// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Common.h"
#include "R3000A.h"
#include "IopBios.h"
#include "IopHw.h"
#include "IopMem.h"
#include "Memory.h"
#include "arm64/rec/ArmRegs.h"
#include "arm64/rec/RecCore.h"
#include "DebugTools/SymbolGuardian.h"

#include "common/Assertions.h"
#include "common/Console.h"

extern void psxADDU();

namespace
{
	ArmBlockMap s_blocks;
	u8* s_base = nullptr;
	u8* s_end = nullptr;
	u8* s_ptr = nullptr;

	Label* s_done = nullptr;
	bool s_closed = false;
	u32 s_pc = 0;

	constexpr u32 kMaxOps = 32;

	u32 Rs(u32 code) { return (code >> 21) & 31; }
	u32 Rt(u32 code) { return (code >> 16) & 31; }
	u32 Rd(u32 code) { return (code >> 11) & 31; }
	u32 Sa(u32 code) { return (code >> 6) & 31; }

	void LoadW(const Register& dest, u32 index)
	{
		if (index == 0)
			armAsm->Mov(dest, 0);
		else
			armAsm->Ldr(dest, MemOperand(x19, index * 4));
	}

	void StoreW(u32 index, const Register& src)
	{
		if (index)
			armAsm->Str(src, MemOperand(x19, index * 4));
	}

	void BumpCycle()
	{
		armAsm->Ldr(x20, MemOperand(x19, offsetof(psxRegisters, cycle)));
		armAsm->Add(x20, x20, 1);
		armAsm->Str(x20, MemOperand(x19, offsetof(psxRegisters, cycle)));
	}

	void StorePc(u32 pc)
	{
		armAsm->Mov(w0, pc);
		armAsm->Str(w0, MemOperand(x19, offsetof(psxRegisters, pc)));
	}

	bool IsBranch(u32 code)
	{
		const u32 op = code >> 26;
		if (op == 1)
		{
			const u32 rt = Rt(code);
			return rt == 0 || rt == 1 || rt == 16 || rt == 17;
		}
		if (op >= 2 && op <= 7)
			return true;
		if (op == 0)
		{
			const u32 funct = code & 63;
			return funct == 8 || funct == 9;
		}
		return false;
	}

	u32 iopInvoke(u32 pc, u32 code, u32 is_branch)
	{
		const u32 next = pc + 4;
		psxRegs.pc = next;
		psxRegs.code = code;
		psxRegs.cycle++;
		psxBSC[code >> 26]();
		if (is_branch)
			return 1;
		return psxRegs.pc != next ? 1 : 0;
	}

	int iopTryIrx(u32 delay_pc)
	{
		const u32 slot = iopMemRead32(delay_pc);
		if ((slot >> 16) == 0x2400)
			return R3000A::irxImportExec(R3000A::irxImportTableAddr(delay_pc), static_cast<u16>(slot)) != 0 ? 1 : 0;
		return 0;
	}

	void iopApplyTarget(u32 target)
	{
		if (target == 0x890)
		{
			DevCon.WriteLn(Color_Gray, "R3000: Branch to 0x890 (SYSMEM). Clearing modules.");
			R3000SymbolGuardian.ClearIrxModules();
		}
		if (target == 0xbfc4a000)
			psxRegs.GPR.n.a0 = Ps2MemSize::ExposedIopRam >> 20;
		psxRegs.pc = target;
	}

	void EmitFallback(u32 pc, u32 code, bool is_branch)
	{
		armAsm->Mov(w0, pc);
		armAsm->Mov(w1, code);
		armAsm->Mov(w2, is_branch ? 1 : 0);
		armEmitCall(reinterpret_cast<const void*>(&iopInvoke));
		armAsm->Cbnz(w0, s_done);
	}

	void EmitAluRR(u32 code, void (*operate)())
	{
		const u32 rd = Rd(code);
		if (!rd)
			return;
		LoadW(w0, Rs(code));
		LoadW(w1, Rt(code));
		operate();
		StoreW(rd, w0);
	}

	void AddOp() { armAsm->Add(w0, w0, w1); }
	void SubOp() { armAsm->Sub(w0, w0, w1); }
	void AndOp() { armAsm->And(w0, w0, w1); }
	void OrOp() { armAsm->Orr(w0, w0, w1); }
	void XorOp() { armAsm->Eor(w0, w0, w1); }
	void NorOp()
	{
		armAsm->Orr(w0, w0, w1);
		armAsm->Mvn(w0, w0);
	}

	void EmitSlt(u32 code, bool unsigned_cmp)
	{
		const u32 rd = Rd(code);
		if (!rd)
			return;
		LoadW(w0, Rs(code));
		LoadW(w1, Rt(code));
		armAsm->Cmp(w0, w1);
		armAsm->Cset(w0, unsigned_cmp ? lo : lt);
		StoreW(rd, w0);
	}

	void EmitShiftImm(u32 code, bool arithmetic, bool right)
	{
		const u32 rd = Rd(code);
		if (!rd)
			return;
		LoadW(w0, Rt(code));
		const u32 sa = Sa(code);
		if (sa)
		{
			if (!right)
				armAsm->Lsl(w0, w0, sa);
			else if (arithmetic)
				armAsm->Asr(w0, w0, sa);
			else
				armAsm->Lsr(w0, w0, sa);
		}
		StoreW(rd, w0);
	}

	void EmitShiftReg(u32 code, bool arithmetic, bool right)
	{
		const u32 rd = Rd(code);
		if (!rd)
			return;
		LoadW(w0, Rt(code));
		LoadW(w1, Rs(code));
		armAsm->And(w1, w1, 31);
		if (!right)
			armAsm->Lsl(w0, w0, w1);
		else if (arithmetic)
			armAsm->Asr(w0, w0, w1);
		else
			armAsm->Lsr(w0, w0, w1);
		StoreW(rd, w0);
	}

	void EmitImmArith(u32 code, bool sign_imm, int kind)
	{
		const u32 rt = Rt(code);
		if (!rt && kind != 4)
			return;
		LoadW(w0, Rs(code));
		const u32 imm = sign_imm ? static_cast<u32>(static_cast<s32>(static_cast<s16>(code & 0xffff))) : (code & 0xffff);
		if (kind == 0)
			armAsm->Add(w0, w0, imm);
		else if (kind == 1)
			armAsm->And(w0, w0, imm);
		else if (kind == 2)
			armAsm->Orr(w0, w0, imm);
		else if (kind == 3)
			armAsm->Eor(w0, w0, imm);
		else
			armAsm->Mov(w0, (code & 0xffff) << 16);
		if (rt)
			StoreW(rt, w0);
	}

	void EmitSltI(u32 code, bool unsigned_cmp)
	{
		const u32 rt = Rt(code);
		if (!rt)
			return;
		LoadW(w0, Rs(code));
		const s32 imm = static_cast<s16>(code & 0xffff);
		armAsm->Cmp(w0, unsigned_cmp ? static_cast<u32>(imm) : imm);
		armAsm->Cset(w0, unsigned_cmp ? lo : lt);
		StoreW(rt, w0);
	}

	bool EmitOne(u32 pc, u32 code);

	void EmitDelay(u32 pc)
	{
		const u32 code = iopMemRead32(pc);
		EmitOne(pc, code);
	}

	void EmitBranch(u32 pc, u32 code, Condition cond, bool have_rt, bool link, bool always, bool reg_target)
	{
		const u32 delay_pc = pc + 4;
		const u32 delay = iopMemRead32(delay_pc);
		if (IsBranch(delay))
		{
			EmitFallback(pc, code, true);
			armAsm->B(s_done);
			s_closed = true;
			return;
		}

		if ((code >> 26) == 2)
		{
			Label cont;
			StorePc(delay_pc);
			armAsm->Mov(w0, delay_pc);
			armEmitCall(reinterpret_cast<const void*>(&iopTryIrx));
			armAsm->Cbz(w0, &cont);
			BumpCycle();
			armAsm->B(s_done);
			armAsm->Bind(&cont);
		}

		if (reg_target)
			LoadW(w22, Rs(code));
		else if (!always)
		{
			LoadW(w0, Rs(code));
			if (have_rt)
				LoadW(w1, Rt(code));
			if (have_rt)
				armAsm->Cmp(w0, w1);
			else
				armAsm->Cmp(w0, 0);
			armAsm->Cset(x21, cond);
		}

		if (link)
		{
			const u32 dest = reg_target ? Rd(code) : 31;
			if (dest)
			{
				armAsm->Mov(w0, pc + 8);
				StoreW(dest, w0);
			}
		}

		BumpCycle();
		EmitDelay(delay_pc);
		if (s_closed)
			return;

		const s32 imm = static_cast<s16>(code & 0xffff);
		const u32 imm_target = pc + 4 + static_cast<u32>(imm * 4);
		const u32 j_target = ((pc + 4) & 0xf0000000u) | ((code & 0x03ffffffu) << 2);
		const u32 fixed_target = ((code >> 26) == 2 || (code >> 26) == 3) ? j_target : imm_target;

		Label miss;
		if (!always && !reg_target)
			armAsm->Cbz(x21, &miss);
		else if (!always && reg_target)
			armAsm->Cbz(x21, &miss);

		if (reg_target)
		{
			armAsm->Mov(w0, w22);
			armEmitCall(reinterpret_cast<const void*>(&iopApplyTarget));
		}
		else
		{
			armAsm->Mov(w0, fixed_target);
			armEmitCall(reinterpret_cast<const void*>(&iopApplyTarget));
		}
		armAsm->B(s_done);

		if (!always)
		{
			armAsm->Bind(&miss);
			StorePc(pc + 8);
			armAsm->B(s_done);
		}
		s_closed = true;
	}

	// 0 = not handled, 1 = arithmetic emitted, 2 = branch emitted.
	int EmitSpecial(u32 pc, u32 code)
	{
		switch (code & 63)
		{
			case 0: EmitShiftImm(code, false, false); return 1;
			case 2: EmitShiftImm(code, false, true); return 1;
			case 3: EmitShiftImm(code, true, true); return 1;
			case 4: EmitShiftReg(code, false, false); return 1;
			case 6: EmitShiftReg(code, false, true); return 1;
			case 7: EmitShiftReg(code, true, true); return 1;
			case 8: EmitBranch(pc, code, al, false, false, true, true); return 2;
			case 9: EmitBranch(pc, code, al, false, true, true, true); return 2;
			case 16:
			case 18:
				if (Rd(code))
				{
					LoadW(w0, (code & 63) == 16 ? 32 : 33);
					StoreW(Rd(code), w0);
				}
				return 1;
			case 17:
			case 19:
				LoadW(w0, Rs(code));
				StoreW((code & 63) == 17 ? 32 : 33, w0);
				return 1;
			case 33: EmitAluRR(code, AddOp); return 1;
			case 35: EmitAluRR(code, SubOp); return 1;
			case 36: EmitAluRR(code, AndOp); return 1;
			case 37: EmitAluRR(code, OrOp); return 1;
			case 38: EmitAluRR(code, XorOp); return 1;
			case 39: EmitAluRR(code, NorOp); return 1;
			case 42: EmitSlt(code, false); return 1;
			case 43: EmitSlt(code, true); return 1;
			default: return 0;
		}
	}

	bool EmitOne(u32 pc, u32 code)
	{
		const u32 op = code >> 26;
		switch (op)
		{
			case 0:
			{
				const int kind = EmitSpecial(pc, code);
				if (kind == 2)
					return true;
				if (kind == 1)
				{
					BumpCycle();
					return false;
				}
				break;
			}
			case 1:
			{
				const u32 rt = Rt(code);
				if (rt == 0)
					EmitBranch(pc, code, lt, false, false, false, false);
				else if (rt == 1)
					EmitBranch(pc, code, ge, false, false, false, false);
				else if (rt == 16)
					EmitBranch(pc, code, lt, false, true, false, false);
				else if (rt == 17)
					EmitBranch(pc, code, ge, false, true, false, false);
				else
					break;
				return true;
			}
			case 2: EmitBranch(pc, code, al, false, false, true, false); return true;
			case 3: EmitBranch(pc, code, al, false, true, true, false); return true;
			case 4: EmitBranch(pc, code, eq, true, false, false, false); return true;
			case 5: EmitBranch(pc, code, ne, true, false, false, false); return true;
			case 6: EmitBranch(pc, code, le, false, false, false, false); return true;
			case 7: EmitBranch(pc, code, gt, false, false, false, false); return true;
			case 9: EmitImmArith(code, true, 0); BumpCycle(); return false;
			case 10: EmitSltI(code, false); BumpCycle(); return false;
			case 11: EmitSltI(code, true); BumpCycle(); return false;
			case 12: EmitImmArith(code, false, 1); BumpCycle(); return false;
			case 13: EmitImmArith(code, false, 2); BumpCycle(); return false;
			case 14: EmitImmArith(code, false, 3); BumpCycle(); return false;
			case 15: EmitImmArith(code, false, 4); BumpCycle(); return false;
			default: break;
		}

		EmitFallback(pc, code, IsBranch(code));
		if (IsBranch(code))
		{
			armAsm->B(s_done);
			s_closed = true;
			return true;
		}
		return false;
	}

	void ResetBuffer()
	{
		s_ptr = s_base;
		s_blocks.Reset();
	}

	u8* Compile(u32 start)
	{
		if (!s_ptr || s_ptr + 16384 >= s_end)
			ResetBuffer();

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_end - s_ptr), nullptr);
		u8* const fn = armStartBlock();
		Label done;
		s_done = &done;
		s_closed = false;

		armBeginStackFrame(false);
		armMoveAddressToReg(x19, &psxRegs);

		u32 pc = start;
		u32 covered = start + 4;
		for (u32 n = 0; n < kMaxOps && !s_closed; n++)
		{
			const u32 code = iopMemRead32(pc);
			s_pc = pc;
			const bool branch = EmitOne(pc, code);
			if (branch)
			{
				covered = pc + 8;
				break;
			}
			pc += 4;
			covered = pc;
		}

		if (!s_closed)
			StorePc(pc);
		armAsm->Bind(&done);
		armEmitCall(reinterpret_cast<const void*>(&iopEventTest));
		armEndStackFrame(false);
		armAsm->Ret();
		armEndBlock();
		s_ptr = armGetAsmPtr();
		s_done = nullptr;

		s_blocks.Insert(start, fn, covered - start);
		return fn;
	}

	void SelfTest()
	{
		psxRegisters saved = psxRegs;
		psxRegs.GPR.r[1] = 5;
		psxRegs.GPR.r[2] = 7;
		psxRegs.GPR.r[3] = 0;
		psxRegs.code = (1u << 21) | (2u << 16) | (3u << 11) | 33u;
		psxADDU();
		const u32 interp = psxRegs.GPR.r[3];

		psxRegs.GPR.r[1] = 5;
		psxRegs.GPR.r[2] = 7;
		psxRegs.GPR.r[3] = 0;
		psxRegs.pc = 0;

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_end - s_ptr), nullptr);
		u8* const fn = armStartBlock();
		armBeginStackFrame(false);
		armMoveAddressToReg(x19, &psxRegs);
		LoadW(w0, 1);
		LoadW(w1, 2);
		armAsm->Add(w0, w0, w1);
		StoreW(3, w0);
		StorePc(0x20);
		armEndStackFrame(false);
		armAsm->Ret();
		armEndBlock();
		s_ptr = armGetAsmPtr();

		using Fn = void (*)();
		reinterpret_cast<Fn>(fn)();
		const u32 rec = psxRegs.GPR.r[3];
		const u32 pc = psxRegs.pc;
		psxRegs = saved;

		if (interp != 12 || rec != 12 || pc != 0x20)
			pxFailRel("arm64 IOP recompiler self-test failed");
	}
}

static void recReserve()
{
	s_base = SysMemory::GetIOPRec();
	s_end = SysMemory::GetIOPRecEnd();
	s_ptr = s_base;
	s_blocks.Reset();
	if (s_base)
		SelfTest();
}

static void recReset()
{
	ResetBuffer();
}

static void recShutdown()
{
	s_blocks.Reset();
	s_ptr = s_base;
}

static s32 recExecuteBlock(s32 eeCycles)
{
	psxRegs.iopBreak = 0;
	psxRegs.iopCycleEE = eeCycles;

	while (psxRegs.iopCycleEE > 0)
	{
		if ((psxHu32(HW_ICFG) & 8) && ((psxRegs.pc & 0x1fffffff) == 0xa0u || (psxRegs.pc & 0x1fffffff) == 0xb0u || (psxRegs.pc & 0x1fffffff) == 0xc0u))
			psxBiosCall();

		const u64 last = psxRegs.cycle;
		u8* fn = s_blocks.Find(psxRegs.pc);
		if (!fn)
			fn = Compile(psxRegs.pc);
		reinterpret_cast<void (*)()>(fn)();

		if (psxHu32(HW_ICFG) & (1 << 3))
		{
			const u32 cnum = 1280;
			const u32 cdenom = 147;
			const u32 t = (cnum * static_cast<u32>(psxRegs.cycle - last)) + psxRegs.iopCycleEECarry;
			psxRegs.iopCycleEE -= static_cast<s32>(t / cdenom);
			psxRegs.iopCycleEECarry = t % cdenom;
		}
		else
			psxRegs.iopCycleEE -= static_cast<s32>(psxRegs.cycle - last) * 8;
	}
	return psxRegs.iopBreak + psxRegs.iopCycleEE;
}

static void recClear(u32 addr, u32 size)
{
	s_blocks.Invalidate(addr, size * 4);
}

R3000Acpu psxRec = {
	recReserve,
	recReset,
	recExecuteBlock,
	recClear,
	recShutdown,
};
