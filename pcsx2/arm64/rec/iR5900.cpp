// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Common.h"
#include "R5900.h"
#include "R5900OpcodeTables.h"
#include "Memory.h"
#include "Cache.h"
#include "Config.h"
#include "VMManager.h"
#include "arm64/rec/ArmRegs.h"
#include "arm64/rec/RecCore.h"
#include "arm64/rec/RecInternal.h"

#include "common/Assertions.h"
#include "common/FastJmp.h"

#include <cstring>

namespace
{
	ArmBlockMap s_blocks;
	u8* s_base = nullptr;
	u8* s_limit = nullptr;
	u8* s_ptr = nullptr;

	Label* s_done = nullptr;
	bool s_closed = false;
	u32 s_ee_pc = 0;
	fastjmp_buf s_jmp;
	bool s_exit = false;

	void Bump()
	{
		armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
		armAsm->Add(x20, x20, 1);
		armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
	}

	constexpr int kHiOff = static_cast<int>(offsetof(cpuRegisters, HI));
	constexpr int kLoOff = static_cast<int>(offsetof(cpuRegisters, LO));

	void Load64(const Register& dest, u32 gpr)
	{
		if (gpr == 0)
			armAsm->Mov(dest, 0);
		else
			armAsm->Ldr(dest, MemOperand(x19, gpr * 16));
	}

	void Load32(const Register& dest, u32 gpr)
	{
		if (gpr == 0)
			armAsm->Mov(dest, 0);
		else
			armAsm->Ldr(dest, MemOperand(x19, gpr * 16));
	}

	void Store64(u32 gpr, const Register& src)
	{
		if (gpr)
			armAsm->Str(src, MemOperand(x19, gpr * 16));
	}

	// LO/HI halves: upper=0 -> UD[0], upper=1 -> UD[1] (pipeline 1).
	void StoreHiLo64(bool upper, const Register& lo, const Register& hi)
	{
		const int add = upper ? 8 : 0;
		armAsm->Str(lo, MemOperand(x19, kLoOff + add));
		armAsm->Str(hi, MemOperand(x19, kHiOff + add));
	}

	void EmitMULT(bool sign, bool upper)
	{
		Load32(w0, _Rs_);
		Load32(w1, _Rt_);
		if (sign)
			armAsm->Smull(x2, w0, w1);
		else
			armAsm->Umull(x2, w0, w1);
		// Sign-extend both halves into 64-bit LO/HI (even for MULTU).
		armAsm->Sxtw(x0, w2);
		armAsm->Asr(x1, x2, 32);
		StoreHiLo64(upper, x0, x1);
		if (_Rd_)
			Store64(_Rd_, x0);
		Bump();
	}

	void EmitMADD(bool sign, bool upper)
	{
		Load32(w0, _Rs_);
		Load32(w1, _Rt_);
		if (sign)
			armAsm->Smull(x2, w0, w1);
		else
			armAsm->Umull(x2, w0, w1);
		const int add = upper ? 8 : 0;
		// Acc = (u32)LO | ((u32)HI << 32), then add product. Needs proper testing.
		armAsm->Ldr(w0, MemOperand(x19, kLoOff + add));
		armAsm->Ldr(w1, MemOperand(x19, kHiOff + add));
		armAsm->Lsl(x1, x1, 32);
		armAsm->Orr(x0, x0, x1);
		armAsm->Add(x2, x2, x0);
		armAsm->Sxtw(x0, w2);
		armAsm->Asr(x1, x2, 32);
		StoreHiLo64(upper, x0, x1);
		if (_Rd_)
			Store64(_Rd_, x0);
		Bump();
	}

	void EmitDIV(bool sign, bool upper)
	{
		Load32(w0, _Rs_);
		Load32(w1, _Rt_);
		Label ok, done;
		armAsm->Cbnz(w1, &ok);
		// MIPS div-by-zero: LO = signed? (rs<0)?1:-1 : -1; HI = (s32)rs
		if (sign)
		{
			armAsm->Asr(w2, w0, 31);
			armAsm->Lsl(w2, w2, 1);
			armAsm->Mvn(w2, w2);
		}
		else
			armAsm->Mov(w2, -1);
		armAsm->Sxtw(x2, w2);
		armAsm->Sxtw(x3, w0);
		armAsm->B(&done);
		armAsm->Bind(&ok);
		// ARM SDIV INT_MIN/-1 matches MIPS (LO=INT_MIN, rem via MSUB = 0).
		if (sign)
			armAsm->Sdiv(w2, w0, w1);
		else
			armAsm->Udiv(w2, w0, w1);
		armAsm->Msub(w3, w2, w1, w0);
		armAsm->Sxtw(x2, w2);
		armAsm->Sxtw(x3, w3);
		armAsm->Bind(&done);
		StoreHiLo64(upper, x2, x3);
		Bump();
	}

	void EmitMFHILO(bool hi, bool upper)
	{
		if (!_Rd_)
			return;
		armAsm->Ldr(x0, MemOperand(x19, (hi ? kHiOff : kLoOff) + (upper ? 8 : 0)));
		Store64(_Rd_, x0);
		Bump();
	}

	void EmitMTHILO(bool hi, bool upper)
	{
		Load64(x0, _Rs_);
		armAsm->Str(x0, MemOperand(x19, (hi ? kHiOff : kLoOff) + (upper ? 8 : 0)));
		Bump();
	}

	void StorePc(u32 pc)
	{
		armAsm->Mov(w0, pc);
		armAsm->Str(w0, MemOperand(x19, offsetof(cpuRegisters, pc)));
	}

	void LoadVec(const VRegister& dest, u32 gpr)
	{
		if (gpr == 0)
			armAsm->Eor(dest.V16B(), dest.V16B(), dest.V16B());
		else
			armAsm->Ldr(dest, MemOperand(x19, gpr * 16));
	}

	void StoreVec(u32 gpr, const VRegister& src)
	{
		if (gpr)
			armAsm->Str(src, MemOperand(x19, gpr * 16));
	}
}

u32 eeRecInvoke(u32 pc, u32 code, void (*fn)(), u32 cycle_add)
{
	const u32 next = pc + 4;
	cpuRegs.pc = next;
	cpuRegs.code = code;
	cpuRegs.cycle += cycle_add ? cycle_add : 1;
	fn();
	return cpuRegs.pc != next ? 1 : 0;
}

void eeRecTestEvents();

void eeRecNotifyHardware(u32 addr)
{
	if ((addr & 0xFFFFE000) == 0x10000000)
		eeRecTestEvents();
}

void eeRecTestEvents()
{
	_cpuEventTest_Shared();
	if (s_exit)
	{
		s_exit = false;
		writebackCache();
		fastjmp_jmp(&s_jmp, 1);
	}
}

void eeEmitInterpreterCall(void (*fn)())
{
	const u32 code = cpuRegs.code;
	const R5900::OPCODE& op = R5900::GetInstruction(code);
	const bool branch = (op.flags & IS_BRANCH) != 0;
	u32 cycles = op.cycles >> 3;
	if (cycles < 1)
		cycles = 1;
	if (branch)
	{
		const u32 delay_cycles = R5900::GetInstruction(memRead32(s_ee_pc + 4)).cycles >> 3;
		cycles += delay_cycles ? delay_cycles : 1;
	}

	armAsm->Mov(w0, s_ee_pc);
	armAsm->Mov(w1, code);
	armMoveAddressToReg(x2, reinterpret_cast<const void*>(fn));
	armAsm->Mov(w3, cycles);
	armEmitCall(reinterpret_cast<const void*>(&eeRecInvoke));
	if (branch)
	{
		armAsm->B(s_done);
		s_closed = true;
	}
	else
		armAsm->Cbnz(w0, s_done);
}

namespace
{
	void CompileDelay(u32 pc)
	{
		const u32 saved_pc = s_ee_pc;
		const u32 saved_code = cpuRegs.code;
		cpuRegs.code = memRead32(pc);
		s_ee_pc = pc;
		const R5900::OPCODE& op = R5900::GetInstruction(cpuRegs.code);
		if (op.recompile)
			op.recompile();
		else if (op.interpret)
			eeEmitInterpreterCall(op.interpret);
		cpuRegs.code = saved_code;
		s_ee_pc = saved_pc;
	}

	void EmitBranch(Condition cond, bool have_rt, bool link, u32 link_reg, bool likely, bool always, bool reg_target, bool jal, bool jr)
	{
		const u32 pc = s_ee_pc;
		const u32 code = cpuRegs.code;
		const u32 delay_pc = pc + 4;
		const u32 delay_code = memRead32(delay_pc);
		if (R5900::GetInstruction(delay_code).flags & IS_BRANCH)
		{
			eeEmitInterpreterCall(R5900::GetInstruction(code).interpret);
			return;
		}

		if (reg_target)
			Load32(w22, _Rs_);
		else if (!always)
		{
			Load64(x0, _Rs_);
			if (have_rt)
				Load64(x1, _Rt_);
			if (have_rt)
				armAsm->Cmp(x0, x1);
			else
				armAsm->Cmp(x0, 0);
			armAsm->Cset(x21, cond);
		}

		if (jal)
		{
			armAsm->Mov(w0, ((pc + 4) & 0xf0000000u) | ((code & 0x03ffffffu) << 2));
			armEmitCall(reinterpret_cast<const void*>(+[](u32 target) {
				if (EmuConfig.Gamefixes.GoemonTlbHack && target == 0x3563b8)
					GoemonUnloadTlb(cpuRegs.GPR.n.a0.UL[0]);
			}));
		}
		if (jr)
		{
			armAsm->Mov(w0, w22);
			armEmitCall(reinterpret_cast<const void*>(+[](u32 target) {
				if (EmuConfig.Gamefixes.GoemonTlbHack && (target == 0x33ad48 || target == 0x35060c))
					GoemonPreloadTlb();
			}));
		}

		if (link && link_reg)
		{
			armAsm->Mov(x0, static_cast<u64>(pc + 8));
			Store64(link_reg, x0);
		}

		const s32 imm = static_cast<s16>(code & 0xffff);
		const u32 imm_target = pc + 4 + static_cast<u32>(imm * 4);
		const u32 j_target = ((pc + 4) & 0xf0000000u) | ((code & 0x03ffffffu) << 2);
		const bool jump = (code >> 26) == 2 || (code >> 26) == 3;
		const u32 fixed = jump ? j_target : imm_target;

		Bump();

		if (likely)
		{
			Label take;
			armAsm->Cbnz(x21, &take);
			StorePc(pc + 8);
			armAsm->B(s_done);
			armAsm->Bind(&take);
		}

		CompileDelay(delay_pc);
		if (s_closed)
			return;

		Label miss;
		if (!always)
			armAsm->Cbz(x21, &miss);

		if (reg_target)
		{
			armAsm->Mov(w0, w22);
			armAsm->Str(w0, MemOperand(x19, offsetof(cpuRegisters, pc)));
		}
		else
			StorePc(fixed);
		armAsm->B(s_done);

		if (!always)
		{
			armAsm->Bind(&miss);
			StorePc(pc + 8);
			armAsm->B(s_done);
		}
		s_closed = true;
	}

	void ResetBuffer()
	{
		s_ptr = s_base;
		s_blocks.Reset();
		armRecResetBackpatch();
	}

	u8* Compile(u32 start)
	{
		if (!s_ptr || s_ptr + 32768 >= s_limit)
			ResetBuffer();

		// Match x86: ELF entry / EELOAD bookkeeping runs when the block is compiled,
		// not by forcing one-instruction blocks until HasBootedELF() (which stays false
		// for BIOS-only boots with CRC 0). Needs proper testing on game ELF boot.
		if (start == VMManager::Internal::GetCurrentELFEntryPoint())
			VMManager::Internal::EntryPointCompilingOnCPUThread();

		if (start == EELOAD_START)
		{
			const u32 mainjump = memRead32(EELOAD_START + 0x9c);
			if (mainjump >> 26 == 3)
				g_eeloadMain = ((EELOAD_START + 0xa0) & 0xf0000000U) | (mainjump << 2 & 0x0fffffffU);
		}

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_limit - s_ptr), nullptr);
		u8* const fn = armStartBlock();
		Label done;
		s_done = &done;
		s_closed = false;

		armBeginStackFrame(false);
		armMoveAddressToReg(x19, &cpuRegs);

		if (g_eeloadMain && start == g_eeloadMain)
		{
			armEmitCall(reinterpret_cast<const void*>(&eeloadHook));
			if (VMManager::Internal::IsFastBootInProgress())
			{
				const u32 typeAexecjump = memRead32(EELOAD_START + 0x470);
				const u32 typeBexecjump = memRead32(EELOAD_START + 0x5B0);
				const u32 typeCexecjump = memRead32(EELOAD_START + 0x618);
				const u32 typeDexecjump = memRead32(EELOAD_START + 0x600);
				if ((typeBexecjump >> 26 == 3) || (typeCexecjump >> 26 == 3) || (typeDexecjump >> 26 == 3))
					g_eeloadExec = EELOAD_START + 0x2B8;
				else if (typeAexecjump >> 26 == 3)
					g_eeloadExec = EELOAD_START + 0x170;
				else
					Console.WriteLn("recCompile: Could not enable launch arguments for fast boot mode; unidentified BIOS version!");
			}
		}

		if (g_eeloadExec && start == g_eeloadExec)
			armEmitCall(reinterpret_cast<const void*>(&eeloadHook2));

		u32 pc = start;
		u32 covered = start + 4;
		constexpr u32 kMaxOps = 32;
		for (u32 n = 0; n < kMaxOps && !s_closed; n++)
		{
			// Split so EELOAD hook sites always begin a fresh block.
			if (n > 0 && (pc == EELOAD_START || (g_eeloadMain && pc == g_eeloadMain) || (g_eeloadExec && pc == g_eeloadExec) ||
						  pc == VMManager::Internal::GetCurrentELFEntryPoint()))
				break;

			const u32 saved_code = cpuRegs.code;
			cpuRegs.code = memRead32(pc);
			s_ee_pc = pc;
			const R5900::OPCODE& op = R5900::GetInstruction(cpuRegs.code);
			if (op.recompile)
				op.recompile();
			else if (op.interpret)
				eeEmitInterpreterCall(op.interpret);
			cpuRegs.code = saved_code;

			if (s_closed)
			{
				covered = pc + ((op.flags & IS_BRANCH) ? 8 : 4);
				break;
			}
			pc += 4;
			covered = pc;
		}

		if (!s_closed)
			StorePc(pc);

		armAsm->Bind(&done);
		armEndStackFrame(false);
		armAsm->Ret();
		armEndBlock();
		s_ptr = armGetAsmPtr();
		s_done = nullptr;
		s_blocks.Insert(start, fn, covered - start);
		return fn;
	}

	void RunBlock()
	{
		if (cpuRegs.cycle >= cpuRegs.nextEventCycle)
			eeRecTestEvents();
		u8* fn = s_blocks.Find(cpuRegs.pc);
		if (!fn)
			fn = Compile(cpuRegs.pc);
		reinterpret_cast<void (*)()>(fn)();
	}

	void SelfTest()
	{
		const auto r1 = cpuRegs.GPR.r[1];
		const auto r2 = cpuRegs.GPR.r[2];
		const u32 pc = cpuRegs.pc;
		const u32 code = cpuRegs.code;

		cpuRegs.GPR.r[1].UD[0] = 10;
		cpuRegs.GPR.r[1].UD[1] = 0x1111;
		cpuRegs.GPR.r[2].UD[0] = 0;
		cpuRegs.GPR.r[2].UD[1] = 0x2222;
		cpuRegs.code = (9u << 26) | (1u << 21) | (2u << 16) | 5u;
		R5900::Interpreter::OpcodeImpl::ADDIU();
		const u64 interp = cpuRegs.GPR.r[2].UD[0];
		const u64 interp_hi = cpuRegs.GPR.r[2].UD[1];

		cpuRegs.GPR.r[1].UD[0] = 10;
		cpuRegs.GPR.r[1].UD[1] = 0x1111;
		cpuRegs.GPR.r[2].UD[0] = 99;
		cpuRegs.GPR.r[2].UD[1] = 0x2222;

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_limit - s_ptr), nullptr);
		u8* const fn = armStartBlock();
		armBeginStackFrame(false);
		armMoveAddressToReg(x19, &cpuRegs);
		Load32(w0, 1);
		armAsm->Add(w0, w0, 5);
		armAsm->Sxtw(x0, w0);
		Store64(2, x0);
		armEndStackFrame(false);
		armAsm->Ret();
		armEndBlock();
		s_ptr = armGetAsmPtr();
		reinterpret_cast<void (*)()>(fn)();

		const u64 rec = cpuRegs.GPR.r[2].UD[0];
		const u64 rec_hi = cpuRegs.GPR.r[2].UD[1];
		cpuRegs.GPR.r[1] = r1;
		cpuRegs.GPR.r[2] = r2;
		cpuRegs.pc = pc;
		cpuRegs.code = code;

		if (interp != 15 || interp_hi != 0x2222 || rec != interp || rec_hi != interp_hi)
			pxFailRel("arm64 EE recompiler self-test failed");

		armRecCop1SelfTest();

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_limit - s_ptr), nullptr);
		armRecMmiSelfTest();
		s_ptr = armGetAsmPtr();

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_limit - s_ptr), nullptr);
		armRecMultDivSelfTest();
		s_ptr = armGetAsmPtr();

		armSetAsmPtr(s_ptr, static_cast<size_t>(s_limit - s_ptr), nullptr);
		armRecUnalignedSelfTest();
		s_ptr = armGetAsmPtr();
	}
}

namespace R5900 {
namespace Dynarec {
namespace OpcodeImpl {

void recADDIU()
{
	if (!_Rt_)
		return;
	Load32(w0, _Rs_);
	armAsm->Add(w0, w0, static_cast<s32>(_Imm_));
	armAsm->Sxtw(x0, w0);
	Store64(_Rt_, x0);
	Bump();
}

void recDADDIU()
{
	if (!_Rt_)
		return;
	Load64(x0, _Rs_);
	armAsm->Add(x0, x0, static_cast<s64>(_Imm_));
	Store64(_Rt_, x0);
	Bump();
}

void recADDU()
{
	if (!_Rd_)
		return;
	Load32(w0, _Rs_);
	Load32(w1, _Rt_);
	armAsm->Add(w0, w0, w1);
	armAsm->Sxtw(x0, w0);
	Store64(_Rd_, x0);
	Bump();
}

void recDADDU()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Add(x0, x0, x1);
	Store64(_Rd_, x0);
	Bump();
}

void recSUBU()
{
	if (!_Rd_)
		return;
	Load32(w0, _Rs_);
	Load32(w1, _Rt_);
	armAsm->Sub(w0, w0, w1);
	armAsm->Sxtw(x0, w0);
	Store64(_Rd_, x0);
	Bump();
}

void recDSUBU()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Sub(x0, x0, x1);
	Store64(_Rd_, x0);
	Bump();
}

void recAND()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->And(x0, x0, x1);
	Store64(_Rd_, x0);
	Bump();
}

void recOR()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Orr(x0, x0, x1);
	Store64(_Rd_, x0);
	Bump();
}

void recXOR()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Eor(x0, x0, x1);
	Store64(_Rd_, x0);
	Bump();
}

void recNOR()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Orr(x0, x0, x1);
	armAsm->Mvn(x0, x0);
	Store64(_Rd_, x0);
	Bump();
}

void recANDI()
{
	if (!_Rt_)
		return;
	Load64(x0, _Rs_);
	armAsm->And(x0, x0, static_cast<u64>(_ImmU_));
	Store64(_Rt_, x0);
	Bump();
}

void recORI()
{
	if (!_Rt_)
		return;
	Load64(x0, _Rs_);
	armAsm->Orr(x0, x0, static_cast<u64>(_ImmU_));
	Store64(_Rt_, x0);
	Bump();
}

void recXORI()
{
	if (!_Rt_)
		return;
	Load64(x0, _Rs_);
	armAsm->Eor(x0, x0, static_cast<u64>(_ImmU_));
	Store64(_Rt_, x0);
	Bump();
}

void recSLT()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Cmp(x0, x1);
	armAsm->Cset(x0, lt);
	Store64(_Rd_, x0);
	Bump();
}

void recSLTU()
{
	if (!_Rd_)
		return;
	Load64(x0, _Rs_);
	Load64(x1, _Rt_);
	armAsm->Cmp(x0, x1);
	armAsm->Cset(x0, lo);
	Store64(_Rd_, x0);
	Bump();
}

void recSLTI()
{
	if (!_Rt_)
		return;
	Load64(x0, _Rs_);
	armAsm->Cmp(x0, static_cast<s64>(_Imm_));
	armAsm->Cset(x0, lt);
	Store64(_Rt_, x0);
	Bump();
}

void recSLTIU()
{
	if (!_Rt_)
		return;
	Load64(x0, _Rs_);
	armAsm->Cmp(x0, static_cast<u64>(static_cast<s64>(_Imm_)));
	armAsm->Cset(x0, lo);
	Store64(_Rt_, x0);
	Bump();
}

void recLUI()
{
	if (!_Rt_)
		return;
	armAsm->Mov(x0, static_cast<s64>(static_cast<s32>(_ImmU_ << 16)));
	Store64(_Rt_, x0);
	Bump();
}

static void ShiftImm32(bool right, bool arithmetic)
{
	if (!_Rd_)
		return;
	Load32(w0, _Rt_);
	if (_Sa_)
	{
		if (!right)
			armAsm->Lsl(w0, w0, _Sa_);
		else if (arithmetic)
			armAsm->Asr(w0, w0, _Sa_);
		else
			armAsm->Lsr(w0, w0, _Sa_);
	}
	armAsm->Sxtw(x0, w0);
	Store64(_Rd_, x0);
	Bump();
}

static void ShiftReg32(bool right, bool arithmetic)
{
	if (!_Rd_)
		return;
	Load32(w0, _Rt_);
	Load32(w1, _Rs_);
	armAsm->And(w1, w1, 31);
	if (!right)
		armAsm->Lsl(w0, w0, w1);
	else if (arithmetic)
		armAsm->Asr(w0, w0, w1);
	else
		armAsm->Lsr(w0, w0, w1);
	armAsm->Sxtw(x0, w0);
	Store64(_Rd_, x0);
	Bump();
}

static void ShiftImm64(u32 extra, bool right, bool arithmetic)
{
	if (!_Rd_)
		return;
	Load64(x0, _Rt_);
	const u32 sa = _Sa_ + extra;
	if (sa)
	{
		if (!right)
			armAsm->Lsl(x0, x0, sa);
		else if (arithmetic)
			armAsm->Asr(x0, x0, sa);
		else
			armAsm->Lsr(x0, x0, sa);
	}
	Store64(_Rd_, x0);
	Bump();
}

static void ShiftReg64(bool right, bool arithmetic)
{
	if (!_Rd_)
		return;
	Load64(x0, _Rt_);
	Load32(w1, _Rs_);
	armAsm->And(w1, w1, 63);
	if (!right)
		armAsm->Lsl(x0, x0, x1);
	else if (arithmetic)
		armAsm->Asr(x0, x0, x1);
	else
		armAsm->Lsr(x0, x0, x1);
	Store64(_Rd_, x0);
	Bump();
}

void recSLL() { ShiftImm32(false, false); }
void recSRL() { ShiftImm32(true, false); }
void recSRA() { ShiftImm32(true, true); }
void recSLLV() { ShiftReg32(false, false); }
void recSRLV() { ShiftReg32(true, false); }
void recSRAV() { ShiftReg32(true, true); }
void recDSLL() { ShiftImm64(0, false, false); }
void recDSRL() { ShiftImm64(0, true, false); }
void recDSRA() { ShiftImm64(0, true, true); }
void recDSLL32() { ShiftImm64(32, false, false); }
void recDSRL32() { ShiftImm64(32, true, false); }
void recDSRA32() { ShiftImm64(32, true, true); }
void recDSLLV() { ShiftReg64(false, false); }
void recDSRLV() { ShiftReg64(true, false); }
void recDSRAV() { ShiftReg64(true, true); }

void recJ() { EmitBranch(al, false, false, 0, false, true, false, false, false); }
void recJAL() { EmitBranch(al, false, true, 31, false, true, false, true, false); }
void recJR() { EmitBranch(al, false, false, 0, false, true, true, false, true); }
void recJALR() { EmitBranch(al, false, true, _Rd_, false, true, true, false, true); }

void recBEQ() { EmitBranch(eq, true, false, 0, false, false, false, false, false); }
void recBNE() { EmitBranch(ne, true, false, 0, false, false, false, false, false); }
void recBLEZ() { EmitBranch(le, false, false, 0, false, false, false, false, false); }
void recBGTZ() { EmitBranch(gt, false, false, 0, false, false, false, false, false); }
void recBLTZ() { EmitBranch(lt, false, false, 0, false, false, false, false, false); }
void recBGEZ() { EmitBranch(ge, false, false, 0, false, false, false, false, false); }
void recBLTZAL() { EmitBranch(lt, false, true, 31, false, false, false, false, false); }
void recBGEZAL() { EmitBranch(ge, false, true, 31, false, false, false, false, false); }
void recBEQL() { EmitBranch(eq, true, false, 0, true, false, false, false, false); }
void recBNEL() { EmitBranch(ne, true, false, 0, true, false, false, false, false); }
void recBLEZL() { EmitBranch(le, false, false, 0, true, false, false, false, false); }
void recBGTZL() { EmitBranch(gt, false, false, 0, true, false, false, false, false); }
void recBLTZL() { EmitBranch(lt, false, false, 0, true, false, false, false, false); }
void recBGEZL() { EmitBranch(ge, false, false, 0, true, false, false, false, false); }
void recBLTZALL() { EmitBranch(lt, false, true, 31, true, false, false, false, false); }
void recBGEZALL() { EmitBranch(ge, false, true, 31, true, false, false, false, false); }

void recLB() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 8, true); }
void recLBU() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 8, false); }
void recLH() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 16, true); }
void recLHU() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 16, false); }
void recLW() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 32, true); }
void recLWU() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 32, false); }
void recLD() { armRecEmitLoad(s_ee_pc, _Rs_, _Rt_, _Imm_, 64, false); }
void recLQ() { armRecEmitLoad128(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recSB() { armRecEmitStore(s_ee_pc, _Rs_, _Rt_, _Imm_, 8); }
void recSH() { armRecEmitStore(s_ee_pc, _Rs_, _Rt_, _Imm_, 16); }
void recSW() { armRecEmitStore(s_ee_pc, _Rs_, _Rt_, _Imm_, 32); }
void recSD() { armRecEmitStore(s_ee_pc, _Rs_, _Rt_, _Imm_, 64); }
void recSQ() { armRecEmitStore128(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recLQC2() { armRecEmitLQC2(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recSQC2() { armRecEmitSQC2(s_ee_pc, _Rs_, _Rt_, _Imm_); }

void recLWL() { armRecEmitLWL(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recLWR() { armRecEmitLWR(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recLDL() { armRecEmitLDL(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recLDR() { armRecEmitLDR(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recSWL() { armRecEmitSWL(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recSWR() { armRecEmitSWR(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recSDL() { armRecEmitSDL(s_ee_pc, _Rs_, _Rt_, _Imm_); }
void recSDR() { armRecEmitSDR(s_ee_pc, _Rs_, _Rt_, _Imm_); }

void recMULT() { EmitMULT(true, false); }
void recMULTU() { EmitMULT(false, false); }
void recMULT1() { EmitMULT(true, true); }
void recMULTU1() { EmitMULT(false, true); }
void recMADD() { EmitMADD(true, false); }
void recMADDU() { EmitMADD(false, false); }
void recMADD1() { EmitMADD(true, true); }
void recMADDU1() { EmitMADD(false, true); }
void recDIV() { EmitDIV(true, false); }
void recDIVU() { EmitDIV(false, false); }
void recDIV1() { EmitDIV(true, true); }
void recDIVU1() { EmitDIV(false, true); }
void recMFHI() { EmitMFHILO(true, false); }
void recMFLO() { EmitMFHILO(false, false); }
void recMTHI() { EmitMTHILO(true, false); }
void recMTLO() { EmitMTHILO(false, false); }
void recMFHI1() { EmitMFHILO(true, true); }
void recMFLO1() { EmitMFHILO(false, true); }
void recMTHI1() { EmitMTHILO(true, true); }
void recMTLO1() { EmitMTHILO(false, true); }

// MMI emitters live in iMMI.cpp.

} // namespace OpcodeImpl
} // namespace Dynarec
} // namespace R5900

namespace
{
	void RunMultDivSnippet(void (*emit)())
	{
		u8* const fn = armStartBlock();
		armBeginStackFrame(false);
		armMoveAddressToReg(x19, &cpuRegs);
		emit();
		armEndStackFrame(false);
		armAsm->Ret();
		armEndBlock();
		reinterpret_cast<void (*)()>(fn)();
	}

	void MultDivSelfTestImpl()
	{
		using namespace R5900::Interpreter::OpcodeImpl;
		using namespace R5900::Dynarec::OpcodeImpl;

		const auto saved_gpr = cpuRegs.GPR;
		const auto saved_hi = cpuRegs.HI;
		const auto saved_lo = cpuRegs.LO;
		const u32 saved_code = cpuRegs.code;
		const u64 saved_cycle = cpuRegs.cycle;

		// MULT rd=3, rs=1, rt=2 — SPECIAL | MULT
		cpuRegs.GPR.r[1].SD[0] = -7;
		cpuRegs.GPR.r[2].SD[0] = 13;
		cpuRegs.GPR.r[3] = {};
		cpuRegs.HI = {};
		cpuRegs.LO = {};
		cpuRegs.code = (1u << 21) | (2u << 16) | (3u << 11) | 0x18u;
		MULT();
		{
			const auto interp_rd = cpuRegs.GPR.r[3];
			const auto interp_hi = cpuRegs.HI;
			const auto interp_lo = cpuRegs.LO;
			cpuRegs.GPR.r[3] = {};
			cpuRegs.HI = {};
			cpuRegs.LO = {};
			cpuRegs.cycle = saved_cycle;
			RunMultDivSnippet([]() { recMULT(); });
			if (memcmp(&cpuRegs.GPR.r[3], &interp_rd, sizeof(interp_rd)) != 0 ||
				memcmp(&cpuRegs.HI, &interp_hi, sizeof(interp_hi)) != 0 ||
				memcmp(&cpuRegs.LO, &interp_lo, sizeof(interp_lo)) != 0)
				pxFailRel("arm64 MULT self-test failed");
		}

		// DIV rs=1, rt=2 — overflow INT_MIN / -1
		cpuRegs.GPR.r[1].UL[0] = 0x80000000u;
		cpuRegs.GPR.r[2].UL[0] = 0xffffffffu;
		cpuRegs.HI = {};
		cpuRegs.LO = {};
		cpuRegs.code = (1u << 21) | (2u << 16) | 0x1au;
		DIV();
		{
			const auto interp_hi = cpuRegs.HI;
			const auto interp_lo = cpuRegs.LO;
			cpuRegs.HI = {};
			cpuRegs.LO = {};
			cpuRegs.cycle = saved_cycle;
			RunMultDivSnippet([]() { recDIV(); });
			if (memcmp(&cpuRegs.HI, &interp_hi, sizeof(interp_hi)) != 0 ||
				memcmp(&cpuRegs.LO, &interp_lo, sizeof(interp_lo)) != 0)
				pxFailRel("arm64 DIV overflow self-test failed");
		}

		// DIVU div-by-zero
		cpuRegs.GPR.r[1].UL[0] = 0x12345678u;
		cpuRegs.GPR.r[2].UL[0] = 0;
		cpuRegs.HI = {};
		cpuRegs.LO = {};
		cpuRegs.code = (1u << 21) | (2u << 16) | 0x1bu;
		DIVU();
		{
			const auto interp_hi = cpuRegs.HI;
			const auto interp_lo = cpuRegs.LO;
			cpuRegs.HI = {};
			cpuRegs.LO = {};
			cpuRegs.cycle = saved_cycle;
			RunMultDivSnippet([]() { recDIVU(); });
			if (memcmp(&cpuRegs.HI, &interp_hi, sizeof(interp_hi)) != 0 ||
				memcmp(&cpuRegs.LO, &interp_lo, sizeof(interp_lo)) != 0)
				pxFailRel("arm64 DIVU zero self-test failed");
		}

		// MADD with non-zero HI/LO accumulator
		cpuRegs.GPR.r[1].SD[0] = 5;
		cpuRegs.GPR.r[2].SD[0] = 7;
		cpuRegs.GPR.r[3] = {};
		cpuRegs.LO.SD[0] = 100;
		cpuRegs.HI.SD[0] = 3;
		cpuRegs.LO.SD[1] = 0x1111;
		cpuRegs.HI.SD[1] = 0x2222;
		cpuRegs.code = (0x1cu << 26) | (1u << 21) | (2u << 16) | (3u << 11) | 0u;
		MADD();
		{
			const auto interp_rd = cpuRegs.GPR.r[3];
			const auto interp_hi = cpuRegs.HI;
			const auto interp_lo = cpuRegs.LO;
			cpuRegs.GPR.r[3] = {};
			cpuRegs.LO.SD[0] = 100;
			cpuRegs.HI.SD[0] = 3;
			cpuRegs.LO.SD[1] = 0x1111;
			cpuRegs.HI.SD[1] = 0x2222;
			cpuRegs.cycle = saved_cycle;
			RunMultDivSnippet([]() { recMADD(); });
			if (memcmp(&cpuRegs.GPR.r[3], &interp_rd, sizeof(interp_rd)) != 0 ||
				memcmp(&cpuRegs.HI, &interp_hi, sizeof(interp_hi)) != 0 ||
				memcmp(&cpuRegs.LO, &interp_lo, sizeof(interp_lo)) != 0)
				pxFailRel("arm64 MADD self-test failed");
		}

		// MFHI / MTLO round-trip
		cpuRegs.HI.UD[0] = 0x0123456789abcdefull;
		cpuRegs.GPR.r[4] = {};
		cpuRegs.code = (4u << 11) | 0x10u; // MFHI r4
		MFHI();
		{
			const u64 interp = cpuRegs.GPR.r[4].UD[0];
			cpuRegs.GPR.r[4] = {};
			cpuRegs.cycle = saved_cycle;
			RunMultDivSnippet([]() { recMFHI(); });
			if (cpuRegs.GPR.r[4].UD[0] != interp)
				pxFailRel("arm64 MFHI self-test failed");
		}

		cpuRegs.GPR.r[5].UD[0] = 0xfedcba9876543210ull;
		cpuRegs.LO.UD[0] = 0;
		cpuRegs.code = (5u << 21) | 0x13u; // MTLO r5
		MTLO();
		{
			const u64 interp = cpuRegs.LO.UD[0];
			cpuRegs.LO.UD[0] = 0;
			cpuRegs.cycle = saved_cycle;
			RunMultDivSnippet([]() { recMTLO(); });
			if (cpuRegs.LO.UD[0] != interp)
				pxFailRel("arm64 MTLO self-test failed");
		}

		cpuRegs.GPR = saved_gpr;
		cpuRegs.HI = saved_hi;
		cpuRegs.LO = saved_lo;
		cpuRegs.code = saved_code;
		cpuRegs.cycle = saved_cycle;
	}
}

void armRecMultDivSelfTest()
{
	MultDivSelfTestImpl();
}

void armRecUnalignedSelfTest()
{
	// Branch-free SDL/SDR merge vs interpreter tables (no vtlb needed).
	static const u64 SDL_MASK[8] = {
		0xffffffffffffff00ULL, 0xffffffffffff0000ULL, 0xffffffffff000000ULL, 0xffffffff00000000ULL,
		0xffffff0000000000ULL, 0xffff000000000000ULL, 0xff00000000000000ULL, 0x0000000000000000ULL};
	static const u64 SDR_MASK[8] = {
		0x0000000000000000ULL, 0x00000000000000ffULL, 0x000000000000ffffULL, 0x0000000000ffffffULL,
		0x00000000ffffffffULL, 0x000000ffffffffffULL, 0x0000ffffffffffffULL, 0x00ffffffffffffffULL};
	static const u8 SDL_SHIFT[8] = {56, 48, 40, 32, 24, 16, 8, 0};
	static const u8 SDR_SHIFT[8] = {0, 8, 16, 24, 32, 40, 48, 56};
	constexpr u64 ones = ~u64{0};
	constexpr u64 rt = 0x0123456789abcdefULL;
	constexpr u64 mem = 0xfedcba9876543210ULL;
	for (u32 a = 0; a < 8; a++)
	{
		const u64 sdl_s = static_cast<u64>((~a) & 7) * 8;
		const u64 sdr_s = static_cast<u64>(a & 7) * 8;
		const u64 sdl_bf = (rt >> sdl_s) | (mem & ~(ones >> sdl_s));
		const u64 sdr_bf = (rt << sdr_s) | (mem & ~(ones << sdr_s));
		const u64 sdl_h = (rt >> SDL_SHIFT[a]) | (mem & SDL_MASK[a]);
		const u64 sdr_h = (rt << SDR_SHIFT[a]) | (mem & SDR_MASK[a]);
		if (sdl_bf != sdl_h || sdr_bf != sdr_h || sdl_s != SDL_SHIFT[a] || sdr_s != SDR_SHIFT[a])
			Console.Error("arm64 unaligned SDL/SDR self-test failed at align %u", a);
	}
}

static void recReserve()
{
	s_base = SysMemory::GetEERec();
	s_limit = SysMemory::GetEERecEnd() - 8192;
	s_ptr = s_base;
	s_blocks.Reset();
	armRecInitStubs();
	if (s_base)
		SelfTest();
}

static void recShutdown()
{
	s_blocks.Reset();
	armRecResetBackpatch();
	s_ptr = s_base;
}

static void recReset()
{
	ResetBuffer();
}

static void recStep()
{
	const u32 pc = cpuRegs.pc;
	cpuRegs.pc = pc + 4;
	cpuRegs.code = memRead32(pc);
	cpuRegs.cycle++;
	const R5900::OPCODE& op = R5900::GetInstruction(cpuRegs.code);
	if (op.interpret)
		op.interpret();
}

static void recExecute()
{
	if (fastjmp_set(&s_jmp) != 0)
		return;

	// EELOAD / ELF entry hooks are emitted from Compile() when a block starts
	// at those PCs, matching x86 recRecompile. Needs proper testing.
	for (;;)
		RunBlock();
}

static void recExitExecution()
{
	if (eeEventTestIsActive)
		s_exit = true;
	else
	{
		writebackCache();
		fastjmp_jmp(&s_jmp, 1);
	}
}

static void recCancelInstruction()
{
	fastjmp_jmp(&s_jmp, 0);
}

static void recClear(u32 addr, u32 size)
{
	s_blocks.Invalidate(addr, size * 4);
}

R5900cpu recCpu = {
	recReserve,
	recShutdown,
	recReset,
	recStep,
	recExecute,
	recExitExecution,
	recCancelInstruction,
	recClear,
};
