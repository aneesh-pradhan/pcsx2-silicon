// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Common.h"
#include "VUmicro.h"
#include "VUops.h"
#include "VUflags.h"
#include "Config.h"
#include "Memory.h"
#include "Vif.h"
#include "Dmac.h"
#include "arm64/AsmHelpers.h"

#include "common/FPControl.h"

#include <arm_neon.h>
#include <algorithm>
#include <cstring>

#include "arm64/rec/ArmRegs.h"

extern int vu0branch;
extern void _vuFlushAll(VURegs* VU);

namespace
{
	using StepFn = void (*)(VURegs*);
	StepFn s_vu0_step = nullptr;
	StepFn s_vu1_step = nullptr;

	float VuFlush(u32 bits, uint idx)
	{
		switch (bits & 0x7f800000)
		{
			case 0:
				bits &= 0x80000000;
				break;
			case 0x7f800000:
				if (CHECK_VU_OVERFLOW(idx))
					bits = (bits & 0x80000000) | 0x7f7fffff;
				break;
			default:
				break;
		}
		float value;
		std::memcpy(&value, &bits, sizeof(value));
		return value;
	}

	void LoadVF(float out[4], const VECTOR& vf, uint vu_index)
	{
		for (int i = 0; i < 4; i++)
			out[i] = VuFlush(vf.UL[i], vu_index);
	}

	void WriteMAC(VURegs* VU, VECTOR* dst, const float rs[4], const bool mask[4])
	{
		if (mask[0])
			dst->i.x = VU_MACx_UPDATE(VU, rs[0]);
		else
			VU_MACx_CLEAR(VU);
		if (mask[1])
			dst->i.y = VU_MACy_UPDATE(VU, rs[1]);
		else
			VU_MACy_CLEAR(VU);
		if (mask[2])
			dst->i.z = VU_MACz_UPDATE(VU, rs[2]);
		else
			VU_MACz_CLEAR(VU);
		if (mask[3])
			dst->i.w = VU_MACw_UPDATE(VU, rs[3]);
		else
			VU_MACw_CLEAR(VU);
		VU_STAT_UPDATE(VU);
	}

	// NEON FMAC helpers for the GT4-hot upper ops (MULq/MULA*/MADD*/OPMULA/…).
	// Still runs inside the interpreter Body/stall path — Stage 3 block rec later.
	// Needs proper testing.
	bool NativeUpper(VURegs* VU)
	{
		const u32 code = VU->code;
		const u32 op = code & 0x3f;
		const u32 fd = (code >> 6) & 31;
		const u32 fs = (code >> 11) & 31;
		const u32 ft = (code >> 16) & 31;
		const bool mask[4] = {
			((code >> 24) & 1u) != 0,
			((code >> 23) & 1u) != 0,
			((code >> 22) & 1u) != 0,
			((code >> 21) & 1u) != 0,
		};
		const uint vu_index = (VU == &VU1) ? 1 : 0;

		alignas(16) float as[4];
		alignas(16) float bs[4];
		alignas(16) float rs[4];
		alignas(16) float accs[4];
		VECTOR discard{};
		VECTOR* dst_vf = fd ? &VU->VF[fd] : &discard;

		auto broadcast_ft = [&](u32 bits) {
			const float s = VuFlush(bits, vu_index);
			bs[0] = bs[1] = bs[2] = bs[3] = s;
		};

		enum class Kind : u8
		{
			None,
			Add,
			Sub,
			Mul,
			Madd,
			Msub,
			OpMula,
			OpMsub,
		};
		Kind kind = Kind::None;
		bool to_acc = false;
		bool have_b = false;

		// Direct upper table (0x00-0x2f).
		if (op <= 0x2f)
		{
			switch (op)
			{
				case 0x00: case 0x01: case 0x02: case 0x03: // ADDx..w
					kind = Kind::Add;
					broadcast_ft(VU->VF[ft].UL[op & 3]);
					have_b = true;
					break;
				case 0x04: case 0x05: case 0x06: case 0x07: // SUBx..w
					kind = Kind::Sub;
					broadcast_ft(VU->VF[ft].UL[op & 3]);
					have_b = true;
					break;
				case 0x08: case 0x09: case 0x0a: case 0x0b: // MADDx..w
					kind = Kind::Madd;
					broadcast_ft(VU->VF[ft].UL[op & 3]);
					have_b = true;
					break;
				case 0x0c: case 0x0d: case 0x0e: case 0x0f: // MSUBx..w
					kind = Kind::Msub;
					broadcast_ft(VU->VF[ft].UL[op & 3]);
					have_b = true;
					break;
				case 0x18: case 0x19: case 0x1a: case 0x1b: // MULx..w
					kind = Kind::Mul;
					broadcast_ft(VU->VF[ft].UL[op & 3]);
					have_b = true;
					break;
				case 0x1c: // MULq
					kind = Kind::Mul;
					broadcast_ft(VU->VI[REG_Q].UL);
					have_b = true;
					break;
				case 0x1e: // MULi
					kind = Kind::Mul;
					broadcast_ft(VU->VI[REG_I].UL);
					have_b = true;
					break;
				case 0x20: // ADDq
					kind = Kind::Add;
					broadcast_ft(VU->VI[REG_Q].UL);
					have_b = true;
					break;
				case 0x21: // MADDq
					kind = Kind::Madd;
					broadcast_ft(VU->VI[REG_Q].UL);
					have_b = true;
					break;
				case 0x22: // ADDi — TriAce addsub hack path; leave to interp
					return false;
				case 0x23: // MADDi
					kind = Kind::Madd;
					broadcast_ft(VU->VI[REG_I].UL);
					have_b = true;
					break;
				case 0x24: // SUBq
					kind = Kind::Sub;
					broadcast_ft(VU->VI[REG_Q].UL);
					have_b = true;
					break;
				case 0x25: // MSUBq
					kind = Kind::Msub;
					broadcast_ft(VU->VI[REG_Q].UL);
					have_b = true;
					break;
				case 0x26: // SUBi — same TriAce concern
					return false;
				case 0x27: // MSUBi
					kind = Kind::Msub;
					broadcast_ft(VU->VI[REG_I].UL);
					have_b = true;
					break;
				case 0x28: // ADD
					kind = Kind::Add;
					break;
				case 0x29: // MADD
					kind = Kind::Madd;
					break;
				case 0x2a: // MUL
					kind = Kind::Mul;
					break;
				case 0x2c: // SUB
					kind = Kind::Sub;
					break;
				case 0x2d: // MSUB
					kind = Kind::Msub;
					break;
				case 0x2e: // OPMSUB
					kind = Kind::OpMsub;
					break;
				default:
					return false;
			}
		}
		else if (op >= 0x3c && op <= 0x3f)
		{
			// FD_00..11 secondary decode via (code >> 6) & 0x1f.
			const u32 sub = (code >> 6) & 0x1f;
			const u32 bc = op - 0x3c; // 0=x,1=y,2=z,3=w for *Abc forms
			to_acc = true;
			switch (sub)
			{
				case 0: // ADDAx..w
					kind = Kind::Add;
					broadcast_ft(VU->VF[ft].UL[bc]);
					have_b = true;
					break;
				case 1: // SUBAx..w
					kind = Kind::Sub;
					broadcast_ft(VU->VF[ft].UL[bc]);
					have_b = true;
					break;
				case 2: // MADDAx..w
					kind = Kind::Madd;
					broadcast_ft(VU->VF[ft].UL[bc]);
					have_b = true;
					break;
				case 3: // MSUBAx..w
					kind = Kind::Msub;
					broadcast_ft(VU->VF[ft].UL[bc]);
					have_b = true;
					break;
				case 6: // MULAx..w
					kind = Kind::Mul;
					broadcast_ft(VU->VF[ft].UL[bc]);
					have_b = true;
					break;
				case 7:
					if (op == 0x3c)
					{
						// MULAq
						kind = Kind::Mul;
						broadcast_ft(VU->VI[REG_Q].UL);
						have_b = true;
					}
					else if (op == 0x3e)
					{
						// MULAi
						kind = Kind::Mul;
						broadcast_ft(VU->VI[REG_I].UL);
						have_b = true;
					}
					else
						return false; // ABS / CLIP
					break;
				case 8:
					if (op == 0x3c)
					{
						// ADDAq
						kind = Kind::Add;
						broadcast_ft(VU->VI[REG_Q].UL);
						have_b = true;
					}
					else if (op == 0x3d)
					{
						// MADDAq
						kind = Kind::Madd;
						broadcast_ft(VU->VI[REG_Q].UL);
						have_b = true;
					}
					else if (op == 0x3e)
					{
						// ADDAi
						kind = Kind::Add;
						broadcast_ft(VU->VI[REG_I].UL);
						have_b = true;
					}
					else if (op == 0x3f)
					{
						// MADDAi
						kind = Kind::Madd;
						broadcast_ft(VU->VI[REG_I].UL);
						have_b = true;
					}
					else
						return false;
					break;
				case 9:
					if (op == 0x3c)
					{
						kind = Kind::Sub;
						broadcast_ft(VU->VI[REG_Q].UL);
						have_b = true;
					}
					else if (op == 0x3d)
					{
						kind = Kind::Msub;
						broadcast_ft(VU->VI[REG_Q].UL);
						have_b = true;
					}
					else if (op == 0x3e)
					{
						// SUBAi
						kind = Kind::Sub;
						broadcast_ft(VU->VI[REG_I].UL);
						have_b = true;
					}
					else if (op == 0x3f)
					{
						kind = Kind::Msub;
						broadcast_ft(VU->VI[REG_I].UL);
						have_b = true;
					}
					else
						return false;
					break;
				case 10: // ADDA / MADDA / MULA
					if (op == 0x3c)
						kind = Kind::Add;
					else if (op == 0x3d)
						kind = Kind::Madd;
					else if (op == 0x3e)
						kind = Kind::Mul;
					else
						return false;
					break;
				case 11: // SUBA / MSUBA / OPMULA
					if (op == 0x3c)
						kind = Kind::Sub;
					else if (op == 0x3d)
						kind = Kind::Msub;
					else if (op == 0x3e)
						kind = Kind::OpMula;
					else
						return false;
					break;
				default:
					return false;
			}
		}
		else
			return false;

		LoadVF(as, VU->VF[fs], vu_index);
		if (!have_b && kind != Kind::OpMula && kind != Kind::OpMsub)
			LoadVF(bs, VU->VF[ft], vu_index);

		VECTOR* dst = to_acc ? &VU->ACC : dst_vf;
		const float32x4_t a = vld1q_f32(as);
		const float32x4_t b = vld1q_f32(bs);

		switch (kind)
		{
			case Kind::Add:
				vst1q_f32(rs, vaddq_f32(a, b));
				WriteMAC(VU, dst, rs, mask);
				return true;
			case Kind::Sub:
				vst1q_f32(rs, vsubq_f32(a, b));
				WriteMAC(VU, dst, rs, mask);
				return true;
			case Kind::Mul:
				vst1q_f32(rs, vmulq_f32(a, b));
				WriteMAC(VU, dst, rs, mask);
				return true;
			case Kind::Madd:
			{
				LoadVF(accs, VU->ACC, vu_index);
				const float32x4_t acc = vld1q_f32(accs);
				vst1q_f32(rs, vmlaq_f32(acc, a, b)); // acc + a*b
				WriteMAC(VU, dst, rs, mask);
				return true;
			}
			case Kind::Msub:
			{
				LoadVF(accs, VU->ACC, vu_index);
				const float32x4_t acc = vld1q_f32(accs);
				vst1q_f32(rs, vmlsq_f32(acc, a, b)); // acc - a*b
				WriteMAC(VU, dst, rs, mask);
				return true;
			}
			case Kind::OpMula:
			{
				// ACC.x = Fs.y*Ft.z; ACC.y = Fs.z*Ft.x; ACC.z = Fs.x*Ft.y
				LoadVF(bs, VU->VF[ft], vu_index);
				VU->ACC.i.x = VU_MACx_UPDATE(VU, as[1] * bs[2]);
				VU->ACC.i.y = VU_MACy_UPDATE(VU, as[2] * bs[0]);
				VU->ACC.i.z = VU_MACz_UPDATE(VU, as[0] * bs[1]);
				VU_STAT_UPDATE(VU);
				return true;
			}
			case Kind::OpMsub:
			{
				LoadVF(bs, VU->VF[ft], vu_index);
				LoadVF(accs, VU->ACC, vu_index);
				dst_vf->i.x = VU_MACx_UPDATE(VU, accs[0] - as[1] * bs[2]);
				dst_vf->i.y = VU_MACy_UPDATE(VU, accs[1] - as[2] * bs[0]);
				dst_vf->i.z = VU_MACz_UPDATE(VU, accs[2] - as[0] * bs[1]);
				VU_STAT_UPDATE(VU);
				return true;
			}
			default:
				return false;
		}
	}

	void ExecUpper(VURegs* VU, u32* ptr, bool vu1)
	{
		VU->code = ptr[1];
		if (NativeUpper(VU))
			return;
		if (vu1)
			VU1_UPPER_OPCODE[VU->code & 0x3f]();
		else
			VU0_UPPER_OPCODE[VU->code & 0x3f]();
	}

	void ExecLower(VURegs* VU, u32* ptr, bool vu1)
	{
		VU->code = ptr[0];
		if (vu1)
			VU1_LOWER_OPCODE[VU->code >> 25]();
		else
			VU0_LOWER_OPCODE[VU->code >> 25]();
	}

	void AnalyzeUpper(VURegs* VU, _VURegsNum* regs, bool vu1)
	{
		if (vu1)
			VU1regs_UPPER_OPCODE[VU->code & 0x3f](regs);
		else
			VU0regs_UPPER_OPCODE[VU->code & 0x3f](regs);
	}

	void AnalyzeLower(VURegs* VU, _VURegsNum* regs, bool vu1)
	{
		if (vu1)
			VU1regs_LOWER_OPCODE[VU->code >> 25](regs);
		else
			VU0regs_LOWER_OPCODE[VU->code >> 25](regs);
	}

	void Body(VURegs* VU, bool vu1)
	{
		_VURegsNum lregs = {};
		_VURegsNum uregs = {};
		u32* ptr = reinterpret_cast<u32*>(&VU->Micro[VU->VI[REG_TPC].UL]);
		VU->VI[REG_TPC].UL += 8;

		if (ptr[1] & 0x40000000)
			VU->ebit = 2;
		if (!vu1 && (ptr[1] & 0x20000000))
			VU->flags |= VUFLAG_MFLAGSET;

		if (ptr[1] & 0x10000000)
		{
			if (!vu1 && (VU0.VI[REG_FBRST].UL & 0x4))
			{
				VU0.VI[REG_VPU_STAT].UL |= 0x2;
				hwIntcIrq(INTC_VU0);
				VU->ebit = 1;
			}
			else if (vu1 && (VU0.VI[REG_FBRST].UL & 0x400))
			{
				VU0.VI[REG_VPU_STAT].UL |= 0x200;
				hwIntcIrq(INTC_VU1);
				VU->ebit = 1;
			}
		}
		if (ptr[1] & 0x08000000)
		{
			if (!vu1 && (VU0.VI[REG_FBRST].UL & 0x8))
			{
				VU0.VI[REG_VPU_STAT].UL |= 0x4;
				hwIntcIrq(INTC_VU0);
				VU->ebit = 1;
			}
			else if (vu1 && (VU0.VI[REG_FBRST].UL & 0x800))
			{
				VU0.VI[REG_VPU_STAT].UL |= 0x400;
				hwIntcIrq(INTC_VU1);
				VU->ebit = 1;
			}
		}

		VU->code = ptr[1];
		AnalyzeUpper(VU, &uregs, vu1);
		const u64 cycles_before = VU->cycle - 1;
		_vuTestUpperStalls(VU, &uregs);

		if (ptr[1] & 0x80000000)
		{
			_vuTestPipes(VU);
			if (VU->VIBackupCycles > 0)
				VU->VIBackupCycles -= std::min<u8>(static_cast<u8>(VU->cycle - cycles_before), VU->VIBackupCycles);
			ExecUpper(VU, ptr, vu1);
			VU->VI[REG_I].UL = ptr[0];
		}
		else
		{
			VECTOR saved_vf;
			VECTOR new_vf;
			REG_VI saved_vi;
			REG_VI new_vi;
			int vfreg = 0;
			int vireg = 0;
			int discard = 0;

			VU->code = ptr[0];
			lregs.cycles = 0;
			AnalyzeLower(VU, &lregs, vu1);
			_vuTestLowerStalls(VU, &lregs);
			_vuTestPipes(VU);
			if (VU->VIBackupCycles > 0)
				VU->VIBackupCycles -= std::min<u8>(static_cast<u8>(VU->cycle - cycles_before), VU->VIBackupCycles);
			if (!vu1)
				vu0branch = lregs.pipe == VUPIPE_BRANCH;

			if (uregs.VFwrite)
			{
				if (lregs.VFwrite == uregs.VFwrite)
					discard = 1;
				if (lregs.VFread0 == uregs.VFwrite || lregs.VFread1 == uregs.VFwrite)
				{
					saved_vf = VU->VF[uregs.VFwrite];
					vfreg = uregs.VFwrite;
				}
			}

			const u32 clip = 1u << REG_CLIP_FLAG;
			const bool clip_hazard = vu1 ? (uregs.VIwrite & clip) != 0 : (uregs.VIread & clip) != 0;
			if (clip_hazard)
			{
				if (lregs.VIwrite & clip)
					discard = 1;
				if (lregs.VIread & clip)
				{
					saved_vi = VU->VI[REG_CLIP_FLAG];
					vireg = REG_CLIP_FLAG;
				}
			}

			ExecUpper(VU, ptr, vu1);
			if (!discard)
			{
				if (vfreg)
				{
					new_vf = VU->VF[vfreg];
					VU->VF[vfreg] = saved_vf;
				}
				if (vireg)
				{
					new_vi = VU->VI[vireg];
					VU->VI[vireg] = saved_vi;
				}
				ExecLower(VU, ptr, vu1);
				if (vfreg)
					VU->VF[vfreg] = new_vf;
				if (vireg)
					VU->VI[vireg] = new_vi;
			}
		}

		if (uregs.pipe == VUPIPE_FMAC || lregs.pipe == VUPIPE_FMAC)
			_vuClearFMAC(VU);
		_vuAddUpperStalls(VU, &uregs);
		_vuAddLowerStalls(VU, &lregs);

		if (VU->branch > 0)
		{
			if (VU->branch-- == 1)
			{
				VU->VI[REG_TPC].UL = VU->branchpc;
				if (VU->takedelaybranch)
				{
					VU->branch = 1;
					VU->branchpc = VU->delaybranchpc;
					VU->takedelaybranch = false;
				}
			}
		}

		if (VU->ebit > 0 && VU->ebit-- == 1)
		{
			VU->VIBackupCycles = 0;
			_vuFlushAll(VU);
			if (!vu1)
			{
				VU0.VI[REG_VPU_STAT].UL &= ~0x1;
				vif0Regs.stat.VEW = false;
			}
			else
			{
				VU0.VI[REG_VPU_STAT].UL &= ~0x100;
				vif1Regs.stat.VEW = false;
				if (VU1.xgkickenable)
					_vuXGKICKTransfer(0, true);
				if (INSTANT_VU1)
					VU1.xgkicklastcycle = cpuRegs.cycle;
			}
		}

		if (uregs.pipe == VUPIPE_FMAC || lregs.pipe == VUPIPE_FMAC)
			VU->fmacwritepos = (VU->fmacwritepos + 1) & 3;
	}

	void Exec0(VURegs* VU)
	{
		VU->VI[REG_TPC].UL &= VU0_PROGMASK;
		VU->cycle++;
		Body(VU, false);
	}

	void Exec1(VURegs* VU)
	{
		VU->VI[REG_TPC].UL &= VU1_PROGMASK;
		VU->cycle++;
		Body(VU, true);
	}

	StepFn CompileStep(bool vu1)
	{
		u8* const base = vu1 ? SysMemory::GetVU1Rec() : SysMemory::GetVU0Rec();
		u8* const end = vu1 ? SysMemory::GetVU1RecEnd() : SysMemory::GetVU0RecEnd();
		armSetAsmPtr(base, static_cast<size_t>(end - base), nullptr);
		u8* const fn = armStartBlock();
		armBeginStackFrame(false);
		armAsm->Mov(x19, x0);
		armAsm->Mov(x0, x19);
		armEmitCall(reinterpret_cast<const void*>(vu1 ? &Exec1 : &Exec0));
		armEndStackFrame(false);
		armAsm->Ret();
		armEndBlock();
		return reinterpret_cast<StepFn>(fn);
	}

	void ApplyRate(VURegs* VU, u64 start)
	{
		if (EmuConfig.Speedhacks.EECycleRate != 0 && (!EmuConfig.Gamefixes.VUSyncHack || EmuConfig.Speedhacks.EECycleRate < 0))
		{
			u64 cycle_change = VU->cycle - start;
			VU->cycle -= cycle_change;
			switch (std::min(static_cast<int>(EmuConfig.Speedhacks.EECycleRate), static_cast<int>(cycle_change)))
			{
				case -3: cycle_change = static_cast<u64>(cycle_change * 2.0f); break;
				case -2: cycle_change = static_cast<u64>(cycle_change * 1.6666667f); break;
				case -1: cycle_change = static_cast<u64>(cycle_change * 1.3333333f); break;
				case 1: cycle_change = static_cast<u64>(cycle_change / 1.3f); break;
				case 2: cycle_change = static_cast<u64>(cycle_change / 1.8f); break;
				case 3: cycle_change = static_cast<u64>(cycle_change / 3.0f); break;
				default: break;
			}
			VU->cycle += cycle_change;
		}
		VU->nextBlockCycles = (VU->cycle - cpuRegs.cycle) + 1;
	}
}

ArmMicroVU0::ArmMicroVU0()
{
	m_Idx = 0;
}

const char* ArmMicroVU0::GetShortName() const
{
	return "armVU0";
}

const char* ArmMicroVU0::GetLongName() const
{
	return "arm64 VU0 Recompiler";
}

void ArmMicroVU0::Reserve()
{
	if (!s_vu0_step)
		s_vu0_step = CompileStep(false);
}

void ArmMicroVU0::Shutdown()
{
	s_vu0_step = nullptr;
}

void ArmMicroVU0::Reset()
{
	VU0.fmacwritepos = 0;
	VU0.fmacreadpos = 0;
	VU0.fmaccount = 0;
	VU0.ialuwritepos = 0;
	VU0.ialureadpos = 0;
	VU0.ialucount = 0;
	s_vu0_step = nullptr;
}

void ArmMicroVU0::SetStartPC(u32 startPC)
{
	VU0.start_pc = startPC;
}

void ArmMicroVU0::Step()
{
	if (!s_vu0_step)
		Reserve();
	s_vu0_step(&VU0);
}

void ArmMicroVU0::Execute(u32 cycles)
{
	if (!s_vu0_step)
		Reserve();

	const FPControlRegisterBackup fpcr_backup(EmuConfig.Cpu.VU0FPCR);
	VU0.VI[REG_TPC].UL <<= 3;
	VU0.flags &= ~VUFLAG_MFLAGSET;
	const u64 start = VU0.cycle;
	while ((VU0.cycle - start) < cycles)
	{
		if (!(VU0.VI[REG_VPU_STAT].UL & 0x1))
		{
			if (VU0.branch)
			{
				VU0.VI[REG_TPC].UL = VU0.branchpc;
				VU0.branch = 0;
			}
			break;
		}
		if (VU0.flags & VUFLAG_MFLAGSET)
			break;
		s_vu0_step(&VU0);
	}
	VU0.VI[REG_TPC].UL >>= 3;
	ApplyRate(&VU0, start);
}

void ArmMicroVU0::Clear(u32 addr, u32 size)
{
	(void)addr;
	(void)size;
}

ArmMicroVU1::ArmMicroVU1()
{
	m_Idx = 1;
}

const char* ArmMicroVU1::GetShortName() const
{
	return "armVU1";
}

const char* ArmMicroVU1::GetLongName() const
{
	return "arm64 VU1 Recompiler";
}

void ArmMicroVU1::Reserve()
{
	if (!s_vu1_step)
		s_vu1_step = CompileStep(true);
}

void ArmMicroVU1::Shutdown()
{
	s_vu1_step = nullptr;
}

void ArmMicroVU1::Reset()
{
	VU1.fmacwritepos = 0;
	VU1.fmacreadpos = 0;
	VU1.fmaccount = 0;
	VU1.ialuwritepos = 0;
	VU1.ialureadpos = 0;
	VU1.ialucount = 0;
	s_vu1_step = nullptr;
}

void ArmMicroVU1::SetStartPC(u32 startPC)
{
	VU1.start_pc = startPC;
}

void ArmMicroVU1::Step()
{
	if (!s_vu1_step)
		Reserve();
	s_vu1_step(&VU1);
}

void ArmMicroVU1::Execute(u32 cycles)
{
	if (!s_vu1_step)
		Reserve();

	const FPControlRegisterBackup fpcr_backup(EmuConfig.Cpu.VU1FPCR);
	VU1.VI[REG_TPC].UL <<= 3;
	const u64 start = VU1.cycle;
	while ((VU1.cycle - start) < cycles)
	{
		if (!(VU0.VI[REG_VPU_STAT].UL & 0x100))
		{
			if (VU1.branch == 1)
			{
				VU1.VI[REG_TPC].UL = VU1.branchpc;
				VU1.branch = 0;
			}
			break;
		}
		s_vu1_step(&VU1);
	}
	VU1.VI[REG_TPC].UL >>= 3;
	VU1.nextBlockCycles = (VU1.cycle - cpuRegs.cycle) + 1;
}

void ArmMicroVU1::Clear(u32 addr, u32 size)
{
	(void)addr;
	(void)size;
}

void ArmMicroVU1::ResumeXGkick()
{
}

ArmMicroVU0 ArmCpuVU0;
ArmMicroVU1 ArmCpuVU1;
