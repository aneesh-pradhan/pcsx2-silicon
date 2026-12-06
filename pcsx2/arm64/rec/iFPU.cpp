// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Common.h"
#include "R5900.h"
#include "R5900OpcodeTables.h"
#include "arm64/rec/ArmRegs.h"
#include "arm64/rec/RecInternal.h"

#include "common/Assertions.h"

#include <cmath>

// COP1 emitters for the arm64 EE recompiler. Arithmetic matches FPU.cpp via the
// same fpuDouble / overflow / underflow rules. Needs proper testing in games.

namespace
{
	constexpr u32 FPUflagC = 0x00800000;
	constexpr u32 FPUflagI = 0x00020000;
	constexpr u32 FPUflagD = 0x00010000;
	constexpr u32 FPUflagO = 0x00008000;
	constexpr u32 FPUflagU = 0x00004000;
	constexpr u32 FPUflagSI = 0x00000040;
	constexpr u32 FPUflagSD = 0x00000020;
	constexpr u32 FPUflagSO = 0x00000010;
	constexpr u32 FPUflagSU = 0x00000008;
	constexpr u32 PosInfinity = 0x7f800000;
	constexpr u32 posFmax = 0x7F7FFFFF;

	constexpr size_t kFpuFromCpu =
		offsetof(cpuRegistersPack, fpuRegs) - offsetof(cpuRegistersPack, cpuRegs);

	u32 Fs() { return (cpuRegs.code >> 11) & 31; }
	u32 Ft() { return (cpuRegs.code >> 16) & 31; }
	u32 Fd() { return (cpuRegs.code >> 6) & 31; }

	void Bump()
	{
		armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
		armAsm->Add(x20, x20, 1);
		armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
	}

	void FpuBase(const Register& dest)
	{
		armAsm->Add(dest, x19, static_cast<int>(kFpuFromCpu));
	}

	float fpuDouble(u32 f)
	{
		switch (f & 0x7f800000)
		{
			case 0x0:
				f &= 0x80000000;
				return *reinterpret_cast<float*>(&f);
			case 0x7f800000:
				f = (f & 0x80000000) | 0x7f7fffff;
				return *reinterpret_cast<float*>(&f);
			default:
				return *reinterpret_cast<float*>(&f);
		}
	}

	bool checkOverflow(u32& xReg, u32 cFlagsToSet)
	{
		if ((xReg & ~0x80000000u) == PosInfinity)
		{
			xReg = (xReg & 0x80000000u) | posFmax;
			fpuRegs.fcr31 |= cFlagsToSet;
			return true;
		}
		else if (cFlagsToSet & FPUflagO)
			fpuRegs.fcr31 &= ~FPUflagO;
		return false;
	}

	bool checkUnderflow(u32& xReg, u32 cFlagsToSet)
	{
		if (((xReg & 0x7F800000) == 0) && ((xReg & 0x007FFFFF) != 0))
		{
			xReg &= 0x80000000u;
			fpuRegs.fcr31 |= cFlagsToSet;
			return true;
		}
		else if (cFlagsToSet & FPUflagU)
			fpuRegs.fcr31 &= ~FPUflagU;
		return false;
	}

	bool checkDivideByZero(u32& xReg, u32 yDivisorReg, u32 zDividendReg, u32 cFlagsToSet1, u32 cFlagsToSet2)
	{
		if ((yDivisorReg & 0x7F800000) == 0)
		{
			fpuRegs.fcr31 |= ((zDividendReg & 0x7F800000) == 0) ? cFlagsToSet2 : cFlagsToSet1;
			xReg = ((yDivisorReg ^ zDividendReg) & 0x80000000u) | posFmax;
			return true;
		}
		return false;
	}

	u32 fp_max(u32 a, u32 b)
	{
		return ((s32)a < 0 && (s32)b < 0) ? std::min<s32>(a, b) : std::max<s32>(a, b);
	}

	u32 fp_min(u32 a, u32 b)
	{
		return ((s32)a < 0 && (s32)b < 0) ? std::max<s32>(a, b) : std::min<s32>(a, b);
	}

	void clearFlags(u32 flags) { fpuRegs.fcr31 &= ~flags; }

	void SetCompare(bool take)
	{
		if (take)
			fpuRegs.fcr31 |= FPUflagC;
		else
			fpuRegs.fcr31 &= ~FPUflagC;
	}

	// --- Host helpers used by emitted BL ---

	void H_ABS(u32 fd, u32 fs)
	{
		fpuRegs.fpr[fd].UL = fpuRegs.fpr[fs].UL & 0x7fffffffu;
		clearFlags(FPUflagO | FPUflagU);
	}

	void H_NEG(u32 fd, u32 fs)
	{
		fpuRegs.fpr[fd].UL = fpuRegs.fpr[fs].UL ^ 0x80000000u;
		clearFlags(FPUflagO | FPUflagU);
	}

	void H_MOV(u32 fd, u32 fs) { fpuRegs.fpr[fd].UL = fpuRegs.fpr[fs].UL; }

	void H_MAX(u32 fd, u32 fs, u32 ft)
	{
		fpuRegs.fpr[fd].UL = fp_max(fpuRegs.fpr[fs].UL, fpuRegs.fpr[ft].UL);
		clearFlags(FPUflagO | FPUflagU);
	}

	void H_MIN(u32 fd, u32 fs, u32 ft)
	{
		fpuRegs.fpr[fd].UL = fp_min(fpuRegs.fpr[fs].UL, fpuRegs.fpr[ft].UL);
		clearFlags(FPUflagO | FPUflagU);
	}

	void H_ADD(u32 fd, u32 fs, u32 ft)
	{
		fpuRegs.fpr[fd].f = fpuDouble(fpuRegs.fpr[fs].UL) + fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.fpr[fd].UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, FPUflagU | FPUflagSU);
	}

	void H_SUB(u32 fd, u32 fs, u32 ft)
	{
		fpuRegs.fpr[fd].f = fpuDouble(fpuRegs.fpr[fs].UL) - fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.fpr[fd].UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, FPUflagU | FPUflagSU);
	}

	void H_MUL(u32 fd, u32 fs, u32 ft)
	{
		fpuRegs.fpr[fd].f = fpuDouble(fpuRegs.fpr[fs].UL) * fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.fpr[fd].UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, FPUflagU | FPUflagSU);
	}

	void H_DIV(u32 fd, u32 fs, u32 ft)
	{
		if (checkDivideByZero(fpuRegs.fpr[fd].UL, fpuRegs.fpr[ft].UL, fpuRegs.fpr[fs].UL, FPUflagD | FPUflagSD, FPUflagI | FPUflagSI))
			return;
		fpuRegs.fpr[fd].f = fpuDouble(fpuRegs.fpr[fs].UL) / fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.fpr[fd].UL, 0))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, 0);
	}

	void H_ADDA(u32 fs, u32 ft)
	{
		fpuRegs.ACC.f = fpuDouble(fpuRegs.fpr[fs].UL) + fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.ACC.UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.ACC.UL, FPUflagU | FPUflagSU);
	}

	void H_SUBA(u32 fs, u32 ft)
	{
		fpuRegs.ACC.f = fpuDouble(fpuRegs.fpr[fs].UL) - fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.ACC.UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.ACC.UL, FPUflagU | FPUflagSU);
	}

	void H_MULA(u32 fs, u32 ft)
	{
		fpuRegs.ACC.f = fpuDouble(fpuRegs.fpr[fs].UL) * fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.ACC.UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.ACC.UL, FPUflagU | FPUflagSU);
	}

	void H_MADD(u32 fd, u32 fs, u32 ft)
	{
		FPRreg temp;
		temp.f = fpuDouble(fpuRegs.fpr[fs].UL) * fpuDouble(fpuRegs.fpr[ft].UL);
		fpuRegs.fpr[fd].f = fpuDouble(fpuRegs.ACC.UL) + fpuDouble(temp.UL);
		if (checkOverflow(fpuRegs.fpr[fd].UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, FPUflagU | FPUflagSU);
	}

	void H_MSUB(u32 fd, u32 fs, u32 ft)
	{
		FPRreg temp;
		temp.f = fpuDouble(fpuRegs.fpr[fs].UL) * fpuDouble(fpuRegs.fpr[ft].UL);
		fpuRegs.fpr[fd].f = fpuDouble(fpuRegs.ACC.UL) - fpuDouble(temp.UL);
		if (checkOverflow(fpuRegs.fpr[fd].UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, FPUflagU | FPUflagSU);
	}

	void H_MADDA(u32 fs, u32 ft)
	{
		fpuRegs.ACC.f += fpuDouble(fpuRegs.fpr[fs].UL) * fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.ACC.UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.ACC.UL, FPUflagU | FPUflagSU);
	}

	void H_MSUBA(u32 fs, u32 ft)
	{
		fpuRegs.ACC.f -= fpuDouble(fpuRegs.fpr[fs].UL) * fpuDouble(fpuRegs.fpr[ft].UL);
		if (checkOverflow(fpuRegs.ACC.UL, FPUflagO | FPUflagSO))
			return;
		checkUnderflow(fpuRegs.ACC.UL, FPUflagU | FPUflagSU);
	}

	void H_SQRT(u32 fd, u32 ft)
	{
		clearFlags(FPUflagI | FPUflagD);
		const u32 ftul = fpuRegs.fpr[ft].UL;
		if (ftul & 0x80000000u)
			fpuRegs.fcr31 |= FPUflagI | FPUflagSI;
		if ((ftul & 0x7F800000) == 0)
			fpuRegs.fpr[fd].UL = 0;
		else
			fpuRegs.fpr[fd].f = sqrtf(fabsf(fpuDouble(ftul)));
	}

	void H_RSQRT(u32 fd, u32 fs, u32 ft)
	{
		clearFlags(FPUflagD | FPUflagI);
		const u32 ftul = fpuRegs.fpr[ft].UL;
		const u32 fsul = fpuRegs.fpr[fs].UL;
		if (ftul & 0x80000000u)
			fpuRegs.fcr31 |= FPUflagI | FPUflagSI;
		if ((ftul & 0x7F800000) == 0)
		{
			if ((fsul & 0x7F800000) == 0)
				fpuRegs.fcr31 |= FPUflagI | FPUflagSI;
			else
				fpuRegs.fcr31 |= FPUflagD | FPUflagSD;
			fpuRegs.fpr[fd].UL = (fsul & 0x80000000u) | posFmax;
			return;
		}
		fpuRegs.fpr[fd].f = fpuDouble(fsul) / sqrtf(fabsf(fpuDouble(ftul)));
		if (checkOverflow(fpuRegs.fpr[fd].UL, 0))
			return;
		checkUnderflow(fpuRegs.fpr[fd].UL, 0);
	}

	void H_CVT_S(u32 fd, u32 fs) { fpuRegs.fpr[fd].f = static_cast<float>(fpuRegs.fpr[fs].SL); }

	void H_CVT_W(u32 fd, u32 fs)
	{
		const u32 fsul = fpuRegs.fpr[fs].UL;
		if ((fsul & 0x7F800000) <= 0x4E800000)
			fpuRegs.fpr[fd].SL = static_cast<s32>(fpuRegs.fpr[fs].f);
		else if ((fsul & 0x80000000u) == 0)
			fpuRegs.fpr[fd].UL = 0x7fffffff;
		else
			fpuRegs.fpr[fd].UL = 0x80000000;
	}

	void H_C_EQ(u32 fs, u32 ft) { SetCompare(fpuDouble(fpuRegs.fpr[fs].UL) == fpuDouble(fpuRegs.fpr[ft].UL)); }
	void H_C_LT(u32 fs, u32 ft) { SetCompare(fpuDouble(fpuRegs.fpr[fs].UL) < fpuDouble(fpuRegs.fpr[ft].UL)); }
	void H_C_LE(u32 fs, u32 ft) { SetCompare(fpuDouble(fpuRegs.fpr[fs].UL) <= fpuDouble(fpuRegs.fpr[ft].UL)); }
	void H_C_F() { clearFlags(FPUflagC); }

	void EmitFdFs(void (*fn)(u32, u32))
	{
		armAsm->Mov(w0, Fd());
		armAsm->Mov(w1, Fs());
		armEmitCall(reinterpret_cast<const void*>(fn));
		Bump();
	}

	void EmitFdFsFt(void (*fn)(u32, u32, u32))
	{
		armAsm->Mov(w0, Fd());
		armAsm->Mov(w1, Fs());
		armAsm->Mov(w2, Ft());
		armEmitCall(reinterpret_cast<const void*>(fn));
		Bump();
	}

	void EmitFsFt(void (*fn)(u32, u32))
	{
		armAsm->Mov(w0, Fs());
		armAsm->Mov(w1, Ft());
		armEmitCall(reinterpret_cast<const void*>(fn));
		Bump();
	}

	void EmitFdFt(void (*fn)(u32, u32))
	{
		armAsm->Mov(w0, Fd());
		armAsm->Mov(w1, Ft());
		armEmitCall(reinterpret_cast<const void*>(fn));
		Bump();
	}
}

namespace R5900 {
namespace Dynarec {
namespace OpcodeImpl {
namespace COP1 {

void recMFC1()
{
	if (!_Rt_)
	{
		Bump();
		return;
	}
	FpuBase(x16);
	armAsm->Ldr(w0, MemOperand(x16, Fs() * 4));
	armAsm->Sxtw(x0, w0);
	armAsm->Str(x0, MemOperand(x19, _Rt_ * 16));
	Bump();
}

void recMTC1()
{
	FpuBase(x16);
	if (_Rt_ == 0)
		armAsm->Mov(w0, 0);
	else
		armAsm->Ldr(w0, MemOperand(x19, _Rt_ * 16));
	armAsm->Str(w0, MemOperand(x16, Fs() * 4));
	Bump();
}

void recCFC1()
{
	if (!_Rt_)
	{
		Bump();
		return;
	}
	if (Fs() >= 16)
	{
		FpuBase(x16);
		armAsm->Ldr(w0, MemOperand(x16, offsetof(fpuRegisters, fcr31)));
		armAsm->Mov(w1, 0x0083c078);
		armAsm->And(w0, w0, w1);
		armAsm->Mov(w1, 0x01000001);
		armAsm->Orr(w0, w0, w1);
		armAsm->Sxtw(x0, w0);
	}
	else
	{
		armAsm->Mov(x0, static_cast<u64>(FPU_REVISION));
	}
	armAsm->Str(x0, MemOperand(x19, _Rt_ * 16));
	Bump();
}

void recCTC1()
{
	if (Fs() != 31)
	{
		Bump();
		return;
	}
	FpuBase(x16);
	if (_Rt_ == 0)
		armAsm->Mov(w0, 0);
	else
		armAsm->Ldr(w0, MemOperand(x19, _Rt_ * 16));
	armAsm->Str(w0, MemOperand(x16, offsetof(fpuRegisters, fcr31)));
	Bump();
}

void recABS_S() { EmitFdFs(&H_ABS); }
void recNEG_S() { EmitFdFs(&H_NEG); }
void recMOV_S() { EmitFdFs(&H_MOV); }
void recMAX_S() { EmitFdFsFt(&H_MAX); }
void recMIN_S() { EmitFdFsFt(&H_MIN); }

void recADD_S() { EmitFdFsFt(&H_ADD); }
void recSUB_S() { EmitFdFsFt(&H_SUB); }
void recMUL_S() { EmitFdFsFt(&H_MUL); }
void recDIV_S() { EmitFdFsFt(&H_DIV); }

void recADDA_S() { EmitFsFt(&H_ADDA); }
void recSUBA_S() { EmitFsFt(&H_SUBA); }
void recMULA_S() { EmitFsFt(&H_MULA); }

void recMADD_S() { EmitFdFsFt(&H_MADD); }
void recMSUB_S() { EmitFdFsFt(&H_MSUB); }
void recMADDA_S() { EmitFsFt(&H_MADDA); }
void recMSUBA_S() { EmitFsFt(&H_MSUBA); }

void recSQRT_S() { EmitFdFt(&H_SQRT); }
void recRSQRT_S() { EmitFdFsFt(&H_RSQRT); }

void recCVT_S() { EmitFdFs(&H_CVT_S); }
void recCVT_W() { EmitFdFs(&H_CVT_W); }

void recC_F()
{
	armEmitCall(reinterpret_cast<const void*>(&H_C_F));
	Bump();
}

void recC_EQ() { EmitFsFt(&H_C_EQ); }
void recC_LT() { EmitFsFt(&H_C_LT); }
void recC_LE() { EmitFsFt(&H_C_LE); }

// Branches still use the interpreter path (delay slot / block end).
void recBC1F() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP1::BC1F); }
void recBC1T() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP1::BC1T); }
void recBC1FL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP1::BC1FL); }
void recBC1TL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP1::BC1TL); }

} // namespace COP1
} // namespace OpcodeImpl
} // namespace Dynarec
} // namespace R5900

namespace
{
	void Cop1SelfTestImpl()
	{
		using namespace R5900::Interpreter::OpcodeImpl::COP1;

		const auto saved_fpu = fpuRegs;
		const auto saved_gpr = cpuRegs.GPR;
		const u32 saved_code = cpuRegs.code;

		fpuRegs.fpr[1].UL = 0x3f800000; // 1.0
		fpuRegs.fpr[2].UL = 0x40000000; // 2.0
		fpuRegs.fpr[3].UL = 0;
		fpuRegs.fcr31 = 0;
		cpuRegs.code = (0x11u << 26) | (0x10u << 21) | (2u << 16) | (1u << 11) | (3u << 6) | 0u; // ADD.S f3,f1,f2
		ADD_S();
		const u32 interp_add = fpuRegs.fpr[3].UL;
		const u32 interp_fcr = fpuRegs.fcr31;

		fpuRegs.fpr[3].UL = 0xdeadbeef;
		fpuRegs.fcr31 = 0;
		H_ADD(3, 1, 2);
		if (fpuRegs.fpr[3].UL != interp_add || fpuRegs.fcr31 != interp_fcr)
			pxFailRel("arm64 COP1 ADD_S self-test failed");

		fpuRegs.fpr[1].UL = 0x3f800000;
		fpuRegs.fpr[2].UL = 0x3f800000;
		fpuRegs.fcr31 = FPUflagC;
		cpuRegs.code = (0x11u << 26) | (0x10u << 21) | (2u << 16) | (1u << 11) | (0u << 6) | 50u; // C.EQ.S
		C_EQ();
		const u32 interp_c = fpuRegs.fcr31;
		fpuRegs.fcr31 = 0;
		H_C_EQ(1, 2);
		if (fpuRegs.fcr31 != interp_c)
			pxFailRel("arm64 COP1 C_EQ self-test failed");

		cpuRegs.GPR.r[4].UD[0] = 0;
		cpuRegs.GPR.r[4].UD[1] = 0xabcd;
		fpuRegs.fpr[5].SL = -7;
		cpuRegs.code = (0x11u << 26) | (0u << 21) | (4u << 16) | (5u << 11); // MFC1 r4,f5
		MFC1();
		const s64 interp_mfc = cpuRegs.GPR.r[4].SD[0];
		if (interp_mfc != -7)
			pxFailRel("arm64 COP1 MFC1 self-test failed");

		fpuRegs = saved_fpu;
		cpuRegs.GPR = saved_gpr;
		cpuRegs.code = saved_code;
	}
}

void armRecCop1SelfTest()
{
	Cop1SelfTestImpl();
}
