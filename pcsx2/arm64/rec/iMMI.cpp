// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Common.h"
#include "R5900.h"
#include "R5900OpcodeTables.h"
#include "arm64/rec/ArmRegs.h"
#include "arm64/rec/RecInternal.h"

#include "common/Assertions.h"

#include <cstring>

// EE MMI emitters for the arm64 recompiler. NEON sequences follow the
// ARMSX2/yaps2 arm64 MMI codegen (GPL-3.0+), adapted to our load/store style
// without a register allocator. Needs proper testing in games.

namespace
{
	constexpr int kHiOff = static_cast<int>(offsetof(cpuRegisters, HI));
	constexpr int kLoOff = static_cast<int>(offsetof(cpuRegisters, LO));

	void Bump()
	{
		armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
		armAsm->Add(x20, x20, 1);
		armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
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

	void Emit3(void (*op)())
	{
		if (!_Rd_)
			return;
		LoadVec(q0, _Rs_);
		LoadVec(q1, _Rt_);
		op();
		StoreVec(_Rd_, q0);
		Bump();
	}

	void Emit2(void (*op)())
	{
		if (!_Rd_)
			return;
		LoadVec(q0, _Rt_);
		op();
		StoreVec(_Rd_, q0);
		Bump();
	}

	void EmitShiftW(void (*op)(u32 sa), u32 sa)
	{
		if (!_Rd_)
			return;
		LoadVec(q0, _Rt_);
		if (sa == 0)
		{
			StoreVec(_Rd_, q0);
			Bump();
			return;
		}
		op(sa);
		StoreVec(_Rd_, q0);
		Bump();
	}

	void EmitShiftH(void (*op)(u32 sa), u32 sa)
	{
		EmitShiftW(op, sa & 0xfu);
	}
}

namespace R5900 {
namespace Dynarec {
namespace OpcodeImpl {
namespace MMI {

static void PaddW() { armAsm->Add(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PsubW() { armAsm->Sub(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PaddH() { armAsm->Add(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PsubH() { armAsm->Sub(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PaddB() { armAsm->Add(q0.V16B(), q0.V16B(), q1.V16B()); }
static void PsubB() { armAsm->Sub(q0.V16B(), q0.V16B(), q1.V16B()); }

static void PadduW() { armAsm->Uqadd(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PsubuW() { armAsm->Uqsub(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PadduH() { armAsm->Uqadd(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PsubuH() { armAsm->Uqsub(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PadduB() { armAsm->Uqadd(q0.V16B(), q0.V16B(), q1.V16B()); }
static void PsubuB() { armAsm->Uqsub(q0.V16B(), q0.V16B(), q1.V16B()); }

static void PaddsW() { armAsm->Sqadd(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PsubsW() { armAsm->Sqsub(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PaddsH() { armAsm->Sqadd(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PsubsH() { armAsm->Sqsub(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PaddsB() { armAsm->Sqadd(q0.V16B(), q0.V16B(), q1.V16B()); }
static void PsubsB() { armAsm->Sqsub(q0.V16B(), q0.V16B(), q1.V16B()); }

static void Pand() { armAsm->And(q0.V16B(), q0.V16B(), q1.V16B()); }
static void Por() { armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B()); }
static void Pxor() { armAsm->Eor(q0.V16B(), q0.V16B(), q1.V16B()); }
static void Pnor()
{
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());
	armAsm->Mvn(q0.V16B(), q0.V16B());
}

static void PcgtW() { armAsm->Cmgt(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PcgtH() { armAsm->Cmgt(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PcgtB() { armAsm->Cmgt(q0.V16B(), q0.V16B(), q1.V16B()); }
static void PceqW() { armAsm->Cmeq(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PceqH() { armAsm->Cmeq(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PceqB() { armAsm->Cmeq(q0.V16B(), q0.V16B(), q1.V16B()); }

static void PmaxW() { armAsm->Smax(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PminW() { armAsm->Smin(q0.V4S(), q0.V4S(), q1.V4S()); }
static void PmaxH() { armAsm->Smax(q0.V8H(), q0.V8H(), q1.V8H()); }
static void PminH() { armAsm->Smin(q0.V8H(), q0.V8H(), q1.V8H()); }

static void PabsW() { armAsm->Sqabs(q0.V4S(), q0.V4S()); }
static void PabsH() { armAsm->Sqabs(q0.V8H(), q0.V8H()); }

static void PextlW() { armAsm->Zip1(q0.V4S(), q1.V4S(), q0.V4S()); }
static void PextuW() { armAsm->Zip2(q0.V4S(), q1.V4S(), q0.V4S()); }
static void PextlH() { armAsm->Zip1(q0.V8H(), q1.V8H(), q0.V8H()); }
static void PextuH() { armAsm->Zip2(q0.V8H(), q1.V8H(), q0.V8H()); }
static void PextlB() { armAsm->Zip1(q0.V16B(), q1.V16B(), q0.V16B()); }
static void PextuB() { armAsm->Zip2(q0.V16B(), q1.V16B(), q0.V16B()); }

static void PpacW() { armAsm->Uzp1(q0.V4S(), q1.V4S(), q0.V4S()); }
static void PpacH() { armAsm->Uzp1(q0.V8H(), q1.V8H(), q0.V8H()); }
static void PpacB() { armAsm->Uzp1(q0.V16B(), q1.V16B(), q0.V16B()); }

static void Pcpyld() { armAsm->Zip1(q0.V2D(), q1.V2D(), q0.V2D()); }
static void Pcpyud() { armAsm->Zip2(q0.V2D(), q0.V2D(), q1.V2D()); }

static void Padsbh()
{
	// lower 4H: sub, upper 4H: add — compute add first so Rd aliasing is safe
	armAsm->Add(q2.V8H(), q0.V8H(), q1.V8H());
	armAsm->Sub(q0.V8H(), q0.V8H(), q1.V8H());
	armAsm->Mov(q0.V2D(), 1, q2.V2D(), 1);
}

static void Pinth()
{
	armAsm->Dup(q2.V2D(), q0.V2D(), 1);
	armAsm->Zip1(q0.V8H(), q1.V8H(), q2.V8H());
}

static void Pinteh()
{
	armAsm->Uzp1(q2.V8H(), q0.V8H(), q0.V8H());
	armAsm->Uzp1(q3.V8H(), q1.V8H(), q1.V8H());
	armAsm->Zip1(q0.V8H(), q3.V8H(), q2.V8H());
}

static void Pexew()
{
	armAsm->Rev64(q0.V4S(), q0.V4S());
	armAsm->Ext(q0.V16B(), q0.V16B(), q0.V16B(), 12);
}

static void Pexeh()
{
	armAsm->Mov(q2.V16B(), q0.V16B());
	armAsm->Mov(q0.V8H(), 0, q2.V8H(), 2);
	armAsm->Mov(q0.V8H(), 2, q2.V8H(), 0);
	armAsm->Mov(q0.V8H(), 4, q2.V8H(), 6);
	armAsm->Mov(q0.V8H(), 6, q2.V8H(), 4);
}

static void Prevh() { armAsm->Rev64(q0.V8H(), q0.V8H()); }

static void Prot3w()
{
	armAsm->Rev64(q2.V4S(), q0.V4S());
	armAsm->Ext(q3.V16B(), q0.V16B(), q0.V16B(), 8);
	armAsm->Zip1(q0.V4S(), q2.V4S(), q3.V4S());
}

static void Pexcw()
{
	armAsm->Rev64(q2.V4S(), q0.V4S());
	armAsm->Uzp1(q0.V4S(), q0.V4S(), q2.V4S());
}

static void Pexch()
{
	armAsm->Mov(q2.V16B(), q0.V16B());
	armAsm->Mov(q0.V8H(), 1, q2.V8H(), 2);
	armAsm->Mov(q0.V8H(), 2, q2.V8H(), 1);
	armAsm->Mov(q0.V8H(), 5, q2.V8H(), 6);
	armAsm->Mov(q0.V8H(), 6, q2.V8H(), 5);
}

static void Pcpyh()
{
	armAsm->Dup(q2.V8H(), q0.V8H(), 4);
	armAsm->Dup(q0.V8H(), q0.V8H(), 0);
	armAsm->Mov(q0.V2D(), 1, q2.V2D(), 0);
}

static void Pext5()
{
	armAsm->Mov(q3.V16B(), q0.V16B());
	armAsm->Shl(q0.V4S(), q3.V4S(), 3);
	armAsm->Movi(q2.V4S(), 0xF8);
	armAsm->And(q0.V16B(), q0.V16B(), q2.V16B());

	armAsm->Shl(q1.V4S(), q3.V4S(), 6);
	armAsm->Movi(q2.V4S(), 0xF8, LSL, 8);
	armAsm->And(q1.V16B(), q1.V16B(), q2.V16B());
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());

	armAsm->Shl(q1.V4S(), q3.V4S(), 9);
	armAsm->Movi(q2.V4S(), 0xF8, LSL, 16);
	armAsm->And(q1.V16B(), q1.V16B(), q2.V16B());
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());

	armAsm->Shl(q1.V4S(), q3.V4S(), 16);
	armAsm->Movi(q2.V4S(), 0x80, LSL, 24);
	armAsm->And(q1.V16B(), q1.V16B(), q2.V16B());
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());
}

static void Ppac5()
{
	armAsm->Mov(q3.V16B(), q0.V16B());
	armAsm->Ushr(q0.V4S(), q3.V4S(), 3);
	armAsm->Movi(q2.V4S(), 0x1F);
	armAsm->And(q0.V16B(), q0.V16B(), q2.V16B());

	armAsm->Ushr(q1.V4S(), q3.V4S(), 6);
	armAsm->Movi(q2.V4S(), 0x3E0);
	armAsm->And(q1.V16B(), q1.V16B(), q2.V16B());
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());

	armAsm->Ushr(q1.V4S(), q3.V4S(), 9);
	armAsm->Movi(q2.V4S(), 0x7C, LSL, 8);
	armAsm->And(q1.V16B(), q1.V16B(), q2.V16B());
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());

	armAsm->Ushr(q1.V4S(), q3.V4S(), 16);
	armAsm->Movi(q2.V4S(), 0x80, LSL, 8);
	armAsm->And(q1.V16B(), q1.V16B(), q2.V16B());
	armAsm->Orr(q0.V16B(), q0.V16B(), q1.V16B());
}

static void ShlW(u32 sa) { armAsm->Shl(q0.V4S(), q0.V4S(), sa); }
static void UshrW(u32 sa) { armAsm->Ushr(q0.V4S(), q0.V4S(), sa); }
static void SshrW(u32 sa) { armAsm->Sshr(q0.V4S(), q0.V4S(), sa); }
static void ShlH(u32 sa) { armAsm->Shl(q0.V8H(), q0.V8H(), sa); }
static void UshrH(u32 sa) { armAsm->Ushr(q0.V8H(), q0.V8H(), sa); }
static void SshrH(u32 sa) { armAsm->Sshr(q0.V8H(), q0.V8H(), sa); }

void recPADDW() { Emit3(PaddW); }
void recPSUBW() { Emit3(PsubW); }
void recPADDH() { Emit3(PaddH); }
void recPSUBH() { Emit3(PsubH); }
void recPADDB() { Emit3(PaddB); }
void recPSUBB() { Emit3(PsubB); }

void recPADDUW() { Emit3(PadduW); }
void recPSUBUW() { Emit3(PsubuW); }
void recPADDUH() { Emit3(PadduH); }
void recPSUBUH() { Emit3(PsubuH); }
void recPADDUB() { Emit3(PadduB); }
void recPSUBUB() { Emit3(PsubuB); }

void recPADDSW() { Emit3(PaddsW); }
void recPSUBSW() { Emit3(PsubsW); }
void recPADDSH() { Emit3(PaddsH); }
void recPSUBSH() { Emit3(PsubsH); }
void recPADDSB() { Emit3(PaddsB); }
void recPSUBSB() { Emit3(PsubsB); }

void recPAND() { Emit3(Pand); }
void recPOR() { Emit3(Por); }
void recPXOR() { Emit3(Pxor); }
void recPNOR() { Emit3(Pnor); }

void recPCGTW() { Emit3(PcgtW); }
void recPCGTH() { Emit3(PcgtH); }
void recPCGTB() { Emit3(PcgtB); }
void recPCEQW() { Emit3(PceqW); }
void recPCEQH() { Emit3(PceqH); }
void recPCEQB() { Emit3(PceqB); }

void recPMAXW() { Emit3(PmaxW); }
void recPMINW() { Emit3(PminW); }
void recPMAXH() { Emit3(PmaxH); }
void recPMINH() { Emit3(PminH); }

void recPABSW() { Emit2(PabsW); }
void recPABSH() { Emit2(PabsH); }

void recPEXTLW() { Emit3(PextlW); }
void recPEXTUW() { Emit3(PextuW); }
void recPEXTLH() { Emit3(PextlH); }
void recPEXTUH() { Emit3(PextuH); }
void recPEXTLB() { Emit3(PextlB); }
void recPEXTUB() { Emit3(PextuB); }

void recPPACW() { Emit3(PpacW); }
void recPPACH() { Emit3(PpacH); }
void recPPACB() { Emit3(PpacB); }

void recPCPYLD() { Emit3(Pcpyld); }
void recPCPYUD() { Emit3(Pcpyud); }
void recPCPYH() { Emit2(Pcpyh); }

void recPADSBH() { Emit3(Padsbh); }
void recPINTH() { Emit3(Pinth); }
void recPINTEH() { Emit3(Pinteh); }

void recPEXEW() { Emit2(Pexew); }
void recPEXEH() { Emit2(Pexeh); }
void recPREVH() { Emit2(Prevh); }
void recPROT3W() { Emit2(Prot3w); }
void recPEXCW() { Emit2(Pexcw); }
void recPEXCH() { Emit2(Pexch); }

void recPEXT5() { Emit2(Pext5); }
void recPPAC5() { Emit2(Ppac5); }

void recPSLLW() { EmitShiftW(ShlW, _Sa_); }
void recPSRLW() { EmitShiftW(UshrW, _Sa_); }
void recPSRAW() { EmitShiftW(SshrW, _Sa_); }
void recPSLLH() { EmitShiftH(ShlH, _Sa_); }
void recPSRLH() { EmitShiftH(UshrH, _Sa_); }
void recPSRAH() { EmitShiftH(SshrH, _Sa_); }

void recPMFHI()
{
	if (!_Rd_)
		return;
	armAsm->Ldr(q0, MemOperand(x19, kHiOff));
	StoreVec(_Rd_, q0);
	Bump();
}

void recPMFLO()
{
	if (!_Rd_)
		return;
	armAsm->Ldr(q0, MemOperand(x19, kLoOff));
	StoreVec(_Rd_, q0);
	Bump();
}

void recPMTHI()
{
	LoadVec(q0, _Rs_);
	armAsm->Str(q0, MemOperand(x19, kHiOff));
	Bump();
}

void recPMTLO()
{
	LoadVec(q0, _Rs_);
	armAsm->Str(q0, MemOperand(x19, kLoOff));
	Bump();
}

// PMULTH: LO={r0,r1,r4,r5}, HI={r2,r3,r6,r7}, Rd={r0,r2,r4,r6}
void recPMULTH()
{
	LoadVec(q0, _Rs_);
	LoadVec(q1, _Rt_);
	armAsm->Smull(q2.V4S(), q0.V4H(), q1.V4H());
	armAsm->Smull2(q1.V4S(), q0.V8H(), q1.V8H());
	armAsm->Trn1(q0.V2D(), q2.V2D(), q1.V2D());
	armAsm->Str(q0, MemOperand(x19, kLoOff));
	armAsm->Trn2(q3.V2D(), q2.V2D(), q1.V2D());
	armAsm->Str(q3, MemOperand(x19, kHiOff));
	if (_Rd_)
	{
		armAsm->Uzp1(q0.V4S(), q2.V4S(), q1.V4S());
		StoreVec(_Rd_, q0);
	}
	Bump();
}

void recPMADDH()
{
	LoadVec(q0, _Rs_);
	LoadVec(q1, _Rt_);
	armAsm->Smull(q2.V4S(), q0.V4H(), q1.V4H());
	armAsm->Smull2(q1.V4S(), q0.V8H(), q1.V8H());
	armAsm->Trn1(q0.V2D(), q2.V2D(), q1.V2D());
	armAsm->Trn2(q2.V2D(), q2.V2D(), q1.V2D());

	armAsm->Ldr(q1, MemOperand(x19, kLoOff));
	armAsm->Add(q0.V4S(), q1.V4S(), q0.V4S());
	armAsm->Str(q0, MemOperand(x19, kLoOff));

	armAsm->Ldr(q1, MemOperand(x19, kHiOff));
	armAsm->Add(q2.V4S(), q1.V4S(), q2.V4S());
	armAsm->Str(q2, MemOperand(x19, kHiOff));

	if (_Rd_)
	{
		armAsm->Trn1(q0.V4S(), q0.V4S(), q2.V4S());
		StoreVec(_Rd_, q0);
	}
	Bump();
}

void recPMSUBH()
{
	LoadVec(q0, _Rs_);
	LoadVec(q1, _Rt_);
	armAsm->Smull(q2.V4S(), q0.V4H(), q1.V4H());
	armAsm->Smull2(q1.V4S(), q0.V8H(), q1.V8H());
	armAsm->Trn1(q0.V2D(), q2.V2D(), q1.V2D());
	armAsm->Trn2(q2.V2D(), q2.V2D(), q1.V2D());

	armAsm->Ldr(q1, MemOperand(x19, kLoOff));
	armAsm->Sub(q0.V4S(), q1.V4S(), q0.V4S());
	armAsm->Str(q0, MemOperand(x19, kLoOff));

	armAsm->Ldr(q1, MemOperand(x19, kHiOff));
	armAsm->Sub(q2.V4S(), q1.V4S(), q2.V4S());
	armAsm->Str(q2, MemOperand(x19, kHiOff));

	if (_Rd_)
	{
		armAsm->Trn1(q0.V4S(), q0.V4S(), q2.V4S());
		StoreVec(_Rd_, q0);
	}
	Bump();
}

} // namespace MMI
} // namespace OpcodeImpl
} // namespace Dynarec
} // namespace R5900

namespace
{
	// Emits into the live EE rec buffer (caller must have armSetAsmPtr active).
	void RunRecSnippet(void (*emit)())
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

	void MmiSelfTestImpl()
	{
		using namespace R5900::Interpreter::OpcodeImpl::MMI;
		using namespace R5900::Dynarec::OpcodeImpl::MMI;

		const auto saved_gpr = cpuRegs.GPR;
		const auto saved_hi = cpuRegs.HI;
		const auto saved_lo = cpuRegs.LO;
		const u32 saved_code = cpuRegs.code;
		const u64 saved_cycle = cpuRegs.cycle;

		// PEXTLW rd=3, rs=1, rt=2
		cpuRegs.GPR.r[1].UL[0] = 0x11111111;
		cpuRegs.GPR.r[1].UL[1] = 0x22222222;
		cpuRegs.GPR.r[1].UL[2] = 0x33333333;
		cpuRegs.GPR.r[1].UL[3] = 0x44444444;
		cpuRegs.GPR.r[2].UL[0] = 0xaaaaaaaa;
		cpuRegs.GPR.r[2].UL[1] = 0xbbbbbbbb;
		cpuRegs.GPR.r[2].UL[2] = 0xcccccccc;
		cpuRegs.GPR.r[2].UL[3] = 0xdddddddd;
		// SPECIAL2 | MMI0 | sa=PEXTLW
		cpuRegs.code = (0x1cu << 26) | (1u << 21) | (2u << 16) | (3u << 11) | (18u << 6) | 8u;
		PEXTLW();
		const auto interp_pext = cpuRegs.GPR.r[3];

		cpuRegs.GPR.r[3] = {};
		cpuRegs.cycle = saved_cycle;
		RunRecSnippet([]() { recPEXTLW(); });
		if (memcmp(&cpuRegs.GPR.r[3], &interp_pext, sizeof(interp_pext)) != 0)
			pxFailRel("arm64 MMI PEXTLW self-test failed");

		// SPECIAL2 | MMI2 | sa=PMULTH — simple halfword lanes
		for (int i = 0; i < 8; i++)
		{
			cpuRegs.GPR.r[1].SS[i] = static_cast<s16>(i + 1);
			cpuRegs.GPR.r[2].SS[i] = static_cast<s16>(2);
		}
		cpuRegs.HI = {};
		cpuRegs.LO = {};
		cpuRegs.GPR.r[3] = {};
		cpuRegs.code = (0x1cu << 26) | (1u << 21) | (2u << 16) | (3u << 11) | (24u << 6) | 9u;
		PMULTH();
		const auto interp_rd = cpuRegs.GPR.r[3];
		const auto interp_hi = cpuRegs.HI;
		const auto interp_lo = cpuRegs.LO;

		cpuRegs.HI = {};
		cpuRegs.LO = {};
		cpuRegs.GPR.r[3] = {};
		cpuRegs.cycle = saved_cycle;
		RunRecSnippet([]() { recPMULTH(); });
		if (memcmp(&cpuRegs.GPR.r[3], &interp_rd, sizeof(interp_rd)) != 0 ||
			memcmp(&cpuRegs.HI, &interp_hi, sizeof(interp_hi)) != 0 ||
			memcmp(&cpuRegs.LO, &interp_lo, sizeof(interp_lo)) != 0)
			pxFailRel("arm64 MMI PMULTH self-test failed");

		cpuRegs.GPR = saved_gpr;
		cpuRegs.HI = saved_hi;
		cpuRegs.LO = saved_lo;
		cpuRegs.code = saved_code;
		cpuRegs.cycle = saved_cycle;
	}
}

void armRecMmiSelfTest()
{
	MmiSelfTestImpl();
}
