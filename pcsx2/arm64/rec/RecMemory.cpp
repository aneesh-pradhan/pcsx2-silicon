// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "arm64/rec/RecInternal.h"

#include "arm64/rec/ArmRegs.h"
#include "Config.h"
#include "Memory.h"
#include "R5900.h"
#include "vtlb.h"

#include "common/Assertions.h"
#include "common/Console.h"
#include "common/HostSys.h"

#include <cstring>
#include <unordered_map>

void eeRecAddressError(u32 addr, u32 store);

using vtlb_private::vtlbdata;

namespace
{
	struct SiteInfo
	{
		u32 guest_addr;
		u8 bits;
		bool sign_extend;
		bool is_load;
	};

	std::unordered_map<uptr, SiteInfo> s_sites;
	u8* s_load_stub = nullptr;
	u8* s_store_stub = nullptr;

	u64 Extend(u64 value, u32 bits, bool sign_extend)
	{
		switch (bits)
		{
			case 8: return sign_extend ? static_cast<u64>(static_cast<s64>(static_cast<s8>(value))) : static_cast<u8>(value);
			case 16: return sign_extend ? static_cast<u64>(static_cast<s64>(static_cast<s16>(value))) : static_cast<u16>(value);
			case 32: return sign_extend ? static_cast<u64>(static_cast<s64>(static_cast<s32>(value))) : static_cast<u32>(value);
			default: return value;
		}
	}

	u64 SlowRead(u32 addr, u32 bits, bool sign_extend)
	{
		u64 value = 0;
		switch (bits)
		{
			case 8: value = memRead8(addr); break;
			case 16: value = memRead16(addr); break;
			case 32: value = memRead32(addr); break;
			default: value = memRead64(addr); break;
		}
		eeRecNotifyHardware(addr);
		return Extend(value, bits, sign_extend);
	}

	void SlowWrite(u32 addr, u64 value, u32 bits)
	{
		switch (bits)
		{
			case 8: memWrite8(addr, static_cast<u8>(value)); break;
			case 16: memWrite16(addr, static_cast<u16>(value)); break;
			case 32: memWrite32(addr, static_cast<u32>(value)); break;
			default: memWrite64(addr, value); break;
		}
	}

	void EmitRawLoad(u32 bits, bool sign_extend, const Register& base)
	{
		const MemOperand mem(base);
		SingleEmissionCheckScope guard(armAsm);
		if (bits == 8)
			sign_extend ? armAsm->ldrsb(x0, mem) : armAsm->ldrb(w0, mem);
		else if (bits == 16)
			sign_extend ? armAsm->ldrsh(x0, mem) : armAsm->ldrh(w0, mem);
		else if (bits == 32)
			sign_extend ? armAsm->ldrsw(x0, mem) : armAsm->ldr(w0, mem);
		else
			armAsm->ldr(x0, mem);
	}

	void EmitRawStore(u32 bits, const Register& base)
	{
		const MemOperand mem(base);
		SingleEmissionCheckScope guard(armAsm);
		if (bits == 8)
			armAsm->strb(w1, mem);
		else if (bits == 16)
			armAsm->strh(w1, mem);
		else if (bits == 32)
			armAsm->str(w1, mem);
		else
			armAsm->str(x1, mem);
	}

	void EmitAddress(u32 rs, s32 imm)
	{
		if (rs == 0)
			armAsm->Mov(x2, 0);
		else
			armAsm->Ldr(w2, MemOperand(x19, rs * 16));

		if (imm != 0)
			armAsm->Add(w2, w2, imm);
	}

	void EmitAlignment(u32 bits, bool store)
	{
		u32 mask = 0;
		if (bits == 16)
			mask = 1;
		else if (bits == 32)
			mask = 3;
		else if (bits == 64)
			mask = 7;
		if (!mask)
			return;

		Label ok;
		armAsm->Tst(w2, mask);
		armAsm->B(&ok, eq);
		armAsm->Mov(w0, w2);
		armAsm->Mov(w1, store ? 1 : 0);
		armEmitCall(reinterpret_cast<const void*>(&eeRecAddressError));
		armAsm->Bind(&ok);
	}

	void PatchToStub(uptr code_address, u8* stub)
	{
		const s64 disp = (reinterpret_cast<s64>(stub) - static_cast<s64>(code_address)) >> 2;
		pxAssertRel(vixl::IsInt26(disp), "arm64 fastmem stub is out of branch range");

		const u32 bl = 0x94000000u | (static_cast<u32>(disp) & 0x03ffffffu);
		HostSys::BeginCodeWrite();
		std::memcpy(reinterpret_cast<void*>(code_address), &bl, sizeof(bl));
		HostSys::EndCodeWrite();
		HostSys::FlushInstructionCache(reinterpret_cast<void*>(code_address), sizeof(bl));
	}
}

void eeRecAddressError(u32 addr, u32 store)
{
	Console.Error("Address Error, addr=0x%08x [%s]", addr, store ? "store" : "load");
	Cpu->CancelInstruction();
}

void eeBackpatchLoad(uptr retaddr, u64* out_value)
{
	const auto it = s_sites.find(retaddr - 4);
	if (it == s_sites.end())
	{
		*out_value = 0;
		return;
	}
	*out_value = SlowRead(it->second.guest_addr, it->second.bits, it->second.sign_extend);
}

void eeBackpatchStore(u64 data, uptr retaddr)
{
	const auto it = s_sites.find(retaddr - 4);
	if (it == s_sites.end())
		return;
	SlowWrite(it->second.guest_addr, data, it->second.bits);
}

void armRecInitStubs()
{
	if (s_load_stub)
		return;

	u8* const end = SysMemory::GetEERecEnd();
	armSetAsmPtr(end - 4096, 4096, nullptr);

	s_load_stub = armStartBlock();
	armAsm->Sub(sp, sp, 32);
	armAsm->Stp(x29, x30, MemOperand(sp));
	armAsm->Mov(x0, x30);
	armAsm->Add(x1, sp, 16);
	armEmitCall(reinterpret_cast<const void*>(&eeBackpatchLoad));
	armAsm->Ldr(x0, MemOperand(sp, 16));
	armAsm->Ldp(x29, x30, MemOperand(sp));
	armAsm->Add(sp, sp, 32);
	armAsm->Ret();
	armEndBlock();

	s_store_stub = armStartBlock();
	armAsm->Sub(sp, sp, 32);
	armAsm->Stp(x29, x30, MemOperand(sp));
	armAsm->Mov(x0, x1);
	armAsm->Mov(x1, x30);
	armEmitCall(reinterpret_cast<const void*>(&eeBackpatchStore));
	armAsm->Ldp(x29, x30, MemOperand(sp));
	armAsm->Add(sp, sp, 32);
	armAsm->Ret();
	armEndBlock();
}

void armRecResetBackpatch()
{
	s_sites.clear();
}

static void EmitVmapLoad(u32 bits, bool sign_extend, Label* done)
{
	Label slow;
	armMoveAddressToReg(x4, &vtlbdata.vmap);
	armAsm->Ldr(x4, MemOperand(x4));
	armAsm->Lsr(x3, x2, vtlb_private::VTLB_PAGE_BITS);
	armAsm->Ldr(x4, MemOperand(x4, x3, LSL, 3));
	armAsm->Add(x5, x4, x2);
	armAsm->Tbnz(x5, 63, &slow);
	EmitRawLoad(bits, sign_extend, x5);
	armAsm->B(done);
	armAsm->Bind(&slow);
	armAsm->Mov(w0, w2);
	armAsm->Mov(w1, bits);
	armAsm->Mov(w2, sign_extend ? 1 : 0);
	armEmitCall(reinterpret_cast<const void*>(&SlowRead));
}

static void EmitVmapStore(u32 bits, Label* done)
{
	Label slow;
	armAsm->Mov(x6, x1);
	armMoveAddressToReg(x4, &vtlbdata.vmap);
	armAsm->Ldr(x4, MemOperand(x4));
	armAsm->Lsr(x3, x2, vtlb_private::VTLB_PAGE_BITS);
	armAsm->Ldr(x4, MemOperand(x4, x3, LSL, 3));
	armAsm->Add(x5, x4, x2);
	armAsm->Tbnz(x5, 63, &slow);
	EmitRawStore(bits, x5);
	armAsm->B(done);
	armAsm->Bind(&slow);
	armAsm->Mov(w0, w2);
	armAsm->Mov(x1, x6);
	armAsm->Mov(w2, bits);
	armEmitCall(reinterpret_cast<const void*>(&SlowWrite));
}

static bool TryFastmem(u32 guest_pc, u32 bits, bool sign_extend, bool is_load, Label* done)
{
	if (!CHECK_FASTMEM || !vtlbdata.fastmem_base || vtlb_IsFaultingPC(guest_pc) || !s_load_stub)
		return false;

	armMoveAddressToReg(x3, reinterpret_cast<const void*>(vtlbdata.fastmem_base));
	armAsm->Add(x3, x3, x2);
	u8* const site = armGetCurrentCodePointer();
	if (is_load)
		EmitRawLoad(bits, sign_extend, x3);
	else
		EmitRawStore(bits, x3);

	pxAssertRel(static_cast<u32>(armGetCurrentCodePointer() - site) == 4, "arm64 fastmem access was not one instruction");
	vtlb_AddLoadStoreInfo(reinterpret_cast<uptr>(site), 4, guest_pc, 0, 0, 2, is_load ? 0 : 1, static_cast<u8>(bits), sign_extend, is_load, false);
	armAsm->B(done);
	return true;
}

static void StoreResult(u32 rt)
{
	if (rt)
		armAsm->Str(x0, MemOperand(x19, rt * 16));
}

void armRecEmitLoad(u32 guest_pc, u32 rs, u32 rt, s32 imm, u32 bits, bool sign_extend)
{
	Label done;
	EmitAddress(rs, imm);
	EmitAlignment(bits, false);
	if (!TryFastmem(guest_pc, bits, sign_extend, true, &done))
		EmitVmapLoad(bits, sign_extend, &done);
	armAsm->Bind(&done);
	StoreResult(rt);
	armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
	armAsm->Add(x20, x20, 1);
	armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
}

void armRecEmitStore(u32 guest_pc, u32 rs, u32 rt, s32 imm, u32 bits)
{
	Label done;
	EmitAddress(rs, imm);
	EmitAlignment(bits, true);
	if (rt == 0)
		armAsm->Mov(x1, 0);
	else if (bits <= 32)
		armAsm->Ldr(w1, MemOperand(x19, rt * 16));
	else
		armAsm->Ldr(x1, MemOperand(x19, rt * 16));

	if (!TryFastmem(guest_pc, bits, false, false, &done))
		EmitVmapStore(bits, &done);
	armAsm->Bind(&done);
	armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
	armAsm->Add(x20, x20, 1);
	armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
}

static u128 s_dummy128;

static void SlowLoad128(u32 addr, u128* dest)
{
	memRead128(addr, dest);
	eeRecNotifyHardware(addr);
}

static void SlowStore128(u32 addr, const u128* src)
{
	memWrite128(addr, *src);
}

void armRecEmitLoad128(u32 guest_pc, u32 rs, u32 rt, s32 imm)
{
	Label slow;
	Label done;
	Label after;
	(void)guest_pc;
	EmitAddress(rs, imm);
	armAsm->Bic(x2, x2, 0xf);

	armMoveAddressToReg(x4, &vtlbdata.vmap);
	armAsm->Ldr(x4, MemOperand(x4));
	armAsm->Lsr(x3, x2, vtlb_private::VTLB_PAGE_BITS);
	armAsm->Ldr(x4, MemOperand(x4, x3, LSL, 3));
	armAsm->Add(x5, x4, x2);
	armAsm->Tbnz(x5, 63, &slow);
	{
		SingleEmissionCheckScope guard(armAsm);
		armAsm->ldr(q0, MemOperand(x5));
	}
	armAsm->B(&done);

	armAsm->Bind(&slow);
	armAsm->Mov(w0, w2);
	if (rt)
		armAsm->Add(x1, x19, rt * 16);
	else
		armMoveAddressToReg(x1, &s_dummy128);
	armEmitCall(reinterpret_cast<const void*>(&SlowLoad128));
	armAsm->B(&after);

	armAsm->Bind(&done);
	if (rt)
		armAsm->Str(q0, MemOperand(x19, rt * 16));
	armAsm->Bind(&after);
	armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
	armAsm->Add(x20, x20, 1);
	armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
}

void armRecEmitStore128(u32 guest_pc, u32 rs, u32 rt, s32 imm)
{
	Label slow;
	Label done;
	(void)guest_pc;
	EmitAddress(rs, imm);
	armAsm->Bic(x2, x2, 0xf);
	if (rt == 0)
		armAsm->Eor(q1.V16B(), q1.V16B(), q1.V16B());
	else
		armAsm->Ldr(q1, MemOperand(x19, rt * 16));

	armMoveAddressToReg(x4, &vtlbdata.vmap);
	armAsm->Ldr(x4, MemOperand(x4));
	armAsm->Lsr(x3, x2, vtlb_private::VTLB_PAGE_BITS);
	armAsm->Ldr(x4, MemOperand(x4, x3, LSL, 3));
	armAsm->Add(x5, x4, x2);
	armAsm->Tbnz(x5, 63, &slow);
	{
		SingleEmissionCheckScope guard(armAsm);
		armAsm->str(q1, MemOperand(x5));
	}
	armAsm->B(&done);

	armAsm->Bind(&slow);
	armAsm->Sub(sp, sp, 16);
	armAsm->Str(q1, MemOperand(sp));
	armAsm->Mov(w0, w2);
	armAsm->Mov(x1, sp);
	armEmitCall(reinterpret_cast<const void*>(&SlowStore128));
	armAsm->Add(sp, sp, 16);
	armAsm->Bind(&done);
	armAsm->Ldr(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
	armAsm->Add(x20, x20, 1);
	armAsm->Str(x20, MemOperand(x19, offsetof(cpuRegisters, cycle)));
}

void vtlb_DynBackpatchLoadStore(uptr code_address, u32 code_size, u32 guest_pc, u32 guest_addr, u32 gpr_bitmask, u32 fpr_bitmask, u8 address_register, u8 data_register, u8 size_in_bits, bool is_signed, bool is_load, bool is_fpr)
{
	(void)code_size;
	(void)guest_pc;
	(void)gpr_bitmask;
	(void)fpr_bitmask;
	(void)address_register;
	(void)data_register;
	(void)is_fpr;

	if (!s_load_stub || !s_store_stub)
		armRecInitStubs();

	s_sites[code_address] = SiteInfo{guest_addr, size_in_bits, is_signed, is_load};
	PatchToStub(code_address, is_load ? s_load_stub : s_store_stub);
}
