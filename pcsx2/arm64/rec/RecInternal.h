// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "common/Pcsx2Defs.h"

// EE blocks keep &cpuRegs in x19 for the whole block. Memory emitters use that
// register and may clobber x0-x7 and x16-x17. x20-x22 stay live across calls.

void armRecEmitLoad(u32 guest_pc, u32 rs, u32 rt, s32 imm, u32 bits, bool sign_extend);
void armRecEmitStore(u32 guest_pc, u32 rs, u32 rt, s32 imm, u32 bits);
void armRecEmitLoad128(u32 guest_pc, u32 rs, u32 rt, s32 imm);
void armRecEmitStore128(u32 guest_pc, u32 rs, u32 rt, s32 imm);

void armRecInitStubs();
void armRecResetBackpatch();

// Runs one interpreter opcode the way execI would: pc is already the delay-slot
// address (instr_pc + 4). Returns 1 when the helper changed pc again.
u32 eeRecInvoke(u32 pc, u32 code, void (*fn)(), u32 cycle_add);

// Used by the memory helpers when a load hits an EE hardware register.
void eeRecNotifyHardware(u32 addr);

// Emits a call to the interpreter for the instruction currently in cpuRegs.code
// at s_ee_pc. Branch instructions end the block and leave pc alone.
void eeEmitInterpreterCall(void (*fn)());
