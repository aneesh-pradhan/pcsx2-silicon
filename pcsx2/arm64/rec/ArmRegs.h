// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "arm64/AsmHelpers.h"

// Import the VIXL names the recompilers use without the scalar FP registers.
// Those registers are also named s8/s16, which are PCSX2's signed integer types.

namespace a64 = vixl::aarch64;

using a64::Label;
using a64::Register;
using a64::VRegister;
using a64::MemOperand;
using a64::Condition;
using a64::Operand;
using a64::SingleEmissionCheckScope;
using a64::LSL;

using a64::x0;
using a64::x1;
using a64::x2;
using a64::x3;
using a64::x4;
using a64::x5;
using a64::x6;
using a64::x16;
using a64::x19;
using a64::x20;
using a64::x21;
using a64::x22;
using a64::x29;
using a64::x30;
using a64::w0;
using a64::w1;
using a64::w2;
using a64::w3;
using a64::w8;
using a64::w9;
using a64::w10;
using a64::w21;
using a64::w22;
using a64::x8;
using a64::x9;
using a64::x10;
using a64::q0;
using a64::q1;
using a64::q2;
using a64::q3;
using a64::q4;
using a64::sp;

using a64::eq;
using a64::ne;
using a64::lt;
using a64::le;
using a64::gt;
using a64::ge;
using a64::lo;
using a64::al;
