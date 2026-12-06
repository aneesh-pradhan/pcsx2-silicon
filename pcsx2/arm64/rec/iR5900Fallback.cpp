// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "arm64/rec/RecInternal.h"
#include "R5900OpcodeTables.h"

namespace R5900::Dynarec::OpcodeImpl {

void recUnknown() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::Unknown); }
void recMMI_Unknown() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI_Unknown); }
void recCOP0_Unknown() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0_Unknown); }
void recCOP1_Unknown() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP1_Unknown); }
void recCOP2() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP2); }
void recCACHE() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::CACHE); }
void recPREF() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::PREF); }
void recSYSCALL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::SYSCALL); }
void recBREAK() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::BREAK); }
void recSYNC() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::SYNC); }
void recTGEI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TGEI); }
void recTGEIU() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TGEIU); }
void recTLTI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TLTI); }
void recTLTIU() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TLTIU); }
void recTEQI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TEQI); }
void recTNEI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TNEI); }
void recTGE() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TGE); }
void recTGEU() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TGEU); }
void recTLT() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TLT); }
void recTLTU() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TLTU); }
void recTEQ() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TEQ); }
void recTNE() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::TNE); }
void recADDI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::ADDI); }
void recDADDI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::DADDI); }
void recDADD() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::DADD); }
void recDSUB() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::DSUB); }
void recADD() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::ADD); }
void recSUB() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::SUB); }
void recMOVZ() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MOVZ); }
void recMOVN() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MOVN); }
void recMFSA() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MFSA); }
void recMTSA() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MTSA); }
void recMTSAB() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MTSAB); }
void recMTSAH() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MTSAH); }
void recLWC1() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::LWC1); }
void recLQC2() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::LQC2); }
void recSWC1() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::SWC1); }
void recSQC2() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::SQC2); }

namespace MMI {
void recPLZCW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PLZCW); }
void recPMFHL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMFHL); }
void recPMTHL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMTHL); }
void recPSLLVW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PSLLVW); }
void recPSRLVW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PSRLVW); }
void recPSRAVW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PSRAVW); }
void recQFSRV() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::QFSRV); }
void recPHMADH() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PHMADH); }
void recPHMSBH() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PHMSBH); }
void recPMADDW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMADDW); }
void recPMSUBW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMSUBW); }
void recPMULTW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMULTW); }
void recPMADDUW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMADDUW); }
void recPMULTUW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PMULTUW); }
void recPDIVUW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PDIVUW); }
void recPDIVW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PDIVW); }
void recPDIVBW() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::MMI::PDIVBW); }
}

namespace COP0 {
void recMFC0() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::MFC0); }
void recMTC0() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::MTC0); }
void recBC0F() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::BC0F); }
void recBC0T() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::BC0T); }
void recBC0FL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::BC0FL); }
void recBC0TL() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::BC0TL); }
void recTLBR() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::TLBR); }
void recTLBWI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::TLBWI); }
void recTLBWR() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::TLBWR); }
void recTLBP() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::TLBP); }
void recERET() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::ERET); }
void recEI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::EI); }
void recDI() { eeEmitInterpreterCall(&R5900::Interpreter::OpcodeImpl::COP0::DI); }
}

// COP1 arithmetic/compares/moves live in iFPU.cpp.
// Most MMI ops live in iMMI.cpp; remaining multimply/div/var-shift stay above.

}
