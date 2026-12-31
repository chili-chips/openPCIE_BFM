// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// host_aer.h: the RC's side of Advanced Error Reporting (7.10), for any
// endpoint. VUserMain2.cpp includes it after the stages it reuses.
//
// Aer() (CASE=aer; in the full run): finds AER in the extended capability
// chain from 100h; without it, skipped. Then error by error, Device
// Control's four reporting enables on:
//   1. both status registers cleared (RW1C: they must read 0 after);
//   2. the RC causes one error (below);
//   3. the status bits must be the error's, no others; the First Error
//      Pointer one of the Uncorrectable bits; the Messages those of the bits
//      by mask and severity, as read (ERR_COR, ERR_NONFATAL, ERR_FATAL).
//      An Advisory Non-Fatal case sets Correctable bit 13, its Uncorrectable
//      bit only with the Advisory Non-Fatal Mask clear (6.2.4.3, Figure 6-2);
//   4. cleared again, read back 0.
// The errors: on the link a TLP with a bad LCRC (Bad TLP), a DLLP with a bad
// CRC (Bad DLLP), Acks held past the replay timer (Replay Timer Timeout), an
// Ack for a TLP never sent (Data Link Protocol); requests a posted write to
// no BAR (UR) and a poisoned write (Poisoned TLP, Advisory with Role-Based
// Error Reporting); as the host the endpoint reads from, an Unexpected
// Completion, and with CplRx() Completions UR, CA, poisoned, never sent
// (Completion Timeout; UR and CA set only Status, 7.5.1.2); a write over
// Max_Payload_Size Supported (Malformed; MpsOver(), when it runs). Last, if
// the mask is writable: the Unexpected Completion again, Advisory Non-Fatal
// unmasked (its Uncorrectable bit, First Error Pointer, ERR_COR). A step
// whose stage did not run is left out. The checker's rule: CFG.AER.
//==========================================================================

#ifndef HOST_AER_H
#define HOST_AER_H

#define AER_MSG_WAIT_NS 30000ull                // a Message after its error (TL.ERR-MSG allows 100 us)

// AER's offset in the endpoint's config space (0: none)
static uint32_t AerFind(pcieModelClass *pcie)
{
    for (uint32_t off = 0x100, n = 0; n < 48 && off >= 0x100 && off < 0x1000; n++)
    {
        uint32_t h = CfgSweepRd(pcie, (int)off);
        if (h == 0 || h == 0xffffffffu)
        {
            return 0;
        }
        if ((h & 0xffff) == 0x0001)
        {
            return off;
        }
        off = (h >> 20) & 0xffc;
    }
    return 0;
}

static void Aer(pcieModelClass *pcie)
{
    const uint32_t p  = AerFind(pcie);
    const int      dc = DevCtlDw(pcie);
    if (!p || !dc)
    {
        VPrint("===> AER: not tried: the endpoint has no AER capability\n");
        return;
    }
    const uint32_t umask = CfgSweepRd(pcie, p + 0x08), sev = CfgSweepRd(pcie, p + 0x0c);
    const uint32_t cmask = CfgSweepRd(pcie, p + 0x14);
    const bool     rber  = (CfgSweepRd(pcie, dc - 4) >> 15) & 1;
    const uint32_t adv   = rber ? 1u << AER_COR_ADVISORY : 0;
    VPrint("===> AER: at %03xh; Uncorrectable mask %08x, severity %08x; Correctable mask %08x; RBER %d\n", p, umask, sev, cmask,
           rber);
    const uint32_t v = CfgSweepRd(pcie, dc);
    CfgSweepWr(pcie, dc, (v & 0x0000ffff) | 0xf);   // Correctable, Non-Fatal, Fatal, UR Reporting on (7.8.4)
    auto clear = [&](const char *when) {
        CfgSweepWr(pcie, p + 0x04, 0xffffffffu);
        CfgSweepWr(pcie, p + 0x10, 0xffffffffu);
        uint32_t u = CfgSweepRd(pcie, p + 0x04), c = CfgSweepRd(pcie, p + 0x10);
        char     what[160];
        snprintf(what, sizeof what, "status cleared %s (RW1C): Uncorrectable %08x, Correctable %08x", when, u, c);
        ChkAer(u == 0 && c == 0, what);
    };
    DevStatusCheck(pcie, dc);                   // Device Status read, then cleared
    clear("before the errors");

    struct Step
    {
        const char           *what;
        std::function<bool()> run;              // false: not run here
        uint32_t              cor, unc;
        uint32_t              may;              // Correctable bits it may set too
        bool                  poisoned_req;     // Advisory or Non-Fatal, either (below)
        bool                  anf_on;           // Advisory Non-Fatal unmasked for it (restored after)
    };
    const Step steps[] = {
        {"a TLP with a bad LCRC (Bad TLP)",
         [&]() {
             ChkFault(FAULT_TX_BAD_LCRC);
             InjectFault(FAULT_TX_BAD_LCRC, rc_node);
             FaultReads(pcie, 1, "AER: a read sent with a bad LCRC");
             return true;
         },
         1u << AER_COR_BAD_TLP, 0},
        {"a DLLP with a bad CRC (Bad DLLP)",
         [&]() {
             ChkFault(FAULT_TX_BAD_DLLP);
             InjectFault(FAULT_TX_BAD_DLLP, rc_node);
             FaultReads(pcie, 1, "AER: a read after a DLLP with a bad CRC");
             return true;
         },
         1u << AER_COR_BAD_DLLP, 0, 1u << AER_COR_REPLAY_TO},
        {"Acks held past the replay timer (Replay Timer Timeout)",
         [&]() {
             pcie->configurePcie(CONFIG_ENABLE_ACK, 2 * RplSym());
             FaultReads(pcie, 1, "AER: a read with the Acks held");
             LinkIdle(2 * RplSym(), rc_node);
             pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
             LinkIdle(4 * RplSym(), rc_node);
             return true;
         },
         1u << AER_COR_REPLAY_TO, 0, 1u << AER_COR_ROLLOVER},   // 4 replays of one TLP: a rollover (x4)
        {"a posted write to no BAR (Unsupported Request)",
         [&]() {
             PktData_t d4[4] = {1, 2, 3, 4};
             pcie->memWrite(UrMemAddr(), d4, 4, 0, FW_REQUESTER_ID, SEND);
             ChkUrPosted();
             return true;
         },
         0, 1u << AER_UNC_UR},
        {"a poisoned write (Poisoned TLP)",
         [&]() {
             if (!bar_size[0])
             {
                 return false;
             }
             PktData_t  pw[4] = {5, 6, 7, 8};
             PktData_t *q     = pcie->memWrite(bar_base[0], pw, 4, 0, FW_REQUESTER_ID, true);
             q[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;
             CalcLcrc(q);
             pcie->sendPacket();
             stim[S_POISON]++;
             FaultReads(pcie, 1, "AER: a read after a poisoned write");
             return true;
         },
         adv, 1u << AER_UNC_POISON, 0, true},
        {"an Unexpected Completion",
         [&]() {
             CplUnexp(pcie);
             return true;
         },
         adv, 1u << AER_UNC_UNEXP_CPL},
        {"an Ack for a TLP never sent (Data Link Protocol Error)",
         [&]() {
             ChkFault(CHK_FAULT_ACK_UNSENT);
             SendAck((ChkEpNextSeq() + 100) & 0xfff, rc_node);
             FaultReads(pcie, 2, "AER: a read after an Ack for a TLP never sent");
             return true;
         },
         0, 1u << AER_UNC_DLP, 1u << AER_COR_REPLAY_TO},
        {"the endpoint's reads answered UR, CA, poisoned, never (Completion Timeout)",
         [&]() {
             unsigned n = stim[S_CPL_RX];
             CplRx(pcie);
             return stim[S_CPL_RX] != n;
         },
         adv, (1u << AER_UNC_POISON) | (1u << AER_UNC_CTO) | (1u << AER_UNC_UNEXP_CPL)},
        {"a write over Max_Payload_Size Supported (Malformed TLP)",
         [&]() {
             unsigned n = stim[S_MPS_OVER];
             MpsOver(pcie);
             return stim[S_MPS_OVER] != n;
         },
         0, 1u << AER_UNC_MALFORMED},
        {"an Unexpected Completion, Advisory Non-Fatal unmasked",
         [&]() {
             if (!rber)
             {
                 return false;                  // not Advisory: as the step above
             }
             CfgSweepWr(pcie, p + 0x14, cmask & ~(1u << AER_COR_ADVISORY));
             if ((CfgSweepRd(pcie, p + 0x14) >> AER_COR_ADVISORY) & 1)
             {
                 return false;                  // the mask read-only
             }
             CplUnexp(pcie);
             return true;
         },
         adv, 1u << AER_UNC_UNEXP_CPL, 0, false, true},
    };
    unsigned tried = 0, wrong = 0;
    for (const Step &s : steps)
    {
        unsigned m0[3], m1[3];
        char     what[320];
        snprintf(what, sizeof what, "AER: %s", s.what);
        FaultMark(what);
        ChkErrMsgs(m0);
        if (!s.run())
        {
            VPrint("===> AER: %s: not tried here\n", s.what);
            if (s.anf_on)
            {
                CfgSweepWr(pcie, p + 0x14, cmask);
            }
            continue;
        }
        WaitUntilNs(GetLinkTimeNs(rc_node) + AER_MSG_WAIT_NS);
        tried++;
        stim[S_AER]++;
        uint32_t u = CfgSweepRd(pcie, p + 0x04), c = CfgSweepRd(pcie, p + 0x10);
        uint32_t fep = CfgSweepRd(pcie, p + 0x18) & 0x1f;
        uint32_t cm  = CfgSweepRd(pcie, p + 0x14);
        ChkErrMsgs(m1);
        // the Messages due: unmasked bits, an Uncorrectable one by its severity.
        // A Requester's poisoned or Unexpected Completion, a poisoned request,
        // with RBER: Advisory Non-Fatal, ERR_COR if unmasked (6.2.3.2.4)
        const bool     anf_m = (cm >> AER_COR_ADVISORY) & 1;
        const uint32_t nf = s.unc & ~umask & ~sev, fatal = s.unc & ~umask & sev;
        const uint32_t advs = s.unc & ~sev & (rber ? (1u << AER_UNC_POISON) | (1u << AER_UNC_UNEXP_CPL) : 0);
        const uint32_t advb = nf & advs;
        // Advisory Non-Fatal: Correctable bit 13; the Uncorrectable bit only
        // with its mask clear, else it stays 0 (6.2.4.3, Figure 6-2)
        const uint32_t unc = s.unc & ~(anf_m ? advs : 0);
        bool want[3] = {(s.cor & ~cm & ~(1u << AER_COR_ADVISORY)) != 0 || (advb && !anf_m), (nf & ~advb) != 0, fatal != 0};
        bool got[3]  = {m1[0] != m0[0], m1[1] != m0[1], m1[2] != m0[2]};
        bool ok_bits = u == unc && (c & ~s.may) == s.cor;
        bool may_cor = (c & s.may & ~cm) != 0;  // an ERR_COR for it may come
        got[0]       = got[0] && !(may_cor && !want[0]);
        bool ok_fep  = !unc || ((u >> fep) & 1);
        bool ok_msg  = got[0] == want[0] && got[1] == want[1] && got[2] == want[2];
        // A poisoned request: Advisory only if the endpoint carries on with the
        // data's loss (6.2.3.2.4.3, its choice). Else Non-Fatal: no bit 13, an ERR_NONFATAL
        if (s.poisoned_req && !ok_bits && u == s.unc && (c & ~s.may) == 0 && got[1] && !got[0] && !got[2])
        {
            ok_bits = ok_msg = true;
            ok_fep  = (u >> fep) & 1;
        }
        // 'may': bits a side effect may set too, e.g. a lost Ack's Replay Timer Timeout
        char may[24] = "";
        if (s.may)
        {
            snprintf(may, sizeof may, ", may %08x", s.may);
        }
        snprintf(what, sizeof what, "%s: Uncorrectable %08x (want %08x), Correctable %08x (want %08x%s), First Error Pointer %u, "
                 "Messages COR %u NF %u FATAL %u (want %d %d %d)", s.what, u, unc, c, s.cor, may, fep, m1[0] - m0[0],
                 m1[1] - m0[1], m1[2] - m0[2], want[0], want[1], want[2]);
        ChkAer(ok_bits && ok_fep && ok_msg, what);
        wrong += !(ok_bits && ok_fep && ok_msg);
        VPrint("===> AER: %s\n", what);
        DevStatusCheck(pcie, dc);
        clear("after it");
        if (s.anf_on)
        {
            CfgSweepWr(pcie, p + 0x14, cmask);
        }
    }
    CfgSweepWr(pcie, dc, (v & 0x0000ffff) | 0x000f0000);
    VPrint("===> AER: %u errors caused, %u not as they must be\n", tried, wrong);
}

#endif // HOST_AER_H

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Dec 21, 2026
// -----------------------------------------------------------------------------
