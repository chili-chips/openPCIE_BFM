// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_aer.h: the endpoint model's Advanced Error Reporting (7.10), checked by
// the RC model's Aer() (CFG.AER). The endpoint program VUserMain1.cpp
// includes it: EpAerInit() builds the capability at 100h, EpAer() from the
// idle loop sets its status bits.
//
// The errors come by AER bit: from pcieVHost (GetAerEvents(),
// pcievhost-speed.patch) and from the user code's Requester checks
// (ep_aer_user[], ep_dma.h: Completion Timeout, Unexpected and poisoned
// Completions).
// Supported, the rest hardwired 0:
//   Uncorrectable: Data Link Protocol 4, Poisoned TLP 12, Completion Timeout
//     14, Unexpected Completion 16, Receiver Overflow 17, Malformed TLP 18,
//     Unsupported Request 20.
//   Correctable: Receiver Error 0, Bad TLP 6, Bad DLLP 7, REPLAY_NUM Rollover
//     8, Replay Timer Timeout 12, Advisory Non-Fatal 13.
// Status bits RW1C (7.10.3, 7.10.6). Masks and severities read-only at their
// defaults: the error Messages stay as without AER (ep_err_msg.h). Only the
// Advisory Non-Fatal Mask (Correctable bit 13) is RW, set by default.
// A Requester's poisoned or Unexpected Completion with Role-Based Error
// Reporting is Advisory Non-Fatal (6.2.3.2.4): bit 13; its Uncorrectable bit
// and an ERR_COR only with that mask clear (6.2.4.3, Figure 6-2). First
// Error Pointer: the first Uncorrectable status bit set while none was. No
// header log (all 0).
// make EP_AER=0 (A7RC_EP_AER=0): no AER, to try the RC's skip.
//==========================================================================

#ifndef EP_AER_H
#define EP_AER_H

#define EP_AER_PTR       0x100
#define EP_AER_UNC_SUP   0x00175010u            // bits 4, 12, 14, 16, 17, 18, 20
#define EP_AER_COR_SUP   0x000031c1u            // bits 0, 6, 7, 8, 12, 13
#define EP_AER_UNC_SEV   0x00062030u            // default severity (7.10.5): DLP, Surprise Down, FC Protocol, Overflow, Malformed Fatal
#define EP_AER_COR_MASK  0x00002000u            // default: Advisory Non-Fatal masked (7.10.7)

#ifndef EP_AER_USER
#define EP_AER_USER
static uint32_t ep_aer_user[2][32];            // errors the user code logs, by AER bit (ep_dma.h)
#endif
#ifndef EP_ERR_USER
#define EP_ERR_USER
static uint32_t ep_err_user[ERR_EV_NUM];       // errors the user code logs: their Messages too (ep_err_msg.h)
#endif

static bool ep_aer_on = false;

static void EpAerInit(pcieModelClass *pcie, const int node)
{
    const char *e = getenv("A7RC_EP_AER");
    ep_aer_on     = !(e && *e && !strcmp(e, "0"));
    if (!ep_aer_on)
    {
        return;
    }
    const uint32_t p = EP_AER_PTR;
    pcie->writeConfigSpace(p + 0x00, 0x00010001u);      // ID 0001h, version 1, no next
    pcie->writeConfigSpaceMask(p + 0x00, 0xffffffffu);
    for (uint32_t r = 0x04; r <= 0x28; r += 4)
    {
        pcie->writeConfigSpace(r + p, 0);
        pcie->writeConfigSpaceMask(r + p, 0xffffffffu);   // read-only
    }
    pcie->writeConfigSpace(p + 0x0c, EP_AER_UNC_SEV);
    pcie->writeConfigSpace(p + 0x14, EP_AER_COR_MASK);
    pcie->writeConfigSpaceMask(p + 0x14, ~(1u << AER_COR_ADVISORY));   // the Advisory Non-Fatal Mask RW
    WriteConfigSpaceW1c(p + 0x04, EP_AER_UNC_SUP, node);   // Uncorrectable Status
    WriteConfigSpaceW1c(p + 0x10, EP_AER_COR_SUP, node);   // Correctable Status
}

// From the idle loop: each new error sets its status bit
static void EpAer(pcieModelClass *pcie, const int node)
{
    static uint32_t seen[2][32], seen_user[32];
    if (!ep_aer_on)
    {
        return;
    }
    const uint32_t sup[2] = {EP_AER_COR_SUP, EP_AER_UNC_SUP};
    uint32_t       set[2] = {0, 0}, user = 0;   // new bits; Uncorrectable ones from the user code
    for (int u = 0; u < 2; u++)
    {
        for (int b = 0; b < 32; b++)
        {
            uint32_t n = GetAerEvents(u, b, node) + ep_aer_user[u][b];
            if (n != seen[u][b] && (sup[u] >> b & 1))
            {
                set[u] |= 1u << b;
            }
            seen[u][b] = n;
            if (u && ep_aer_user[1][b] != seen_user[b])
            {
                user |= 1u << b;
                seen_user[b] = ep_aer_user[1][b];
            }
        }
    }
    if (!set[0] && !set[1])
    {
        return;
    }
    // A Requester's poisoned or Unexpected Completion, RBER: Advisory (6.2.3.2.4)
    const uint32_t p    = EP_AER_PTR;
    uint32_t       dcap = 0;
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x10)
        {
            dcap = pcie->readConfigSpace(ptr + 4);
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    const uint32_t advs = (1u << AER_UNC_UNEXP_CPL) | (1u << AER_UNC_POISON);
    if (((dcap >> 15) & 1) && (user & advs))
    {
        set[0] |= 1u << AER_COR_ADVISORY;
    }
    // Advisory Non-Fatal (also pcieVHost's, a poisoned request): Correctable
    // bit 13; the Uncorrectable bit and an ERR_COR only with its mask clear
    // (6.2.4.3, Figure 6-2)
    if (set[0] >> AER_COR_ADVISORY & 1)
    {
        if (pcie->readConfigSpace(p + 0x14) >> AER_COR_ADVISORY & 1)
        {
            set[1] &= ~(advs & ~EP_AER_UNC_SEV);
        }
        else
        {
            ep_err_user[ERR_EV_COR]++;
        }
    }
    uint32_t unc = pcie->readConfigSpace(p + 0x04);
    uint32_t cap = pcie->readConfigSpace(p + 0x18);
    if (set[1] && !(unc >> (cap & 0x1f) & 1))
    {
        int first = 0;
        while (!(set[1] >> first & 1))
        {
            first++;
        }
        pcie->writeConfigSpace(p + 0x18, (cap & ~0x1fu) | (uint32_t)first);   // First Error Pointer
    }
    pcie->writeConfigSpace(p + 0x04, unc | set[1]);
    pcie->writeConfigSpace(p + 0x10, pcie->readConfigSpace(p + 0x10) | set[0]);
}

#endif // EP_AER_H

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Dec 21, 2026
// -----------------------------------------------------------------------------
