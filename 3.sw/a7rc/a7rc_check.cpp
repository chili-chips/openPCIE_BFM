// SPDX-FileCopyrightText: 2026 Chili.CHIPS
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// Copyright (c) 2026 Chili.CHIPS
//--------------------------------------------------------------------------
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
// 1. Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
// contributors may be used to endorse or promote products derived
// from this software without specific prior written permission.
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
// LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
// DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
// THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//              https://opensource.org/license/bsd-3-clause
//--------------------------------------------------------------------------
// Description:
//   The Artix-7 RC model's checker (a7rc_check.h). pcieVHost's packet
//   monitor hands it every TLP and DLLP, both ways. It sees the endpoint's
//   before the model processes them. The rules judge the endpoint's side of
//   the link against PCIe Base Specification 2.1 (section numbers only).
//   The line is error-free in simulation: a Nak or a replay is the
//   endpoint's fault, not noise.
//
//   Rule IDs by layer:
//     TL.  Transaction Layer
//     DL.  Data Link Layer
//     FC.  flow control (both layers)
//     CFG. configuration space, judged from the RC's Configuration Requests
//          and their Completions
//     PL.  Physical Layer
//   The model checks its own packets too (self-check). A bad one is a model
//   error, not the endpoint's.
//==========================================================================

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <vector>
#include <map>
#include <algorithm>
#include <string>

#include "VProcClass.h"
#include "pcieModelClass.h"

extern "C"
{
#include "ltssm.h"

// From pcie_utils.c (pcie_utils.h is C only): write a packet's CRCs in place
void CalcLcrc   (PktData_t *pkt);
void CalcDllpCrc(PktData_t *dllp);
}

// pcie.h's TLP_HAS_DIGEST() and GET_TLP_FBE/LBE() use masks from pcie_utils.h
#ifndef BIT7MASK
#define BIT7MASK              0x80
#endif
#ifndef LO_NIBBLE_MASK
#define LO_NIBBLE_MASK        0x0f
#endif

#include "a7rc_check.h"

// ---- Limits ---------------------------------------------------------------


// The link's width: the one it trained, x1 to the wrapper's lanes
// (GetLinkWidth()). Its tables have x1, x2 and x4 (ChkWidthRow())
static int ChkWidth(void);

// The row of a width in the tables: x1, x2, x4; others take x1's
static int ChkWidthRow(void)
{
    return (ChkWidth() == 4) ? 2 : (ChkWidth() == 2) ? 1 : 0;
}

// Max_Payload_Size, bytes: 128, Device Control's default, until the tester sets
// 256 or 512 (ChkMps())
static int chk_mps = 128;

void ChkMps(const int bytes)
{
    chk_mps = bytes;
}

// Ack latency limit in symbol times (3.5.3.1, Tables 3-6/3-7: x1, x2 or x4,
// Max_Payload_Size 128, 256 or 512)
static int AckTable(const int gen)
{
    static const int sym[3][3][2] = {{{237, 288}, {128, 179}, {73, 124}},     // [MPS][x1, x2, x4][Gen2]
                                     {{416, 467}, {217, 268}, {118, 169}},
                                     {{559, 610}, {289, 340}, {154, 205}}};
    return sym[(chk_mps > 256) ? 2 : (chk_mps > 128) ? 1 : 0][ChkWidthRow()][gen == 2];
}

int ChkAckLimitSym(const int gen)
{
    return AckTable(gen);
}

// The limit has no tolerance, unlike the replay timer. A measurement may add a
// TLP already in progress (the largest, CHK_TLP_MAX_SYM, striped over the
// lanes) and the Ack DLLP itself (8 symbols).
#define CHK_TLP_MAX_SYM       ((24 + chk_mps + ChkWidth() - 1) / ChkWidth())   // STP, 2 + 16 + MPS + 4, END
#define CHK_ACK_LAT_GEN1_SYM  (AckTable(1) + CHK_TLP_MAX_SYM + 8)
#define CHK_ACK_LAT_GEN2_SYM  (AckTable(2) + CHK_TLP_MAX_SYM + 8)

// The replay timer limit in symbol times: three times the Ack latency limit
// (3.5.2.1, Tables 3-4/3-5), -0%/+100%. Once it has passed since a TLP went
// out, the endpoint may replay it without a Nak.
#define CHK_REPLAY_GEN1_SYM   (3 * AckTable(1))
#define CHK_REPLAY_GEN2_SYM   (3 * AckTable(2))
// The endpoint's own pipeline: an Ack or Nak through its receiver, and a TLP
// through its transmitter (an FPGA's PIPE clock is slow: 12 clocks of 32 ns)
#define CHK_EP_PIPE_NS        400
// Margin on the replay's late bound (twice the timer): the link's round trip,
// that pipeline, and two TLPs. A replay is timed at its END, so it counts the
// TLP in progress when the timer ran out, and the replayed one.
#define CHK_REPLAY_SLACK_NS   (CHK_LINK_RT_NS + CHK_EP_PIPE_NS + 2 * CHK_TLP_MAX_SYM * 4)

// The Ack latency limit in ns, for a TLP sent at Gen 'tx' and Acked at Gen 'now'
#define CHK_ACK_LIMIT_NS(tx, now) ((((tx) == 2 && (now) == 2) ? CHK_ACK_LAT_GEN2_SYM * 2 : CHK_ACK_LAT_GEN1_SYM * 4) + CHK_LINK_RT_NS)

// The link both ways, which the RC model sees on top of the endpoint's own
// Ack latency: its TLP's END goes out, the Ack comes back. On the serial
// line, the SerDes BFM and Cologne Chip's PIPE logic add about 0.5 us
#ifdef SIM_SERIAL
#define CHK_LINK_RT_NS        1000
#else
#define CHK_LINK_RT_NS        100
#endif

// UpdateFC for each finite type at least every 30 us, -0%/+50% (2.6.1.2)
#define CHK_UPDATEFC_NS       45000

// Read sizes. The RC model reads at most 512 bytes, its Max_Read_Request_Size.
// The endpoint reads at most its Device Control's value, as the RC wrote or
// read it (7.8.4). chk_mrrs holds it, the default 512 bytes until then.
// An endpoint completer splits reads on 128 bytes, its RCB (2.3.1.1).
#define CHK_MRRS_BYTES        512
#define CHK_RCB_BYTES         128
#define CHK_RC_RCB_BYTES      64    // the RC's own splits (its self-check): a Root Port's RCB
static uint32_t chk_mrrs = CHK_MRRS_BYTES;


#define CHK_PRINT_MAX         10        // violations printed per rule
#define CHK_SKP_MIN_SYM       1180      // SKP Ordered Set interval (4.2.7.1), on average
#define CHK_SKP_MAX_SYM       1538
#define CHK_SKP_GAP_SYM       (CHK_SKP_MAX_SYM + chk_mps + 28)   // the longest gap a receiver takes (4.2.7.2)
#define CHK_SKP_REC_SYM       (CHK_SKP_MAX_SYM + 32)   // ... in Recovery: no packets, so the next TS boundary (4.2.7.1)
#define CHK_SKP_PAIR_SYM      8         // two SKP Ordered Sets back to back: the second at most this after the first
#define CHK_LTSSM_DETECT      0         // GetLtssmState() (ltssm.c)
#define CHK_LTSSM_POLLING     1
#define CHK_LTSSM_CONFIG      2
#define CHK_LTSSM_RECOVERY    3
#define CHK_LTSSM_DISABLED    4
#define CHK_LTSSM_HOTRESET    5
#define CHK_LTSSM_LOOPBACK    6
#define CHK_LTSSM_L0          7
#define CHK_LTSSM_L0S         8
#define CHK_LTSSM_L1          9
#define CHK_LTSSM_L2          10
#define CHK_HOT_RESET_NS      1990000   // Hot Reset: 2 ms after the RC's last TS1 with it (4.2.6.11), less 10 us of link
#define CHK_PM_GAP_SYM        32        // PM_Enter_* again: 4 Symbol Times of idle, other DLLPs and SKP between (5.3.2.1)
#define CHK_COMPLIANCE_NS     24000000  // Polling.Active, then Polling.Compliance (4.2.6.2.1)
#define CHK_PAD               0x1f7     // K23.7: Link or Lane Number not set
#define CHK_EIOS_IDLE_NS      800       // Recovery.Speed: the shortest electrical idle (4.2.6.4.2)
#define CHK_EIOS_FAIL_NS      6000      // ... after a failed speed negotiation
#define CHK_RCVRLOCK_NS       23900000  // Recovery.RcvrLock times out, to Recovery.Speed: 24 ms (4.2.6.4.1),
                                        // less the time the RC takes to see the Recovery (receiver lock)
#define CHK_SC_TS2            32        // TS2s with speed_change before Recovery.Speed (4.2.6.4.3)
#define CHK_PERST_GRACE_NS    1000      // PERST#: what the endpoint sent before it, still on the link and in its PIPE
#define CHK_PERST_DETECT_NS   20000000  // ... the LTSSM in Detect within 20 ms of its end (6.6.1): a TS1 by then
#define CHK_NOISE_L0_NS       1000000   // line noise: the link back in L0 within 1 ms of its end (PL.NOISE)
#define CHK_IDLE_TO_NS        2000000   // Recovery.Idle times out: 2 ms (4.2.6.4.4)
#define CHK_IDLE_TO_EARLY_NS  5000      // ... less 5 us: the endpoint may begin it before the RC
#define CHK_IDLE_TO_LATE_NS   100000    // ... plus 5%
// PL.TS-COUNT: TS1 in Polling.Active (4.2.6.2.1); 16 with LTSSM_ABBREVIATED, the
// pcieVHost LTSSM's short training (ltssm.c), or -DCHK_POLL_TS1=N for an
// endpoint with a shortened Polling.Active of its own
#ifndef CHK_POLL_TS1
#ifdef LTSSM_ABBREVIATED
#define CHK_POLL_TS1          16
#else
#define CHK_POLL_TS1          1024
#endif
#endif
#define CHK_CFG_TS2           16        // TS2 after one received: Polling.Configuration (4.2.6.2.3),
                                        // Configuration.Complete (4.2.6.3.5), Recovery.RcvrCfg (4.2.6.4.3)
#define CHK_IDLE_SYM          16        // Idle data after one received: Configuration.Idle (4.2.6.3.6),
                                        // Recovery.Idle (4.2.6.4.4)

// ---- Rules ----------------------------------------------------------------

enum
{
    R_FMT_TYPE, R_RSVD, R_LENGTH, R_ECRC, R_POISON, R_REQ_ID, R_REQ_ADDR, R_REQ_4KB, R_REQ_BE,
    R_CPL_MATCH, R_CPL_ID, R_CPL_STATUS, R_CPL_FIELDS, R_CPL_TC_ATTR, R_CPL_ALL,
    R_DLLP_CRC, R_DLLP_TYPE, R_NAK, R_LCRC, R_SEQ, R_REPLAY, R_ACK_SEQ, R_ACK_LAT,
    R_FC_ORDER, R_FC_SAME, R_FC_INF, R_FC_FWD, R_FC_RANGE, R_FC_PERIOD, R_TLP_EARLY, R_EP_CREDITS,
    R_CFG_ID, R_CFG_HEADER, R_CFG_CAPS, R_CFG_PCIE_CAP, R_CFG_LINK, R_CFG_EXT_CAPS, R_CFG_BAR, R_CFG_RO,
    R_CFG_RW1C, R_CFG_FN, R_ORDER, R_DLLP_RSVD, R_FC_INIT_MIN, R_FC_CPL_INF, R_FC_RETURN, R_FRAMING,
    R_UR, R_CRS, R_ERR_STATUS, R_REPLAY_ORDER, R_BAD_TLP, R_DUPLICATE, R_REPLAY_NUM, R_REQ_BME, R_ERR_MSG,
    R_PL_L0_ONLY, R_PL_SPEED, R_PL_TS_FIELDS, R_PL_SKP, R_PL_EIOS, R_PL_IDLE_TO, R_CFG_MSI_CAP, R_TL_MSI,
    R_PME_ACK, R_CFG_SLOT_PWR, R_PL_TS_COUNT, R_UR_STATE, R_PL_OS_ONLY, R_PL_SKP_RX, R_MALFORMED, R_CPL_RX,
    R_FRAMING_RX, R_PL_TS_SHORT,
    R_DL_DOWN, R_CFG_RESET, R_PL_HOT_RESET, R_PL_DISABLED, R_PM_L1_ENTRY, R_PM_SEQ, R_PL_L1_EXIT, R_PM_L23,
    R_CFG_DEV_NUM, R_TL_RSVD_RX, R_DL_RSVD_RX, R_PL_LOOPBACK, R_PL_COMPLIANCE, R_PL_RX_L0S,
    R_CPL_TO, R_BE_RX, R_REQ_TAG, R_MSI_64, R_CFG_BAR_PF,
    R_CPL_PASS, R_CFG_DEV_CTL, R_PL_PERST, R_PL_NOISE,
    R_UR_DETECTED, R_REQ_D3, R_MPS_SUP,
    R_REQ_ATTR, R_REQ_TC, R_CFG_PCI_COMPAT, R_CFG_DEV_CAP, R_CFG_TXN_PEND, R_CFG_LINK_CTL, R_CFG_LINK_STS,
    R_CFG_V2_REGS,
    R_FC_RET_10US, R_CFG_PM_CAP, R_CFG_SERR, R_DIGEST_RX, R_CPL_WAIT, R_ORDER_PC, R_NP_PASS,
    R_CFG_AER, R_FC_OVER, R_FC_LEAK, R_CFG_MPS, R_SRC_OVERFLOW, R_DMA_RESUME, R_CTO_SENT,
    R_MSI_BME, R_BME_DROPS,
    R_NUM
};

// Profiles (README, "Profiles: lite and full"). LITE: what a Linux host uses
// with an endpoint driver. FULL: the rest, not judged under A7RC_PROFILE=lite.
enum { LITE, FULL };

struct Rule
{
    const char *id;
    const char *sec;                    // PCIe Base 2.1
    int         profile;                // LITE or FULL
    const char *what;
    unsigned    checks = 0;
    unsigned    fails  = 0;
};

static Rule rules[R_NUM] =
{
    {"TL.FMT-TYPE",     "2.2.1",   LITE, "Fmt/Type defined for an endpoint: no MRdLk, no Cfg, no I/O (but a Legacy Endpoint); Message routing it may use"},
    {"TL.RSVD",         "2.2.1",   LITE, "reserved header bits 0; TH, IDO, AT 0 (not enabled)"},
    {"TL.LENGTH",       "2.2.2",   LITE, "Length matches the payload; payload <= MPS, read <= MRRS (7.8.4: as the RC set it, 128 to 512 bytes)"},
    {"TL.ECRC",         "2.7.1",   FULL, "no ECRC (TD 0): the endpoint has no AER, so ECRC generation is off, also for requests with ECRC"},
    {"TL.POISON",       "2.7.2.2",   LITE, "EP 1 only on a TLP with data"},
    {"TL.REQ-ID",       "2.2.6.2", LITE, "requests carry the captured bus/device, function 0"},
    {"TL.REQ-ADDR",     "2.2.4.1", LITE, "address bits 1:0 0; 64-bit format only above 4 GB"},
    {"TL.REQ-4KB",      "2.2.7",   LITE, "no memory request crosses a 4 KB boundary"},
    {"TL.REQ-BE",       "2.2.5",   LITE, "First/Last DW Byte Enables legal for the Length"},
    {"TL.CPL-MATCH",    "2.3.2",   LITE, "Completion for an outstanding request: Requester ID, Tag"},
    {"TL.CPL-ID",       "2.2.9", LITE, "Completer ID: the captured bus/device, function addressed"},
    {"TL.CPL-STATUS",   "2.2.9",   LITE, "status defined; CRS only for Cfg; data only with SC, for reads"},
    {"TL.CPL-FIELDS",   "2.2.9",   LITE, "Byte Count, Lower Address, Length; BCM 0; a split ends on the completer's RCB, 128 bytes (2.3.1.1)"},
    {"TL.CPL-TC-ATTR",  "2.2.9",   LITE, "Completion TC and Attr as the request's"},
    {"TL.CPL-ALL",      "2.3.1",   LITE, "every non-posted request completed"},
    {"DL.DLLP-CRC",     "3.4.1",   LITE, "DLLP CRC good"},
    {"DL.DLLP-TYPE",    "3.4.1",   LITE, "DLLP type defined, VC0 only"},
    {"DL.NAK",          "3.5.3.1", LITE, "no Nak: the line is error-free, but for the RC's injected faults (and the buffer slips of a common-clock endpoint, A7RC_CLOCKING)"},
    {"DL.LCRC",         "3.5.2.1", LITE, "TLP LCRC good, or inverted with EDB"},
    {"DL.SEQ",          "3.5.2.1", LITE, "TLP sequence numbers from 0, one up per new TLP"},
    {"DL.REPLAY",       "3.5.2.1", LITE, "a replay only after an RC Nak that asks for one, or once the replay timer expired, and by twice the timer"},
    {"DL.ACK-SEQ",      "3.5.2.2", LITE, "Ack/Nak names a TLP sent, never an older one"},
    {"DL.ACK-LAT",      "3.5.3.1", LITE, "each TLP Acked within the Ack latency limit (no tolerance), plus a TLP in progress and the link"},
    {"FC.INIT-ORDER",   "3.3.1",   LITE, "InitFC1, then InitFC2, then UpdateFC; each set P, NP, Cpl in order; UpdateFC once FC_INIT2 can be done"},
    {"FC.INIT-SAME",    "2.6.1.2",   LITE, "InitFC2 credits equal InitFC1"},
    {"FC.INFINITE",     "2.6.1",   LITE, "UpdateFC of an infinite credit type carries 0"},
    {"FC.FORWARD",      "2.6.1.2",   LITE, "UpdateFC never moves a credit limit back"},
    {"FC.RANGE",        "2.6.1",   LITE, "at most 127 header and 2047 data credits ahead of the RC"},
    {"FC.UPDATE-PERIOD","2.6.1.2", LITE, "UpdateFC of each finite type at most 30 us +50% apart"},
    {"FC.TLP-EARLY",    "3.3.1",   LITE, "no TLP before the endpoint left FC_INIT2: its InitFC2 sent, or the RC's received"},
    {"FC.EP-CREDITS",   "2.6.1.1",   LITE, "the endpoint's TLPs fit the RC's credits"},
    {"CFG.ID",          "7.5.1",   LITE, "Vendor ID neither FFFFh nor 0000h"},
    {"CFG.HEADER",      "7.5.1.2",   LITE, "Header Type 0, Latency Timer 0, Capabilities List 1, Capabilities Pointer >= 40h; reserved 0"},
    {"CFG.CAP-LIST",    "7.6",   LITE, "capability chain ends, no loop; PM and PCIe Capabilities present"},
    {"CFG.PCIE-CAP",    "7.8.2",   LITE, "PCIe Capability version 2 (1 only for a 2.5 GT/s device), Endpoint, no slot; MPS Supported defined; Role-Based Error Reporting (7.8.3)"},
    {"CFG.LINK",        "7.8.6",   LITE, "Link Capabilities speed/width defined; Link Status = the trained link"},
    {"CFG.EXT-CAPS",    "7.9.1",     LITE, "extended capability chain from 100h ends (all 0 if none)"},
    {"CFG.BAR",         "7.5.2.1", LITE, "BAR sizing read: type defined, size mask contiguous"},
    {"CFG.RO",          "7.4",     LITE, "read-only bits keep their value across a write"},
    {"CFG.RW1C",        "7.4",     LITE, "RW1C bits that were 1: 0 after a write of 1, still 1 after a write of 0"},
    {"CFG.FN",          "7.3.3",     FULL, "a request to a function a single-function device lacks gets UR"},
    {"TL.ORDER",        "2.4.1",     LITE, "in memory, a read returns what the RC wrote before it (or after it: a write may pass); register windows not judged (RegRegions())"},
    {"DL.DLLP-RSVD",    "3.4.1",     LITE, "DLLP reserved fields 0"},
    {"FC.INIT-MIN",     "2.6.1",   LITE, "initial data credits: P and Cpl >= Max_Payload_Size Supported, NP >= 1 (or infinite)"},
    {"FC.CPL-INF",      "2.6.1",   LITE, "an endpoint advertises infinite Completion credits"},
    {"FC.RETURN",       "2.6.1.2",   LITE, "by the end, UpdateFC returned every credit the RC's TLPs used (an expectation: the run idles 45 us first)"},
    {"PL.FRAMING",      "4.2.2",   LITE, "no K symbol inside a packet; a DLLP is 8 symbols and ends in END"},
    {"TL.UR",           "2.3.1",   LITE, "an unsupported non-posted request gets UR, a supported one never"},
    {"TL.CRS",          "2.3.1",   LITE, "CRS only until the first successful Configuration Completion"},
    {"CFG.ERR-STATUS",  "6.2.5",   LITE, "Device Status after an error, Figure 6-2 (no AER): a posted UR Non-Fatal and UR Detected; an Advisory one (non-posted UR, RBER) no severity; Bad TLP/DLLP, replay timeout Correctable; Data Link Protocol Error, Malformed TLP, Receiver Overflow Fatal"},
    {"DL.REPLAY-ORDER", "3.5.2.1", LITE, "a replay starts at the oldest unAcked TLP (after a Nak, the one after its), in order, before any new TLP"},
    {"DL.BAD-TLP",      "3.5.3.1", LITE, "a TLP with a bad LCRC, or with a Receiver Error (an 8b/10b disparity or code error, 4.2.1.3; one that takes its END too), is Naked with the last good sequence number, and dropped; one Nak until the TLP after it comes again (NAK_SCHEDULED): the TLPs before the replay dropped without a Nak"},
    {"DL.DUPLICATE",    "3.5.3.1", LITE, "a duplicate TLP (sent again after its Ack) is Acked within the Ack latency limit, not Naked, and dropped"},
    {"DL.REPLAY-NUM",   "3.5.2.1", LITE, "REPLAY_NUM rolls over on the 4th replay without an Ack or Nak that advanced: that replay only after the endpoint retrained the link (its TS1)"},
    {"TL.REQ-BME",      "7.5.1.1", LITE, "the endpoint's memory and I/O requests only with Bus Master Enable set"},
    {"TL.ERR-MSG",      "6.2.5",   FULL, "Figure 6-2 (no AER): ERR_COR only with Correctable Error Reporting Enable, ERR_NONFATAL and ERR_FATAL only with theirs or SERR# Enable; and one within 100 us of each error the RC caused while it was on (a posted UR also needs UR Reporting Enable, or SERR# Enable with RBER)"},
    {"PL.L0-ONLY",      "4.2.6.4", LITE, "no TLP or DLLP from the endpoint's first TS1/TS2 of a training or Recovery until it can be in L0: the RC back in L0, or 16 symbol times and a DLLP after the RC began Configuration.Idle or Recovery.Idle"},
    {"PL.SPEED",        "4.2.6.4.3", LITE, "a speed change up only in a Recovery whose TS2s from the endpoint carried speed_change, to a rate they advertised (down to 2.5 GT/s: also the fallback, 4.2.6.4.2)"},
    {"PL.TS-FIELDS",    "4.2.4.1", LITE, "TS1/TS2: Data Rate bit 1 set, bits 0, 3-5 0, speed_change not in Polling or Configuration, the same rates there; Training Control 0 but Disable Scrambling (bits 5-7 reserved; Hot Reset, Disable Link and Loopback judged by PL.HOT-RESET, PL.DISABLED, PL.LOOPBACK; no Compliance Receive); after Configuration, the Link and Lane Numbers it set, or PAD once Recovery.RcvrLock may have timed out to Configuration (24 ms)"},
    {"PL.SKP",          "4.2.7.1", LITE, "SKP Ordered Sets, lane 0: in Polling, Configuration, Recovery (but while the endpoint is electrically idle there) and L0 never more than 1538 + Max_Payload_Size + 28 Symbol Times apart (4.2.7.2); in L0 one per 1180 to 1538 (give or take one per L0 period; of two back to back at L0 entry, before its first packet, from its Idle state, one counts)"},
    {"PL.EIOS",         "4.2.4.2", LITE, "EIOS from the endpoint, lane 0: only in Recovery, on the way to Recovery.Speed (after TS2s with speed_change, at 2.5 GT/s with 5.0 GT/s on both sides; or, at 5.0 GT/s or back from a changed rate, after RcvrLock timed out with TS1 only, 4.2.6.4.1, or in RcvrCfg, after its TS2, once the RC sent EIOS, 4.2.6.4.3); one at 2.5 GT/s, two in a row at 5.0 GT/s; at least 32 TS2s with speed_change before (counted from its first); then electrically idle until the RC is, and for at least 800 ns after the later EIOS, 6 us without speed_change (4.2.6.4.2)"},
    {"PL.IDLE-TO",     "4.2.6.4.4", LITE, "Recovery.Idle without Idle data from the RC (make IDLE_TO=1): the endpoint times out after 2 ms (-5 us for its earlier start, +5%) to Recovery.RcvrLock, TS1s, not to Detect: the first timeout since L0 (idle_to_rlock_transitioned)"},
    {"CFG.MSI-CAP",     "7.7",     LITE, "MSI Capability, if present: Multiple Message Capable <= 5, MSI Enable and Multiple Message Enable 0 after reset, reserved bits 15:9 0; Message Address bits 1:0 read 0"},
    {"TL.MSI",          "6.1.4",   LITE, "a write to the programmed Message Address is an MSI: only with MSI Enable set, one DW, Byte Enables 1111/0000, Message Data in bits 15:0 (16 bits 0 above), 4 DW header only with a Message Upper Address; after the endpoint's earlier posted writes (2.4.1, Msi())"},
    {"TL.PME-ACK",      "5.3.3.2.1", FULL, "after the RC's PME_Turn_Off, one PME_TO_Ack, routed Gather, without data, within 1 ms (the shortest the Root Port may wait); none unasked"},
    {"CFG.SLOT-PWR",    "7.8.3",   FULL, "Device Capabilities read after a Set_Slot_Power_Limit: Captured Slot Power Limit Value [25:18] and Scale [27:26] are its data's [7:0] and [9:8] (2.2.8.5; the read cannot pass the posted Message, 2.4.1)"},
    {"PL.TS-COUNT",     "4.2.6",   LITE, "the endpoint's own counts, lane 0: at least 1024 TS1 in Polling.Active, before its first TS2 (4.2.6.2.1); at least 16 TS2 after one received, before it leaves Polling.Configuration (its first TS1), Configuration.Complete or Recovery.RcvrCfg (on to L0; 4.2.6.2.3, 4.2.6.3.5, 4.2.6.4.3); at least 16 Idle data symbols after one received, before its first TLP or DLLP (4.2.6.3.6, 4.2.6.4.4); with Extended Synch set, at least 1024 TS1 in Recovery.RcvrLock (4.2.6.4.1). Counted from the RC's first TS2 or Idle data of the phase: the link's round trip counts too"},
    {"TL.UR-STATE",     "2.3.1",   FULL, "memory requests with Memory Space Enable 0 (7.5.1.1) or in D3hot (5.3.1.4.1), and AtomicOps to an endpoint without AtomicOp Completer support (6.15, 7.8.15): UR; a posted one dropped, its data never read back; Configuration Requests completed in D3hot"},
    {"PL.OS-ONLY",      "4.2.6",   LITE, "in Polling, Configuration and Recovery the endpoint sends ordered sets only, lane 0: none cut short (a TS of 16 symbols, 4.2.4.1; an SKP only at an ordered set boundary, 4.2.7.1), no symbol outside one, but Idle data after its TS2 in Configuration.Idle and Recovery.Idle (4.2.6.3.6, 4.2.6.4.4) and electrical idle after its EIOS"},
    {"PL.SKP-RX",       "4.2.7.2", LITE, "the endpoint takes SKP Ordered Sets of COM and 1 to 5 SKP symbols, and at any symbol between packets (every byte of its word, back to back, between TLPs and DLLPs), its descrambler in step (4.2.3): no Nak and no Recovery (its TS1) while the RC sends them, and the reads around them complete"},
    {"TL.MALFORMED",    "2.3",     LITE, "a Malformed TLP (Length or TD not its payload, 2.2.2, 2.2.3; over Max_Payload_Size, 2.2.2; an undefined Fmt/Type, 2.3; an optional check that drops one, 6.2.3.4) is dropped: no Completion, its data never read back; Fatal (6.2.7: CFG.ERR-STATUS, TL.ERR-MSG)"},
    {"TL.CPL-RX",       "2.3.2",   LITE, "the endpoint as Requester (7.5.1.2): a Completion with UR sets Received Master Abort, with CA Received Target Abort; a poisoned CplD Detected Parity Error, and Master Data Parity Error only with Parity Error Response (2.7.2.2); the data of a read used (written back) only once it completed with SC, in CplDs split on the RCB (2.3.1.1), never that of a failed one or of an Unexpected Completion (2.3.2)"},
    {"PL.FRAMING-RX",   "4.2.2",   LITE, "a TLP from the RC with a framing error (its END as PAD) is a Receiver Error: dropped, Naked with the last good sequence number (3.5.3.1)"},
    {"PL.TS-SHORT",     "4.2.6.4.1", LITE, "with the RC's TS cut short (15 symbols), the endpoint leaves Recovery.RcvrLock (its first TS2) only after eight consecutive whole TS1 or TS2 from the RC (4.2.4.1)"},
    {"DL.DOWN",         "2.9.1",   LITE, "after LinkUp went 0 (DL_Down, 3.2.1): the endpoint's first TLP has sequence number 0 (its retry buffer discarded), nothing from before comes (no Completion for an earlier request, no Ack before the RC's first TLP), and flow control starts with InitFC1 (FC.INIT-ORDER)"},
    {"CFG.RESET",       "6.6.1",   LITE, "after a Function reset (LinkUp lost, 2.9.1; D3hot to D0 with No_Soft_Reset 0, 5.3.1.4) the first reads show the defaults: Command 10:0 0 (7.5.1.1), Device Control enables and Max_Payload_Size 0 (7.8.4), MSI Enable 0 (7.7), PowerState D0 (7.6); with No_Soft_Reset 1, D3hot to D0 keeps Command and BAR0"},
    {"PL.HOT-RESET",    "4.2.6.11", LITE, "after the RC's TS1s with Hot Reset (from Recovery.Idle, 4.2.6.4.4): the endpoint sends TS1 with Hot Reset and its Link and Lane numbers, and stays in Hot Reset at least 2 ms after the RC's last (its next TS1/TS2 without the bit: Detect, Polling)"},
    {"PL.DISABLED",     "4.2.6.9", FULL, "after the RC's TS1s with Disable Link: the endpoint sends 16 to 32 TS1 with Disable Link (lane 0), then EIOS, then is electrically idle until the RC leaves Disabled; then it trains from Detect"},
    {"PM.L1-ENTRY",     "5.3.2.1", FULL, "the endpoint in D3hot (the RC's PMCSR write completed) initiates L1: PM_Enter_L1 (the tester waits 100 us); none in D0, and no PM_Active_State_Request_L1 (ASPM L1 not enabled, 5.4.1.2)"},
    {"PM.L1-SEQ",       "5.3.2.1", FULL, "a PM handshake (PM_Enter_L1, PM_Enter_L23, 5.3.2.3): only once every TLP of the endpoint's is Acked and the PMCSR write completed; then no new TLP; PM_Enter_* at most 32 Symbol Times apart until the RC's PM_Request_Ack; its EIOS only after that Ack; nothing from it while the RC is in L1 or L2"},
    {"PL.L1-EXIT",      "4.2.6.7.2", FULL, "out of L1 through Recovery (5.3.2.2): the link back in L0 with LinkUp held, not through Detect"},
    {"PM.L23",          "5.3.2.3", FULL, "after its PME_TO_Ack, the endpoint initiates L2/L3 Ready: PM_Enter_L23 (the tester waits 100 us); never without a PME_TO_Ack before"},
    {"CFG.DEV-NUM",     "7.3.1",   FULL, "a Type 0 Configuration Request is completed whatever its Device Number (successfully, for function 0); the numbers of a write captured (2.2.6.2; TL.CPL-ID, TL.REQ-ID)"},
    {"TL.RSVD-RX",      "2.3",     LITE, "a request with reserved header bits set (DW0 byte 1 bits 7, 3, 1) is handled as without them: values in Reserved fields must be ignored by the Receiver; the write lands, the read completes with its data"},
    {"DL.RSVD-RX",      "3.4.1",   LITE, "an Ack with reserved bits set is taken (Receivers ignore them): the TLPs it acknowledges are not sent again; a DLLP of a reserved Type encoding or of VC1-7 (Table 3-1) is discarded without further action (3.5.2.2, required): no error logged, no credit or Ack taken from it, the link works on"},
    {"PL.LOOPBACK",     "4.2.6.10", FULL, "the endpoint as loopback slave, after the RC's TS1s with Loopback: retransmits what it receives: the RC's Loopback.Active TS1s (N_FTS 1, 2, ...) come back in order, none lost; on the RC's EIOS it goes electrically idle, then trains from Detect"},
    {"PL.COMPLIANCE",   "4.2.6.2.2", FULL, "the endpoint in Polling.Active 24 ms without the RC out of electrical idle goes to Polling.Compliance: the compliance pattern (4.2.8); back to Polling.Active once the RC leaves electrical idle (make COMPLIANCE=1)"},
    {"PL.RX-L0S",       "4.2.6.6.1", FULL, "for an endpoint that advertises L0s support only: the RC's Tx_L0s (EIOS, idle, N_FTS FTS, SKP): the endpoint's receiver takes it, also with L0s disabled in its Link Control (5.4.1.1.1): no Recovery (its TS1) and no Nak, and the reads around it complete"},
    {"TL.CPL-TO",       "2.8",     LITE, "a request the RC never completes: the endpoint's Completion Timeout not before 50 us and by 50 ms (the default range: Device Control 2 Value 0), Non-Fatal (6.2.7: Device Status, ERR_NONFATAL; Advisory only with RBER for a request sent again, 6.2.3.2.4.4); Completion Timeout Disable Supported if it issues non-posted requests (7.8.15); Device Control 2 Value and Disable 0 after reset (7.8.16)"},
    {"TL.BE-RX",        "2.2.5",   LITE, "the endpoint as Completer: a zero-length read (1 DW, Byte Enables 0000b) completed with one DW (Byte Count 1, 2.3.1.1), nothing changed; a zero-length write changes nothing; non-contiguous Byte Enables (1 DW; 2 DW in one QW) honoured: only the enabled bytes written, the reads completed"},
    {"TL.REQ-TAG",      "2.2.6.2", LITE, "the endpoint's non-posted requests: a Tag none of its outstanding requests has (until their last Completion, or their Completion Timeout: 50 us); 0-31 only unless Extended Tag Field Enable (Device Control 8) is set"},
    {"TL.MSI-64",       "6.1.4",   LITE, "a Function that interrupts (Interrupt Pin, INTx Messages, MSIs) has an MSI or MSI-X Capability; a PCI Express Endpoint's MSI Capability is 64 bit Address Capable (7.7; a Legacy Endpoint may be 32-bit); with a Message Upper Address set, the MSI goes to the whole address in a 4 DW header (2.2.4.1), never to its low 32 bits alone"},
    {"CFG.BAR-PF",      "7.5.2.1", LITE, "a PCI Express Endpoint's prefetchable memory BAR is 64-bit (type 10b; a non-prefetchable one may be 32-bit): every memory BAR's type bits, at its sizing read"},
    {"TL.CPL-PASS",     "2.4.1",   LITE, "a read Completion must not pass the endpoint's own earlier posted writes (Table 2-34, D2a): what a register read reports written (a DMA count, a status) is in the RC's memory when its Completion arrives"},
    {"CFG.DEV-CTL",     "7.8.4",   LITE, "Device Control at its first read and after every reset: the error reporting enables, Max_Payload_Size (128 bytes), Phantom Functions Enable, bit 15 0; Max_Read_Request_Size 010b (512 bytes); Enable Relaxed Ordering and Enable No Snoop 1, or hardwired 0 (a 1 written reads 0)"},
    {"PL.PERST",        "4.2.4.7.1", LITE, "a Fundamental Reset in the run (PERST#, 6.6.1): the endpoint sends nothing while it is asserted; once released its first ordered set is a TS1 of Polling (Link and Lane PAD) at 2.5 GT/s (4.2.4.8), no packet before; the first by 20 ms (Detect, 6.6.1)"},
    {"PL.NOISE",        "4.2.4.6", LITE, "line noise (make NOISE=US) towards the endpoint, then towards the RC, reads outstanding: the link back in L0 within 1 ms of its end, LinkUp held (Recovery: 4.2.4.6, the REPLAY_NUM rollover's retraining, 3.5.2.1), every read completed with its data; the link rules not judged from the noise until the link is quiet again"},
    {"CFG.UR-DETECTED", "7.8.5",   LITE, "Device Status UR Detected set after every Unsupported Request the endpoint received, posted or not, also an Advisory one with Role-Based Error Reporting: logged whatever the error reporting enables (required; CFG.ERR-STATUS takes it either way, Figure 6-2 ends before it)"},
    {"TL.REQ-D3",       "5.3.1.4.1", FULL, "no request of the endpoint's own (memory, I/O, MSI) while in D3hot, Bus Master Enable set or not, from 2 us after the RC's PMCSR write completed (our choice: 5.3.1.2 and 5.3.1.3 forbid it in D1 and D2 but for PME; 5.3.1.4.1 does not say it of D3hot)"},
    {"TL.MPS-SUPPORTED", "7.8.4",  FULL, "Device Control Max_Payload_Size written above Max_Payload_Size Supported (Device Capabilities 2:0; software must not, 7.8.4): the endpoint sends no payload over what it supports, and takes a TLP over it as Malformed (TL.MALFORMED; our choice: the spec leaves it undefined)"},
    {"TL.REQ-ATTR",     "2.2.6.3", LITE, "the endpoint's requests: Relaxed Ordering and No Snoop only with Enable Relaxed Ordering, Enable No Snoop set in Device Control (7.8.4); both 0 on MSIs (6.1.4), Messages (but Vendor_Defined) and I/O Requests (2.2.6.4, 2.2.6.5)"},
    {"TL.REQ-TC",       "2.5",     LITE, "the endpoint's requests and Messages on TC0 only without a VC or MFVC Capability (2.2.6.6); I/O Requests (2.2.6.6) and Messages but Vendor_Defined (INTx, PM, Error, 2.2.8.1-2.2.8.3) on TC0 always"},
    {"CFG.PCI-COMPAT",  "7.5.1.1", LITE, "Command Special Cycle Enable, Memory Write and Invalidate, VGA Palette Snoop, IDSEL Stepping, Fast Back-to-Back Enable hardwired 0 (a 1 written reads 0); Cache Line Size read-write (7.5.1.3); Min_Gnt and Max_Lat 0 (7.5.2.2)"},
    {"CFG.DEV-CAP",     "7.8.3",   LITE, "Device Capabilities as the endpoint behaves: Extended Tag Field Enable and Phantom Functions Enable read-write if supported, else hardwired 0 (7.8.4: a 1 written reads 0); no 8-bit Tag without Extended Tag Field Supported, no Phantom Function without its support (2.2.6.2); Initiate Function Level Reset reads 0"},
    {"CFG.TXN-PENDING", "7.8.5",   LITE, "Device Status Transactions Pending: set while a non-posted request of the endpoint's is outstanding (sent before the RC's read, its Completion not sent, not yet timed out), clear once all completed or timed out (2 us for the endpoint to see it)"},
    {"CFG.LINK-CTL",    "7.8.7",   LITE, "Link Control of an Endpoint: Link Disable, Retrain Link, the Link Bandwidth interrupt enables and RsvdP bits read 0; Common Clock Configuration and Extended Synch read-write; Enable Clock Power Management read-write with Clock Power Management (Link Capabilities 18), else hardwired 0; ASPM Control read-write for the states ASPM Support has"},
    {"CFG.LINK-STS",    "7.8.8",   LITE, "Link Status of an Endpoint: Link Training, Link Bandwidth Management Status, Link Autonomous Bandwidth Status 0; Data Link Layer Link Active 0 (its Reporting Capable 0 for an Upstream Port, 7.8.6, as Surprise Down Error Reporting Capable and Link Bandwidth Notification Capability); Slot Clock Configuration is a board fact: not judged"},
    {"CFG.V2-REGS",     "7.8.19",  LITE, "PCIe Capability version 2: Device Status 2 and Link Capabilities 2 read 0 (2.1 placeholders, 7.8.17, 7.8.18); Link Control 2 Target Link Speed at its first read the highest speed of Link Capabilities (0000b allowed at 2.5 GT/s only), and read-write"},
    {"FC.RETURN-10US",  "2.3.1",   LITE, "the RC out of posted header credits: the endpoint returns one (UpdateFC-P) within 10 us of the TLP that used the last, plus the link (a Posted Request is not held more than 10 us; 2.6.1.2: an UpdateFC as soon as credits free up when none are left). Longer at a steady pace: a slow consumer, a note; over 1 ms, or 8 times the pace so far, a failure"},
    {"CFG.PM-CAP",      "7.6",     LITE, "PM Capability: PMC PME Clock 0 (7.6); a PowerState write of D1 or D2 that PMC does not support is ignored, PowerState unchanged (5.3.1.2, 5.3.1.3; PCI-PM 1.2). PMC and the PMCSR's read-only bits: CFG.RO"},
    {"CFG.SERR",        "7.5.1.2", FULL, "Status Signaled System Error set once the endpoint sent ERR_NONFATAL or ERR_FATAL with SERR# Enable set (6.2.5): judged at the next read of Status"},
    {"TL.DIGEST-RX",    "2.2.3",   LITE, "a TLP with TD 1 and its digest (ECRC), Length right, is no Malformed TLP: taken as any other, its data read back as written, no error Message, no error bit in Device Status; with every posted credit used at once, each comes back (UpdateFC, 2.6.1.2)"},
    {"TL.CPL-WAIT",     "2.4.1",   LITE, "a Completion waits only for the posted requests queued before its request came: config reads while the endpoint streams posted writes without pause complete within 50 us (make CFG_DMA_LIMIT_US), the shortest Completion Timeout (2.8); so does the Configuration Write that clears Bus Master Enable or enters D3hot while a read of the endpoint's waits for credits, writes behind it (BmeDma()). Our choice: D2a holds a Completion behind earlier posted requests only, and A5a lets later ones pass it, but passing it for ever starves it into the host's Completion Timeout"},
    {"TL.ORDER-PC",     "2.4.1",   LITE, "producer and consumer (Table 2-34; PCI 3.0 Appendix E): the endpoint writes data, then a flag, then counts it in a register. A read's Completion that counts data finds it in the RC's memory, whole and right, and its flag too (D2a); a flag finds its data there (A2a). A Completion or flag ahead of its data breaks it: a driver would read stale data"},
    {"TL.NP-PASS",      "2.4.1",   LITE, "posted requests and Completions pass a blocked non-posted request (Table 2-34 A3, A4, D3, D4): while the endpoint has no non-posted header credit left, has posted credits for a write and owes the RC a Completion, it sends a TLP within 10 us (L0 time). NpPass() too: posted TLPs sent meanwhile, the RC's reads complete within 10 us"},
    {"CFG.AER",         "7.10",    LITE, "Advanced Error Reporting, when the endpoint has it (Aer(), skipped without): each error the RC caused sets its status bit, Uncorrectable or Correctable, and no other; RW1C clears it; the First Error Pointer names a set Uncorrectable bit; the Message is the error's by its severity (ERR_COR, ERR_NONFATAL, ERR_FATAL), none for a masked one; Advisory Non-Fatal: Correctable bit 13, the Uncorrectable bit and ERR_COR only with its mask clear (6.2.4.3, Figure 6-2); a Requester's UR or CA Completion sets no AER bit (only Status)"},
    {"FC.OVER",         "2.6.1",   LITE, "the credits the endpoint makes available (its limit less the RC's use) never exceed its InitFC"},
    {"FC.LEAK",         "2.6.1.2", LITE, "after each stage, the RC's requests done and up to 60 us for UpdateFC: the credits available equal InitFC, none kept back"},
    {"CFG.MPS",         "7.8.4",   LITE, "Device Control Max_Payload_Size: at most Supported (Device Capabilities; but where the RC wrote it higher, TL.MPS-SUPPORTED), reads back as written (000b if hardwired, Supported 128 only), and is the MPS TL.LENGTH judges the endpoint's TLPs by"},
    {"SRC.OVERFLOW",    "board",   LITE, "the source probe (make SRC_MBS=r,...): a source at r MB/s in front of the endpoint's DMA never needs more than its FIFO, SRC_FIFO bytes (default 16384), in any window of the host's credit stalls"},
    {"DMA.RESUME",      "7.5.1.1", LITE, "after Bus Master Enable 0 and back on (TxnPend(); LitePCIe's DMA restarted as a driver would), the endpoint's DMA moves again and never stands still longer than DMA_RESUME_US (default 200)"},
    {"TL.CTO-SENT",     "2.8",     LITE, "a Completion Timeout the endpoint logs (AER Uncorrectable Status bit 14, newly read 1) is for a request it transmitted: one of its non-posted requests was on the link without its last Completion for 50 us at least, less the link's round trip (the timer starts when the Request is transmitted). Not for a read it never sent (one dropped at Bus Master Enable 0), nor one completed in time"},
    {"TL.MSI-BME",      "6.1.4",   LITE, "an MSI must not report data the host never got, nor be lost for data it got. One the endpoint asked for and could not send before Bus Master Enable 0 (7.5.1.1) is not sent while the bit is 0. Once it is set again it goes once, after the posted writes it follows, or never if those were dropped: as many MSIs as markers (TxnPend(), the doorbell). One asked for after its data was dropped is never sent: a DMA Writer's IRQ for a buffer with a write dropped at Bus Master Enable 0 (TxnMsiDrop()). A drop costs no other source its MSI: the doorbell's still comes while the Writer's drop waits for its IRQ. Our choice, as the Pending bit of a masked vector (PCI 3.0, 6.8.3.4): an MSI lost for data the host got leaves a driver waiting; one for data it never got reports data that is not there (2.4.1)"},
    {"DMA.BME-DROPS",   "7.5.1.1", LITE, "an endpoint that counts the requests it drops at Bus Master Enable 0 (an adapter: bme_drops_adapters[], e.g. openCologne-PCIE's bme_drops): after a TxnPend() round in which a request waited and none went after it, in the queue the endpoint drops from (the adapter says which kinds wait there), the count of its kind (MemWr, MRd) is 1 at least; a write clears it to 0. Our choice: a dropped MemWr has no error path, so the count is what tells a driver its data never went"},
};

static int PcieCapDw(void);
static int MsiCapDw(void);
static int PmCapDw(void);
static void RxPmEnter(const bool l23);
static void CtoSeen(const char *how);
static int  VcCap(void);
static void TxnDue(const uint64_t now);

// ---- State ----------------------------------------------------------------

static int      chk_node = -1;

static int ChkWidth(void)
{
    return (chk_node < 0) ? 1 : GetLinkWidth(chk_node);
}

// Endpoint TLPs: the next new sequence number; an RC Nak since the last one
static int      ep_next_seq   = 0;
static bool     rc_nak_since  = false;

// RC TLPs: the last new sequence number sent, the last one Acked, and when
// each pending one went out
static int      rc_last_seq   = 0xfff;
static int      rc_acked      = 0xfff;
static uint64_t rc_tx_ns[4096];
static int      rc_tx_gen[4096];        // the speed it went out at
static uint64_t rc_tx_wall[4096];       // ... and when, in link time (the probe: no Recovery since)
static uint64_t ep_tx_ns[4096];         // endpoint TLPs: when each last went out
static int      ep_acked      = 0xfff;  // ... the last the RC Acked, and when that advanced
static uint64_t ep_ack_ns     = 0;
static uint64_t ep_ack_prev_ns = 0;     // ... and the advance before it
static int      ep_last_rpl   = -1;     // ... the last one sent again
static bool     rc_nak_owed   = false;  // the RC Naked, the replay not yet started
static uint64_t rc_nak_ns     = 0;      // ... when
static int      ep_acked_prev = 0xfff;  // the RC's Acks: the one before the last advance
static bool     rc_init2_sent = false;  // the RC sent InitFC2: the endpoint may leave FC_INIT2
static bool     corr_since    = false;  // a Correctable error at the endpoint since Device Status was read
static bool     fatal_since   = false;  // ... a Fatal one: a Data Link Protocol Error, a Malformed TLP, a Receiver Overflow

// TL.ERR-MSG: the error Message enables (Device Control 3:0, Command 8), from
// the RC's Configuration Writes and reads. 'may' holds from a write's request
// on, 'sure' once its Completion confirmed it. Then the Messages expected.
enum { EN_COR = 1, EN_NF = 2, EN_FATAL = 4, EN_UR = 8, EN_SERR = 16 };
enum { EM_COR, EM_NF, EM_FATAL, EM_NUM };
#define CHK_ERR_MSG_NS 100000ull                // the time a Message may take
static uint32_t err_en_may = 0, err_en_sure = 0;
static uint64_t err_msg_last[EM_NUM];           // the last one's time, ns (0: none yet)
static bool     err_pend[EM_NUM];               // one expected ...
static uint64_t err_due[EM_NUM];                // ... by then
static const char *const err_msg_name[EM_NUM] = {"ERR_COR", "ERR_NONFATAL", "ERR_FATAL"};
static bool     fc_return_off = false;          // a Receiver Overflow fault ran: posted credits are no longer judged
static bool     fc_mal_off    = false;          // a Malformed TLP whose Length or Type is not as sent: no credits judged after it
static uint64_t ovf_at        = 0;              // ... from then
static void     ErrExpect(const int em, const uint64_t at, const bool ur = false);
static void     ErrMsgDue(const uint64_t now);
static void     ErrMsgSeen(const uint32_t code);
static uint32_t ErrEnBits(const int k, const uint32_t v);
static uint32_t ErrEnMask(const int k);
static bool     EpRber(void);

// TL.PME-ACK: a PME_TO_Ack due after the RC's PME_Turn_Off. CFG.SLOT-PWR: the
// last Set_Slot_Power_Limit's value [7:0] and scale [9:8]
#define CHK_PME_ACK_NS 1000000ull               // the shortest wait a Root Port may give it
static bool     pme_pend  = false;
static uint64_t pme_due   = 0;
static bool     sspl_sent = false;
static uint32_t sspl_val  = 0;
static bool     ErrMsgOn(const int em, const uint32_t en);
static bool     sse_owed      = false;  // CFG.SERR: Signaled System Error owed at the next Status read
// DL.BAD-TLP: the endpoint's last Nak (NAK_SCHEDULED, 3.5.3.1) and when the
// RC sent the TLP after it, the replay that clears it (0: not yet)
static int      nak_sched_seq = -1;
// The BER bound (serial, ChkReport()): line bits from the endpoint in L0, TLPs
// it sent that the RC rejected unasked (not injected), line noise run
static double   ber_bits  = 0;
static uint64_t ber_last  = 0;
static unsigned ber_errs  = 0;
static bool     ber_noise = false;

static uint64_t nak_replay_ns = 0;
static void     BerTick(void);
// FC.RETURN-10US: when the RC used its last posted header credit (0: it has some)
#define CHK_POSTED_NS 10000ull                  // a Posted Request held at most 10 us (2.3.1)
static uint64_t rc_p_block_ns = 0;
// ... and the credit return of every posted TLP the RC sent: its time, by the
// RC's posted header count after it; the count returned last
static uint64_t rc_p_sent_ns[256];
static uint32_t rc_p_ret = 0;
static bool     rc_p_ret_ok = false;
// A wait over 10 us: a slow consumer, not a failure, while credits come back
// at a steady pace. 2.6.1.2 asks for an UpdateFC once credits free up, and at
// least every 30 us (-0%/+50%; FC.UPDATE-PERIOD). It sets no time for the
// receiver to free them: firmware draining BAR0 frees one a write. Fails:
// a credit over 1 ms (a leak), or 8 times the pace so far (erratic).
// FC.LEAK judges the totals after each stage
#define CHK_SLOW_MAX_NS    1000000ull
#define CHK_SLOW_FACTOR    8
#define CHK_SLOW_MIN       4                    // slow waits before the pace is judged
static std::vector<uint64_t> rc_p_slow;         // the waits over 10 us
// PL.TS-COUNT with Extended Synch (ChkExtSynch()): on; the endpoint's TS1 since its
// last TS2; the Recoveries judged
static bool     xs_on         = false;
static unsigned xs_ts1        = 0, xs_judged = 0;
static unsigned rc_nullified  = 0;      // the RC's nullified TLPs (FAULT_TX_NULLIFY): on the wire, not sent
static bool     poison_np     = false;  // a poisoned non-posted request: its UR, and maybe Non-Fatal too
static unsigned ep_naks       = 0;      // the endpoint's Naks
// A7RC_CLOCKING=common: the endpoint has a common REFCLK only, no clock
// tolerance compensation (4.2.7). A7RC_PPM sets its REFCLK off the RC's.
// Its receive buffer then slips, may corrupt a TLP, and Naks it. Those Naks
// are expected, counted and reported, not violations.
static bool     chk_slips     = false;
static double   chk_ppm       = 0.0;
static unsigned ep_slip_naks  = 0;      // its Naks with no fault of the RC's behind them
static unsigned rc_naks       = 0;      // for the report: the RC's Naks, the endpoint's replays
// The endpoint's error injection (ChkEpErrInj()): on, new TLPs only, and the
// TLPs it corrupted. Then the TLPs the RC rejected, by kind (0 a bad LCRC,
// 1 a Receiver Error), and those sent again whole. ep_rej_seq: the one that
// waits for its replay; the RC drops the TLPs behind it.
static bool     ep_inj_on     = false;
static bool     ep_inj_new    = true;
static bool     ep_line_err   = false;  // A7RC_EP_LINE_ERRORS=1: the endpoint's line errors expected all run
static unsigned ep_inj_seen   = 0;
static bool     ep_inj_open   = false;
static int      ep_rej_seq    = -1;
static unsigned ep_rej[2]     = {0, 0};
static unsigned ep_rej_again  = 0;
static unsigned ep_rpl_runs   = 0, ep_rpl_tlps = 0;
static unsigned ep_rpl_noprog[2] = {0, 0};   // the endpoint's replays since an Ack or Nak advanced (its REPLAY_NUM): with, without a replay that crossed that Ack
static bool     ep_rpl_ok[2]     = {true, true};   // ... and no 4th without a retraining under that count
static bool     ep_ts_since   = false;  // ... a TS1/TS2 from it since its last replay: it retrained

// The probe: the endpoint's Data Link timing, as the RC sees it (with the
// link), printed at the end (ChkReport()), as openPCIE's HM_PROBE measures
// the hard macro
struct Probe
{
    uint64_t min = ~0ull, max = 0;
    unsigned n   = 0;
    void add(const uint64_t v)
    {
        min = (v < min) ? v : min;
        max = (v > max) ? v : max;
        n++;
    }
};
static Probe    pr_ack[2];              // Ack latency for the RC's TLPs, Gen1 and Gen2
static Probe    pr_bad_nak;             // a TLP with a bad LCRC: to its Nak
static Probe    pr_dup_ack;             // a duplicate: to its Ack
static Probe    pr_nak_rpl;             // the RC's Nak: to the replay
static Probe    pr_timer[2];            // no Nak: the replay timer, from its start to the replay, Gen1 and Gen2
static Probe    pr_fc;                  // UpdateFC period, finite types
static Probe    pr_p_ret;               // the RC out of posted header credits: to the UpdateFC-P that returns one
static Probe    pr_p_cred;              // a posted TLP of the RC's: to the UpdateFC-P that returns its header credit
static Probe    pr_rd_lat;              // the RC's memory read to its first Completion (min: a single read)
// The RC's posted burst (ChkBurst()), a BAR each: its writes after the first,
// their payload and symbols, and the first and last END
struct PrBurst
{
    unsigned n     = 0;
    uint64_t bytes = 0, sym = 0, first = 0, last = 0;
    int      gen   = 1;
};
static PrBurst  pr_burst[6];
static int      pr_burst_bar = -1;      // the one under way, else -1

// The RC's injected faults (ChkFault()): armed, then the TLP they hit
static int      rc_fault_arm  = 0;
static int      rc_bad_seq    = -1;     // a TLP sent with a bad LCRC: a Nak is due
static bool     rc_bad_frame  = false;  // ... with a framing error (PL.FRAMING-RX)
static int      rc_dup_seq    = -1;     // a TLP sent twice: an Ack is due
static uint64_t rc_dup_ns     = 0;      // ... when it went out, at which speed
static int      rc_dup_gen    = 1;

// The endpoint's own requests: Bus Master Enable as the RC last wrote it;
// requests seen, non-posted ones, and the RC's last Completions to them
static bool     ep_bme        = false;
static unsigned ep_reqs       = 0, ep_np = 0, ep_np_done = 0;

// TL.NP-PASS: the endpoint out of the RC's non-posted header credits. From
// when, the window of silence (L0 time; it restarts at each TLP of the
// endpoint's and whenever the rule stops applying), and the TLPs it sent
// meanwhile, posted and Completions
#define CHK_NP_PASS_NS        10000
#define CHK_NP_OWED_NS        1000000   // the RC's requests older than this are not owed here (CPL_ALL judges them)
static uint64_t np_starve_ns  = 0;      // 0: not starved
static uint64_t np_win_ns     = 0;
static bool     np_win_on     = false;
static unsigned np_posted     = 0, np_cpls = 0;
static unsigned np_windows    = 0, np_posted_all = 0, np_cpls_all = 0;   // every window so far
static uint32_t ep_post_hdr_min = 0xff; // the fewest posted header credits the endpoint had left
static uint32_t ep_post_hdr_low = 0xff; // ... since ChkEpPostLow() last read it

// MSI as the RC programmed it (CfgWritten()); the MSIs seen; the markers the
// tester expects, one before each MSI (ChkMsiExpect()): their address, and
// the markers and MSIs seen since
static bool     msi_en        = false;
static uint32_t msi_mme       = 0;
static uint64_t msi_addr      = 0;
static bool     msi_addr_set  = false;
static uint32_t msi_data      = 0;
static unsigned msi_seen      = 0;
static bool     msi_mark_on   = false;
static uint32_t msi_mark_addr = 0;
static unsigned msi_mark_n    = 0, msi_mark_msis = 0;
static unsigned msi_bme0      = 0;           // MSIs seen with Bus Master Enable 0 (TL.MSI-BME)
static bool     rc_pending[4096];

// Flow control, per type (FC_POST, FC_NONPOST, FC_CMPL): what the endpoint
// advertised, at InitFC1 and since; what the RC consumed of it; and the
// other way round
static int      ep_fc_kind     = 0;     // 0 none yet, 1 InitFC1, 3 InitFC2, 2 UpdateFC
static int      ep_fc_next     = 0;     // the type expected next in a set
static bool     ep_init1_valid[FC_NUMTYPES];
static uint32_t ep_init1_hdr[FC_NUMTYPES], ep_init1_data[FC_NUMTYPES];
static uint32_t ep_lim_hdr[FC_NUMTYPES],   ep_lim_data[FC_NUMTYPES];
static uint64_t ep_fc_last_ns[FC_NUMTYPES];
static bool     ep_init2_seen  = false;
static uint32_t rc_cons_hdr[FC_NUMTYPES],  rc_cons_data[FC_NUMTYPES];

// ChkBarDmaOpen(): the RC's CplDs and its posted credits, for BarDma()
static bool      bd_open     = false;
static uint32_t  bd_need     = 0;       // data credits of one of the stage's writes
static uint64_t  bd_last     = 0;       // the last CplD, or the window's start
static uint64_t  bd_starve   = 0;       // posted credits short since then (0: not short)
static ChkBarDma bd;

// After any change of the RC's posted credits: short of one write, or not
static uint64_t Now(void);
static void BdCredits(void)
{
    const int t = FC_POST;
    if (!bd_open || !ep_init1_valid[t])
    {
        return;
    }
    bool short_hdr  = ep_init1_hdr[t] != FC_INFINITE_CREDITS && ((ep_lim_hdr[t] - rc_cons_hdr[t]) & 0xff) == 0;
    bool short_data = ep_init1_data[t] != FC_INFINITE_CREDITS && ((ep_lim_data[t] - rc_cons_data[t]) & 0xfff) < bd_need;
    if ((short_hdr || short_data) && !bd_starve)
    {
        bd_starve = Now();
    }
    else if (!short_hdr && !short_data && bd_starve)
    {
        bd.starved_ns += Now() - bd_starve;
        bd_starve = 0;
    }
}

// The RC's last TLPs, for an FC.LEAK report
#define RC_HIST               8
struct RcTlp
{
    int      seq, type;
    uint32_t len, credits;
    uint64_t ns;
};
static RcTlp    rc_hist[RC_HIST];
static unsigned rc_hist_n = 0;

static bool     rc_fc_valid[FC_NUMTYPES];
static uint32_t rc_lim_hdr[FC_NUMTYPES],   rc_lim_data[FC_NUMTYPES];
static bool     rc_inf_hdr[FC_NUMTYPES],   rc_inf_data[FC_NUMTYPES];   // ... infinite, from InitFC1
static uint32_t ep_cons_hdr[FC_NUMTYPES],  ep_cons_data[FC_NUMTYPES];

// The RC's non-posted requests, by tag, until their last Completion
enum { REQ_MEM_RD, REQ_MEM_RDLK, REQ_IO_CFG_RD, REQ_IO_CFG_WR };

struct Req
{
    bool     live;
    int      kind;
    bool     cfg;                       // a Configuration Request: CRS allowed
    bool     cfg0;                      // Type 0, to function 0: the shadow below
    uint32_t reg, be, wdata;            // Cfg: the DW, First DW BE, the data written
    uint32_t rid, tc, attr;
    uint32_t fn;                        // the function addressed (Cfg), else 0
    uint32_t dev;                       // ... the Device Number (Cfg), else 0
    uint32_t remaining;                 // memory reads: bytes still to come
    uint32_t addr;                      // memory reads: the next byte's address, low byte
    int      cap_bus, cap_dev;          // a Type 0 CfgWr: what the endpoint captures, else -1
    uint64_t start, next;               // memory reads: the first byte's address, the next one's
    std::vector<int> exp;               // memory reads, per byte: the data written before (-1 none,
                                        // or a byte the read did not enable)
    std::vector<std::vector<uint8_t>> alt;  // and every value written after it (a write may pass the read)
    bool     expect_ur;                 // the stimulus sent it as an Unsupported Request
    int      ur_rule;                   // ... judged by this rule (TL.UR, TL.UR-STATE)
    uint64_t sent_l0, sent_wall;        // memory reads: when it went out (L0 time, link time), for the probe
    bool     lat_open;                  // ... its first Completion not yet in
};

static Req      req[256];
static unsigned req_gen[256];           // non-posted requests sent with each tag
static int      ur_next[256];           // the next request with this tag is an Unsupported Request: its rule + 1
static int      ur_since    = 0;        // Unsupported Requests since the last Device Status read: UR_NP, UR_P
enum { UR_NP = 1, UR_P = 2 };
static bool     ur_clear    = false;    // UR Detected read 0, and no Unsupported Request since
static bool     cfg_sc_seen = false;    // a Configuration Request completed successfully

// The endpoint's bus/device numbers, captured from Type 0 CfgWr (2.2.6.2)
static int      ep_bus = -1, ep_dev = -1;

// Function 0's configuration space, by DW, as read: the first value and the
// link speed then (structure checks), the last value; a write since the last
// read, with the value before it
#define CFG_DWS               1024
static bool     cfg_seen[CFG_DWS];
static uint32_t cfg_first[CFG_DWS], cfg_first_speed[CFG_DWS], cfg_val[CFG_DWS];
static bool     cfg_wr_pend[CFG_DWS], cfg_before_ok[CFG_DWS];
static uint32_t cfg_wr_data[CFG_DWS], cfg_wr_be[CFG_DWS], cfg_before[CFG_DWS];

// Memory as the RC wrote it, by byte address (TL.ORDER); and what a poisoned
// write may have left there (its data may or may not be used, 2.7.2.2)
static std::map<uint64_t, uint8_t> mem;
static std::map<uint64_t, std::vector<uint8_t>> maybe;
static bool     poison_status = false;  // a poisoned write since the last read of Status
static bool     poison_dev    = false;  // ... and of Device Status

// The model's own packets that broke the framing rules
static int      model_errors = 0;

// Writes the endpoint must drop (a posted UR, TL.UR-STATE; a Malformed TLP,
// TL.MALFORMED): their bytes, which a later read must not return, by the rule
static std::map<uint64_t, std::pair<uint8_t, int>> nowrite;
static bool     mal_np_seen   = false;  // a Malformed non-posted request: its tag, which no Completion may answer
static int      mal_tag       = -1;
static uint64_t mal_tag_until = 0;

// TL.CPL-RX: what the RC's Completions to the endpoint's requests carried, for
// the next read of Status; Parity Error Response as the RC last wrote it
static bool     rxcpl_ur = false, rxcpl_ca = false, rxcpl_poison = false;
static bool     cmd_per  = false;
static bool     rxcpl_err_nf = false;   // a poisoned or Unexpected Completion: Non-Fatal, or Advisory with RBER
static bool     cpl_lost_open = false;  // an endpoint read left without a Completion (CHK_FAULT_CPL_LOST): its timeout's Non-Fatal at any time

// TL.REQ-TAG: the endpoint's non-posted requests by tag, until their last
// Completion from the RC; one the RC never completes (ChkCplLost()) until its
// Completion Timeout may have run out (50 us, 2.8). Extended Tag Field Enable
// (Device Control 8) as the RC last wrote or read it
struct EpReq
{
    bool     live, lost;
    uint64_t sent, addr;
};
static EpReq    ep_req[256];
static bool     ext_tag_en    = false;

// TL.REQ-ATTR: Enable Relaxed Ordering and Enable No Snoop (Device Control 4,
// 11) as last read, or written 1 since; their default is 1 (7.8.4). Turned
// off: when, the endpoint's TLPs already on the way taken for 2 us
#define CHK_ATTR_GRACE_NS     2000
static bool     ro_en = true, ns_en = true;
static uint64_t attr_off_ns = 0;

// CFG.TXN-PENDING: when the RC's Configuration Read under way was sent.
// ep_np_end_ns: when the endpoint's last outstanding non-posted request ended
// (the RC's last Completion to it, or its Completion Timeout seen).
// txn_owed: Transactions Pending read 1 with none outstanding, so a request of
// the endpoint's is owed by then.
#define CHK_TXN_GRACE_NS      2000
static uint64_t cfg_rd_sent  = 0;
static uint64_t ep_np_end_ns = 0;
static uint64_t txn_owed     = 0;
static uint32_t txn_owed_v   = 0;
static uint64_t txn_owed_gap = 0;


// TL.CPL-TO: a window in which the RC completes none of the endpoint's
// non-posted requests (ChkCtoArm()); the first one dropped, when and where;
// the first sign of its Completion Timeout (Device Status Non-Fatal, an
// ERR_NONFATAL, the request sent again), when and which
#define CHK_CTO_MIN_NS        50000ull      // 2.8: not before 50 us ...
#define CHK_CTO_MAX_NS        50000000ull   // ... and by 50 ms, without a programmed range (Device Control 2 Value 0)
#define CHK_CTO_SLACK_NS      300000ull     // its report: a Message, or the RC's next Device Status read
static bool     cto_arm  = false;
static unsigned cto_n    = 0;
static uint64_t cto_t0   = 0, cto_addr = 0;
static uint64_t cto_seen = 0;
static bool     cto_nf   = false, cto_retry = false;

// TL.CTO-SENT: AER's Completion Timeout Status read 1 since it last read 0 or
// was cleared; a request of the endpoint's on the link 50 us without its last
// Completion since then (the timer's cause)
static bool     cto_sts_set = false;
static bool     cto_cause   = false;

static bool CtoWaited(const EpReq &e)
{
    return e.live && e.sent + CHK_CTO_MIN_NS <= Now() + CHK_LINK_RT_NS;
}

// TL.MSI-64: interrupts seen (INTx Messages, MSIs)
static bool     intx_seen     = false;

// PL.OS-ONLY: the endpoint's last ordered set on lane 0 (TS1_ID, TS2_ID, IDL)
static int      pl_os_last    = 0;
// PL.SKP-RX: the window of SKP Ordered Sets of other lengths (ChkSkpLen())
static int      skp_rx_len    = 0;
static unsigned skp_rx_naks   = 0;
static bool     skp_rx_ts     = false;
// TL.DIGEST-RX: the endpoint's error Messages, all told; the window's start
static unsigned err_msg_n     = 0;
static unsigned err_msg_by[3]  = {0, 0, 0};   // ... by kind (EM_*): ChkErrMsgs()
static unsigned digest_msg_n  = 0;
// PL.TS-SHORT: the RC's TS cut short (ChkTsShort()), judged at the endpoint's
// first TS2 of the Recovery
static bool     ts_short_on   = false;

// DL.DOWN: LinkUp lost (ChkLinkDown()): the requests outstanding then, whose
// Completions must never come; the endpoint's first TLP since; an Ack before the RC's
static bool     req_stale[256];
static bool     dl_down_first = false;
static bool     dl_down_open  = false;
static bool     dl_down_acks  = false;          // ... until its first Ack in range since
// CFG.RESET: the DWs whose next read must show their defaults (a Function
// reset), or the value before (No_Soft_Reset 1); BAR0 too then
static bool     cfg_reset_pend[CFG_DWS];
static bool     cfg_keep_pend[CFG_DWS];
static uint32_t cfg_keep_val[CFG_DWS];
// PL.HOT-RESET, PL.DISABLED, PL.LOOPBACK, PL.COMPLIANCE, PL.RX-L0S: a window the
// tester opened (ChkDirected(), ChkLoopback(), ChkCompliance(), ChkRxL0s())
static bool     hr_open = false, hr_echo = false, hr_nums = true;
static uint64_t hr_end  = 0;                    // the RC left Hot Reset (its LinkUp 0)
static bool     dis_open = false, dis_eios = false, dis_after = false;
static unsigned dis_n    = 0;
static bool     lb_open = false, lb_bad = false, lb_in = false;   // ... lb_in: the RC was in Loopback since
static unsigned lb_next = 1, lb_got = 0, lb_entry = 0;
static bool     cp_open = false;
static unsigned cp_n    = 0;
static uint64_t cp_t0   = 0, cp_first = 0;
static bool     l0s_open = false, l0s_ts = false;
static unsigned l0s_naks = 0;
// PM: PowerState as the RC wrote it; a PME_TO_Ack seen (PM.L23); a handshake
// from the endpoint open (its first PM_Enter_*), its kind, the last one's time,
// the RC's PM_Request_Ack since; the endpoint electrically idle after it (L1
// or L2/L3 Ready), and the link downs then (PL.L1-EXIT)
static uint32_t pm_dstate  = 0;
static bool     pme_acked  = false;
static bool     pm_hs_open = false, pm_hs_l23 = false, pm_rc_ack = false;
static uint64_t pm_last_ns = 0;
static bool     pm_low     = false, pm_low_l23 = false;
// DL.RSVD-RX: the RC's Ack with reserved bits set (FAULT_TX_ACK_RSVD) and what it Acked
static bool     ack_rsvd_open = false;
static int      ack_rsvd_seq  = 0;
// ... and the RC's DLLPs of a reserved Type or of VC1-7 (CHK_FAULT_DLLP_RSVD)
static unsigned dllp_rsvd_sent = 0;
// TL.MALFORMED: a Malformed PME_Turn_Off (TC 1-7): its PME_TO_Ack would show it taken
static bool     mal_pme       = false;
// CFG.DEV-CTL: Device Control's next read shows its defaults (the first, and
// after a Function reset); Enable Relaxed Ordering (4) and Enable No Snoop (11)
// read 0 there: hardwired, so a 1 written must read 0
static bool     devctl_pend   = true;
static int      dc_mps_wr     = 0;      // CFG.MPS: the Max_Payload_Size field the RC wrote last
static uint32_t devctl_hw0    = 0;
// PL.PERST: a Fundamental Reset under way (ChkPerst()), from when
static bool     perst_open    = false;
static uint64_t perst_t0      = 0;
// PL.NOISE: line noise (ChkNoise()): the link rules (PL., DL., FC.) not judged;
// the link due back in L0 by noise_due (0: judged)
static bool     noise_on      = false;
static uint64_t noise_due     = 0;
// The link rules not judged until then: the packet PERST# cut short (ChkPerst())
static uint64_t link_off_until = 0;
// The endpoint's own registers in memory space, which it changes itself
// (ChkVolatile()): never in the memory shadow (TL.ORDER)
static std::vector<std::pair<uint64_t, uint32_t>> volatiles;

// ---- Helpers --------------------------------------------------------------

static uint64_t Now(void)
{
    return GetLinkTimeNs(chk_node);
}

// Link time in L0: the Ack latency and UpdateFC timers stop in Recovery
static uint64_t L0Now(void)
{
    return GetLinkTimeNs(chk_node) - GetLinkRecoveryNs(chk_node);
}

// A7RC_PROFILE=lite: the FULL rules are not judged (ChkInit())
static bool chk_lite = false;

// Counts one check of rule 'r'; on failure prints the details
static void Check(const int r, const bool ok, const char *fmt, ...)
{
    if (chk_lite && rules[r].profile == FULL)
    {
        return;
    }
    // line noise (ChkNoise()), PERST# (ChkPerst()): what they made on the
    // link is not the endpoint's
    if ((noise_on || (link_off_until && Now() < link_off_until)) && r != R_PL_NOISE && rules[r].id[2] == '.' &&
        (!strncmp(rules[r].id, "PL", 2) || !strncmp(rules[r].id, "DL", 2) || !strncmp(rules[r].id, "FC", 2)))
    {
        return;
    }
    rules[r].checks++;
    if (ok)
    {
        return;
    }
    if (rules[r].fails++ < CHK_PRINT_MAX)
    {
        char    msg[256];
        va_list args;
        va_start(args, fmt);
        vsnprintf(msg, sizeof(msg), fmt, args);
        va_end(args);
        VPrint("**** CHECK %s (%s) at %.3f us: %s\n", rules[r].id, rules[r].sec, Now() / 1000.0, msg);
    }
}

// a is at most 'half' ahead of b, modulo 'mod': a >= b in sequence space
static bool NotBehind(const uint32_t a, const uint32_t b, const uint32_t mod)
{
    return ((a - b) & (mod - 1)) <= mod / 2;
}

// A TLP's flow control type, and the data credits its payload uses
static int TlpFcType(const PktData_t *d)
{
    int ft = d[TLP_TYPE_BYTE_OFFSET] & 0x7f;
    int t  = ft & 0x1f;

    if ((t & 0x18) == 0x10 || (t == 0 && (ft & TL_TYPE_WRITE)))
    {
        return FC_POST;                         // Msg, MsgD, MWr
    }
    if (t == 0x0a || t == 0x0b)
    {
        return FC_CMPL;                         // Cpl, CplD, CplLk, CplDLk
    }
    return FC_NONPOST;                          // MRd, MRdLk, IO, Cfg
}

// Length in DW: 0 is 1024 (2.2.2)
static uint32_t Len(const PktData_t *d)
{
    uint32_t n = GET_TLP_LENGTH(d);
    return n ? n : 1024;
}

static uint32_t TlpDataCredits(const PktData_t *d)
{
    if (!(d[TLP_TYPE_BYTE_OFFSET] & TL_TYPE_WRITE))
    {
        return 0;
    }
    return (Len(d) * 4 + FC_DATA_CREDIT_BYTES - 1) / FC_DATA_CREDIT_BYTES;
}

static const char *TlpKind(const int ft)
{
    int t = ft & 0x1f;
    return (t == 0x00) ? ((ft & TL_TYPE_WRITE) ? "MWr" : "MRd") : (t == 0x02) ? ((ft & TL_TYPE_WRITE) ? "IOWr" : "IORd")
           : (t == 0x04 || t == 0x05) ? ((ft & TL_TYPE_WRITE) ? "CfgWr" : "CfgRd") : ((t & 0x18) == 0x10) ? ((ft & TL_TYPE_WRITE) ? "MsgD" : "Msg")
           : (t == 0x0a) ? ((ft & TL_TYPE_WRITE) ? "CplD" : "Cpl") : "TLP";
}

// A new TLP from the RC: the endpoint's credits it uses, and the history
static void RcConsume(const PktData_t *d, const int seq)
{
    int t            = TlpFcType(d);
    rc_cons_hdr[t]  += 1;
    rc_cons_data[t] += TlpDataCredits(d);
    rc_last_seq      = seq;
    rc_hist[rc_hist_n++ % RC_HIST] = {seq, d[TLP_TYPE_BYTE_OFFSET] & 0x7f, (d[TLP_TYPE_BYTE_OFFSET] & TL_TYPE_WRITE) ? Len(d) : 0,
                                      TlpDataCredits(d), Now()};
}

// The packet's symbols, to its PKT_TERMINATION, for a CRC calculation
static std::vector<PktData_t> Copy(const PktData_t *d)
{
    std::vector<PktData_t> v;
    for (int i = 0; d[i] != PKT_TERMINATION; i++)
    {
        v.push_back(d[i]);
    }
    v.push_back(PKT_TERMINATION);
    return v;
}

static void FcFields(const PktData_t *d, uint32_t *hdr, uint32_t *data)
{
    *hdr  = ((d[2] & 0x3f) << 2) | ((d[3] >> 6) & 0x3);
    *data = ((d[3] & 0x0f) << 8) | (d[4] & 0xff);
}

// ---- Framing --------------------------------------------------------------

// A packet's symbols: STP (TLP) or SDP (DLLP) first, END (or EDB, a TLP) last,
// no K symbol between; a DLLP is 8 symbols. Returns what is wrong, or NULL
static const char *Framing(const PktData_t *d, const bool tlp)
{
    int n = 0;
    while (d[n] != PKT_TERMINATION)
    {
        n++;
    }
    if (n < 2 || d[0] != (tlp ? STP : SDP))
    {
        return "no STP/SDP first";
    }
    if (!(d[n - 1] == END || (tlp && d[n - 1] == EDB)))
    {
        return "no END/EDB last";
    }
    for (int i = 1; i < n - 1; i++)
    {
        if (d[i] & 0x100)
        {
            return "a K symbol inside";
        }
    }
    if (!tlp && n != 8)
    {
        return "a DLLP not 8 symbols";
    }
    return NULL;
}

// ---- Endpoint DLLPs -------------------------------------------------------

static void RxAckNak(const bool nak, const int seq)
{
    // DL.DOWN: since LinkUp went 0 the RC sent no TLP: an Ack or Nak is from before
    if (dl_down_open)
    {
        Check(R_DL_DOWN, seq == 0xfff, "%s %d after the link went down, before any TLP of the RC's: from before (3.2.1)",
              nak ? "Nak" : "Ack", seq);
        return;
    }
    // ... and one for a sequence number the RC has not sent since: NEXT_RCV_SEQ not reset
    bool in_range = NotBehind(rc_last_seq, seq, 4096) && NotBehind(seq, rc_acked, 4096);
    if (dl_down_acks && !in_range)
    {
        Check(R_DL_DOWN, false, "%s %d: the RC sent up to %d since the link went down: its NEXT_RCV_SEQ from before (3.2.1)",
              nak ? "Nak" : "Ack", seq, rc_last_seq);
        return;
    }
    dl_down_acks &= !in_range;
    Check(R_NAK, !nak || rc_bad_seq >= 0 || chk_slips, "Nak, sequence number %d", seq);
    // One Nak until the TLP after it comes (NAK_SCHEDULED, 3.5.3.1): the TLPs
    // the RC sent before its replay are dropped without another Nak
    if (nak && !chk_slips && !noise_on)
    {
        Check(R_BAD_TLP, nak_sched_seq < 0 || nak_replay_ns, "Nak %d while its Nak %d still waits for the replay of TLP %d "
              "(NAK_SCHEDULED set: no Nak)", seq, nak_sched_seq, (nak_sched_seq + 1) & 0xfff);
        nak_sched_seq = seq;
        nak_replay_ns = 0;
    }
    else if (!nak && nak_sched_seq >= 0 && NotBehind(seq, (nak_sched_seq + 1) & 0xfff, 4096))
    {
        nak_sched_seq = -1;                     // the replay taken
    }
    ep_slip_naks += nak && rc_bad_seq < 0 && chk_slips;
    ep_naks += nak;

    // A bad TLP: Naked with the sequence number before it, not Acked
    if (rc_bad_seq >= 0 && (nak || NotBehind(seq, rc_bad_seq, 4096)))
    {
        // a framing error (FAULT_TX_BAD_FRAME): a Receiver Error, judged as its own rule
        Check(rc_bad_frame ? R_FRAMING_RX : R_BAD_TLP, nak && seq == ((rc_bad_seq - 1) & 0xfff),
              "TLP %d sent %s: the endpoint's %s %d", rc_bad_seq,
              rc_bad_frame ? "with its END as PAD (a framing error)" : "with a bad LCRC, a skipped sequence number or an 8b/10b error",
              nak ? "Nak" : "Ack", seq);
        if (nak)
        {
            pr_bad_nak.add(L0Now() - rc_tx_ns[rc_bad_seq]);
        }
        rc_bad_seq   = -1;
        rc_bad_frame = false;
    }
    // A duplicate: Acked (it names the last TLP received, at or past it)
    else if (rc_dup_seq >= 0 && (nak || NotBehind(seq, rc_dup_seq, 4096)))   // sent after its Ack: this one is the duplicate's
    {
        uint64_t lat = L0Now() - rc_dup_ns, lim = CHK_ACK_LIMIT_NS(rc_dup_gen, (int)GetLinkSpeed(chk_node));
        Check(R_DUPLICATE, !nak && lat <= lim, "TLP %d sent again after its Ack: the endpoint's %s %d after %llu ns, limit %llu ns",
              rc_dup_seq, nak ? "Nak" : "Ack", seq, (unsigned long long)lat, (unsigned long long)lim);
        if (!nak)
        {
            pr_dup_ack.add(lat);
        }
        rc_dup_seq = -1;
    }

    Check(R_ACK_SEQ, NotBehind(rc_last_seq, seq, 4096) && NotBehind(seq, rc_acked, 4096),
          "%s %d: the RC sent up to %d, Acked up to %d", nak ? "Nak" : "Ack", seq, rc_last_seq, rc_acked);

    // Ack and Nak both acknowledge up to 'seq'
    if (seq == rc_acked || !NotBehind(seq, rc_acked, 4096))
    {
        return;
    }
    uint32_t gen   = GetLinkSpeed(chk_node);
    bool     first = true;
    for (int s = (rc_acked + 1) & 0xfff; ; s = (s + 1) & 0xfff)
    {
        if (rc_pending[s])
        {
            uint64_t limit = CHK_ACK_LIMIT_NS(rc_tx_gen[s], (int)gen);
            uint64_t lat   = L0Now() - rc_tx_ns[s];
            Check(R_ACK_LAT, lat <= limit, "TLP %d Acked after %llu ns in L0, limit %llu ns at Gen%u",
                  s, (unsigned long long)lat, (unsigned long long)limit, gen);
            if (first && GetLtssmState(chk_node) == CHK_LTSSM_L0 && GetLtssmL0Ns(chk_node) <= rc_tx_wall[s])
            {
                pr_ack[gen == 2].add(lat);          // the oldest TLP the Ack covers, in L0 all along
            }
            first = false;
            rc_pending[s] = false;
        }
        if (s == seq)
        {
            break;
        }
    }
    rc_acked = seq;
}

// The pace of a slow consumer: the median of the last 16 slow waits, or 0
// with fewer than CHK_SLOW_MIN
static uint64_t FcSlowPace(void)
{
    if (rc_p_slow.size() < CHK_SLOW_MIN)
    {
        return 0;
    }
    std::vector<uint64_t> v(rc_p_slow.end() - std::min<size_t>(16, rc_p_slow.size()), rc_p_slow.end());
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

// FC.RETURN-10US: the RC out of posted header credits for w ns, then one back
static void FcSlow(const uint64_t w)
{
    if (w <= CHK_POSTED_NS + CHK_LINK_RT_NS)
    {
        Check(R_FC_RET_10US, true, "");
        return;
    }
    uint64_t pace = FcSlowPace();
    if (w > CHK_SLOW_MAX_NS)
    {
        Check(R_FC_RET_10US, false, "UpdateFC-P %llu ns after the RC used its last posted header credit: over 1 ms, a leak",
              (unsigned long long)w);
    }
    else if (pace && w > CHK_SLOW_FACTOR * pace)
    {
        Check(R_FC_RET_10US, false, "UpdateFC-P %llu ns after the RC used its last posted header credit: over %d times the "
              "pace so far (%llu ns a TLP), not steady", (unsigned long long)w, CHK_SLOW_FACTOR, (unsigned long long)pace);
    }
    else
    {
        Check(R_FC_RET_10US, true, "");
        if (rc_p_slow.empty())
        {
            VPrint("===> Checker: FC.RETURN-10US at %.3f us: the RC out of posted header credits %.1f us; a slow consumer "
                   "while the pace stays steady, a note (end of run)\n", Now() / 1000.0, w / 1000.0);
        }
    }
    rc_p_slow.push_back(w);
}

static void RxFc(const int type, const PktData_t *d)
{
    int      kind = (type >> 6) & 3;            // 1 InitFC1, 3 InitFC2, 2 UpdateFC
    int      t    = (type >> 4) & 3;            // FC_POST, FC_NONPOST, FC_CMPL
    uint32_t hdr, data;
    FcFields(d, &hdr, &data);

    // Order: InitFC1 sets, InitFC2 sets, UpdateFCs; each set P, NP, Cpl
    static const char *kind_name[4] = {"nothing", "InitFC1", "UpdateFC", "InitFC2"};
    const char *prev     = kind_name[ep_fc_kind];
    bool        order_ok = true;
    if (kind != 2)
    {
        bool from_ok = (ep_fc_kind == kind) || (ep_fc_kind == 0 && kind == 1) ||
                       (ep_fc_kind == 1 && kind == 3);       // FI1 may come mid-set
        if (ep_fc_kind != kind)
        {
            ep_fc_next = 0;
        }
        order_ok   = from_ok && t == ep_fc_next;
        ep_fc_next = (t + 1) % 3;
        ep_fc_kind = kind;
    }
    else
    {
        order_ok   = ep_init2_seen || rc_init2_sent;
        ep_fc_kind = 2;
    }
    Check(R_FC_ORDER, order_ok, "%s type %d after %s", kind_name[kind], t, prev);

    if (kind == 1)
    {
        if (t == FC_CMPL)
        {
            Check(R_FC_CPL_INF, hdr == FC_INFINITE_CREDITS && data == FC_INFINITE_CREDITS, "InitFC1-Cpl %u/%u", hdr, data);
        }
        ep_init1_valid[t] = true;
        if (t == FC_POST)
        {
            rc_p_ret    = 0;                    // FC.RETURN-10US: from the first posted TLP
            rc_p_ret_ok = hdr != FC_INFINITE_CREDITS;
        }
        ep_init1_hdr[t]   = ep_lim_hdr[t]  = hdr;
        ep_init1_data[t]  = ep_lim_data[t] = data;
        return;
    }

    if (kind == 3)
    {
        Check(R_FC_SAME, ep_init1_valid[t] && hdr == ep_init1_hdr[t] && data == ep_init1_data[t],
              "InitFC2 type %d: %u/%u, InitFC1 %u/%u", t, hdr, data, ep_init1_hdr[t], ep_init1_data[t]);
        ep_init2_seen = true;
    }
    else
    {
        // UpdateFC: 0 stays 0 for an infinite type; a finite limit only moves on
        bool hdr_inf  = ep_init1_hdr[t] == FC_INFINITE_CREDITS;
        bool data_inf = ep_init1_data[t] == FC_INFINITE_CREDITS;
        Check(R_FC_INF, (!hdr_inf || hdr == 0) && (!data_inf || data == 0),
              "UpdateFC type %d %u/%u, InitFC %u/%u", t, hdr, data, ep_init1_hdr[t], ep_init1_data[t]);
        Check(R_FC_FWD, (hdr_inf || NotBehind(hdr, ep_lim_hdr[t], 256)) && (data_inf || NotBehind(data, ep_lim_data[t], 4096)),
              "UpdateFC type %d %u/%u after %u/%u", t, hdr, data, ep_lim_hdr[t], ep_lim_data[t]);
        // Not after a Receiver Overflow or a Malformed TLP: the RC counted TLPs
        // the endpoint did not, so the credits are not defined then
        Check(R_FC_RANGE, ((fc_return_off && t == FC_POST) || fc_mal_off) || ((hdr_inf || ((hdr - rc_cons_hdr[t]) & 0xff) <= 127) &&
                                            (data_inf || ((data - rc_cons_data[t]) & 0xfff) <= 2047)),
              "UpdateFC type %d %u/%u, the RC consumed %u/%u", t, hdr, data, rc_cons_hdr[t] & 0xff, rc_cons_data[t] & 0xfff);
        // FC.OVER: no more available than advertised (the field widths wrap)
        Check(R_FC_OVER, ((fc_return_off && t == FC_POST) || fc_mal_off) ||
                         ((hdr_inf || ((hdr - rc_cons_hdr[t]) & 0xff) <= ep_init1_hdr[t]) &&
                          (data_inf || ((data - rc_cons_data[t]) & 0xfff) <= ep_init1_data[t])),
              "UpdateFC type %d %u/%u, the RC consumed %u/%u: %u/%u available, InitFC %u/%u", t, hdr, data,
              rc_cons_hdr[t] & 0xff, rc_cons_data[t] & 0xfff, (hdr - rc_cons_hdr[t]) & 0xff, (data - rc_cons_data[t]) & 0xfff,
              ep_init1_hdr[t], ep_init1_data[t]);
        // FC.RETURN-10US. Probe: each posted TLP's header credit, from the TLP
        // to the UpdateFC-P that returns it. Rule: with the RC out of posted
        // header credits, one comes back within 10 us of the TLP that used the last.
        bool p_ok = t == FC_POST && !hdr_inf && !noise_on && !fc_return_off && !fc_mal_off;
        if (p_ok && rc_p_ret_ok)
        {
            uint32_t ret = (hdr - ep_init1_hdr[t]) & 0xff;      // the RC's TLPs whose credit is back
            for (uint32_t k = rc_p_ret; k != ret && ((rc_cons_hdr[t] - k) & 0xff) != 0 && ((rc_cons_hdr[t] - k) & 0xff) < 128; k = (k + 1) & 0xff)
            {
                pr_p_cred.add(L0Now() - rc_p_sent_ns[(k + 1) & 0xff]);
                rc_p_ret = (k + 1) & 0xff;
            }
        }
        else if (t == FC_POST && !hdr_inf)
        {
            rc_p_ret = (hdr - ep_init1_hdr[t]) & 0xff;      // not measured: in step again
        }
        if (t == FC_POST && !hdr_inf && rc_p_block_ns && hdr != ep_lim_hdr[t])
        {
            uint64_t w = L0Now() - rc_p_block_ns;
            if (p_ok)
            {
                pr_p_ret.add(w);
                FcSlow(w);
            }
            rc_p_block_ns = 0;                  // back, measured or not (line noise)
        }
        else if (t == FC_POST && !hdr_inf && rc_p_block_ns && p_ok && L0Now() - rc_p_block_ns > CHK_SLOW_MAX_NS)
        {
            Check(R_FC_RET_10US, false, "no posted header credit back %llu ns after the RC used its last: over 1 ms, a leak",
                  (unsigned long long)(L0Now() - rc_p_block_ns));
            rc_p_block_ns = 0;                  // judged once
        }
        if (!hdr_inf)
        {
            ep_lim_hdr[t] = hdr;
        }
        if (!data_inf)
        {
            ep_lim_data[t] = data;
        }
        BdCredits();
    }

    // Period: since the last InitFC2 or UpdateFC of the type
    bool finite = ep_init1_hdr[t] != FC_INFINITE_CREDITS || ep_init1_data[t] != FC_INFINITE_CREDITS;
    if (finite && ep_fc_last_ns[t])
    {
        uint64_t gap = L0Now() - ep_fc_last_ns[t];
        Check(R_FC_PERIOD, gap <= CHK_UPDATEFC_NS, "UpdateFC type %d %llu ns after the last", t, (unsigned long long)gap);
        pr_fc.add(gap);
    }
    ep_fc_last_ns[t] = L0Now();
}

// Counts the line's bits since the last call, at the link's rate and width
static void BerTick(void)
{
    uint64_t now = L0Now();
    if (ber_last && now > ber_last && GetLinkSpeed(chk_node))
    {
        ber_bits += (double)(now - ber_last) * 2.5 * GetLinkSpeed(chk_node) * ChkWidth();
    }
    ber_last   = now;
    ber_noise |= noise_on;
}

static void RxDllp(const PktData_t *d)
{
    BerTick();
    const char *bad = Framing(d, false);
    Check(R_FRAMING, !bad, "DLLP: %s", bad ? bad : "");
    if (bad)
    {
        return;
    }

    std::vector<PktData_t> c = Copy(d);
    CalcDllpCrc(c.data());
    bool crc_ok = c[5] == d[5] && c[6] == d[6];
    Check(R_DLLP_CRC, crc_ok, "DLLP type 0x%02x, CRC %02x%02x, expected %02x%02x", d[1] & 0xff, d[5] & 0xff, d[6] & 0xff,
          c[5] & 0xff, c[6] & 0xff);
    if (!crc_ok)
    {
        return;
    }

    int  type    = d[1] & 0xff;
    bool fc      = (type & 0x40) || (type & 0x80);
    int  base    = fc ? (type & 0xf8) : type;
    bool defined = base == DL_ACK || base == DL_NAK || base == DL_VENDOR ||
                   base == 0x20 || base == 0x21 || base == 0x23 || base == 0x24 ||   // PM; 22h is reserved
                   base == DL_INITFC1_P || base == DL_INITFC1_NP || base == DL_INITFC1_CPL ||
                   base == DL_INITFC2_P || base == DL_INITFC2_NP || base == DL_INITFC2_CPL ||
                   base == DL_UPDATEFC_P || base == DL_UPDATEFC_NP || base == DL_UPDATEFC_CPL;
    Check(R_DLLP_TYPE, defined && (!fc || (type & DL_VC_BITS) == 0), "DLLP type 0x%02x", type);

    // Reserved: Ack/Nak byte 1 and the top of byte 2; FC bits 7:6 of byte 1,
    // 5:4 of byte 2; PM bytes 1-3
    uint32_t rsvd = (base == DL_ACK || base == DL_NAK)                ? ((d[2] & 0xff) | (d[3] & 0xf0))
                  : fc                                                ? ((d[2] & 0xc0) | (d[3] & 0x30))
                  : (base == 0x20 || base == 0x21 || base == 0x23 || base == 0x24) ? ((d[2] | d[3] | d[4]) & 0xff)
                  : 0;
    Check(R_DLLP_RSVD, rsvd == 0, "DLLP type 0x%02x: bytes 1-3 %02x %02x %02x", type, d[2] & 0xff, d[3] & 0xff, d[4] & 0xff);

    if (base == DL_ACK || base == DL_NAK)
    {
        RxAckNak(base == DL_NAK, ((d[3] & 0xf) << 8) | (d[4] & 0xff));
    }
    else if (fc && defined && (type & DL_VC_BITS) == 0)
    {
        RxFc(base, d);
    }
    else if (type == DL_PM_ENTER_L1 || type == DL_PM_ENTER_L23)
    {
        RxPmEnter(type == DL_PM_ENTER_L23);
    }
    else if (type == DL_PM_REQ_L1)
    {
        Check(R_PM_L1_ENTRY, false, "PM_Active_State_Request_L1: ASPM L1 is not enabled (5.4.1.2)");
    }
}

// ---- Transaction Layer ----------------------------------------------------

// TLP header byte 'k' (byte 0: Fmt/Type)
static uint32_t H(const PktData_t *d, const int k)
{
    return d[TLP_TYPE_BYTE_OFFSET + k] & 0xff;
}

// Byte Enable helpers: the lowest enabled byte, and the bytes a read asks
// for (2.2.9, its rules for Byte Count)
static int BeLow(const uint32_t be)
{
    int n = 0;
    while (n < 4 && !((be >> n) & 1))
    {
        n++;
    }
    return n;
}

static int BeHigh(const uint32_t be)
{
    int n = 3;
    while (n >= 0 && !((be >> n) & 1))
    {
        n--;
    }
    return n;
}

static uint32_t ReadBytes(const uint32_t len, const uint32_t fbe, const uint32_t lbe)
{
    if (len == 1)
    {
        return fbe ? BeHigh(fbe) - BeLow(fbe) + 1 : 1;
    }
    return len * 4 - BeLow(fbe) - (3 - BeHigh(lbe));
}

// An RC memory write: into the shadow, and into the reads still waiting that
// it overlaps (a posted write may pass a read, 2.4)
static void TxMemWrite(const PktData_t *d)
{
    uint64_t         base = GET_TLP_ADDRESS(d) & ~3ull;
    uint32_t         len  = Len(d), fbe = GET_TLP_FBE(d), lbe = GET_TLP_LBE(d);
    const PktData_t *p    = GET_TLP_PAYLOAD_PTR(d);
    bool             pois = (H(d, 2) & 0x40) || (rc_fault_arm & CHK_FAULT_OVERFLOW);   // may be dropped

    for (uint32_t i = 0; i < len * 4; i++)
    {
        uint32_t be = (i < 4) ? fbe : (len > 1 && i >= (len - 1) * 4) ? lbe : 0xf;
        if (!((be >> (i & 3)) & 1))
        {
            continue;
        }
        uint64_t a = base + i;
        bool     vol = false;
        for (const auto &v : volatiles)
        {
            vol |= a >= v.first && a < v.first + v.second;
        }
        if (vol)
        {
            continue;                           // ChkVolatile(): the endpoint's own register
        }
        nowrite.erase(a);                       // written again: a dropped write's byte no longer shows
        if (pois)
        {
            maybe[a].push_back(p[i] & 0xff);
        }
        else
        {
            mem[a] = p[i] & 0xff;
            maybe.erase(a);
        }
        for (Req &r : req)
        {
            if (r.live && r.kind == REQ_MEM_RD && a >= r.next && a < r.start + r.exp.size())
            {
                r.alt[a - r.start].push_back(p[i] & 0xff);
            }
        }
    }
}

// An RC request: a non-posted one waits for its Completions
static void TxRequest(const PktData_t *d)
{
    uint32_t type = H(d, 0) & 0x1f;
    bool     wr   = H(d, 0) & TL_TYPE_WRITE;
    int      kind;

    // A poisoned request (CFG.ERR-STATUS) sets Detected Parity Error, always.
    // A posted one logs Poisoned TLP Received. A non-posted one is an
    // Unsupported Request here, and UR takes precedence (6.2).
    if (H(d, 2) & 0x40)
    {
        poison_status = true;
        poison_np    |= !((type == 0x00 && wr) || (type & 0x18) == 0x10);
        poison_dev   |= (type == 0x00 && wr) || (type & 0x18) == 0x10;
        if (((type == 0x00 && wr) || (type & 0x18) == 0x10) && !EpRber())
        {
            ErrExpect(EM_NF, Now());            // not Advisory without RBER
        }
    }

    // The RC's Messages the endpoint must act on (TL.PME-ACK, CFG.SLOT-PWR); a
    // poisoned one is dropped
    if ((type & 0x18) == 0x10 && !(H(d, 2) & 0x40))
    {
        if (H(d, 7) == MSG_PME_OFF)
        {
            pme_pend = true;
            pme_due  = Now() + CHK_PME_ACK_NS;
        }
        else if (H(d, 7) == MSG_SET_PWR_LIMIT && wr && Len(d) == 1)
        {
            const PktData_t *p = GET_TLP_PAYLOAD_PTR(d);
            sspl_val           = p[0] | ((p[1] & 3) << 8);
            sspl_sent          = true;
        }
    }

    if (type == 0x00 && !wr)
    {
        kind = REQ_MEM_RD;
    }
    else if (type == 0x01)
    {
        kind = REQ_MEM_RDLK;
    }
    else if (type == 0x02 || type == 0x04 || type == 0x05)
    {
        kind = wr ? REQ_IO_CFG_WR : REQ_IO_CFG_RD;
    }
    else if (type >= 0x0c && type <= 0x0e)
    {
        kind = REQ_IO_CFG_RD;                   // an AtomicOp: non-posted, its Completion a read's (sent only as a UR)
    }
    else
    {
        if (type == 0x00 && wr)
        {
            TxMemWrite(d);
        }
        return;                                 // posted
    }

    if (mal_tag == H(d, 6))
    {
        mal_tag = -1;                           // the tag in use again
    }
    Req &r    = req[H(d, 6)];
    Check(R_CPL_ALL, !r.live, "tag %u reused while its request is outstanding: that one never completed", H(d, 6));
    req_gen[H(d, 6)]++;
    r.live      = true;
    r.expect_ur = ur_next[H(d, 6)] != 0;
    r.ur_rule   = ur_next[H(d, 6)] ? ur_next[H(d, 6)] - 1 : R_UR;
    ur_next[H(d, 6)] = 0;
    r.kind    = kind;
    r.sent_l0   = L0Now();
    r.sent_wall = Now();
    r.lat_open  = kind == REQ_MEM_RD;
    r.cfg     = type == 0x04 || type == 0x05;
    r.rid     = (H(d, 4) << 8) | H(d, 5);
    r.tc      = (H(d, 1) >> 4) & 7;
    r.attr    = (H(d, 2) >> 4) & 3;
    if (kind == REQ_IO_CFG_WR && type == 0x04 && !(H(d, 9) & 7) && (((H(d, 10) & 0xf) << 6) | (H(d, 11) >> 2)) == 1 &&
        (H(d, 12) & 4))
    {
        ep_bme = true;                          // the endpoint may act on it before its Completion
    }
    r.fn      = r.cfg ? H(d, 9) & 7 : 0;
    r.dev     = r.cfg ? H(d, 9) >> 3 : 0;
    r.cfg0    = type == 0x04 && r.fn == 0;
    req_stale[H(d, 6)] = false;                 // DL.DOWN: the tag in use again
    r.reg     = ((H(d, 10) & 0xf) << 6) | (H(d, 11) >> 2);
    r.be      = GET_TLP_FBE(d);
    r.wdata   = (r.cfg && wr) ? ((d[TLP_DATA_OFFSET32] & 0xff) | ((d[TLP_DATA_OFFSET32 + 1] & 0xff) << 8) |
                                 ((d[TLP_DATA_OFFSET32 + 2] & 0xff) << 16) | ((uint32_t)(d[TLP_DATA_OFFSET32 + 3] & 0xff) << 24))
                              : 0;
    if (r.cfg0 && wr)
    {
        int pcd = PcieCapDw();
        int kr  = r.reg;
        if ((kr == 1 && (r.be & 2)) || (pcd >= 0 && kr == pcd + 2 && (r.be & 1)))
        {
            err_en_may  |= ErrEnBits(kr, r.wdata);
            err_en_sure &= ~ErrEnMask(kr) | ErrEnBits(kr, r.wdata);
            for (int em = 0; em < EM_NUM; em++)
            {
                err_pend[em] &= ErrMsgOn(em, err_en_sure);   // the endpoint may now send none
            }
        }
        if (pcd >= 0 && kr == pcd + 2 && (r.be & 2) && ((r.wdata >> 8) & 1))
        {
            ext_tag_en = true;                  // TL.REQ-TAG: the endpoint may use it before the Completion
        }
        if (pcd >= 0 && kr == pcd + 2)
        {
            ro_en |= (r.be & 1) && ((r.wdata >> 4) & 1);    // TL.REQ-ATTR: likewise
            ns_en |= (r.be & 2) && ((r.wdata >> 11) & 1);
        }
    }
    r.cap_bus = (type == 0x04 && wr) ? (int)H(d, 8) : -1;
    r.cap_dev = (type == 0x04 && wr) ? (int)(H(d, 9) >> 3) : -1;
    if (kind == REQ_MEM_RD || kind == REQ_MEM_RDLK)
    {
        uint32_t fbe = GET_TLP_FBE(d);
        r.remaining  = ReadBytes(Len(d), fbe, GET_TLP_LBE(d));
        r.addr       = (H(d, TLP_HDR_4DW(d) ? 15 : 11) & 0xfc) | (fbe ? BeLow(fbe) : 0);
        r.start      = (GET_TLP_ADDRESS(d) & ~3ull) + (fbe ? BeLow(fbe) : 0);
        r.next       = r.start;
        r.exp.assign(r.remaining, -1);
        r.alt.assign(r.remaining, {});
        uint32_t len  = Len(d), lbe = GET_TLP_LBE(d);
        uint64_t dw0  = GET_TLP_ADDRESS(d) & ~3ull;
        for (uint32_t i = 0; i < r.remaining; i++)
        {
            uint64_t a  = r.start + i;
            uint32_t dw = (a - dw0) / 4;
            uint32_t be = (dw == 0) ? fbe : (dw == len - 1) ? lbe : 0xf;
            auto     m  = mem.find(a);
            if (((be >> (a & 3)) & 1) && m != mem.end())
            {
                r.exp[i] = m->second;
                auto q   = maybe.find(a);
                if (q != maybe.end())
                {
                    r.alt[i] = q->second;
                }
            }
        }
    }
}

// Every new endpoint TLP: its header, and for requests the request rules.
// 'symbols' is its length to END (after the LCRC), 'lcrc_at' where the header
// says the LCRC starts
static void RxEpWrite(const PktData_t *d, const uint64_t addr, const uint32_t len);

static void RxTlpHeader(const PktData_t *d, const uint32_t symbols, const uint32_t lcrc_at)
{
    ErrMsgDue(Now());
    TxnDue(Now());
    uint32_t fmt  = H(d, 0) >> 5;
    uint32_t type = H(d, 0) & 0x1f;
    bool     data = fmt & 2;
    bool     msg  = (type & 0x18) == 0x10;
    uint32_t len  = Len(d);

    // Fmt/Type. No TLP Prefix (Fmt 4). Message routing 011 is the RC's
    // broadcast; 110 and 111 are reserved. An endpoint originates no MRdLk
    // (6.5) and no Configuration Request (7.3).
    int  pcap    = PcieCapDw();
    bool legacy  = pcap >= 0 && cfg_seen[pcap] && ((cfg_first[pcap] >> 20) & 0xf) == 1;   // a Legacy Endpoint may (1.3.2.1)
    bool defined = (type == 0x00 && fmt <= 3) || (type == 0x02 && legacy && (fmt == 0 || fmt == 2)) ||
                   ((type == 0x0a || type == 0x0b) &&
                    (fmt == 0 || fmt == 2)) ||
                   (msg && (fmt == 1 || fmt == 3) && (type & 7) != 3 && (type & 7) < 6);
    Check(R_FMT_TYPE, defined, "Fmt %u Type 0x%02x", fmt, type);

    Check(R_RSVD, (H(d, 1) & 0x8f) == 0 && (H(d, 2) & 0x0c) == 0,
          "Fmt/Type 0x%02x: DW0 bytes 1-2 0x%02x%02x (reserved, IDO, TH, AT)", H(d, 0), H(d, 1), H(d, 2));

    Check(R_LENGTH, symbols == lcrc_at + 5 && (!data || len * 4 <= chk_mps) &&
                    !((type == 0x00 || type == 0x01) && !data && len * 4 > chk_mrrs),
          "Fmt/Type 0x%02x, Length %u DW, %u symbols to END (header: %u); MPS %d, MRRS %u", H(d, 0), (data || type <= 1) ? len : 0,
          symbols, lcrc_at + 5, chk_mps, chk_mrrs);

    // TL.MPS-SUPPORTED: never over Max_Payload_Size Supported, whatever Device Control says
    if (data && pcap >= 0 && cfg_seen[pcap + 1])
    {
        uint32_t sup = 128u << (cfg_first[pcap + 1] & 7);
        Check(R_MPS_SUP, len * 4 <= sup, "Fmt/Type 0x%02x, Length %u DW, Max_Payload_Size Supported %u bytes", H(d, 0), len, sup);
    }

    Check(R_ECRC, !TLP_HAS_DIGEST(d), "Fmt/Type 0x%02x with TD 1", H(d, 0));
    Check(R_POISON, !(H(d, 2) & 0x40) || data, "Fmt/Type 0x%02x poisoned (EP 1) without data", H(d, 0));

    if (type == 0x0a || type == 0x0b)
    {
        return;                                 // a Completion: RxCpl()
    }

    // The endpoint's own request: memory and I/O only with Bus Master Enable;
    // its Messages (the error Messages) do not count as its DMA's requests
    ep_reqs += !msg;
    ep_np += (type <= 0x02 && !(H(d, 0) & TL_TYPE_WRITE)) || type == 0x02;
    if (type <= 0x02)
    {
        Check(R_REQ_BME, ep_bme, "Fmt/Type 0x%02x: Bus Master Enable 0", H(d, 0));
    }
    uint32_t rid = (H(d, 4) << 8) | H(d, 5);
    if (ep_bus >= 0)
    {
        Check(R_REQ_ID, rid == (uint32_t)((ep_bus << 8) | (ep_dev << 3)),
              "Fmt/Type 0x%02x, Requester ID 0x%04x, captured %02x:%02x.0", H(d, 0), rid, ep_bus, ep_dev);
    }

    // TL.REQ-ATTR: Relaxed Ordering and No Snoop only when enabled (7.8.4); 0
    // on MSIs (6.1.4), Messages (but where permitted: Vendor_Defined) and I/O
    // Requests (2.2.6.4, 2.2.6.5). A Requester's choice where enabled
    uint32_t tc   = (H(d, 1) >> 4) & 7;
    uint32_t ro   = (H(d, 2) >> 5) & 1, ns = (H(d, 2) >> 4) & 1;
    bool     vdm  = msg && (H(d, 7) == 0x7e || H(d, 7) == 0x7f);
    bool     msiw = type == 0x00 && data && msi_addr_set && GET_TLP_ADDRESS(d) == msi_addr;
    bool     late = attr_off_ns && Now() < attr_off_ns + CHK_ATTR_GRACE_NS;
    if ((msg && !vdm) || msiw || type == 0x02)
    {
        Check(R_REQ_ATTR, !ro && !ns, "%s (Fmt/Type 0x%02x) with Relaxed Ordering %u, No Snoop %u: both 0",
              msiw ? "an MSI" : msg ? "a Message" : "an I/O Request", H(d, 0), ro, ns);
    }
    else
    {
        Check(R_REQ_ATTR, (!ro || ro_en || late) && (!ns || ns_en || late), "Fmt/Type 0x%02x with Relaxed Ordering %u, "
              "No Snoop %u; Device Control Enable Relaxed Ordering %u, Enable No Snoop %u", H(d, 0), ro, ns, ro_en, ns_en);
    }

    // TL.REQ-TC: without a VC or MFVC Capability, requests on TC0 only (2.5);
    // I/O Requests (2.2.6.6) and Messages but Vendor_Defined (2.2.8) on TC0
    // always. Not judged until the extended capability chain was read
    int vc = VcCap();
    if ((msg && !vdm) || type == 0x02 || vc == 0)
    {
        Check(R_REQ_TC, tc == 0, "Fmt/Type 0x%02x%s on TC %u: %s", H(d, 0), msiw ? " (an MSI)" : "", tc,
              (msg && !vdm) ? "a Message of this code on TC0 only (2.2.8)" : (type == 0x02) ? "an I/O Request on TC0 only (2.2.6.6)" :
              "no VC Capability, so TC0 only");
    }

    // TL.REQ-TAG: a non-posted request (a read, an I/O request, an AtomicOp)
    // takes a tag none of its outstanding requests has (2.2.6.2); the upper 3
    // bits 0 without Extended Tag Field Enable. TL.CPL-TO: one the RC dropped,
    // sent again (Advisory, 6.2.3.2.4.4), is a sign of its Completion Timeout
    if ((type <= 0x01 && !data) || type == 0x02 || (type >= 0x0c && type <= 0x0e))
    {
        uint32_t tag  = H(d, 6);
        uint64_t addr = (type == 0x02) ? GET_TLP_ADDRESS(d) & 0xffffffffull : GET_TLP_ADDRESS(d);
        EpReq   &e    = ep_req[tag];
        if (e.live && e.lost && Now() >= e.sent + CHK_CTO_MIN_NS)
        {
            e.live    = false;                  // its Completion Timeout may have run out
            cto_cause = true;                   // TL.CTO-SENT
        }
        Check(R_REQ_TAG, tag < 32 || ext_tag_en, "Fmt/Type 0x%02x, Tag %u with Extended Tag Field Enable 0: 0-31 only",
              H(d, 0), tag);
        Check(R_REQ_TAG, !e.live, "Fmt/Type 0x%02x, Tag %u, its request of %.3f us (to 0x%llx) still outstanding", H(d, 0), tag,
              e.sent / 1000.0, (unsigned long long)e.addr);
        // CFG.DEV-CAP: an 8-bit Tag only with Extended Tag Field Supported, a
        // Phantom Function only with Phantom Functions Supported (2.2.6.2, 7.8.3)
        if (pcap >= 0 && cfg_seen[pcap + 1])
        {
            uint32_t dcap = cfg_first[pcap + 1];
            Check(R_CFG_DEV_CAP, (tag < 32 || ((dcap >> 5) & 1)) && (!(rid & 7) || ((dcap >> 3) & 3)),
                  "Fmt/Type 0x%02x, Tag %u, Requester ID 0x%04x; Device Capabilities 0x%08x: Extended Tag Field Supported %u, "
                  "Phantom Functions Supported %u", H(d, 0), tag, rid, dcap, (dcap >> 5) & 1, (dcap >> 3) & 3);
        }
        txn_owed = 0;                           // CFG.TXN-PENDING: a request on its way when the bit read 1
        if (cto_arm && cto_n && !cto_seen && addr == cto_addr)
        {
            cto_retry = true;
            CtoSeen("the request sent again");
        }
        e = {true, false, Now(), addr};
    }

    if (msg)
    {
        intx_seen |= (H(d, 7) & 0xf8) == 0x20;  // Assert_INTx, Deassert_INTx (2.2.8.1): the Function interrupts
        if (H(d, 7) == MSG_PME_TO_ACK && !pme_pend && mal_pme)
        {
            Check(R_MALFORMED, false, "PME_TO_Ack for a PME_Turn_Off on TC 1-7, which is Malformed (2.2.8.2): taken");
            mal_pme = false;
            ErrMsgSeen(H(d, 7));
            return;
        }
        if (H(d, 7) == MSG_PME_TO_ACK)
        {
            pme_acked = true;                   // PM.L23: L2/L3 Ready next
            Check(R_PME_ACK, pme_pend, "PME_TO_Ack with no PME_Turn_Off before it");
            Check(R_PME_ACK, H(d, 0) == (TL_MSG | MSG_ROUTE_GATHER), "PME_TO_Ack with Fmt/Type 0x%02x, 0x%02x expected",
                  H(d, 0), TL_MSG | MSG_ROUTE_GATHER);
            pme_pend = false;
        }
        ErrMsgSeen(H(d, 7));                    // byte 7 is the Message Code
        return;
    }

    uint32_t fbe = GET_TLP_FBE(d), lbe = GET_TLP_LBE(d);
    bool     be_ok;
    if (type != 0x00 && type != 0x01)
    {
        be_ok = len == 1 && lbe == 0;           // IO, Cfg: one DW
    }
    else if (len == 1)
    {
        be_ok = lbe == 0;
    }
    else
    {
        // Contiguous, except a 2 DW request in one aligned QW
        bool contig = (fbe == 0xf || fbe == 0xe || fbe == 0xc || fbe == 0x8) &&
                      (lbe == 0xf || lbe == 0x7 || lbe == 0x3 || lbe == 0x1);
        be_ok = fbe && lbe && (contig || (len == 2 && !(GET_TLP_ADDRESS(d) & 4)));
    }
    Check(R_REQ_BE, be_ok, "Fmt/Type 0x%02x, Length %u DW, First/Last DW BE 0x%x/0x%x", H(d, 0), len, fbe, lbe);

    if (type == 0x00 || type == 0x01)
    {
        uint64_t addr = GET_TLP_ADDRESS(d);
        Check(R_REQ_ADDR, !(H(d, TLP_HDR_4DW(d) ? 15 : 11) & 3) && (!TLP_HDR_4DW(d) || addr >> 32),
              "Fmt/Type 0x%02x, address 0x%llx", H(d, 0), (unsigned long long)addr);
        Check(R_REQ_4KB, (addr & 0xffc) + len * 4 <= 4096, "Fmt/Type 0x%02x, address 0x%llx, Length %u DW", H(d, 0),
              (unsigned long long)addr, len);
        if (type == 0x00 && data)
        {
            RxEpWrite(d, addr, len);
        }
    }
}

// An MWr from the endpoint: the tester's marker (Msi()), or an MSI: a write
// to the programmed Message Address (6.1.4)
static void RxEpWrite(const PktData_t *d, const uint64_t addr, const uint32_t len)
{
    int hdr = TLP_HDR_4DW(d) ? 16 : 12;
    if (msi_mark_on && addr == msi_mark_addr)
    {
        msi_mark_n++;
    }
    // TL.MSI-64: with a Message Upper Address, the whole address (6.1.4, 2.2.4.1)
    if (msi_addr_set && (msi_addr >> 32) && addr != msi_addr && (uint32_t)addr == (uint32_t)msi_addr)
    {
        Check(R_MSI_64, false, "an MSI to 0x%llx, the Message Address 0x%llx: its upper 32 bits dropped", (unsigned long long)addr,
              (unsigned long long)msi_addr);
    }
    if (!msi_addr_set || addr != msi_addr)
    {
        return;
    }
    if (msi_addr >> 32)
    {
        Check(R_MSI_64, TLP_HDR_4DW(d), "an MSI to 0x%llx with a 3 DW header", (unsigned long long)addr);
    }
    msi_seen++;
    msi_bme0 += !ep_bme;
    uint32_t got = H(d, hdr) | (H(d, hdr + 1) << 8) | (H(d, hdr + 2) << 16) | (H(d, hdr + 3) << 24);
    uint32_t vec = (1u << msi_mme) - 1;          // the low bits the endpoint may change (Multiple Message Enable)
    Check(R_TL_MSI, msi_en, "an MSI to 0x%llx with MSI Enable 0", (unsigned long long)addr);
    Check(R_TL_MSI, len == 1 && GET_TLP_FBE(d) == 0xf && GET_TLP_LBE(d) == 0,
          "MSI: Length %u DW, First/Last DW BE 0x%x/0x%x", len, GET_TLP_FBE(d), GET_TLP_LBE(d));
    Check(R_TL_MSI, (got & ~vec) == (msi_data & ~vec), "MSI data 0x%08x, Message Data 0x%04x (Multiple Message Enable %u)",
          got, msi_data, msi_mme);
    Check(R_TL_MSI, TLP_HDR_4DW(d) == ((msi_addr >> 32) != 0), "MSI to 0x%llx with a %d DW header",
          (unsigned long long)addr, hdr / 4);
    if (msi_mark_on)
    {
        msi_mark_msis++;
        Check(R_TL_MSI, msi_mark_n >= msi_mark_msis, "MSI %u before the endpoint's write of its marker to 0x%08x "
              "(%u marker(s) seen)", msi_mark_msis, msi_mark_addr, msi_mark_n);
    }
}

// ---- Configuration space --------------------------------------------------

// The PCIe Capability's first DW, from the chain as first read; -1 if not
// (yet) found
static int PcieCapDw(void)
{
    if (!cfg_seen[0x0d])
    {
        return -1;
    }
    uint32_t ptr = cfg_first[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40 && cfg_seen[ptr / 4]; n++)
    {
        if ((cfg_first[ptr / 4] & 0xff) == 0x10)
        {
            return ptr / 4;
        }
        ptr = (cfg_first[ptr / 4] >> 8) & 0xfc;
    }
    return -1;
}

// The MSI Capability's first DW, likewise; -1 if none (an endpoint that
// generates no interrupts needs none, 6.1.4)
static int MsiCapDw(void)
{
    if (!cfg_seen[0x0d])
    {
        return -1;
    }
    uint32_t ptr = cfg_first[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40 && cfg_seen[ptr / 4]; n++)
    {
        if ((cfg_first[ptr / 4] & 0xff) == 0x05)
        {
            return ptr / 4;
        }
        ptr = (cfg_first[ptr / 4] >> 8) & 0xfc;
    }
    return -1;
}

// The PM Capability's first DW, likewise; -1 if none
static int PmCapDw(void)
{
    if (!cfg_seen[0x0d])
    {
        return -1;
    }
    uint32_t ptr = cfg_first[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40 && cfg_seen[ptr / 4]; n++)
    {
        if ((cfg_first[ptr / 4] & 0xff) == 0x01)
        {
            return ptr / 4;
        }
        ptr = (cfg_first[ptr / 4] >> 8) & 0xfc;
    }
    return -1;
}

// A VC or MFVC Capability (7.11, 7.12) in the extended capability chain: 1, 0
// if none, -1 until the chain was read
static int VcCap(void)
{
    uint32_t off = 0x100;
    for (int n = 0; n < 64; n++)
    {
        if (!cfg_seen[off / 4])
        {
            return -1;
        }
        uint32_t h = cfg_first[off / 4], next = h >> 20;
        if ((h & 0xffff) == 0x0002 || (h & 0xffff) == 0x0009)
        {
            return 1;
        }
        if (!next || next < 0x100 || (next & 3))
        {
            return 0;
        }
        off = next;
    }
    return 0;
}

// AER's first DW in the extended capability chain; -1 if none or not read yet
static int AerCapDw(void)
{
    uint32_t off = 0x100;
    for (int n = 0; n < 64 && cfg_seen[off / 4]; n++)
    {
        uint32_t h = cfg_first[off / 4], next = h >> 20;
        if ((h & 0xffff) == 0x0001)
        {
            return off / 4;
        }
        if (!next || next < 0x100 || (next & 3))
        {
            return -1;
        }
        off = next;
    }
    return -1;
}

// TL.CTO-SENT on a read of AER's Uncorrectable Error Status (AER + 4h):
// Completion Timeout Status (bit 14) newly set must have a cause, a request
// of the endpoint's transmitted and not completed for 50 us (2.8: the timer
// starts when the Request is transmitted). A read dropped before the link,
// or one completed in time, is none
static void CtoSent(const int k, const uint32_t v)
{
    const int a = AerCapDw();
    if (a < 0 || k != a + 1)
    {
        return;
    }
    const bool set = (v >> 14) & 1;
    if (set && !cto_sts_set)
    {
        int waited = -1;
        for (int t = 0; t < 256 && waited < 0; t++)
        {
            waited = CtoWaited(ep_req[t]) ? t : -1;
        }
        VPrint("===> Checker: AER Completion Timeout Status set: %s\n", cto_cause ? "a request of the endpoint's timed out before" :
               waited >= 0 ? "a request of the endpoint's waits over 50 us" : "no request of the endpoint's waited 50 us on the link");
        Check(R_CTO_SENT, cto_cause || waited >= 0, "Uncorrectable Error Status 0x%08x: Completion Timeout set, but no "
              "non-posted request of the endpoint's was on the link 50 us without its Completion: the timer starts when the "
              "Request is transmitted (2.8); a read it never sent (dropped at Bus Master Enable 0?) cannot time out", v);
    }
    else
    {
        Check(R_CTO_SENT, true, "");            // no new Completion Timeout
    }
    cto_sts_set = set;
    cto_cause   = cto_cause && set;
}

// CFG.TXN-PENDING: Transactions Pending read 1 with none of the endpoint's
// requests outstanding, and none of its own on the way since
static void TxnDue(const uint64_t now)
{
    if (txn_owed && now > txn_owed)
    {
        Check(R_CFG_TXN_PEND, false, "Device Status 0x%04x: Transactions Pending set, and no non-posted request of the endpoint's "
              "outstanding (the last ended %.3f us before the read) nor sent within %u us after it", txn_owed_v >> 16,
              txn_owed_gap / 1000.0, CHK_TXN_GRACE_NS / 1000);
        txn_owed = 0;
    }
}

// A PM_Enter_L1 or PM_Enter_L23 from the endpoint (PM.L1-ENTRY, PM.L23,
// PM.L1-SEQ): the first of a handshake only in D3hot, or after its PME_TO_Ack,
// with all its TLPs Acked and the PMCSR write completed; then again and again,
// at most CHK_PM_GAP_SYM apart, until the RC's PM_Request_Ack
static void RxPmEnter(const bool l23)
{
    if (!pm_hs_open)
    {
        if (l23)
        {
            Check(R_PM_L23, pme_acked, "PM_Enter_L23 with no PME_TO_Ack before it");
        }
        else
        {
            Check(R_PM_L1_ENTRY, pm_dstate != 0, "PM_Enter_L1 in D0: no ASPM L1, so only a D-state may ask for it");
        }
        int  pm   = PmCapDw();
        bool open = false;
        for (const Req &r : req)
        {
            open |= r.live && r.cfg0 && r.kind == REQ_IO_CFG_WR && pm >= 0 && (int)r.reg == pm + 1;
        }
        bool acked = ep_acked == ((ep_next_seq - 1) & 0xfff);
        Check(R_PM_SEQ, acked && !open && (!l23 || pme_acked), "the first PM_Enter_%s with %s", l23 ? "L23" : "L1",
              open ? "the RC's PMCSR write not yet completed" : !acked ? "its TLPs not all Acked" : "its PME_TO_Ack not sent");
        pm_hs_open = true;
        pm_hs_l23  = l23;
        pm_rc_ack  = false;
    }
    else if (!pm_rc_ack)
    {
        uint64_t gap = (Now() - pm_last_ns) / ((GetLinkSpeed(chk_node) == 2) ? 2 : 4);
        Check(R_PM_SEQ, gap <= CHK_PM_GAP_SYM, "PM_Enter_%s again %llu Symbol Times after the last, at most %d", l23 ? "L23" : "L1",
              (unsigned long long)gap, CHK_PM_GAP_SYM);
    }
    pm_last_ns = Now();
}

// Read-only bits per DW (7.5.1, 7.8):
//   whole DWs: the IDs, Class Code, Subsystem IDs, Capabilities Pointer
//   Command/Status: reserved bits, Capabilities List, 66 MHz, Fast Back-to-Back, DEVSEL
//   Latency Timer and Header Type
//   PCIe Capabilities, Device Capabilities, Link Capabilities
//   MSI Capability (7.7): ID and pointer, Multiple Message Capable, 64-bit,
//     Per-Vector Masking Capable, Message Address bits 1:0
// RW1C (CfgW1cMask()): Status bits 15:11 and 8, Device Status bits 3:0
static uint32_t CfgRoMask(const int k)
{
    int p = PcieCapDw(), m = MsiCapDw();
    switch (k)
    {
    case 0x00: case 0x02: case 0x0b: case 0x0d:
        return 0xffffffff;
    case 0x01:
        return 0x06f7f800;
    case 0x03:
        return 0x00ffff00;
    default:
        if (m >= 0 && k == m)
        {
            return 0x018effff;
        }
        if (m >= 0 && k == m + 1)
        {
            return 0x00000003;
        }
        // the PM Capability (7.6): PMC all read-only; PMCSR No_Soft_Reset,
        // Data_Scale, the reserved bits 7:4, 2, PMCSR_BSE and Data
        int pm = PmCapDw();
        if (pm >= 0 && k == pm)
        {
            return 0xffffffff;
        }
        if (pm >= 0 && k == pm + 1)
        {
            return 0xffff60fc;
        }
        return (p >= 0 && (k == p || k == p + 1 || k == p + 3)) ? 0xffffffff : 0;
    }
}

static uint32_t CfgW1cMask(const int k)
{
    int p = PcieCapDw();
    return (k == 0x01) ? 0xf9000000 : (p >= 0 && k == p + 2) ? 0x000f0000 : 0;
}

// A mask of ones from bit 31 down, then zeros only
static bool Contig(const uint32_t m)
{
    uint32_t x = ~m + 1;
    return m && !(x & (x - 1));
}

// A BAR read back after all ones were written to it (7.5.2.1)
static void CfgBarSize(const int k, const uint32_t v)
{
    bool upper = k > 4 && cfg_seen[k - 1] && (cfg_val[k - 1] & 7) == 4;   // of a 64-bit memory BAR
    bool ok;
    if (upper)
    {
        ok = v == 0 || Contig(v);
    }
    else if (v & 1)
    {
        uint32_t m = v & ~3u;                   // IO: may stop at bit 15
        ok = !(v & 2) && Contig(m | ((m & 0xffff0000) ? 0 : 0xffff0000));
    }
    else
    {
        uint32_t type = (v >> 1) & 3, m = v & ~0xfu;
        ok = v == 0 || ((type == 0 || type == 2) && (Contig(m) || (type == 2 && m == 0)));
        // CFG.BAR-PF: a PCI Express Endpoint's prefetchable BAR is 64-bit
        // (7.5.2.1); a Legacy Endpoint's need not be
        int  pc     = PcieCapDw();
        bool legacy = pc >= 0 && cfg_seen[pc] && ((cfg_first[pc] >> 20) & 0xf) == 1;
        if (v)
        {
            Check(R_CFG_BAR_PF, !(v & 8) || type == 2 || legacy, "BAR at %03xh reads 0x%08x after all ones: prefetchable, %s",
                  k * 4, v, type == 0 ? "32-bit" : "type 01b");
        }
    }
    Check(R_CFG_BAR, ok, "BAR at %03xh reads 0x%08x after all ones", k * 4, v);
}

// Role-Based Error Reporting (Device Capabilities 15); assumed until read
static bool EpRber(void)
{
    int pc = PcieCapDw();
    return pc < 0 || !cfg_seen[pc + 1] || ((cfg_first[pc + 1] >> 15) & 1);
}

// TL.ERR-MSG: the Message of kind 'em' on with enables 'en' (Figure 6-2)
static bool ErrMsgOn(const int em, const uint32_t en)
{
    bool serr = en & EN_SERR;
    return em == EM_COR ? (en & EN_COR) != 0 : em == EM_NF ? ((en & EN_NF) || serr) : ((en & EN_FATAL) || serr);
}

// An error the RC caused at 'at' (ns): its Message expected, if surely
// enabled. 'ur': a posted UR, which also needs UR Reporting Enable, or SERR#
// Enable with RBER (implementation note in 6.2.5; ep_err_msg.h)
static void ErrExpect(const int em, const uint64_t at, const bool ur)
{
    bool ur_on = (err_en_sure & EN_UR) || ((err_en_sure & EN_SERR) && EpRber());
    if (!ErrMsgOn(em, err_en_sure) || (ur && !ur_on) || err_msg_last[em] >= at)
    {
        return;
    }
    if (!err_pend[em])
    {
        err_pend[em] = true;
        err_due[em]  = at + CHK_ERR_MSG_NS;
    }
}

static void ErrMsgDue(const uint64_t now)
{
    for (int em = 0; em < EM_NUM; em++)
    {
        if (err_pend[em] && now > err_due[em])
        {
            Check(R_ERR_MSG, false, "no %s within %llu us of an error it reports", err_msg_name[em],
                  CHK_ERR_MSG_NS / 1000);
            err_pend[em] = false;
        }
    }
    if (pme_pend && now > pme_due)                 // TL.PME-ACK, also judged here
    {
        Check(R_PME_ACK, false, "no PME_TO_Ack within %llu us of PME_Turn_Off", CHK_PME_ACK_NS / 1000);
        pme_pend = false;
    }
}

// An endpoint Message: its code
static void ErrMsgSeen(const uint32_t code)
{
    int em = code == 0x30 ? EM_COR : code == 0x31 ? EM_NF : code == 0x33 ? EM_FATAL : -1;
    if (em < 0)
    {
        return;
    }
    err_msg_n++;
    err_msg_by[em]++;
    Check(R_ERR_MSG, ErrMsgOn(em, err_en_may), "%s with its enable off (Device Control 3:0 0x%x, SERR# Enable %d)",
          err_msg_name[em], err_en_may & 0xf, (err_en_may & EN_SERR) != 0);
    err_msg_last[em] = Now();
    err_pend[em]     = false;
    // CFG.SERR: ERR_NONFATAL or ERR_FATAL sent with SERR# Enable set (Command 8):
    // Signaled System Error (Status 14) at the next read of Status (7.5.1.2)
    if (em != EM_COR && (err_en_sure & EN_SERR))
    {
        sse_owed = true;
    }
    if (em == EM_NF && cto_arm && cto_n && !cto_seen)
    {
        cto_nf = true;                          // TL.CPL-TO: its Completion Timeout reported
        CtoSeen("ERR_NONFATAL");
    }
}

// TL.CPL-TO: the first sign of the endpoint's Completion Timeout, for the
// first request the RC dropped. Not before 50 us after it, less the link's
// round trip (its timer starts at transmission). By 50 ms (2.8), plus the
// time its report takes.
static void CtoSeen(const char *how)
{
    cto_seen   = Now();
    ep_np_end_ns = std::max<uint64_t>(ep_np_end_ns, Now());   // CFG.TXN-PENDING: its request over
    uint64_t t = cto_seen - cto_t0;
    VPrint("===> Checker: Completion Timeout: %s %.1f us after the request the RC never completed\n", how, t / 1000.0);
    Check(R_CPL_TO, t + CHK_LINK_RT_NS >= CHK_CTO_MIN_NS, "%s %.3f us after the request the RC never completed: its Completion "
          "Timeout under 50 us", how, t / 1000.0);
    Check(R_CPL_TO, t <= CHK_CTO_MAX_NS + CHK_CTO_SLACK_NS, "%s %.3f us after the request the RC never completed: its Completion "
          "Timeout over 50 ms", how, t / 1000.0);
}

// The error Message enables in a Command (k 1) or Device Control DW value
static uint32_t ErrEnBits(const int k, const uint32_t v)
{
    return (k == 1) ? (((v >> 8) & 1) ? EN_SERR : 0) : (v & 0xf);
}

static uint32_t ErrEnMask(const int k)
{
    return (k == 1) ? EN_SERR : 0xf;
}

// TL.REQ-ATTR: Enable Relaxed Ordering, Enable No Snoop now; one turned off
// starts the grace for TLPs already on the way
static void AttrEn(const bool ro, const bool ns)
{
    if ((ro_en && !ro) || (ns_en && !ns))
    {
        attr_off_ns = Now();
    }
    ro_en = ro;
    ns_en = ns;
}

// A Type 0 CfgWr to function 0 completed: the next read of the DW is checked
// against it
static void CfgWritten(const Req &r)
{
    int k              = r.reg;
    cfg_wr_pend[k]     = true;
    cfg_wr_data[k]     = r.wdata;
    cfg_wr_be[k]       = r.be;
    cfg_before[k]      = cfg_val[k];
    cfg_before_ok[k]   = cfg_seen[k];
    if (k == AerCapDw() + 1 && k > 0 && (r.be & 2) && ((r.wdata >> 14) & 1))
    {
        cto_sts_set = cto_cause = false;        // TL.CTO-SENT: Completion Timeout Status cleared (RW1C)
    }
    if (k == 1 && (r.be & 1))
    {
        ep_bme  = (r.wdata >> 2) & 1;
        cmd_per = (r.wdata >> 6) & 1;
    }
    // MSI: Enable and Multiple Message Enable, the Message Address and Data
    int m = MsiCapDw();
    if (m >= 0)
    {
        bool b64 = (cfg_first[m] >> 23) & 1;
        if (k == m && (r.be & 4))
        {
            msi_en  = (r.wdata >> 16) & 1;
            msi_mme = (r.wdata >> 20) & 7;
        }
        else if (k == m + 1 && r.be == 0xf)
        {
            msi_addr     = (msi_addr & ~0xffffffffull) | (r.wdata & ~3u);
            msi_addr_set = true;
        }
        else if (k == m + 2 && b64 && r.be == 0xf)
        {
            msi_addr = (msi_addr & 0xffffffffull) | ((uint64_t)r.wdata << 32);
        }
        else if (k == m + (b64 ? 3 : 2) && (r.be & 3) == 3)
        {
            msi_data = r.wdata & 0xffff;
        }
    }
    int pc = PcieCapDw();
    if ((k == 1 && (r.be & 2)) || (pc >= 0 && k == pc + 2 && (r.be & 1)))
    {
        err_en_may  = (err_en_may & ~ErrEnMask(k)) | ErrEnBits(k, r.wdata);
        err_en_sure = (err_en_sure & ~ErrEnMask(k)) | ErrEnBits(k, r.wdata);
    }
    if (pc >= 0 && k == pc + 2 && (r.be & 2))
    {
        ext_tag_en = (r.wdata >> 8) & 1;        // TL.REQ-TAG: Extended Tag Field Enable
        uint32_t f = (r.wdata >> 12) & 7;       // TL.LENGTH: Max_Read_Request_Size (5, 6, 7 reserved)
        chk_mrrs   = 128u << ((f > 5) ? 5 : f);
    }
    if (pc >= 0 && k == pc + 2)
    {
        AttrEn((r.be & 1) ? (r.wdata >> 4) & 1 : ro_en, (r.be & 2) ? (r.wdata >> 11) & 1 : ns_en);
    }
    // PM.L1-ENTRY: PowerState (PMCSR 1:0)
    int pm = PmCapDw();
    if (pm >= 0 && k == pm + 1 && (r.be & 1))
    {
        // D1 or D2 written but not supported: ignored (CFG.PM-CAP), the state as it was
        uint32_t ps = r.wdata & 3;
        bool     no = cfg_seen[pm] && ((ps == 1 && !((cfg_first[pm] >> 25) & 1)) || (ps == 2 && !((cfg_first[pm] >> 26) & 1)));
        pm_dstate   = no ? pm_dstate : ps;
    }
}

// CFG.TXN-PENDING on a Device Status read 'v' (7.8.5).
// Set: while one of the endpoint's non-posted requests is outstanding. It was
//   sent before the RC's read, is not completed, and not lost past 50 us (2.8).
// Clear: once none is, or may be (a lost one until its timeout), 2 us after
//   the last one ended. A 1 then fails only if the endpoint sends no request
//   within 2 us (TxnDue()).
static void TxnPending(const uint32_t v)
{
    uint64_t now  = Now();
    int      must = -1, pc = PcieCapDw();
    bool     may  = false;
    bool     dis  = pc >= 0 && cfg_seen[pc + 10] && ((cfg_val[pc + 10] >> 4) & 1);    // Completion Timeout Disable (7.8.16)
    for (int t = 0; t < 256; t++)
    {
        const EpReq &e = ep_req[t];
        if (!e.live || (e.lost && !dis && (cto_seen >= e.sent || now >= e.sent + CHK_CTO_MAX_NS + CHK_CTO_SLACK_NS)))
        {
            continue;
        }
        may = true;
        if (e.sent + CHK_LINK_RT_NS < cfg_rd_sent && (!e.lost || dis || cfg_rd_sent + CHK_LINK_RT_NS < e.sent + CHK_CTO_MIN_NS))
        {
            must = t;
        }
    }
    bool tp = (v >> 21) & 1;
    if (must >= 0)
    {
        Check(R_CFG_TXN_PEND, tp, "Device Status 0x%04x: Transactions Pending clear, the endpoint's request Tag %d (to 0x%llx, "
              "%.3f us before the read) not completed", v >> 16, must, (unsigned long long)ep_req[must].addr,
              (cfg_rd_sent - ep_req[must].sent) / 1000.0);
    }
    else if (!may && tp && cfg_rd_sent > ep_np_end_ns + CHK_TXN_GRACE_NS)
    {
        txn_owed     = now + CHK_TXN_GRACE_NS;  // TxnDue()
        txn_owed_v   = v;
        txn_owed_gap = cfg_rd_sent - ep_np_end_ns;
    }
    else if (!may && !tp)
    {
        Check(R_CFG_TXN_PEND, true, "");
    }
}

// The PCI compatibility, Device Capabilities, Link and version 2 registers on
// a read of DW k (CFG.PCI-COMPAT, CFG.DEV-CAP, CFG.LINK-CTL, CFG.LINK-STS,
// CFG.V2-REGS); a write pending: its value read back
static void CfgRegRules(const int k, const uint32_t v)
{
    int      pc = PcieCapDw();
    bool     wr = cfg_wr_pend[k];
    uint32_t wd = cfg_wr_data[k], be = cfg_wr_be[k];

    // 7.5.1.1: Special Cycle Enable (3), Memory Write and Invalidate (4), VGA
    // Palette Snoop (5), IDSEL Stepping (7), Fast Back-to-Back Enable (9)
    // hardwired 0 for PCI Express
    if (k == 0x01 && wr && (be & 3) == 3 && (wd & 0x02b8))
    {
        Check(R_CFG_PCI_COMPAT, !(v & wd & 0x02b8), "Command 0x%04x after writing 0x%04x: Special Cycle, Memory Write and "
              "Invalidate, VGA Palette Snoop, IDSEL Stepping, Fast Back-to-Back hardwired 0 (0x%03x read 1)", v & 0xffff,
              wd & 0xffff, v & wd & 0x02b8);
    }
    // 7.5.1.3: Cache Line Size read-write (no effect on PCI Express)
    if (k == 0x03 && wr && (be & 1))
    {
        Check(R_CFG_PCI_COMPAT, (v & 0xff) == (wd & 0xff), "Cache Line Size 0x%02x after writing 0x%02x: read-write", v & 0xff,
              wd & 0xff);
    }
    // 7.5.2.2: Min_Gnt and Max_Lat do not apply to PCI Express: 0
    if (k == 0x0f)
    {
        Check(R_CFG_PCI_COMPAT, !(v >> 16), "DW 03Ch 0x%08x: Min_Gnt 0x%02x, Max_Lat 0x%02x: 0", v, (v >> 16) & 0xff, v >> 24);
    }
    if (pc < 0 || k < pc + 2 || k > pc + 12)
    {
        return;
    }
    uint32_t dcap = cfg_seen[pc + 1] ? cfg_first[pc + 1] : 0;
    uint32_t lcap = cfg_seen[pc + 3] ? cfg_first[pc + 3] : 0;

    // 7.8.4: Initiate Function Level Reset reads 0; Extended Tag Field Enable
    // and Phantom Functions Enable hardwired 0 without the capability (7.8.3
    // Extended Tag Field Supported, Phantom Functions Supported), else RW
    if (k == pc + 2)
    {
        Check(R_CFG_DEV_CAP, !(v & 0x8000), "Device Control 0x%04x: Initiate Function Level Reset reads 0", v & 0xffff);
        if (wr && (be & 2) && (wd & 0x0300) && cfg_seen[pc + 1])
        {
            uint32_t want = wd & (((dcap >> 5) & 1 ? 0x0100 : 0) | ((dcap >> 3) & 3 ? 0x0200 : 0));
            Check(R_CFG_DEV_CAP, (v & wd & 0x0300) == (want & 0x0300),
                  "Device Control 0x%04x after writing 0x%04x, Device Capabilities 0x%08x (Extended Tag Field Supported %u, "
                  "Phantom Functions Supported %u): Extended Tag Field Enable, Phantom Functions Enable 0x%03x expected",
                  v & 0xffff, wd & 0xffff, dcap, (dcap >> 5) & 1, (dcap >> 3) & 3, want & 0x0300);
        }
        TxnPending(v);
    }

    // 7.8.7: Link Control of an Endpoint. Link Disable, Retrain Link and the
    // Link Bandwidth interrupt enables reserved (read 0), 15:12 RsvdP; Common
    // Clock Configuration, Extended Synch, ASPM Control RW; Enable Clock Power
    // Management RW with Clock Power Management (Link Capabilities 18), else
    // hardwired 0. Hardware Autonomous Width Disable may be hardwired: not judged
    if (k == pc + 4)
    {
        Check(R_CFG_LINK_CTL, !(v & 0xfc30), "Link Control 0x%04x: Link Disable, Retrain Link, the Link Bandwidth interrupt "
              "enables and 15:12 read 0 on an Endpoint", v & 0xffff);
        if (wr && (be & 3) == 3 && cfg_seen[pc + 3])
        {
            uint32_t want = (wd & 0x00c3) | (((lcap >> 18) & 1) ? wd & 0x0100 : 0);
            Check(R_CFG_LINK_CTL, (v & 0x01c3) == want, "Link Control 0x%04x after writing 0x%04x, Link Capabilities 0x%08x: "
                  "ASPM Control, Common Clock Configuration, Extended Synch, Enable Clock Power Management 0x%03x expected",
                  v & 0xffff, wd & 0xffff, lcap, want);
        }
        // 7.8.8: Link Training (11), Link Bandwidth Management Status (14) and
        // Link Autonomous Bandwidth Status (15) do not apply to an Endpoint: 0.
        // Data Link Layer Link Active (13) is 0 unless its Reporting Capable
        // (7.8.6, bit 20) is set. That bit, Surprise Down Error Reporting
        // Capable (19) and Link Bandwidth Notification Capability (21) are 0
        // for an Upstream Port.
        Check(R_CFG_LINK_STS, !(v & 0xc8000000) && (!(v & 0x20000000) || ((lcap >> 20) & 1)),
              "Link Status 0x%04x: Link Training, Link Bandwidth Management Status, Link Autonomous Bandwidth Status 0, "
              "Data Link Layer Link Active 0 (Link Capabilities 0x%08x)", v >> 16, lcap);
    }
    if (k == pc + 3)
    {
        Check(R_CFG_LINK_STS, !(v & 0x00380000), "Link Capabilities 0x%08x: Surprise Down Error Reporting, Data Link Layer "
              "Link Active Reporting, Link Bandwidth Notification Capable 0 for an Upstream Port", v);
    }

    // 7.8.17, 7.8.18: Device Status 2, Link Capabilities 2 placeholders (0);
    // 7.8.19: Target Link Speed, default the highest Supported Link Speed
    // (0000b allowed at 2.5 GT/s), RW. Version 2 capability only (7.8.2)
    if (!cfg_seen[pc] || ((cfg_first[pc] >> 16) & 0xf) < 2)
    {
        return;
    }
    if (k == pc + 10)
    {
        Check(R_CFG_V2_REGS, !(v >> 16), "Device Status 2 0x%04x: 0", v >> 16);
    }
    if (k == pc + 11)
    {
        Check(R_CFG_V2_REGS, !v, "Link Capabilities 2 0x%08x: 0", v);
    }
    if (k == pc + 12 && cfg_seen[pc + 3])
    {
        uint32_t max = lcap & 0xf, tls = v & 0xf;
        if (!cfg_seen[k])
        {
            Check(R_CFG_V2_REGS, tls == max || (max == 1 && tls == 0), "Link Control 2 0x%04x at its first read: Target Link "
                  "Speed %u, Link Capabilities Supported Link Speeds %u", v & 0xffff, tls, max);
        }
        if (wr && (be & 1) && (wd & 0xf) >= 1 && (wd & 0xf) <= max)
        {
            Check(R_CFG_V2_REGS, tls == (wd & 0xf), "Link Control 2 0x%04x after writing 0x%04x: Target Link Speed read-write",
                  v & 0xffff, wd & 0xffff);
        }
    }
}

// A Type 0 CfgRd of function 0 completed with 'v'
static void CfgRead(const int k, const uint32_t v)
{
    // CFG.RESET: the first read after a Function reset: the defaults; with
    // No_Soft_Reset 1, the value before D3hot
    if (cfg_reset_pend[k])
    {
        int      pc = PcieCapDw(), m = MsiCapDw(), pm = PmCapDw();
        uint32_t bad = (k == 1) ? v & 0x7ff : (k == pc + 2) ? v & 0xef : (k == m) ? v & 0x10000 : (k == pm + 1) ? v & 3 : 0;
        const char *what = (k == 1) ? "Command 10:0" : (k == pc + 2) ? "Device Control enables, Max_Payload_Size" :
                           (k == m) ? "MSI Enable" : "PowerState";
        Check(R_CFG_RESET, !bad, "DW %03xh 0x%08x after a Function reset: %s not 0 (0x%x)", k * 4, v, what, bad);
        cfg_reset_pend[k] = false;
    }
    if (cfg_keep_pend[k])
    {
        uint32_t mask = (k == 1) ? 0x7ff : 0xfffffff0;
        Check(R_CFG_RESET, !((v ^ cfg_keep_val[k]) & mask), "DW %03xh 0x%08x after D3hot to D0 with No_Soft_Reset 1, 0x%08x before: "
              "the Function reset", k * 4, v, cfg_keep_val[k]);
        cfg_keep_pend[k] = false;
    }

    // CFG.SERR: Signaled System Error (Status 14), owed since ErrMsgSeen()
    if (k == 0x01 && sse_owed)
    {
        Check(R_CFG_SERR, (v >> 30) & 1, "Status 0x%04x after ERR_NONFATAL or ERR_FATAL with SERR# Enable: Signaled System Error 0",
              v >> 16);
        sse_owed = false;
    }
    // CFG.PM-CAP: PME Clock 0; a PowerState write of an unsupported D1 or D2 ignored
    int pmk = PmCapDw();
    if (pmk >= 0 && k == pmk)
    {
        Check(R_CFG_PM_CAP, !((v >> 19) & 1), "PMC 0x%04x: PME Clock 1 (7.6: hardwired 0)", v >> 16);
    }
    if (pmk >= 0 && k == pmk + 1 && cfg_wr_pend[k] && (cfg_wr_be[k] & 1) && cfg_before_ok[k] && cfg_seen[pmk])
    {
        uint32_t ps = cfg_wr_data[k] & 3;
        bool     no = (ps == 1 && !((cfg_first[pmk] >> 25) & 1)) || (ps == 2 && !((cfg_first[pmk] >> 26) & 1));
        if (no)
        {
            Check(R_CFG_PM_CAP, (v & 3) == (cfg_before[k] & 3), "PMCSR 0x%04x after writing PowerState D%u, which PMC 0x%04x does "
                  "not support: PowerState D%u before, the write must be ignored", v & 0xffff, ps, cfg_first[pmk] >> 16,
                  cfg_before[k] & 3);
        }
    }
    // Status after a poisoned request: Detected Parity Error (7.5.1.2)
    if (k == 0x01 && poison_status)
    {
        Check(R_ERR_STATUS, (v >> 31) & 1, "Status 0x%04x after a poisoned request: Detected Parity Error 0", v >> 16);
        poison_status = false;
    }
    // Status after the RC's Completions to the endpoint's requests (TL.CPL-RX,
    // 7.5.1.2): UR Received Master Abort, CA Received Target Abort, a poisoned
    // CplD Detected Parity Error, and Master Data Parity Error only with
    // Parity Error Response
    if (k == 0x01 && (rxcpl_ur || rxcpl_ca || rxcpl_poison))
    {
        uint32_t want = (rxcpl_ur ? 0x20000000u : 0) | (rxcpl_ca ? 0x10000000u : 0) |
                        (rxcpl_poison ? 0x80000000u | (cmd_per ? 0x01000000u : 0) : 0);
        uint32_t clr  = (rxcpl_poison && !cmd_per) ? 0x01000000u : 0;
        Check(R_CPL_RX, (v & want) == want && !(v & clr), "Status 0x%04x after Completions to its requests with%s%s%s "
              "(Parity Error Response %d): 0x%04x expected set, 0x%04x clear", v >> 16, rxcpl_ur ? " UR" : "",
              rxcpl_ca ? " CA" : "", rxcpl_poison ? " poisoned data" : "", cmd_per, want >> 16, clr >> 16);
        rxcpl_ur = rxcpl_ca = rxcpl_poison = false;
    }

    int pc = PcieCapDw();
    if (k == 1 || (pc >= 0 && k == pc + 2))
    {
        err_en_may  = (err_en_may & ~ErrEnMask(k)) | ErrEnBits(k, v);
        err_en_sure = (err_en_sure & ~ErrEnMask(k)) | ErrEnBits(k, v);
    }
    if (pc >= 0 && k == pc + 2)
    {
        // CFG.DEV-CTL: the defaults (7.8.4); Enable Relaxed Ordering and Enable
        // No Snoop 1, or hardwired 0: then a 1 written reads 0
        // CFG.MPS: the field against Supported, what was written, the checker's MPS
        if (!devctl_pend)
        {
            int  f   = (v >> 5) & 7;
            bool wr  = cfg_wr_pend[k] && (cfg_wr_be[k] & 1);
            dc_mps_wr = wr ? (int)((cfg_wr_data[k] >> 5) & 7) : dc_mps_wr;
            int  sup = cfg_seen[pc + 1] ? (int)(cfg_first[pc + 1] & 7) : 7;
            bool over = dc_mps_wr > sup;        // written above Supported on purpose (MpsOver())
            Check(R_CFG_MPS, over || (f <= sup && (f == dc_mps_wr || (sup == 0 && f == 0)) && (128 << f) == chk_mps),
                  "Device Control Max_Payload_Size %u bytes, written %u, Supported %u; the RC's MPS %d", 128u << f, 128u << dc_mps_wr,
                  128u << sup, chk_mps);
        }
        if (devctl_pend)
        {
            Check(R_CFG_DEV_CTL, !(v & 0x82ef) && (v & 0x7000) == 0x2000,
                  "Device Control 0x%04x at its first read or after a reset: enables, Max_Payload_Size, Phantom Functions "
                  "Enable, bit 15 0 and Max_Read_Request_Size 010b expected", v & 0xffff);
            devctl_pend = false;
            devctl_hw0  = ~v & 0x0810;
        }
        else if (cfg_wr_pend[k] && (cfg_wr_be[k] & 3) == 3 && (cfg_wr_data[k] & v & devctl_hw0))
        {
            Check(R_CFG_DEV_CTL, false, "Device Control 0x%04x after writing 0x%04x: Enable Relaxed Ordering or Enable No Snoop "
                  "read 0 after reset but 1 now: their default is 1 (hardwired 0 only)", v & 0xffff, cfg_wr_data[k] & 0xffff);
            devctl_hw0 &= ~v;
        }
        else if (cfg_wr_pend[k] && (cfg_wr_be[k] & 3) == 3 && (cfg_wr_data[k] & devctl_hw0))
        {
            Check(R_CFG_DEV_CTL, true, "");     // hardwired 0, as it read
        }
        uint32_t f = (v >> 12) & 7;
        chk_mrrs   = 128u << ((f > 5) ? 5 : f);
        ext_tag_en = (v >> 8) & 1;              // TL.REQ-TAG
        AttrEn((v >> 4) & 1, (v >> 11) & 1);    // TL.REQ-ATTR
        if (cto_arm && cto_n && !cto_seen && (v & 0x00020000))
        {
            cto_nf = true;                      // TL.CPL-TO: Non-Fatal Error Detected
            CtoSeen("Device Status Non-Fatal Error Detected");
        }
        // Device Status by Figure 6-2 (6.2.5), no AER. Judged once Device
        // Capabilities was read (RBER known).
        //   Unsupported Request: UR Detected and Non-Fatal Error Detected. A
        //     non-posted one with Role-Based Error Reporting is Advisory
        //     (6.2.3.2.4.1): no severity bit. UR Detected set or clear is
        //     accepted here (7.8.5 has it, the figure ends before it).
        //   Poisoned posted request: Non-Fatal, or none with RBER if Advisory
        //     (6.2.3.2.4.3).
        //   Correctable error (Bad TLP, Bad DLLP, Replay Timer Timeout, 6.2.7):
        //     Correctable Error Detected.
        bool     known  = cfg_seen[pc + 1];
        bool     rber   = known && ((cfg_first[pc + 1] >> 15) & 1);
        bool     nf_req = (ur_since & UR_P) || (ur_since && !rber) || (poison_dev && !rber) || (rxcpl_err_nf && !rber);
        bool     nf_may = nf_req || poison_dev || poison_np || rxcpl_err_nf || cpl_lost_open;   // one report per TLP only recommended (6.2.3.2.3)
        uint32_t bits   = ((ur_since & UR_P) || (ur_since && !rber) ? 0x00080000 : 0) | (nf_req ? 0x00020000 : 0) |
                          (corr_since ? 0x00010000 : 0) | (fatal_since ? 0x00040000 : 0);
        uint32_t clr    = (fatal_since ? 0 : 0x00040000) | (nf_may ? 0 : 0x00020000);   // Correctable may have causes the RC cannot see
        if (known && (ur_since || poison_dev || corr_since || fatal_since || rxcpl_err_nf))
        {
            Check(R_ERR_STATUS, (v & bits) == bits && !(v & clr),
                  "Device Status 0x%04x after %s: 0x%04x expected set, 0x%04x clear", v >> 16,
                  ur_since ? "an Unsupported Request" : poison_dev ? "a poisoned request" :
                  fatal_since ? "a Fatal error" : rxcpl_err_nf ? "a poisoned or Unexpected Completion" : "a Correctable error",
                  bits >> 16, clr >> 16);
            corr_since  = false;
            fatal_since = false;
            poison_np  = false;
            rxcpl_err_nf = false;
        }
        // CFG.UR-DETECTED: 7.8.5 logs every UR, Advisory or not (required)
        if (ur_since)
        {
            Check(R_UR_DETECTED, v & 0x00080000, "Device Status 0x%04x after %s Unsupported Request: UR Detected clear",
                  v >> 16, (ur_since & UR_P) ? "a posted" : "a non-posted");
        }
        // Once read clear, UR Detected stays clear with no Unsupported Request since
        if (!ur_since && ur_clear)
        {
            Check(R_ERR_STATUS, !(v & 0x00080000), "Device Status 0x%04x: UR Detected set, no Unsupported Request since it read 0",
                  v >> 16);
        }
        ur_since   = 0;
        ur_clear   = !(v & 0x00080000);
        poison_dev = false;                     // consumed, also with RBER (nothing expected then)
    }
    CfgRegRules(k, v);
    CtoSent(k, v);

    if (cfg_wr_pend[k])
    {
        uint32_t bem = 0;
        for (int b = 0; b < 4; b++)
        {
            bem |= ((cfg_wr_be[k] >> b) & 1) ? 0xffu << (8 * b) : 0;
        }
        uint32_t ro  = CfgRoMask(k) & bem;
        uint32_t w1c = CfgW1cMask(k) & bem & cfg_wr_data[k];
        if (ro && cfg_before_ok[k])
        {
            Check(R_CFG_RO, !((v ^ cfg_before[k]) & ro), "DW %03xh: 0x%08x after writing 0x%08x, 0x%08x before (read-only 0x%08x)",
                  k * 4, v, cfg_wr_data[k], cfg_before[k], ro);
        }
        w1c &= cfg_before_ok[k] ? cfg_before[k] : 0;  // only bits that were 1 before: else a 0 proves nothing
        uint32_t keep = CfgW1cMask(k) & bem & ~cfg_wr_data[k] & (cfg_before_ok[k] ? cfg_before[k] : 0);
        if (keep)
        {
            Check(R_CFG_RW1C, (v & keep) == keep, "DW %03xh: 0x%08x after writing 0x%08x: RW1C bits written 0 must stay 1 (0x%08x)",
                  k * 4, v, cfg_wr_data[k], keep);
        }
        if (w1c)
        {
            Check(R_CFG_RW1C, !(v & w1c), "DW %03xh: 0x%08x after writing 0x%08x (RW1C 0x%08x)", k * 4, v, cfg_wr_data[k], w1c);
        }
        if (k >= 4 && k <= 9 && cfg_wr_data[k] == 0xffffffff && bem == 0xffffffff)
        {
            CfgBarSize(k, v);
        }
        cfg_wr_pend[k] = false;
    }

    if (!cfg_seen[k])
    {
        cfg_first[k]       = v;
        cfg_first_speed[k] = GetLinkSpeed(chk_node);
        cfg_seen[k]        = true;

        // Header fields, on the first read
        if (k == 0x00)
        {
            Check(R_CFG_ID, (v & 0xffff) != 0xffff && (v & 0xffff) != 0, "Vendor ID 0x%04x", v & 0xffff);
        }
        else if (k == 0x01)
        {
            Check(R_CFG_HEADER, (v & 0x0010f800) == 0x00100000 && !(v & 0x00070000),
                  "Command/Status 0x%08x: Capabilities List 0, or reserved bits set", v);
        }
        else if (k == 0x03)
        {
            Check(R_CFG_HEADER, !(v & 0x007fff00), "DW 00Ch 0x%08x: Header Type layout or Latency Timer not 0", v);
        }
        else if (k == 0x0d)
        {
            Check(R_CFG_HEADER, (v & 0xffffff03) == 0 && (v & 0xff) >= 0x40, "Capabilities Pointer DW 0x%08x", v);
        }
    }

    // Device Capabilities after a Set_Slot_Power_Limit (CFG.SLOT-PWR)
    int p = PcieCapDw();
    if (sspl_sent && p >= 0 && k == p + 1)
    {
        Check(R_CFG_SLOT_PWR, ((v >> 18) & 0x3ff) == sspl_val,
              "Device Capabilities 0x%08x: Captured Slot Power Limit Value 0x%02x Scale %u, Set_Slot_Power_Limit "
              "sent 0x%02x and %u", v, (v >> 18) & 0xff, (v >> 26) & 3, sspl_val & 0xff, sspl_val >> 8);
    }
    cfg_val[k] = v;
}

// At the end: the chains and capabilities, from the first reads; a check
// counts only once every DW it needs was read
static void CfgReport(void)
{
    TxnDue(Now());                              // CFG.TXN-PENDING: a 1 still owed a request at the end
    // The capability chain
    if (cfg_seen[0x0d])
    {
        uint32_t ptr = cfg_first[0x0d] & 0xff;
        bool     pm = false, pcie = false, ok = true, ended = false, unread = false, msi = false, msix = false;
        for (int n = 0; n <= 48; n++)           // 48 capabilities fill 40h-FFh; the 49th pointer must be 0
        {
            if (ptr == 0)
            {
                ended = true;
                break;
            }
            if (ptr < 0x40 || (ptr & 3))
            {
                ok = false;
                break;
            }
            if (!cfg_seen[ptr / 4])
            {
                unread = true;
                break;
            }
            pm   |= (cfg_first[ptr / 4] & 0xff) == 0x01;
            pcie |= (cfg_first[ptr / 4] & 0xff) == 0x10;
            msi  |= (cfg_first[ptr / 4] & 0xff) == 0x05;
            msix |= (cfg_first[ptr / 4] & 0xff) == 0x11;
            ptr   = (cfg_first[ptr / 4] >> 8) & 0xff;
        }
        if (!unread)
        {
            Check(R_CFG_CAPS, ok && ended && pm && pcie, "capability chain: %s at %02xh, PM %s, PCIe %s",
                  !ok ? "bad pointer" : ended ? "ends" : "loops", ptr, pm ? "found" : "missing", pcie ? "found" : "missing");
        }
        // TL.MSI-64: a Function that interrupts implements MSI or MSI-X (6.1.4):
        // an Interrupt Pin (7.5.1.6), an INTx Message, an MSI seen
        uint32_t pin = cfg_seen[0x0f] ? (cfg_first[0x0f] >> 8) & 0xff : 0;
        if (!unread && ok && ended && (pin || intx_seen || msi_seen))
        {
            Check(R_MSI_64, msi || msix, "the Function interrupts (Interrupt Pin %u, INTx Messages %s, MSIs %u): no MSI or MSI-X "
                  "Capability", pin, intx_seen ? "seen" : "none", msi_seen);
        }
    }

    // The PCIe Capability: the Capabilities register, Device and Link
    // Capabilities, Link Status
    int p = PcieCapDw();
    if (p >= 0 && cfg_seen[p + 1])
    {
        uint32_t caps = cfg_first[p] >> 16, ver = caps & 0xf, type = (caps >> 4) & 0xf;
        // Role-Based Error Reporting: set by every function of PCIe 1.1 on (7.8.3)
        bool gen2 = cfg_seen[p + 3] && (cfg_first[p + 3] & 0xf) >= 2;   // 2.1 hardwires 2h; 1 allowed for a 1.x (2.5 GT/s) device
        Check(R_CFG_PCIE_CAP, (ver == 2 || (ver == 1 && !gen2)) && (type == 0 || type == 1) && !(caps & 0x100) &&
                              (cfg_first[p + 1] & 7) <= 5 && ((cfg_first[p + 1] >> 15) & 1),
              "PCIe Capabilities 0x%04x (version %u, type %u), Device Capabilities 0x%08x (Role-Based Error Reporting %u)",
              caps, ver, type, cfg_first[p + 1], (cfg_first[p + 1] >> 15) & 1);
    }
    // TL.CPL-TO, for PCIe Capability version 2 on. Device Capabilities 2:
    // Completion Timeout Disable Supported, required of an Endpoint that issues
    // requests (7.8.15; judged once it sent a non-posted one). Device Control 2:
    // Completion Timeout Value and Disable 0 after reset (7.8.16), the default
    // range of 50 us to 50 ms that TL.CPL-TO judges.
    if (p >= 0 && ((cfg_first[p] >> 16) & 0xf) >= 2)
    {
        if (cfg_seen[p + 9] && ep_np)
        {
            Check(R_CPL_TO, (cfg_first[p + 9] >> 4) & 1, "Device Capabilities 2 0x%08x: Completion Timeout Disable Supported 0, "
                  "and the endpoint sent %u non-posted request(s)", cfg_first[p + 9], ep_np);
        }
        if (cfg_seen[p + 10])
        {
            Check(R_CPL_TO, !(cfg_first[p + 10] & 0x1f), "Device Control 2 0x%04x at its first read: Completion Timeout Value "
                  "%u, Disable %u (0 after reset)", cfg_first[p + 10] & 0xffff, cfg_first[p + 10] & 0xf, (cfg_first[p + 10] >> 4) & 1);
        }
    }
    if (p >= 0 && cfg_seen[p + 3])
    {
        // information only (project decision: L0s not required of a minimal endpoint)
        VPrint("===> Checker: Link Capabilities ASPM Support %u%u (L0s %s)\n", (cfg_first[p + 3] >> 11) & 1, (cfg_first[p + 3] >> 10) & 1,
               ((cfg_first[p + 3] >> 10) & 1) ? "supported" : "not supported: 00b is reserved in 2.1, allowed by the ASPM Optionality ECN");
    }
    if (p >= 0 && cfg_seen[p + 3] && cfg_seen[p + 4])
    {
        uint32_t lcap = cfg_first[p + 3], lsta = cfg_first[p + 4] >> 16;
        uint32_t max_speed = lcap & 0xf, max_width = (lcap >> 4) & 0x3f;
        uint32_t speed = lsta & 0xf, width = (lsta >> 4) & 0x3f;
        bool     width_ok = max_width == 1 || max_width == 2 || max_width == 4 || max_width == 8 || max_width == 12 ||
                            max_width == 16 || max_width == 32;
        Check(R_CFG_LINK, (max_speed == 1 || max_speed == 2) && width_ok && speed == cfg_first_speed[p + 4] &&
                          speed <= max_speed && (int)width == ChkWidth() && width <= max_width,
              "Link Capabilities 0x%08x (Gen%u x%u), Link Status 0x%04x (Gen%u x%u), the link Gen%u x%u", lcap, max_speed,
              max_width, lsta, speed, width, cfg_first_speed[p + 4], ChkWidth());
    }

    // The MSI Capability, if any: its first reads (reset values), 7.7
    int m = MsiCapDw();
    if (m >= 0 && cfg_seen[m + 1])
    {
        uint32_t ctl = cfg_first[m] >> 16;
        Check(R_CFG_MSI_CAP, ((ctl >> 1) & 7) <= 5 && !(ctl & 1) && !((ctl >> 4) & 7) && !(ctl & 0xfe00) &&
                             !(cfg_first[m + 1] & 3),
              "Message Control 0x%04x (Multiple Message Capable %u, Enable %u, Multiple Message Enable %u), "
              "Message Address 0x%08x", ctl, (ctl >> 1) & 7, ctl & 1, (ctl >> 4) & 7, cfg_first[m + 1]);
    }
    // TL.MSI-64: a PCI Express Endpoint's MSI Capability supports a 64-bit
    // Message Address (6.1.4, 7.7); a Legacy Endpoint may have the 32-bit one
    if (m >= 0 && p >= 0)
    {
        uint32_t ctl    = cfg_first[m] >> 16;
        bool     legacy = ((cfg_first[p] >> 20) & 0xf) == 1;
        Check(R_MSI_64, ((ctl >> 7) & 1) || legacy, "Message Control 0x%04x: 64 bit Address Capable 0 (a PCI Express Endpoint)",
              ctl);
    }

    // The extended capability chain from 100h
    if (cfg_seen[0x40])
    {
        uint32_t off = 0x100;
        bool     ok = false, unread = false;
        for (int n = 0; n < 64; n++)            // more than 64: a loop
        {
            if (!cfg_seen[off / 4])
            {
                unread = true;
                break;
            }
            uint32_t h    = cfg_first[off / 4];
            uint32_t next = h >> 20;
            if (h == 0 && off == 0x100)
            {
                ok = true;                      // no extended capabilities
                break;
            }
            if ((h & 0xffff) == 0 || h == 0xffffffff || (next && (next < 0x100 || (next & 3))))
            {
                break;
            }
            if (!next)
            {
                ok = true;
                break;
            }
            off = next;
        }
        if (!unread)
        {
            Check(R_CFG_EXT_CAPS, ok, "extended capability at %03xh: 0x%08x", off, cfg_first[off / 4]);
        }
    }
}

// A memory read's data, 'n' bytes from 'skip' into the payload, against what
// the RC wrote: before the read, or after it (a write may pass a read)
static void CplOrder(const PktData_t *d, const Req &r, const uint32_t n, const uint32_t skip, const uint32_t tag)
{
    const PktData_t *p     = &d[TLP_DATA_OFFSETCPL];
    uint32_t         off   = r.next - r.start;
    bool             known = false, nw_failed = false;
    for (uint32_t i = 0; i < n && off + i < r.exp.size(); i++)
    {
        int  e    = r.exp[off + i], v = p[skip + i] & 0xff;
        bool late = false;
        for (uint8_t a : r.alt[off + i])
        {
            late |= v == a;
        }
        // a byte of a write the endpoint had to drop (TL.UR-STATE, TL.MALFORMED)
        auto nw = nowrite.find(r.start + off + i);
        if (nw != nowrite.end() && !late)
        {
            bool taken = v == nw->second.first && v != e;
            if (taken && e < 0)
            {
                // never written: the byte may hold that value by chance; only
                // the whole DW, all four of the write's bytes, is evidence
                uint64_t dw = (r.start + off + i) & ~3ull;
                for (uint64_t b = dw; b < dw + 4 && taken; b++)
                {
                    auto     o = nowrite.find(b);
                    uint64_t j = b - r.start - off;     // its index in this Completion's data
                    taken = o != nowrite.end() && b >= r.start + off && j < n &&
                            (p[skip + j] & 0xff) == o->second.first;
                }
            }
            if (!nw_failed)
            {
                Check(nw->second.second, !taken, "tag %u, address 0x%llx: 0x%02x, the data of a write "
                      "that had to be dropped (0x%02x before it)", tag, (unsigned long long)(r.start + off + i), v, e);
            }
            nw_failed |= taken;
            nowrite.erase(nw);
            if (taken)
            {
                mem[r.start + off + i] = v;     // judged once, by its rule: there it is now, no TL.ORDER error too
                continue;
            }
        }
        if (e < 0)
        {
            continue;
        }
        known = true;
        if (v != e && !late)
        {
            Check(R_ORDER, false, "tag %u, address 0x%llx: 0x%02x, written 0x%02x", tag,
                  (unsigned long long)(r.start + off + i), v, e);
            return;
        }
        // A poisoned write's byte: the read shows which value is there now
        auto q = maybe.find(r.start + off + i);
        if (q != maybe.end())
        {
            mem[q->first] = v;
            maybe.erase(q);
        }
    }
    if (known)
    {
        Check(R_ORDER, true, "");
    }
}

// An endpoint Completion, against the RC's request with its tag
static void RxCpl(const PktData_t *d)
{
    bool     data   = H(d, 0) & TL_TYPE_WRITE;
    bool     locked = (H(d, 0) & 0x1f) == 0x0b;
    uint32_t cid    = (H(d, 4) << 8) | H(d, 5);
    uint32_t status = H(d, 6) >> 5;
    uint32_t bcm    = (H(d, 6) >> 4) & 1;
    uint32_t bc     = ((H(d, 6) & 0xf) << 8) | H(d, 7);
    uint32_t rid    = (H(d, 8) << 8) | H(d, 9);
    uint32_t tag    = H(d, 10);
    uint32_t la     = H(d, 11) & 0x7f;
    uint32_t len    = Len(d);
    Req     &r      = req[tag];

    bc = bc ? bc : 4096;

    if ((int)tag == mal_tag && Now() < mal_tag_until && !r.live)
    {
        Check(R_MALFORMED, false, "a Completion (tag %u, status %u) for a Malformed request: it must be dropped", tag, status);
        return;
    }
    // DL.DOWN: for a request sent before the link went down
    if (!r.live && req_stale[tag])
    {
        Check(R_DL_DOWN, false, "a Completion (tag %u, status %u) for a request sent before the link went down (2.9.1: "
              "discarded)", tag, status);
        return;
    }
    Check(R_CPL_MATCH, r.live && rid == r.rid, "Completion tag %u, Requester ID 0x%04x: %s 0x%04x", tag, rid,
          r.live ? "the request's" : "no request outstanding, last", r.rid);
    if (!r.live)
    {
        return;
    }

    // The probe: a memory read's END to its first Completion's END, in L0 all along
    if (r.lat_open)
    {
        if (GetLtssmState(chk_node) == CHK_LTSSM_L0 && GetLtssmL0Ns(chk_node) <= r.sent_wall)
        {
            pr_rd_lat.add(L0Now() - r.sent_l0);
        }
        r.lat_open = false;
    }

    // Completer ID: the bus/device captured from the last Type 0 CfgWr, or
    // from the one this completes
    int bus = cid >> 8, dev = (cid >> 3) & 0x1f;
    // (a UR for a function the device lacks: its function number is not checked)
    bool fn_ok = (cid & 7) == r.fn || (status == CPL_UNSUPPORTED && r.fn != 0);
    Check(R_CPL_ID, fn_ok && (ep_bus < 0 || (bus == ep_bus && dev == ep_dev) ||
                                          (bus == r.cap_bus && dev == r.cap_dev)),
          "tag %u, Completer ID %02x:%02x.%x, captured %02x:%02x, function %u addressed", tag, bus, dev, cid & 7,
          ep_bus & 0xff, ep_dev & 0xff, r.fn);

    bool        sc  = status == CPL_SUCCESS;
    bool        rd  = r.kind != REQ_IO_CFG_WR;
    const char *bad = NULL;
    if (status != CPL_SUCCESS && status != CPL_UNSUPPORTED && status != CPL_CRS && status != CPL_ABORT)
    {
        bad = "reserved status";
    }
    else if (status == CPL_CRS && !r.cfg)
    {
        bad = "CRS for a request other than Configuration";
    }
    else if (data && !sc)
    {
        bad = "data with a status other than SC";
    }
    else if (sc && data != rd)
    {
        bad = rd ? "SC without data for a read" : "data for a write";
    }
    else if (locked && r.kind != REQ_MEM_RDLK)
    {
        bad = "CplLk for a request other than MRdLk";
    }
    else if (r.kind == REQ_MEM_RDLK && !locked)
    {
        bad = "MRdLk completed without CplLk or CplDLk";
    }
    Check(R_CPL_STATUS, !bad, "tag %u, status %u: %s", tag, status, bad ? bad : "");
    if (r.cfg && status == CPL_CRS)
    {
        Check(R_CRS, !cfg_sc_seen, "tag %u: CRS after a Configuration Request already completed successfully", tag);
    }
    if (status == CPL_UNSUPPORTED)
    {
        ur_since |= UR_NP;
    }

    Check(R_CPL_TC_ATTR, ((H(d, 1) >> 4) & 7) == r.tc && ((H(d, 2) >> 4) & 3) == r.attr,
          "tag %u, TC %u Attr %u, the request's TC %u Attr %u", tag, (H(d, 1) >> 4) & 7, (H(d, 2) >> 4) & 3, r.tc,
          r.attr);

    // Byte Count and Lower Address: memory reads count down the bytes still
    // to come, a split ends on the RCB; IO and Cfg: 4 and 0
    bool     last   = true;
    bool     ok     = bcm == 0 && !(H(d, 11) & 0x80);
    uint32_t exp_bc = 4, exp_la = 0;
    if (sc && (r.kind == REQ_MEM_RD || r.kind == REQ_MEM_RDLK))
    {
        uint32_t delivered = len * 4 - (la & 3);
        exp_bc             = r.remaining;
        exp_la             = r.addr & 0x7f;
        ok                &= bc == exp_bc && la == exp_la;
        if (data && r.kind == REQ_MEM_RD)
        {
            CplOrder(d, r, (delivered < r.remaining) ? delivered : r.remaining, la & 3, tag);
        }
        if (delivered >= r.remaining)
        {
            ok         &= delivered - r.remaining < 4;
            r.remaining = 0;
        }
        else
        {
            ok          &= ((r.addr + delivered) % CHK_RCB_BYTES) == 0;
            r.remaining -= delivered;
            r.addr      += delivered;
            r.next      += delivered;
            last         = false;
        }
    }
    else if (r.kind == REQ_IO_CFG_RD || r.kind == REQ_IO_CFG_WR)
    {
        ok &= bc == 4 && la == 0 && (!data || len == 1);
    }
    else
    {
        exp_bc = bc;                            // a memory read's error status: not checked
        exp_la = la;
    }
    Check(R_CPL_FIELDS, ok, "tag %u: Byte Count %u (expected %u), Lower Address 0x%02x (0x%02x), Length %u DW, BCM %u",
          tag, bc, exp_bc, la, exp_la, data ? len : 0, bcm);

    if (last)
    {
        if (sc && r.cap_bus >= 0)
        {
            ep_bus = r.cap_bus;
            ep_dev = r.cap_dev;
        }
        r.live = false;
        Check(R_CPL_ALL, true, "");
        if (r.cfg && sc)
        {
            cfg_sc_seen = true;
        }
        if (r.expect_ur || status == CPL_UNSUPPORTED)
        {
            Check(r.ur_rule, r.expect_ur == (status == CPL_UNSUPPORTED), "tag %u: %s request completed with status %u", tag,
                  r.expect_ur ? "an unsupported" : "a supported", status);
        }

        // CFG.DEV-NUM: a Type 0 one to another Device Number: completed (7.3.1)
        if (r.cfg0 && r.dev != 0 && !r.expect_ur)
        {
            Check(R_CFG_DEV_NUM, sc, "tag %u: a Type 0 Configuration Request to device %u, function 0: status %u", tag, r.dev, status);
        }

        // Configuration space
        if (r.cfg && r.fn != 0 && cfg_seen[3] && !(cfg_first[3] & 0x00800000))
        {
            Check(R_CFG_FN, status == CPL_UNSUPPORTED, "Cfg to function %u of a single-function device: status %u", r.fn,
                  status);
        }
        if (r.cfg0 && sc)
        {
            if (r.kind == REQ_IO_CFG_WR)
            {
                CfgWritten(r);
            }
            else if (data)
            {
                const PktData_t *p = &d[TLP_DATA_OFFSETCPL];
                cfg_rd_sent        = r.sent_wall;   // CFG.TXN-PENDING
                CfgRead(r.reg, (p[0] & 0xff) | ((p[1] & 0xff) << 8) | ((p[2] & 0xff) << 16) | ((uint32_t)(p[3] & 0xff) << 24));
            }
        }
    }
}

// ---- Endpoint TLPs --------------------------------------------------------

static void RxTlp(const pPkt_t pkt, const int edb)
{
    const PktData_t *d = pkt->data;
    BerTick();

    const char *bad = Framing(d, true);

    // A TLP the RC rejects (3.5.3.1), counted in every run:
    //   a bad LCRC (Bad TLP, 6.2.7)
    //   a Receiver Error (4.2.1.3, 4.2.2): a framing error, or an EDB without
    //     the inverted LCRC of a nullified TLP, as an 8b/10b code error ends it
    // It must come again whole, before any newer TLP; the RC drops those behind
    // it (DL.REPLAY-ORDER). Expected while the endpoint's error injection
    // (ChkEpErrInj()) or its line errors (A7RC_EP_LINE_ERRORS) are on. Else it
    // is a violation too (DL.LCRC, PL.FRAMING): the line is error-free.
    if (!noise_on)
    {
        std::vector<PktData_t> e = Copy(d);
        bool   cut = e.size() < 15u + 4u * TLP_HDR_4DW(d) + 6u;
        bool   lcrc_ok = !cut, inv = !cut;
        if (!cut)
        {
            size_t at = e.size() - 6;
            CalcLcrc(e.data());
            for (int i = 0; i < 4; i++)
            {
                lcrc_ok &= e[at + i] == d[at + i];
                inv     &= (~e[at + i] & 0xff) == d[at + i];
            }
        }
        bool rx_err = bad || (edb && !inv), bad_tlp = !rx_err && !edb && !lcrc_ok;
        if (rx_err || bad_tlp)
        {
            int seq = pkt->seq & 0xfff;
            ep_rej[rx_err]++;
            ber_errs += !ep_inj_on;
            if (!ep_inj_open)
            {
                ep_rej_seq  = seq;
                ep_inj_open = true;                 // the RC Naks it; it comes again
            }
            if (ep_inj_on)
            {
                Check(R_LCRC, !ep_inj_new || seq == ep_next_seq, "TLP sequence number %d corrupted, not a new one (next new: %d): "
                      "a replay must go out good", seq, ep_next_seq);
                ep_inj_seen++;
                return;
            }
        }
    }

    Check(R_FRAMING, !bad, "TLP sequence number %d: %s", pkt->seq, bad ? bad : "");
    if (bad)
    {
        return;
    }

    // LCRC: good, or inverted on a TLP nullified with EDB
    bool     has_data = d[TLP_TYPE_BYTE_OFFSET] & TL_TYPE_WRITE;
    uint32_t lcrc_at  = 15 + 4 * ((has_data ? Len(d) : 0) + TLP_HAS_DIGEST(d) + TLP_HDR_4DW(d));
    std::vector<PktData_t> c = Copy(d);
    // Shorter than its header says: with a good LCRC before END, the link layer
    // takes it (Acked, its sequence number used). It is then a Malformed TLP
    // (2.2.2), for TL.LENGTH below. Only one without room for its header and
    // LCRC is judged here.
    bool short_tlp = c.size() < lcrc_at + 5;
    if (short_tlp && c.size() < 15u + 4u * TLP_HDR_4DW(d) + 6u)
    {
        Check(R_LCRC, false, "TLP of %u symbols, LCRC expected at %u", (unsigned)c.size() - 1, lcrc_at);
        return;
    }
    // the LCRC before END, where CalcLcrc() puts it: a packet longer than its
    // header says (line noise) is judged by its last 4 symbols, not by the ones
    // where its header puts the LCRC
    size_t at = c.size() - 6;
    CalcLcrc(c.data());
    bool good = true, inverted = true;
    for (int i = 0; i < 4; i++)
    {
        good     &= c[at + i] == d[at + i];
        inverted &= (~c[at + i] & 0xff) == d[at + i];
    }
    Check(R_LCRC, edb ? inverted : good, "TLP sequence number %d, %s", pkt->seq, edb ? "EDB without the inverted LCRC" : "bad LCRC");
    if (edb || !good)
    {
        return;                                 // not a TLP the link layer takes
    }

    Check(R_TLP_EARLY, ep_init2_seen || rc_init2_sent, "TLP sequence number %d before FC_INIT2 could end", pkt->seq);

    // PM.L1-SEQ: TLP scheduling stopped from the first PM_Enter_* (5.3.2.1 step 3)
    if (pm_hs_open)
    {
        Check(R_PM_SEQ, false, "TLP %d after its PM_Enter_%s", pkt->seq & 0xfff, pm_hs_l23 ? "L23" : "L1");
    }

    // Sequence number: the next new one, or a replay
    int seq = pkt->seq & 0xfff;

    // DL.DOWN: the first since LinkUp went 0 has NEXT_TRANSMIT_SEQ 0 (3.2.1);
    // judged once, then the count goes on from it
    if (dl_down_first)
    {
        dl_down_first = false;
        Check(R_DL_DOWN, seq == 0, "its first TLP after the link went down: sequence number %d, 0 expected (the retry buffer "
              "discarded, NEXT_TRANSMIT_SEQ reset)", seq);
        ep_next_seq = seq;
    }
    if (ep_inj_open && seq == ep_rej_seq)
    {
        ep_inj_open = false;                    // a rejected TLP's replay, whole: the run goes on
        ep_rej_again++;
    }
    if (seq == ep_next_seq)
    {
        Check(R_SEQ, true, "");
        // A replay runs to the newest TLP before any new one, but may skip those
        // Acked meanwhile (3.5.2.1). One left unsent and unAcked was skipped.
        if (ep_last_rpl >= 0)
        {
            int  last  = (seq - 1) & 0xfff;
            bool acked = NotBehind(ep_acked, last, 4096) ||
                         L0Now() - ep_ack_ns <= CHK_LINK_RT_NS + CHK_TLP_MAX_SYM * ((GetLinkSpeed(chk_node) == 2) ? 2 : 4);
            Check(R_REPLAY_ORDER, acked, "TLP %d new while the replay left TLPs %d to %d unsent and unAcked", seq,
                  (ep_last_rpl + 1) & 0xfff, last);
        }
        ep_last_rpl = -1;                       // a replay after this one is a new run
        // A TLP already on its way when the Nak came may finish first (3.5.2.1)
        uint64_t sym = (GetLinkSpeed(chk_node) == 2) ? 2 : 4;
        if (rc_nak_owed && L0Now() - rc_nak_ns > CHK_LINK_RT_NS + CHK_TLP_MAX_SYM * sym)
        {
            Check(R_REPLAY_ORDER, false, "TLP %d new, before the replay the RC's Nak asked for (from %d)", seq,
                  (ep_acked + 1) & 0xfff);
            rc_nak_owed = false;
        }
        ep_next_seq  = (seq + 1) & 0xfff;
        if (L0Now() - rc_nak_ns > CHK_LINK_RT_NS + CHK_TLP_MAX_SYM * sym)
        {
            rc_nak_since = false;               // (a TLP already on its way when the Nak came keeps its excuse)
        }
        ep_tx_ns[seq] = L0Now();

        // Transaction Layer rules, once per TLP
        RxTlpHeader(d, c.size() - 1, lcrc_at);
        if ((H(d, 0) & 0x1e) == 0x0a && !short_tlp)   // a short one's data is not where its header says
        {
            RxCpl(d);
        }

        // A new TLP consumes the RC's credits
        int t = TlpFcType(d);
        ep_cons_hdr[t]  += 1;
        ep_cons_data[t] += TlpDataCredits(d);
        if (rc_fc_valid[t])
        {
            bool hdr_ok  = rc_inf_hdr[t] || ((rc_lim_hdr[t]  - ep_cons_hdr[t])  & 0xff)  <= 128;
            bool data_ok = rc_inf_data[t] || ((rc_lim_data[t] - ep_cons_data[t]) & 0xfff) <= 2048;
            Check(R_EP_CREDITS, hdr_ok && data_ok, "TLP %d of type %d: consumed %u/%u, the RC's limit %u/%u",
                  seq, t, ep_cons_hdr[t] & 0xff, ep_cons_data[t] & 0xfff, rc_lim_hdr[t], rc_lim_data[t]);
            if (t == FC_POST && hdr_ok && !rc_inf_hdr[t])
            {
                uint32_t left   = (rc_lim_hdr[t] - ep_cons_hdr[t]) & 0xff;   // for the report: starved to 0?
                ep_post_hdr_min = (left < ep_post_hdr_min) ? left : ep_post_hdr_min;
                ep_post_hdr_low = (left < ep_post_hdr_low) ? left : ep_post_hdr_low;
            }
        }
    }
    else if (NotBehind(ep_next_seq - 1, seq, 4096))
    {
        // A replay (3.5.2.1). The same run goes on in order, and may skip TLPs
        // Acked meanwhile. A new run starts at the oldest unAcked TLP, or at
        // one whose Ack was still on its way.
        int      next  = (ep_last_rpl + 1) & 0xfff;
        uint64_t sym   = (GetLinkSpeed(chk_node) == 2) ? 2 : 4;
        bool     soon  = ep_last_rpl >= 0 && L0Now() - ep_tx_ns[ep_last_rpl] <= CHK_LINK_RT_NS + 2 * CHK_TLP_MAX_SYM * sym;
        bool     go_on = soon && (seq == next || (NotBehind(seq, next, 4096) && NotBehind((ep_acked + 1) & 0xfff, seq, 4096)));
        bool     fresh = L0Now() - ep_ack_ns <= CHK_LINK_RT_NS + CHK_EP_PIPE_NS + CHK_TLP_MAX_SYM * sym;
        int      from  = fresh ? (ep_acked_prev + 1) & 0xfff : (ep_acked + 1) & 0xfff;
        if (!go_on)
        {
            Check(R_REPLAY_ORDER, NotBehind(seq, from, 4096) && NotBehind((ep_acked + 1) & 0xfff, seq, 4096),
                  "a replay from TLP %d, the oldest unAcked %d", seq, (ep_acked + 1) & 0xfff);
            ep_rpl_runs++;
            rc_nak_owed    = false;
            // Timed from its transmission or the last Ack that advanced,
            // whichever came later. An Ack still on its way (the link and a
            // TLP) has not restarted the endpoint's timer yet: the one before counts.
            uint64_t ack   = fresh ? ep_ack_prev_ns : ep_ack_ns;
            uint64_t start = (ep_tx_ns[seq] > ack) ? ep_tx_ns[seq] : ack;
            uint64_t since = L0Now() - start;
            uint64_t timer = (GetLinkSpeed(chk_node) == 2) ? CHK_REPLAY_GEN2_SYM * 2 : CHK_REPLAY_GEN1_SYM * 4;
            // Not before the timer (-0%), not after twice it (+100%) plus
            // CHK_REPLAY_SLACK_NS. After a retraining (REPLAY_NUM's rollover,
            // DL.REPLAY-NUM), the endpoint's L0 return and the replay that
            // waits for it come on top: no upper bound then.
            Check(R_REPLAY, rc_nak_since || (since >= timer && (since <= 2 * timer + CHK_REPLAY_SLACK_NS || ep_ts_since)),
                  "TLP %d sent again %llu ns after the replay timer started, no Nak asking for it, replay timer %llu ns",
                  seq, (unsigned long long)since, (unsigned long long)timer);
            if (rc_nak_since)
            {
                pr_nak_rpl.add(L0Now() - rc_nak_ns);
            }
            else
            {
                pr_timer[GetLinkSpeed(chk_node) == 2].add(since);
            }
            corr_since  |= !rc_nak_since;        // the endpoint's Replay Timer Timeout: Correctable
            if (!rc_nak_since)
            {
                ErrExpect(EM_COR, Now());
            }
            rc_nak_since = false;               // a Nak excuses one replay
            // REPLAY_NUM rolls over on the 4th replay without progress, and the
            // link retrains before that replay goes (3.5.2.1). A replay that
            // starts while an advancing Ack is on its way (fresh) may count
            // before or after that Ack reset REPLAY_NUM. So both counts are
            // kept, [0] with it and [1] without; a violation must hold under both.
            bool fourth = false;
            for (int i = 0; i < 2; i++)
            {
                if ((i == 0 || !fresh) && ++ep_rpl_noprog[i] == 4)
                {
                    fourth           = true;
                    ep_rpl_ok[i]    &= ep_ts_since;
                    ep_rpl_noprog[i] = 0;
                }
            }
            if (fourth)
            {
                Check(R_REPLAY_NUM, ep_rpl_ok[0] || ep_rpl_ok[1],
                      "TLP %d: the 4th replay without an Ack that advanced, and no retraining (TS1) before it", seq);
                if (!ep_rpl_ok[0] && !ep_rpl_ok[1])
                {
                    ep_rpl_ok[0] = ep_rpl_ok[1] = true;   // reported: start again
                }
            }
            ep_ts_since = false;
        }
        // DL.RSVD-RX: a TLP the RC's Ack with reserved bits set covered
        if (ack_rsvd_open && NotBehind(ack_rsvd_seq, seq, 4096))
        {
            Check(R_DL_RSVD_RX, false, "TLP %d sent again after the RC's Ack %d with reserved bits set: the Ack was not taken",
                  seq, ack_rsvd_seq);
            ack_rsvd_open = false;
        }
        ep_last_rpl   = (seq == ((ep_next_seq - 1) & 0xfff)) ? -1 : seq;   // the newest TLP ends the replay
        ep_tx_ns[seq] = L0Now();
        ep_rpl_tlps++;
    }
    else if (ep_inj_open)
    {
        return;                                 // behind a corrupted TLP: dropped by the RC, taken from the replay
    }
    else
    {
        Check(R_SEQ, false, "TLP %d, expected %d", seq, ep_next_seq);
        // in the noise (PL.NOISE): the TLPs before it were lost on the line,
        // so the RC drops it too (3.5.3.1) and takes it from the replay
        if (noise_on)
        {
            return;
        }
        ep_next_seq = (seq + 1) & 0xfff;
    }
}

// ---- RC packets -----------------------------------------------------------

// A DLLP Type of Table 3-1 for VC0: Ack, Nak, PM, Vendor Specific, InitFC1/2
// and UpdateFC of P, NP, Cpl
static bool DllpOurs(const int type)
{
    bool fc = (type & 0xc0) && (type & 0x30) != 0x30;
    return type == DL_ACK || type == DL_NAK || type == 0x20 || type == 0x21 || type == 0x23 || type == 0x24 || type == 0x30 ||
           (fc && !(type & DL_VC_BITS));
}

static void TxPkt(const pPkt_t pkt)
{
    const PktData_t *d = pkt->data;

    // Self-check: the model's own framing
    const char *bad = Framing(d, pkt->seq != DLLP_SEQ_ID);
    if (bad)
    {
        VPrint("**** ERROR: RC model self-check at %.3f us: its %s %d: %s\n", Now() / 1000.0,
               pkt->seq == DLLP_SEQ_ID ? "DLLP type" : "TLP", pkt->seq == DLLP_SEQ_ID ? (int)(d[1] & 0xff) : pkt->seq, bad);
        model_errors++;
    }
    uint32_t t = H(d, 0) & 0x1f, n = GET_TLP_LENGTH(d) ? GET_TLP_LENGTH(d) : 1024;
    bool malformed = (rc_fault_arm & CHK_FAULT_MALFORMED) != 0;   // Malformed on purpose
    if (pkt->seq != DLLP_SEQ_ID && (t == 0x00 || t == 0x01) && !malformed &&
        (((H(d, 0) & TL_TYPE_WRITE) ? n * 4 > chk_mps : n * 4 > CHK_MRRS_BYTES) ||
         (GET_TLP_ADDRESS(d) & 0xffc) + n * 4 > 4096))
    {
        VPrint("**** ERROR: RC model self-check at %.3f us: its TLP %d, Fmt/Type 0x%02x, %u DW at 0x%llx: over MPS/MRRS or across 4 KB\n",
               Now() / 1000.0, pkt->seq, H(d, 0), n, (unsigned long long)GET_TLP_ADDRESS(d));
        model_errors++;
    }
    // ... its CplDs: at most MPS; one that is not the read's last ends on
    // the Root Port's RCB, 64 bytes (2.3.1.1), whatever split size it uses
    if (pkt->seq != DLLP_SEQ_ID && H(d, 0) == 0x4a && !malformed)
    {
        uint32_t bc   = ((H(d, 6) & 0xf) << 8) | H(d, 7);
        uint32_t la   = H(d, 11) & 0x7f;
        uint32_t data = n * 4 - (la & 3);
        bc            = bc ? bc : 4096;
        if (n * 4 > (uint32_t)chk_mps || (bc > data && (la + data) % CHK_RC_RCB_BYTES))
        {
            VPrint("**** ERROR: RC model self-check at %.3f us: its CplD %d, %u DW, Byte Count %u, Lower Address 0x%02x: over "
                   "MPS, or a split off the RCB\n", Now() / 1000.0, pkt->seq, n, bc, la);
            model_errors++;
        }
    }

    if (pkt->seq == DLLP_SEQ_ID && (rc_fault_arm & FAULT_TX_BAD_DLLP))
    {
        rc_fault_arm &= ~FAULT_TX_BAD_DLLP;     // sent with a bad CRC: the endpoint drops it
        corr_since    = true;                   // its Bad DLLP
        ErrExpect(EM_COR, Now());
        return;
    }
    if (pkt->seq == DLLP_SEQ_ID && (rc_fault_arm & CHK_FAULT_DLLP_RSVD) && !DllpOurs(d[1] & 0xff))
    {
        dllp_rsvd_sent++;                       // DL.RSVD-RX: the endpoint discards it; the RC's own view unchanged
        return;
    }
    if (pkt->seq == DLLP_SEQ_ID)
    {
        int type = d[1] & 0xff;
        int base = ((type & 0x40) || (type & 0x80)) ? (type & 0xf8) : type;
        if (type == DL_PM_REQ_ACK && pm_hs_open)
        {
            pm_rc_ack = true;                   // PM.L1-SEQ: the endpoint's EIOS may follow
        }
        if (base == DL_ACK || base == DL_NAK)
        {
            int      a     = ((d[3] & 0xf) << 8) | (d[4] & 0xff);

            // DL.RSVD-RX: the RC's Ack with reserved bits set (FAULT_TX_ACK_RSVD):
            // what it Acks must not come again
            if ((rc_fault_arm & FAULT_TX_ACK_RSVD) && ((d[2] & 0xff) || (d[3] & 0xf0)))   // an Ack or a Nak
            {
                rc_fault_arm &= ~FAULT_TX_ACK_RSVD;
                ack_rsvd_open = true;
                ack_rsvd_seq  = a;
            }

            // The RC's Ack for a TLP the endpoint never sent (ChkFault()): a
            // Data Link Protocol Error, discarded, logged Fatal (3.5.2.1)
            if ((rc_fault_arm & CHK_FAULT_ACK_UNSENT) && a != ((ep_next_seq - 1) & 0xfff) &&
                NotBehind(a, (ep_next_seq - 1) & 0xfff, 4096))
            {
                rc_fault_arm &= ~CHK_FAULT_ACK_UNSENT;
                fatal_since   = true;
                ErrExpect(EM_FATAL, Now());
                return;
            }
            // The replay timer's late bound: an unAcked TLP waits at most
            // twice the timer for its replay (3.5.2.1, +100%)
            int      old   = (ep_acked + 1) & 0xfff;
            uint64_t timer = (GetLinkSpeed(chk_node) == 2) ? CHK_REPLAY_GEN2_SYM * 2 : CHK_REPLAY_GEN1_SYM * 4;
            if (old != ep_next_seq && NotBehind((ep_next_seq - 1) & 0xfff, old, 4096))
            {
                uint64_t start = (ep_tx_ns[old] > ep_ack_ns) ? ep_tx_ns[old] : ep_ack_ns;
                uint64_t wait  = L0Now() - start;
                Check(R_REPLAY, wait <= 2 * timer + CHK_REPLAY_SLACK_NS, "TLP %d unAcked for %llu ns, not sent again, replay timer %llu ns",
                      old, (unsigned long long)wait, (unsigned long long)timer);
            }
            if (base == DL_NAK)
            {
                rc_naks++;
                rc_nak_ns    = L0Now();
                // TLPs after it to send again; a Nak of the newest TLP
                // acknowledges it and owes none, so it excuses no replay
                rc_nak_owed  = a != ((ep_next_seq - 1) & 0xfff);
                rc_nak_since = rc_nak_owed;
            }
            // Ack and Nak both acknowledge up to a
            if (a != ep_acked && NotBehind(a, ep_acked, 4096))
            {
                ep_acked_prev  = ep_acked;
                ep_acked       = a;
                ep_ack_prev_ns = ep_ack_ns;
                ep_ack_ns      = L0Now();
                ep_rpl_noprog[0] = ep_rpl_noprog[1] = 0;   // forward progress: REPLAY_NUM back to 0
                ep_rpl_ok[0]     = ep_rpl_ok[1]     = true;
            }
        }
        else if (base == DL_INITFC2_P || base == DL_INITFC2_NP || base == DL_INITFC2_CPL)
        {
            rc_init2_sent = true;
        }
        // VC0's only: DllpRsvd()'s VC1 UpdateFCs of 0 credits would read as infinite
        if ((type & 7) == 0 && (base == DL_INITFC1_P || base == DL_INITFC1_NP || base == DL_INITFC1_CPL ||
                                base == DL_UPDATEFC_P || base == DL_UPDATEFC_NP || base == DL_UPDATEFC_CPL))
        {
            int      t = (base >> 4) & 3;
            uint32_t hdr, data;
            FcFields(d, &hdr, &data);
            if (!rc_fc_valid[t])               // InitFC1: infinite is 0 here only; a running limit wraps through 0
            {
                rc_inf_hdr[t]  = hdr == FC_INFINITE_CREDITS;
                rc_inf_data[t] = data == FC_INFINITE_CREDITS;
            }
            if (!rc_fc_valid[t] || base >= DL_UPDATEFC_P)
            {
                rc_lim_hdr[t]  = hdr;
                rc_lim_data[t] = data;
                rc_fc_valid[t] = true;
            }
        }
        return;
    }

    // A TLP: new ones consume the endpoint's credits, and wait for an Ack
    int seq = pkt->seq & 0xfff;
    dl_down_open = false;                       // DL.DOWN: Acks from now on are for these

    // The RC's last Completion to one of the endpoint's requests
    if (seq == ((rc_last_seq + 1) & 0xfff) && (H(d, 0) & 0x1f) == 0x0a && ep_bus >= 0 &&
        (uint32_t)((H(d, 8) << 8) | H(d, 9)) == (uint32_t)((ep_bus << 8) | (ep_dev << 3)))
    {
        uint32_t bc = ((H(d, 6) & 0xf) << 8) | H(d, 7);
        if (!(rc_fault_arm & CHK_FAULT_CPL_UNEXP))   // an Unexpected Completion completes none of its requests
        {
            ep_np_done += !(H(d, 0) & TL_TYPE_WRITE) || (bc ? bc : 4096) <= Len(d) * 4;
        }
        // TL.REQ-TAG: its tag free again after its last Completion (its bytes
        // from the Lower Address on are all that is left)
        if (!(H(d, 0) & TL_TYPE_WRITE) || (bc ? bc : 4096) <= Len(d) * 4 - (H(d, 11) & 3))
        {
            cto_cause            |= CtoWaited(ep_req[H(d, 10)]);   // TL.CTO-SENT: it may have timed out first
            ep_req[H(d, 10)].live = false;
            // CFG.TXN-PENDING: over; after an Unexpected Completion the request
            // it hit may be outstanding until its timeout or its own Completion
            ep_np_end_ns = std::max<uint64_t>(ep_np_end_ns, Now() + ((rc_fault_arm & CHK_FAULT_CPL_UNEXP) ? CHK_CTO_MAX_NS : 0));
        }
        // TL.CPL-RX: what the endpoint's next Status read must show (7.5.1.2)
        uint32_t st = H(d, 6) >> 5;
        bool     ep = (H(d, 0) & TL_TYPE_WRITE) && (H(d, 2) & 0x40);
        rxcpl_ur     |= st == CPL_UNSUPPORTED;
        rxcpl_ca     |= st == CPL_ABORT;
        rxcpl_poison |= ep;
        // a poisoned or an Unexpected Completion (CHK_FAULT_CPL_UNEXP): Non-Fatal,
        // or with Role-Based Error Reporting Advisory (6.2.3.2.4)
        if (ep || (rc_fault_arm & CHK_FAULT_CPL_UNEXP))
        {
            rc_fault_arm &= ~CHK_FAULT_CPL_UNEXP;
            rxcpl_err_nf  = true;
            if (!EpRber())
            {
                ErrExpect(EM_NF, Now());
            }
        }
    }
    // A Malformed TLP on purpose (ChkFault(CHK_FAULT_MALFORMED)): dropped, no
    // Completion, its data never read back; Fatal (2.2.2, 2.2.3, 2.3, 6.2.7). Its
    // credits are not judged after one whose Length or Type the endpoint cannot
    // take as sent
    if (seq == ((rc_last_seq + 1) & 0xfff) && (rc_fault_arm & CHK_FAULT_MALFORMED))
    {
        rc_fault_arm &= ~CHK_FAULT_MALFORMED;
        fatal_since   = true;
        ErrExpect(EM_FATAL, Now());
        uint32_t sym = 0;
        while (d[sym] != PKT_TERMINATION)
        {
            sym++;
        }
        uint32_t hdr  = TLP_HDR_4DW(d) ? 16 : 12;
        uint32_t wire = (sym > 8 + hdr) ? (sym - 8 - hdr) / 4 : 0;    // DWs after the header: STP, sequence, LCRC, END
        bool     wr   = H(d, 0) & TL_TYPE_WRITE;
        uint32_t ft   = H(d, 0), ty = ft & 0x1f;
        bool     def  = ((ty == 0x00 || ty == 0x01) && (ft >> 5) <= 3) || ty == 0x04 || ty == 0x05 || ty == 0x02 ||
                        (ty & 0x18) == 0x10;      // a Message on TC 1-7 (2.2.8.2, 2.2.8.3): its Type is defined
        mal_pme      |= (ty & 0x18) == 0x10 && H(d, 7) == MSG_PME_OFF;
        if (!def || wire != (wr ? Len(d) : 0) + TLP_HAS_DIGEST(d))
        {
            fc_mal_off    = true;
        }
        if (wr)
        {
            uint64_t a = GET_TLP_ADDRESS(d) & ~3ull;
            uint32_t n = (wire < Len(d)) ? wire : Len(d);
            const PktData_t *p = GET_TLP_PAYLOAD_PTR(d);
            for (uint32_t i = 0; i < 4 * n; i++)
            {
                nowrite[a + i] = {(uint8_t)(p[i] & 0xff), R_MALFORMED};
            }
        }
        if (!wr && (ty & 0x18) != 0x10)
        {
            mal_tag       = H(d, 6);            // a non-posted one: no Completion may answer it
            mal_tag_until = Now() + 200000;
        }
        Check(R_MALFORMED, true, "");
        int t = TlpFcType(d);
        RcConsume(d, seq);
    }
    // A posted request with the memory space off (CHK_FAULT_UR_DROP): a UR,
    // dropped (TL.UR-STATE, CFG.ERR-STATUS, TL.ERR-MSG)
    else if (seq == ((rc_last_seq + 1) & 0xfff) && (rc_fault_arm & CHK_FAULT_UR_DROP) && (H(d, 0) & 0xdf) == 0x40)
    {
        rc_fault_arm &= ~CHK_FAULT_UR_DROP;
        ur_since     |= UR_P;
        ErrExpect(EM_NF, Now(), true);
        uint64_t a = GET_TLP_ADDRESS(d) & ~3ull;
        const PktData_t *p = GET_TLP_PAYLOAD_PTR(d);
        for (uint32_t i = 0; i < 4 * Len(d); i++)
        {
            nowrite[a + i] = {(uint8_t)(p[i] & 0xff), R_UR_STATE};
        }
        int t = TlpFcType(d);
        RcConsume(d, seq);
    }
    // DL.BAD-TLP: the replay after the endpoint's Nak
    if (nak_sched_seq >= 0 && !nak_replay_ns && seq == ((nak_sched_seq + 1) & 0xfff))
    {
        nak_replay_ns = L0Now();
    }
    // A symbol from the wrong disparity column, or an END in no column
    // (serial): a Receiver Error. The endpoint drops the TLP and Naks it with
    // the last good one (4.2.1.3, 3.5.3.1). The fault went into the first new
    // TLP after which it no longer waits; one with no symbol to take it passes it on.
    int sym_fault = rc_fault_arm & (FAULT_TX_BAD_DISP | FAULT_TX_BAD_CODE);
    if (seq == ((rc_last_seq + 1) & 0xfff) && sym_fault && !(GetFaults(chk_node) & sym_fault))
    {
        rc_bad_seq    = seq;
        rc_fault_arm &= ~sym_fault;
        corr_since    = true;                   // the endpoint's Receiver Error
        ErrExpect(EM_COR, Now());
    }
    // A bad LCRC, or a sequence number one ahead on the wire: the endpoint
    // Naks, with the last good one (3.5.3.1)
    else if (seq == ((rc_last_seq + 1) & 0xfff) && (rc_fault_arm & (FAULT_TX_BAD_LCRC | FAULT_TX_SEQ_SKIP)))
    {
        rc_bad_seq    = seq;
        rc_fault_arm &= (rc_fault_arm & FAULT_TX_BAD_LCRC) ? ~FAULT_TX_BAD_LCRC : ~FAULT_TX_SEQ_SKIP;
        corr_since    = true;                   // the endpoint's Bad TLP
        ErrExpect(EM_COR, Now());
    }
    // Its END sent as PAD (FAULT_TX_BAD_FRAME): a framing error, a Receiver
    // Error; the endpoint drops the TLP and Naks it (4.2.2, 3.5.3.1)
    else if (seq == ((rc_last_seq + 1) & 0xfff) && (rc_fault_arm & FAULT_TX_BAD_FRAME))
    {
        rc_bad_seq    = seq;
        rc_bad_frame  = true;
        rc_fault_arm &= ~FAULT_TX_BAD_FRAME;
        corr_since    = true;                   // the endpoint's Receiver Error
        ErrExpect(EM_COR, Now());
    }
    else if (seq == rc_last_seq && (rc_fault_arm & FAULT_TX_DUP))
    {
        rc_dup_seq    = seq;
        rc_dup_ns     = L0Now();
        rc_dup_gen    = GetLinkSpeed(chk_node);
        rc_fault_arm &= ~FAULT_TX_DUP;
    }
    if (seq == ((rc_last_seq + 1) & 0xfff))
    {
        int t = TlpFcType(d);
        RcConsume(d, seq);
        // FC.RETURN-10US: its time; its last posted header credit used
        if (t == FC_POST)
        {
            rc_p_sent_ns[rc_cons_hdr[t] & 0xff] = L0Now();
        }
        if (t == FC_POST && ep_init1_valid[t] && ep_init1_hdr[t] != FC_INFINITE_CREDITS &&
            ((ep_lim_hdr[t] - rc_cons_hdr[t]) & 0xff) == 0 && !rc_p_block_ns)
        {
            rc_p_block_ns = L0Now();
        }
        BdCredits();
        // BarDma(): each new CplD, and the gap before it
        if (bd_open && (H(d, 0) & 0xdf) == 0x4a)
        {
            uint64_t gap = Now() - bd_last;
            bd.gap_ns    = (gap > bd.gap_ns) ? gap : bd.gap_ns;
            bd_last      = Now();
            bd.cpld++;
            bd.bytes += 4 * Len(d);
        }
        TxRequest(d);

        // The posted-write probe (ChkBurst()): the burst's new MWr, each at its END
        if (pr_burst_bar >= 0 && (H(d, 0) & 0xdf) == 0x40)
        {
            PrBurst &pb  = pr_burst[pr_burst_bar];
            uint32_t sym = 0;
            while (d[sym] != PKT_TERMINATION)
            {
                sym++;
            }
            if (pb.n++)
            {
                pb.bytes += 4 * Len(d);
                pb.sym   += sym;
            }
            else
            {
                pb.first = Now();
            }
            pb.last = Now();
            pb.gen  = GetLinkSpeed(chk_node);
        }
    }
    // Timed from its last transmission; a replay of a TLP Acked meanwhile
    // (a repeated Nak) needs no Ack
    if (seq != rc_acked && NotBehind(seq, rc_acked, 4096))
    {
        rc_tx_ns[seq]   = L0Now();
        rc_tx_wall[seq] = Now();
        rc_tx_gen[seq]  = GetLinkSpeed(chk_node);
        rc_pending[seq] = true;
    }
}

// ---- Monitor --------------------------------------------------------------

// ---- Physical Layer: ordered sets (SetOsMonitor()) and the LTSSM --------------

static uint64_t pl_l0_ns       = 0;         // GetLtssmL0Ns() last seen: a new value, back in L0
static int      pl_speed       = 0;         // the link speed in the last L0
static bool     pl_ep_training = false;     // the endpoint sent TS1/TS2 since the link was last in L0
static uint64_t pl_ep_ts_ns    = 0;         // ... its last one's time
static bool     pl_rec_spdchg  = false;     // ... TS2 with speed_change, and the rates they advertised
static int      pl_rec_rates   = 0;
static int      pl_train_rates = -1;        // the rates advertised in Polling and Configuration
static int      pl_cfg_link[MAX_LINK_WIDTH], pl_cfg_lane[MAX_LINK_WIDTH];   // set in Configuration
static bool     pl_cfg_set     = false;     // the link has been in L0: Link and Lane Numbers set
static uint64_t pl_skp_base    = 0;         // the last SKP in this L0 (or L0 entry), when
static unsigned pl_skp_n       = 0;         // SKP Ordered Sets in L0, and L0 time in Symbol Times (L0Now()):
static uint64_t pl_l0_sym      = 0;         // the periods before this one, and this one's start and Symbol Time
static uint64_t pl_l0_from     = 0, pl_l0_sym_ns = 4;
static unsigned pl_l0_periods  = 0;
static uint64_t pl_skp_min     = ~0ull, pl_skp_max = 0;
static bool     pl_skp_first   = false;     // the next SKP is the first of this L0
static unsigned pl_skp_idle    = 0;         // SKPs back to back at L0 entry, from the endpoint's Idle state: not counted
static bool     pl_ep_eidle    = false;     // the endpoint electrically idle in Recovery (its EIOS, Recovery.Speed) or in training (to Detect)
static bool     pl_skp_rec     = false;     // the next SKP falls due in Recovery: CHK_SKP_REC_SYM
static bool     pl_ep_pkt      = false;     // a packet from the endpoint since its last TS1/TS2 (in L0)
static int      pl_state       = -1;        // the RC's LTSSM state at the last callback
static unsigned pl_eios_n      = 0;         // EIOS in the burst open (0: none), the last one's time,
static uint64_t pl_eios_ns     = 0;         // the rate at the first, and the shortest idle after
static int      pl_eios_gen    = 0;
static uint64_t pl_eios_min    = 0;
static bool     pl_eios_spdchg = false;     // TS2s with speed_change since L0 or the last idle, how many
static unsigned pl_eios_sc_n   = 0;
static uint64_t pl_rec_ns      = 0;         // the RC entered Recovery, or the endpoint last left idle,
static bool     pl_rec_ts2     = false;     // and the endpoint sent TS2 since (in RcvrCfg)

// PL.TS-COUNT, the endpoint's TS1/TS2 on lane 0: Polling.Active's TS1 from
// Detect on (armed until its first TS2); a run of TS2, counted from the RC's
// first TS2 of the phase (GetLtssmTs2Ns()), with PAD for a Link number in
// Polling.Configuration; its last TS1/TS2, and the SKPs since, for the Idle
// data before its first packet; the least of each, for the report
static bool     pl_tsc_poll    = true;
static unsigned pl_tsc_slack   = 0;         // TS1s the RC may miss: on the serial line, the first after electrical idle (a link down)
static unsigned pl_tsc_ts1     = 0;
static bool     pl_tsc_run     = false;
static bool     pl_tsc_pad     = false;
static int      pl_tsc_where   = 0;         // the RC's LTSSM state as the run began
static uint64_t pl_tsc_from    = 0;
static unsigned pl_tsc_ts2     = 0;
static uint64_t pl_tsc_ts_ns   = 0;
static uint64_t pl_tsc_skp_ns[4];
static unsigned pl_tsc_skp_n   = 0;
static unsigned pl_tsc_min_ts1 = ~0u, pl_tsc_min_ts2 = ~0u, pl_tsc_min_idle = ~0u;

static uint64_t PlSym(void)
{
    return (GetLinkSpeed(chk_node) == 2) ? 2 : 4;
}

static void PlNoiseDue(void);
static void PlPerst(const char *what, const pTS_t ts, const bool ts1);

// Back in L0: the speed change the Recovery made, and a new SKP interval
static void PlTick(void)
{
    PlNoiseDue();
    uint64_t l0 = GetLtssmL0Ns(chk_node);
    if (l0 == pl_l0_ns || GetLtssmState(chk_node) != CHK_LTSSM_L0)
    {
        return;
    }
    // PL.L1-EXIT: back in L0 from L1 with LinkUp held (a link down judges it
    // too: ChkLinkDown())
    if (pm_low && !pm_low_l23)
    {
        Check(R_PL_L1_EXIT, true, "");
        pm_low = false;
    }
    int spd = GetLinkSpeed(chk_node);
    if (pl_cfg_set && spd != pl_speed)
    {
        Check(R_PL_SPEED, spd == 1 || (pl_rec_spdchg && (pl_rec_rates & 4)),
              "Gen%d to Gen%d: the endpoint's TS2s %s speed_change, advertised rates 0x%02x", pl_speed, spd,
              pl_rec_spdchg ? "with" : "without", pl_rec_rates);
    }
    pl_speed       = spd;
    pl_l0_ns       = l0;
    pl_cfg_set     = true;
    pl_ep_training = pl_rec_spdchg = pl_eios_spdchg = false;
    pl_rec_rates   = 0;
    pl_eios_sc_n   = 0;
    pl_skp_base    = l0;
    pl_skp_first   = true;
    if (pl_l0_periods++)
    {
        pl_l0_sym += (L0Now() - pl_l0_from) / pl_l0_sym_ns;
    }
    pl_l0_from   = L0Now();
    pl_l0_sym_ns = PlSym();
}

// The endpoint out of electrical idle (any ordered set or packet): the EIOS
// burst before it, and the idle time
static void PlEiosEnd(uint64_t now)
{
    if (!pl_eios_n)
    {
        return;
    }
    // Idle until its receivers are, then the minimum: from the later EIOS, its own or the RC's
    uint64_t rc   = GetLtssmEiosNs(chk_node);
    uint64_t base = (rc > pl_eios_ns) ? rc : pl_eios_ns;
    Check(R_PL_EIOS, pl_eios_n >= (unsigned)pl_eios_gen, "%u EIOS in a row at Gen%d", pl_eios_n, pl_eios_gen);
    Check(R_PL_EIOS, rc > pl_rec_ns, "out of electrical idle before the RC went idle");
    Check(R_PL_EIOS, now - base >= pl_eios_min, "out of electrical idle %llu ns after the last EIOS (%s), at least %llu",
          (unsigned long long)(now - base), (rc > pl_eios_ns) ? "the RC's" : "its own", (unsigned long long)pl_eios_min);
    pl_eios_n  = 0;
    pl_rec_ns  = now;
    pl_rec_ts2 = false;
}

// PL.TS-COUNT: the TS2 run ends, the endpoint leaves the state: at least 16
// TS2 after one received (4.2.6.2.3, 4.2.6.3.5, 4.2.6.4.3). The checker
// sees the RC's side: it counts those that reached the RC from the RC's first
// TS2 of the phase on, so the link's round trip counts too
static const char *PlTs2Where(void)
{
    return pl_tsc_pad ? "Polling.Configuration" :
           (pl_tsc_where == CHK_LTSSM_CONFIG) ? "Configuration.Complete" : "Recovery.RcvrCfg";
}

static void PlTs2Run(const char *until)
{
    Check(R_PL_TS_COUNT, pl_tsc_ts2 >= CHK_CFG_TS2, "%s: %u TS2 from the RC's first TS2 to its %s, at least %d",
          PlTs2Where(), pl_tsc_ts2, until, CHK_CFG_TS2);
    pl_tsc_min_ts2 = (pl_tsc_ts2 < pl_tsc_min_ts2) ? pl_tsc_ts2 : pl_tsc_min_ts2;
    pl_tsc_run     = false;
}

// ... a TS1/TS2 from the endpoint, lane 0
static void PlTsCount(const int type, const pTS_t ts, const uint64_t now)
{
    bool pad = ts->linknum == CHK_PAD;
    // Extended Synch set (ChkExtSynch()): at least 1024 TS1 in Recovery.RcvrLock
    // before its first TS2 (4.2.6.4.1, 7.8.7)
    if (xs_on && !pad)
    {
        if (type == TS1_ID)
        {
            xs_ts1++;
        }
        else if (xs_ts1)
        {
            Check(R_PL_TS_COUNT, xs_ts1 + pl_tsc_slack >= 1024, "Recovery.RcvrLock with Extended Synch set: %u TS1 before its "
                  "first TS2, at least 1024", xs_ts1);
            xs_judged++;
            xs_ts1 = 0;
        }
    }
    if (type == TS1_ID)
    {
        // Polling.Active (4.2.6.2.1): TS1 with Link and Lane PAD, in a row
        if (pl_tsc_poll)
        {
            pl_tsc_ts1 = (pad && ts->lanenum == CHK_PAD) ? pl_tsc_ts1 + 1 : 0;
        }
        // Polling.Configuration ends with its first TS1 of Configuration
        // (Linkwidth.Start). Configuration.Complete and Recovery.RcvrCfg end in
        // TS1 only on a timeout or a Link number changed: no count
        if (pl_tsc_run && pl_tsc_pad)
        {
            PlTs2Run("first TS1 of Configuration");
        }
        pl_tsc_run = false;
    }
    else
    {
        // ... its first TS2, PAD: on to Polling.Configuration. With a Link
        // number it never was in Polling: the count starts again
        if (pl_tsc_poll && pad)
        {
            Check(R_PL_TS_COUNT, pl_tsc_ts1 + pl_tsc_slack >= CHK_POLL_TS1, "Polling.Active: %u TS1 before its first TS2, at least %d",
                  pl_tsc_ts1, CHK_POLL_TS1);
            pl_tsc_min_ts1 = (pl_tsc_ts1 < pl_tsc_min_ts1) ? pl_tsc_ts1 : pl_tsc_min_ts1;
            pl_tsc_poll    = false;
        }
        pl_tsc_ts1 = 0;
        // A run of TS2, counted from the RC's first TS2 of the phase; again
        // from its next phase's
        uint64_t from = GetLtssmTs2Ns(chk_node);
        if (!pl_tsc_run)
        {
            pl_tsc_pad   = pad;
            pl_tsc_where = GetLtssmState(chk_node);
        }
        if (!pl_tsc_run || from != pl_tsc_from)
        {
            pl_tsc_ts2  = 0;
            pl_tsc_from = from;
        }
        pl_tsc_run  = true;
        pl_tsc_ts2 += from && now >= from;
    }
    pl_tsc_ts_ns = now;
    pl_tsc_skp_n = 0;
}

// ... its first TLP or DLLP after a TS2 run (Configuration.Complete or
// Recovery.RcvrCfg). Judged: the TS2 count, then at least 16 Idle data
// symbols after one received (4.2.6.3.6, 4.2.6.4.4). Idle data is no ordered
// set, so it is timed: from its last TS1/TS2, or the RC's first Idle data if
// later, to the packet's start (here at its end, less its own symbols).
// Each SKP Ordered Set between takes 4 Symbol Times off.
static void PlTsCountPkt(const PktData_t *d, const bool dllp, const uint64_t now)
{
    if (!pl_tsc_run || pl_tsc_pad)
    {
        pl_tsc_run = false;
        return;
    }
    const char *where = (pl_tsc_where == CHK_LTSSM_CONFIG) ? "Configuration.Idle" : "Recovery.Idle";
    PlTs2Run(dllp ? "first DLLP" : "first TLP");
    uint64_t idle = GetLtssmLastIdleNs(chk_node);
    uint64_t from = (idle > pl_tsc_ts_ns) ? idle : pl_tsc_ts_ns;
    uint64_t sym  = PlSym();
    uint64_t len  = 0;
    while (d[len] != PKT_TERMINATION)
    {
        len++;
    }
    uint64_t pkt  = (len + ChkWidth() - 1) / ChkWidth() * sym;
    uint64_t n    = (now > from + pkt) ? (now - from - pkt) / sym : 0;
    for (unsigned s = 0; s < pl_tsc_skp_n; s++)
    {
        if (pl_tsc_skp_ns[s] > from)
        {
            n = (n > 4) ? n - 4 : 0;
        }
    }
    Check(R_PL_TS_COUNT, n >= CHK_IDLE_SYM, "%s: %llu Idle data symbols from %s to its first %s, at least %d", where,
          (unsigned long long)n, (idle > pl_tsc_ts_ns) ? "the RC's first" : "its last TS", dllp ? "DLLP" : "TLP",
          CHK_IDLE_SYM);
    pl_tsc_min_idle = (n < pl_tsc_min_idle) ? (unsigned)n : pl_tsc_min_idle;
}

// PL.OS-ONLY: an ordered set from the endpoint cut short, or a symbol outside
// any right after one, lane 0, while it trains (its TS since the last L0) and
// the RC is in Polling, Configuration or Recovery. Idle data is its own after
// a TS2 in Configuration.Idle or Recovery.Idle (4.2.6.3.6, 4.2.6.4.4), and
// after an EIOS the line is electrically idle
static void PlOsOnly(const int type)
{
    int st = GetLtssmState(chk_node);
    if (!pl_ep_training || (st != CHK_LTSSM_POLLING && st != CHK_LTSSM_CONFIG && st != CHK_LTSSM_RECOVERY) || pl_os_last == IDL)
    {
        return;
    }
    if (type == OS_STRAY && pl_os_last == TS2_ID && st != CHK_LTSSM_POLLING)
    {
        return;
    }
    Check(R_PL_OS_ONLY, false, "%s in LTSSM state %d, after its %s", type == OS_CUT ? "an ordered set cut short" :
          "a symbol outside any ordered set", st, pl_os_last == TS1_ID ? "TS1" : pl_os_last == TS2_ID ? "TS2" : "training");
}

// The windows the tester opened, on an ordered set from the endpoint, lane 0:
// PL.HOT-RESET, PL.DISABLED, PL.LOOPBACK, PL.RX-L0S, PM.L1-SEQ (its EIOS).
// True when the ordered set is judged here only (a TS with Hot Reset, Disable
// Link or Loopback; an EIOS that ends a PM handshake or begins Disabled)
static bool PlWindows(const int type, const pTS_t ts, const int st, const uint64_t now)
{
    int ctl = ts ? ts->control & 0xff : 0;
    // PL.RX-L0S: no Recovery (its TS1/TS2) while the RC goes in and out of L0s
    l0s_ts |= l0s_open && (type == TS1_ID || type == TS2_ID);
    // PL.HOT-RESET: its TS1 with Hot Reset and its numbers; then 2 ms after the
    // RC left Hot Reset its first without: Detect, Polling
    if (hr_open && type == TS1_ID && (ctl & 0x01))
    {
        hr_echo  = true;
        hr_nums &= !pl_cfg_set || (ts->linknum == pl_cfg_link[0] && ts->lanenum == pl_cfg_lane[0]);
        return true;
    }
    if (hr_open && hr_end && (type == TS1_ID || type == TS2_ID))
    {
        uint64_t held = now - hr_end;
        Check(R_PL_HOT_RESET, hr_echo && hr_nums && held >= CHK_HOT_RESET_NS,
              "the endpoint's TS%d without Hot Reset %.3f us after the RC left Hot Reset: %s", type == TS1_ID ? 1 : 2, held / 1000.0,
              !hr_echo ? "it sent no TS1 with Hot Reset" : !hr_nums ? "its TS1 with Hot Reset had other Link or Lane numbers" :
              "less than 2 ms in Hot Reset");
        hr_open = false;
    }
    // PL.DISABLED: 16 to 32 TS1 with Disable Link, EIOS, electrical idle, then
    // Detect: its first TS1 with PAD judges
    if (dis_open && type == TS1_ID && (ctl & 0x02))
    {
        dis_n++;
        dis_after |= dis_eios;
        return true;
    }
    if (dis_open && type == IDL)
    {
        dis_eios = true;
        pl_eios_n = 0;
        return true;
    }
    if (dis_open && (type == TS1_ID || type == TS2_ID || type == SKP))
    {
        bool pad = type == TS1_ID && ts->linknum == CHK_PAD && ts->lanenum == CHK_PAD;
        if (!pad && st == CHK_LTSSM_DISABLED)
        {
            dis_after |= dis_eios;              // not idle after its EIOS
            return true;
        }
        if (pad || st == CHK_LTSSM_POLLING || st == CHK_LTSSM_CONFIG)
        {
            Check(R_PL_DISABLED, dis_eios && !dis_after && dis_n >= 16 && dis_n <= 32,
                  "the endpoint in Disabled: %u TS1 with Disable Link (16 to 32), %s%s", dis_n, dis_eios ? "its EIOS" : "no EIOS",
                  dis_after ? ", then not electrically idle" : "");
            dis_open = false;
        }
    }
    // PL.LOOPBACK: the RC's Loopback.Active TS1s back, in order (N_FTS 1, 2, ...)
    if (lb_open && type == TS1_ID && (ctl & 0x04))
    {
        unsigned n = ts->n_fts & 0xff;
        if (n != lb_entry)
        {
            lb_bad |= n != lb_next;
            lb_next = n + 1;
            lb_got++;
        }
        return true;
    }
    if (lb_open && (st == CHK_LTSSM_LOOPBACK) && (type == IDL || type == SKP))
    {
        pl_eios_n = 0;
        return true;                            // its echo of the RC's EIOS and SKP
    }
    lb_in |= lb_open && st == CHK_LTSSM_LOOPBACK;
    if (lb_open && lb_in && st != CHK_LTSSM_LOOPBACK && (type == TS1_ID || type == TS2_ID))
    {
        ChkLoopback(false, GetLtssmLoopbackTs(chk_node));   // the RC back in Detect, Polling: judged now
    }
    // PM.L1-SEQ: its EIOS ends the handshake, after the RC's PM_Request_Ack;
    // electrically idle then (L1, L2/L3 Ready)
    if (pm_hs_open && type == IDL)
    {
        Check(R_PM_SEQ, pm_rc_ack, "the endpoint's EIOS before the RC's PM_Request_Ack (PM_Enter_%s)", pm_hs_l23 ? "L23" : "L1");
        pm_hs_open  = false;
        pm_low      = true;
        pm_low_l23  = pm_hs_l23;
        pl_ep_eidle = true;
        pl_eios_n   = 0;
        return true;
    }
    if (pm_low && type == IDL)
    {
        return true;                            // a second EIOS (5.0 GT/s)
    }
    return false;
}

static uint64_t ep_ts1_l0_ns = 0;           // ChkEpTs1Ns()
static unsigned ep_rec_began = 0;           // ... Recoveries it began so (ChkBoardReport())

uint64_t ChkEpTs1Ns(void)
{
    return ep_ts1_l0_ns;
}

static void OsMonitor(int type, int lane, pTS_t ts, void *usrptr)
{
    if (type == OS_COMPLIANCE)
    {
        if (lane == 0 && cp_open)
        {
            cp_first = cp_n++ ? cp_first : GetLinkTimeNs(chk_node);
        }
        if (lane == 0)
        {
            pl_ep_training = false;             // no ordered sets in Polling.Compliance: PL.OS-ONLY from its next TS
            pl_os_last     = IDL;
        }
        return;
    }
    if (type == OS_CUT || type == OS_STRAY)
    {
        if (lane == 0)
        {
            PlOsOnly(type);
        }
        return;
    }
    if (type == OS_EIEOS)
    {
        return;                                 // at 5.0 GT/s, not judged here (COVERAGE.md, 4.2.4.2)
    }
    PlTick();
    if (lane == 0 && perst_open && type != SKP)
    {
        PlPerst(type == TS1_ID ? "TS1" : type == TS2_ID ? "TS2" : type == IDL ? "EIOS" : "ordered set", ts, type == TS1_ID);
    }
    uint64_t now  = GetLinkTimeNs(chk_node);
    int      st   = GetLtssmState(chk_node);
    st            = (st == CHK_LTSSM_L0S) ? CHK_LTSSM_L0 : st;   // the RC's transmitter only: the endpoint's in L0
    bool     train = st == CHK_LTSSM_POLLING || st == CHK_LTSSM_CONFIG;
    if (lane == 0 && PlWindows(type, ts, st, now))
    {
        // Hot Reset, Disabled, Loopback, the end of a PM handshake: electrical
        // idle (or a Detect) next, so no training is under way for PL.OS-ONLY
        // until the endpoint's next TS1/TS2 of its own
        pl_ep_training = false;
        pl_ep_ts_ns    = now;
        pl_os_last     = IDL;
        return;
    }
    if (lane != 0 && (hr_open || dis_open || lb_open) && ts && (ts->control & 0x07))
    {
        return;                                 // lanes 1-3: as lane 0
    }
    // The endpoint's first TS1 with the RC still in L0: a Recovery it began
    if (lane == 0 && type == TS1_ID && st == CHK_LTSSM_L0 && ep_ts1_l0_ns < GetLtssmL0Ns(chk_node))
    {
        ep_ts1_l0_ns = now;
        ep_rec_began++;
    }
    if (lane == 0 && (type == TS1_ID || type == TS2_ID || type == IDL))
    {
        pl_os_last = type;
        if (type != IDL && (train || st == CHK_LTSSM_RECOVERY))
        {
            Check(R_PL_OS_ONLY, true, "");
        }
    }
    // PL.SKP-RX: no Recovery while the RC sends SKP Ordered Sets of other lengths
    skp_rx_ts |= skp_rx_len && lane == 0 && (type == TS1_ID || type == TS2_ID);
    // PL.TS-SHORT: the endpoint's first TS2 in the Recovery: after eight
    // consecutive whole TS from the RC, sent after its last cut one
    if (ts_short_on && lane == 0 && type == TS2_ID && st == CHK_LTSSM_RECOVERY && !pl_rec_ts2)
    {
        uint32_t cut, run8;
        GetTsShort(&cut, &run8, chk_node);
        if (cut)
        {
            Check(R_PL_TS_SHORT, run8 && GetCycleCount(chk_node) > run8, "the endpoint's first TS2 at tick %u, the RC's last "
                  "TS cut short at %u, its 8th whole TS after it %s %u", GetCycleCount(chk_node), cut, run8 ? "at" : "not yet sent", run8);
            ts_short_on = false;
        }
    }
    // The endpoint out of its electrical idle in Recovery: the SKP interval
    // runs again from its first TS1/TS2 (4.2.7.1)
    if (pl_ep_eidle && lane == 0 && (type == TS1_ID || type == TS2_ID))
    {
        pl_ep_eidle = false;
        pl_skp_base = now;
    }
    // The endpoint's EIOS in Polling or Configuration: electrically idle there
    // too, e.g. from Hot Reset to Detect while the RC already trains (4.2.6.11,
    // 4.2.4.2): no SKP due until its next TS1/TS2. Set after the SKP check
    // below: SKPs are due up to the EIOS itself
    bool     eios_train = lane == 0 && type == IDL && train;
    if (st != CHK_LTSSM_RECOVERY && !train && !pm_low)    // (in L1 or L2/L3 Ready: idle until it leaves, lanes 1-3's EIOS after lane 0's)
    {
        pl_ep_eidle = false;
    }
    if (lane == 0 && (type == TS1_ID || type == TS2_ID))
    {
        pl_ep_pkt = false;
    }
    // SKP Ordered Sets are due in Polling, Configuration and Recovery but its
    // electrical idle (Recovery.Speed), and in L0 (checked below)
    bool     skp_due = (train || st == CHK_LTSSM_RECOVERY) && !pl_ep_eidle;
    // In Recovery the endpoint sends only ordered sets, so an SKP due there
    // waits one TS at most. A packet may have held one that fell due before
    // (the interval ran out in L0), or with the endpoint in L0 before the RC
    // (its packets in Recovery.Idle).
    if (st != CHK_LTSSM_RECOVERY || pl_ep_eidle || pl_ep_pkt)
    {
        pl_skp_rec = false;
    }
    else if (!pl_skp_rec && (now - pl_skp_base) / PlSym() < CHK_SKP_MAX_SYM)
    {
        pl_skp_rec = true;
    }
    uint64_t skp_gap = pl_skp_rec ? CHK_SKP_REC_SYM : CHK_SKP_GAP_SYM;
    if (st != pl_state)
    {
        if (st == CHK_LTSSM_DETECT)
        {
            pl_cfg_set     = false;             // trained again from Detect
            pl_train_rates = -1;
            pl_eios_n      = 0;
        }
        if (train && pl_state != CHK_LTSSM_POLLING && pl_state != CHK_LTSSM_CONFIG)
        {
            pl_skp_base = now;                  // out of electrical idle: the SKP interval runs (4.2.7.1)
        }
        if (st == CHK_LTSSM_RECOVERY)
        {
            pl_rec_ns  = now;
            pl_rec_ts2 = false;
        }
        // PL.TS-COUNT: trained again from Detect, Polling.Active's TS1 counted
        if ((st == CHK_LTSSM_DETECT || st == CHK_LTSSM_POLLING) && pl_state != CHK_LTSSM_DETECT && pl_state != CHK_LTSSM_POLLING)
        {
            pl_tsc_poll = true;
            pl_tsc_run  = false;
            pl_tsc_ts1  = 0;
        }
        pl_state = st;
    }
    // An L0 too short for an ordered set from the endpoint: its next Recovery
    // starts after it all the same
    if (GetLtssmL0Ns(chk_node) > pl_rec_ns)
    {
        pl_rec_ns  = GetLtssmL0Ns(chk_node);
        pl_rec_ts2 = false;
    }
    // PL.TS-COUNT: the SKPs since its last TS1/TS2; an EIOS ends a TS2 run
    // uncounted (to Recovery.Speed: PL.EIOS counts its TS2s)
    if (lane == 0 && type == SKP && pl_tsc_skp_n < 4)
    {
        pl_tsc_skp_ns[pl_tsc_skp_n++] = now;
    }
    if (lane == 0 && type == IDL)
    {
        pl_tsc_run = false;
    }
    // EIOS: before Configuration, the link is idle anyway (the endpoint's EIOS until its reset)
    if (lane == 0 && type == IDL && pl_cfg_set && st != CHK_LTSSM_DETECT)
    {
        if (pl_eios_n && now - pl_eios_ns <= 5 * PlSym())
        {
            pl_eios_n++;                        // the next in a row (4 Symbol Times)
        }
        else
        {
            PlEiosEnd(now);
            // Recovery.Speed: after a speed negotiation (at 2.5 GT/s, with 5.0 GT/s
            // on both sides). At 5.0 GT/s or at a rate changed since L0, also from
            // RcvrLock timed out (TS1 only, 4.2.6.4.1), or from RcvrCfg (its TS2)
            // after the RC's EIOS (4.2.6.4.3).
            int  spd  = GetLinkSpeed(chk_node);
            bool neg  = pl_eios_spdchg && (spd == 2 || (pl_rec_rates & GetLtssmRates(chk_node) & 4));
            bool lock = !pl_rec_ts2 && now - pl_rec_ns >= CHK_RCVRLOCK_NS;
            bool cfg  = pl_rec_ts2 && GetLtssmEiosNs(chk_node) > pl_rec_ns;
            Check(R_PL_EIOS, st == CHK_LTSSM_RECOVERY && (neg || ((spd == 2 || spd != pl_speed) && (lock || cfg))),
                  "EIOS in LTSSM state %d at Gen%d (Gen%d in L0): the endpoint's TS2s %s speed_change, rates 0x%02x, the RC's 0x%02x; "
                  "%s, %llu ns since Recovery or idle, the RC's EIOS %s",
                  st, spd, pl_speed, pl_eios_spdchg ? "with" : "without", pl_rec_rates, GetLtssmRates(chk_node),
                  pl_rec_ts2 ? "RcvrCfg" : "RcvrLock", (unsigned long long)(now - pl_rec_ns),
                  GetLtssmEiosNs(chk_node) > pl_rec_ns ? "seen" : "not seen");
            if (neg && spd == pl_speed)
            {
                Check(R_PL_EIOS, pl_eios_sc_n >= CHK_SC_TS2, "EIOS after %u TS2s with speed_change, at least %d",
                      pl_eios_sc_n, CHK_SC_TS2);
            }
            pl_eios_n      = 1;
            pl_eios_gen    = spd;
            pl_ep_eidle    = st == CHK_LTSSM_RECOVERY;   // to Recovery.Speed: no SKP while idle
            pl_eios_min    = pl_eios_spdchg ? CHK_EIOS_IDLE_NS : CHK_EIOS_FAIL_NS;
            pl_eios_spdchg = false;
            pl_eios_sc_n   = 0;
        }
        pl_eios_ns = now;
    }
    else if (lane == 0 && type != IDL)
    {
        PlEiosEnd(now);
    }
    // SKP Ordered Sets in training and in Recovery (not while the endpoint is
    // electrically idle there)
    if (skp_due && lane == 0 && (now - pl_skp_base) / PlSym() > skp_gap)
    {
        Check(R_PL_SKP, false, "no SKP Ordered Set for %llu Symbol Times in LTSSM state %d",
              (unsigned long long)((now - pl_skp_base) / PlSym()), st);
        pl_skp_base = now;                      // once per interval missed
    }
    if (type == SKP && lane == 0 && (st == CHK_LTSSM_L0 || skp_due))
    {
        uint64_t gap = (now - pl_skp_base) / PlSym();
        Check(R_PL_SKP, gap <= skp_gap, "SKP Ordered Set %llu Symbol Times after the last%s",
              (unsigned long long)gap, pl_skp_first ? " (L0 entry)" : (pl_skp_rec ? " (due in Recovery)" : ""));
        // The RC may reach L0 a little before the endpoint (4.2.6.3.6,
        // 4.2.6.4.4). An SKP right behind another, before the endpoint's first
        // packet of this L0, is from its Idle state: not counted in L0's rate
        bool idle_pair = st == CHK_LTSSM_L0 && !pl_ep_pkt && !pl_skp_first && gap <= CHK_SKP_PAIR_SYM;
        pl_skp_idle += idle_pair;
        if (st == CHK_LTSSM_L0 && !idle_pair)
        {
            if (!pl_skp_first)
            {
                pl_skp_min = (gap < pl_skp_min) ? gap : pl_skp_min;
                pl_skp_max = (gap > pl_skp_max) ? gap : pl_skp_max;
            }
            pl_skp_n++;
            pl_skp_first = false;
        }
        pl_skp_base = now;
    }
    if (eios_train)
    {
        pl_ep_eidle = true;
    }
    if ((type != TS1_ID && type != TS2_ID) || ts == NULL)
    {
        return;
    }
    pl_ep_training = true;
    pl_ep_ts_ns    = GetLinkTimeNs(chk_node);
    ep_ts_since    = true;                      // DL.REPLAY-NUM: a retraining
    if (lane == 0)
    {
        PlTsCount(type, ts, now);
    }
    if (!train && st != CHK_LTSSM_RECOVERY && st != CHK_LTSSM_L0)
    {
        return;                                 // the RC in Detect: the endpoint may be ahead
    }
    int  rate  = ts->datarate & 0xff, ctl = ts->control & 0xff;
    if (train && pl_train_rates < 0)
    {
        pl_train_rates = rate & 0x06;
    }
    Check(R_PL_TS_FIELDS, (rate & 0x02) && !(rate & 0x39) && !(train && (rate & 0x80)) &&
                          !(train && (rate & 0x06) != pl_train_rates) && (ctl & ~0x08) == 0,
          "TS%d on lane %d in LTSSM state %d: Data Rate 0x%02x, Training Control 0x%02x", type == TS1_ID ? 1 : 2,
          lane, st, rate, ctl);
    if (lane < MAX_LINK_WIDTH)
    {
        if (st == CHK_LTSSM_CONFIG && type == TS2_ID && ts->linknum != CHK_PAD)
        {
            pl_cfg_link[lane] = ts->linknum;
            pl_cfg_lane[lane] = ts->lanenum;
        }
        else if (pl_cfg_set && !train)
        {
            // Or PAD for both: its Recovery.RcvrLock timed out to Configuration,
            // at 2.5 GT/s, with the RC still in Recovery (4.2.6.4.1)
            uint64_t rec    = GetLtssmRecoveryNs(chk_node);
            bool     to_cfg = type == TS1_ID && ts->linknum == CHK_PAD && ts->lanenum == CHK_PAD && GetLinkSpeed(chk_node) == 1 &&
                              st == CHK_LTSSM_RECOVERY && rec && GetLinkTimeNs(chk_node) - rec >= CHK_RCVRLOCK_NS;
            Check(R_PL_TS_FIELDS, to_cfg || (ts->linknum == pl_cfg_link[lane] && ts->lanenum == pl_cfg_lane[lane]),
                  "TS%d on lane %d after Configuration: Link 0x%x, Lane 0x%x; set 0x%x, 0x%x", type == TS1_ID ? 1 : 2,
                  lane, ts->linknum, ts->lanenum, pl_cfg_link[lane], pl_cfg_lane[lane]);
        }
    }
    pl_rec_ts2 |= type == TS2_ID && lane == 0 && st == CHK_LTSSM_RECOVERY;
    if (type == TS2_ID && (rate & 0x80))
    {
        pl_rec_spdchg  = true;
        pl_rec_rates  |= rate & 0x06;
        pl_eios_spdchg = true;
        pl_eios_sc_n  += (lane == 0);
    }
}

// TL.NP-PASS, at every packet before it is taken in. The rule applies while
// the endpoint has no non-posted header credit left, has posted credits for
// a write of Max_Payload_Size, and owes the RC a Completion. Then a TLP of its
// own must come within CHK_NP_PASS_NS: one waiting for a non-posted credit
// must not hold up the rest (2.4.1, Table 2-34 A3, A4, D3, D4).
static void NpTick(const pPkt_t pkt, const int rx)
{
    const uint64_t now  = L0Now();
    const int      np   = FC_NONPOST, p = FC_POST;
    bool           fin  = rc_fc_valid[np] && !rc_inf_hdr[np];
    bool           none = fin && ((rc_lim_hdr[np] - ep_cons_hdr[np]) & 0xff) == 0;
    if (none && !np_starve_ns)
    {
        np_starve_ns = now ? now : 1;
        np_posted = np_cpls = 0;
        np_windows++;
    }
    else if (!none)
    {
        np_starve_ns = 0;
    }
    bool p_ok = rc_fc_valid[p] && (rc_inf_hdr[p] || ((rc_lim_hdr[p] - ep_cons_hdr[p]) & 0xff) > 0) &&
                (rc_inf_data[p] || ((rc_lim_data[p] - ep_cons_data[p]) & 0xfff) >= (uint32_t)chk_mps / 16);
    bool owed = false;
    for (int t = 0; none && p_ok && !owed && t < 256; t++)
    {
        owed = req[t].live && !req_stale[t] && t != mal_tag && now - req[t].sent_l0 < CHK_NP_OWED_NS;
    }
    bool on = none && p_ok && owed && GetLtssmState(chk_node) == CHK_LTSSM_L0 && !pm_low;
    if (on && np_win_on && now - np_win_ns > CHK_NP_PASS_NS)
    {
        Check(R_NP_PASS, false, "no TLP from the endpoint for %.1f us: out of non-posted header credits since %.1f us, "
              "posted credits left, a Completion owed (%u posted, %u Completions sent meanwhile)",
              (now - np_win_ns) / 1000.0, np_starve_ns / 1000.0, np_posted, np_cpls);
        np_win_ns = now;                        // once per window
    }
    else if (on && np_win_on && rx && pkt->seq != DLLP_SEQ_ID)
    {
        Check(R_NP_PASS, true, "");
    }
    bool tlp = rx && pkt->seq != DLLP_SEQ_ID && (int)(pkt->seq & 0xfff) == ep_next_seq;   // a new TLP of the endpoint's
    if (tlp && np_starve_ns)
    {
        uint32_t t = H(pkt->data, 0) & 0x1f;
        unsigned p = (t == 0x00 && (H(pkt->data, 0) & TL_TYPE_WRITE)) || (t & 0x18) == 0x10;
        unsigned c = (t & 0x1e) == 0x0a;
        np_posted += p;
        np_cpls   += c;
        np_posted_all += p;
        np_cpls_all   += c;
    }
    if (!on || !np_win_on || tlp)
    {
        np_win_ns = now;
    }
    np_win_on = on;
}

static void (*pkt_hook[4])(const pPkt_t pkt, const int rx) = {};   // ChkPktHook()

void ChkPktHook(void (*fn)(const pPkt_t pkt, const int rx))
{
    for (auto &h : pkt_hook)
    {
        if (!h || h == fn)
        {
            h = fn;
            return;
        }
    }
    VPrint("**** ERROR: RC model: ChkPktHook(): no hook free\n");
    model_errors++;
}

// The board report (ChkBoardReport()): the gaps between UpdateFC-P DLLPs, each
// way, in link time; d 0: the RC's (what the endpoint receives), 1: the
// endpoint's. A gap across a Recovery or out of L0 is not counted
static const unsigned fc_gap_us[] = {10, 20, 30, 40, 50, 70, 100, 1000};   // bin edges, us
#define FC_GAP_BINS (sizeof fc_gap_us / sizeof fc_gap_us[0] + 1)
struct FcGap
{
    uint64_t last = 0, rec = 0, max = 0;
    unsigned n = 0, bin[FC_GAP_BINS] = {};
};
static FcGap fc_gap[2];

static void FcGapTick(const pPkt_t pkt, const int rx)
{
    if (pkt->seq != DLLP_SEQ_ID || (pkt->data[1] & 0xff) != DL_UPDATEFC_P)
    {
        return;
    }
    FcGap   &g   = fc_gap[rx ? 1 : 0];
    uint64_t now = Now(), rec = GetLinkRecoveryNs(chk_node);
    if (g.last && rec == g.rec && GetLtssmState(chk_node) == CHK_LTSSM_L0)
    {
        uint64_t gap = now - g.last;
        unsigned b   = 0;
        while (b < FC_GAP_BINS - 1 && gap >= 1000ull * fc_gap_us[b])
        {
            b++;
        }
        g.bin[b]++;
        g.n++;
        g.max = std::max(g.max, gap);
    }
    g.last = now;
    g.rec  = rec;
}

static void Monitor(const pPkt_t pkt, const int rx, const int edb, void *usrptr)
{
    FcGapTick(pkt, rx);
    for (auto h : pkt_hook)
    {
        if (h)
        {
            h(pkt, rx);
        }
    }
    PlTick();
    NpTick(pkt, rx);
    if (rx && perst_open)
    {
        PlPerst(pkt->seq == DLLP_SEQ_ID ? "DLLP" : "TLP", NULL, false);
    }
    if (rx)
    {
        // PM.L1-SEQ: nothing from the endpoint while the RC is in L1 or L2
        int st = GetLtssmState(chk_node);
        if (pm_low && (st == CHK_LTSSM_L1 || st == CHK_LTSSM_L2))
        {
            Check(R_PM_SEQ, false, "a %s from the endpoint while the link is in %s", pkt->seq == DLLP_SEQ_ID ? "DLLP" : "TLP",
                  st == CHK_LTSSM_L1 ? "L1" : "L2/L3 Ready");
        }
        // PL.HOT-RESET: a packet from the endpoint after the RC left Hot Reset,
        // before any TS1/TS2 of its own: it never left L0 (judged now, as its
        // stale flow control may stop the run before the end)
        if (hr_open && hr_end)
        {
            Check(R_PL_HOT_RESET, false, "a %s from the endpoint %.3f us after the RC left Hot Reset, no training: it %s",
                  pkt->seq == DLLP_SEQ_ID ? "DLLP" : "TLP", (Now() - hr_end) / 1000.0,
                  hr_echo ? "left Hot Reset early" : "sent no TS1 with Hot Reset");
            hr_open = false;
        }
        PlEiosEnd(GetLinkTimeNs(chk_node));
        pl_ep_pkt = true;
        // The endpoint is in L0 once it got 8 Idle data symbols from the RC in
        // Configuration.Idle or Recovery.Idle and sent 16 after the first one
        // received; the RC may still owe some of its own (4.2.6.3.6, 4.2.6.4.4).
        // So its packet, here once whole, comes at the earliest 16 symbol times
        // and a DLLP's 8 (over the lanes) after the RC's first Idle data.
        uint64_t idle  = GetLtssmIdleNs(chk_node);
        uint64_t sym   = (GetLinkSpeed(chk_node) == 2) ? 2 : 4;
        uint64_t need  = (16 + (8 + ChkWidth() - 1) / ChkWidth()) * sym;
        uint64_t now   = GetLinkTimeNs(chk_node);
        bool     ep_l0 = idle && now - idle >= need;
        // With Recoveries back to back, the RC may be in the next one (on the
        // endpoint's late TS2s) while the endpoint finishes the last. Its Idle
        // data from the RC then came between the RC's last Idle and that next
        // Recovery, after its last TS1/TS2 left it (a round trip before the RC
        // saw it). The endpoint needs 8 of them: the RC's next Recovery may
        // start before its packet (a directed Loopback right after a speed change).
        uint64_t last  = GetLtssmLastIdleNs(chk_node);
        if (!ep_l0 && last)
        {
            uint64_t rec = GetLtssmRecoveryNs(chk_node);
            uint64_t ts  = (pl_ep_ts_ns > CHK_LINK_RT_NS) ? pl_ep_ts_ns - CHK_LINK_RT_NS : 0;
            uint64_t ws  = (last > ts) ? last : ts;
            uint64_t we  = rec ? rec : now;
            ep_l0        = we > ws && we - ws >= 8 * sym && now - ws >= need;
        }
        Check(R_PL_L0_ONLY, !pl_ep_training || ep_l0, "%s from the endpoint after its TS1/TS2, before L0 (LTSSM state %d)",
              pkt->seq == DLLP_SEQ_ID ? "DLLP" : "TLP", GetLtssmState(chk_node));
        PlTsCountPkt(pkt->data, pkt->seq == DLLP_SEQ_ID, now);
    }
    if (!rx && edb)
    {
        rc_nullified++;                         // nullified (FAULT_TX_NULLIFY): the endpoint drops it, no Nak
    }
    else if (!rx)
    {
        TxPkt(pkt);
    }
    else if (pkt->seq == DLLP_SEQ_ID)
    {
        RxDllp(pkt->data);
    }
    else
    {
        RxTlp(pkt, edb);
    }
}

// ---- LinkUp lost ------------------------------------------------------------

// The RC's LinkUp went 0 (ltssm.c's SetLinkDownMonitor(), after its
// ResetDll()). The endpoint's Data Link Layer and Function must reset too.
// What the checker kept of the link starts again: sequence numbers, Acks,
// credits, flow control, requests, captured numbers, enables, the memory
// shadow. Outstanding requests become stale (DL.DOWN). The next reads of the
// reset registers are judged (CFG.RESET).
static void ChkLinkDown(const int node, void *usrptr)
{
    (void)node; (void)usrptr;
    VPrint("===> Checker: LinkUp went 0 at %.3f us: the link and the endpoint's Function judged as new from here\n", Now() / 1000.0);
    if (GetLtssmState(chk_node) == CHK_LTSSM_HOTRESET)
    {
        hr_end = Now();
    }
    if (pm_low && !pm_low_l23)
    {
        Check(R_PL_L1_EXIT, false, "L1 left through Detect, LinkUp lost: Recovery expected (4.2.6.7.2)");
    }
    pm_low = pm_hs_open = pm_rc_ack = false;
    pme_acked = false;
    pm_dstate = 0;
    if (cp_open)
    {
        cp_t0 = Now();                          // the RC electrically idle from here (SetLtssmDetectHold())
    }

    // Data Link Layer and flow control
    ep_next_seq   = 0;
    np_starve_ns  = 0;                          // TL.NP-PASS: credits start again
    np_win_on     = false;
    rc_nak_since  = rc_nak_owed = false;
    rc_last_seq   = rc_acked = 0xfff;
    ep_acked      = ep_acked_prev = 0xfff;
    ep_ack_ns     = ep_ack_prev_ns = L0Now();
    ep_last_rpl   = -1;
    rc_init2_sent = ep_init2_seen = false;
    rc_bad_seq    = rc_dup_seq = -1;
    rc_bad_frame  = false;
    rc_fault_arm  = 0;
    ep_rpl_noprog[0] = ep_rpl_noprog[1] = 0;
    ep_rpl_ok[0]     = ep_rpl_ok[1]     = true;
    ep_ts_since   = false;
    ack_rsvd_open = false;
    for (int s = 0; s < 4096; s++)
    {
        rc_pending[s] = false;
    }
    ep_fc_kind = ep_fc_next = 0;
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        ep_init1_valid[t] = rc_fc_valid[t] = false;
        ep_lim_hdr[t] = ep_lim_data[t] = rc_cons_hdr[t] = rc_cons_data[t] = ep_cons_hdr[t] = ep_cons_data[t] = 0;
        ep_fc_last_ns[t] = 0;
    }
    fc_return_off = fc_mal_off = false;

    // Transaction Layer: requests outstanding are gone, never completed
    for (int tag = 0; tag < 256; tag++)
    {
        req_stale[tag] = req[tag].live;
        req[tag].live  = false;
        ur_next[tag]   = 0;
        cto_cause |= ep_req[tag].live;          // TL.CTO-SENT: sent, never completed: it times out
        if (ep_req[tag].live)
        {
            ep_np_end_ns = std::max<uint64_t>(ep_np_end_ns, Now() + CHK_CTO_MAX_NS);
        }
        ep_req[tag].live = false;               // ... the endpoint's too (TL.REQ-TAG)
    }
    ext_tag_en = false;
    ro_en = ns_en = true;                       // TL.REQ-ATTR: Device Control's defaults
    txn_owed   = 0;                             // CFG.TXN-PENDING: a request lost with the link may be pending until its timeout
    mal_tag = -1;
    mal_pme = false;
    mem.clear();
    maybe.clear();
    nowrite.clear();

    // the Function's state: numbers, enables, status, Max_Payload_Size
    ep_bus = ep_dev = -1;
    ep_bme = cmd_per = false;
    msi_en = msi_addr_set = false;
    msi_mme = 0;
    err_en_may = err_en_sure = 0;
    for (int em = 0; em < EM_NUM; em++)
    {
        err_pend[em] = false;
    }
    pme_pend = sspl_sent = false;
    poison_status = poison_dev = poison_np = false;
    ur_since = 0;
    ur_clear = false;
    corr_since = fatal_since = false;
    rxcpl_ur = rxcpl_ca = rxcpl_poison = rxcpl_err_nf = cpl_lost_open = false;
    cfg_sc_seen = false;                        // CRS allowed again (2.3.1)
    chk_mps   = 128;
    dc_mps_wr = 0;
    chk_mrrs  = CHK_MRRS_BYTES;                 // Device Control's default (7.8.4)
    if (noise_on)
    {
        Check(R_PL_NOISE, false, "LinkUp went 0 after the line noise: the endpoint did not recover in Recovery");
        noise_due = 0;
    }
    for (int k = 0; k < CFG_DWS; k++)
    {
        cfg_wr_pend[k] = cfg_keep_pend[k] = false;
    }
    ChkFnReset();

    // Physical Layer: trained again from Detect
    pl_cfg_set     = false;
    pl_train_rates = -1;
    pl_eios_n      = 0;
    pl_tsc_poll    = true;
    pl_tsc_run     = false;
    pl_tsc_ts1     = 0;
#ifdef SIM_SERIAL
    pl_tsc_slack   = 1;                         // its receiver locks on again after electrical idle
#endif
    pl_ep_eidle    = false;
    pl_rec_ts2     = false;

    dl_down_first = dl_down_open = dl_down_acks = true;
    ep_inj_open   = false;                      // its retry buffer discarded: nothing owed (DL.DOWN)
    rc_p_block_ns = 0;                          // the credits from InitFC again
    nak_sched_seq = -1;
    rc_p_ret      = 0;
    rc_p_ret_ok   = false;
}

// ---- API ------------------------------------------------------------------

void ChkInit(const int node)
{
    chk_node = node;
    SetPktMonitor(Monitor, NULL, node);
    SetOsMonitor(OsMonitor, NULL, node);
    SetLinkDownMonitor(ChkLinkDown, NULL, node);

    const char *clk = getenv("A7RC_CLOCKING");
    const char *ppm = getenv("A7RC_PPM");
    chk_ppm         = (ppm && *ppm) ? atof(ppm) : 0.0;
    chk_slips       = clk && !strcmp(clk, "common") && chk_ppm != 0.0;
    const char *prof = getenv("A7RC_PROFILE");
    chk_lite         = prof && !strcmp(prof, "lite");
    if (prof && *prof && !chk_lite && strcmp(prof, "full"))
    {
        VPrint("**** ERROR: Checker: A7RC_PROFILE=%s: lite or full\n", prof);
        model_errors++;
    }
    VPrint("===> Checker: profile %s (make PROFILE=lite|full)%s\n", chk_lite ? "lite" : "full",
           chk_lite ? ": the full-only rules not judged" : "");
    if (CHK_POLL_TS1 != 1024)
    {
        VPrint("===> Checker: PL.TS-COUNT takes %d TS1 in Polling.Active, not 1024 (LTSSM_ABBREVIATED or CHK_POLL_TS1)\n",
               CHK_POLL_TS1);
    }
    if (chk_slips)
    {
        VPrint("===> Checker: a common-clock endpoint (A7RC_CLOCKING) on a line %g ppm off: its receive "
               "buffer slips, so its Naks are expected (4.2.7)\n", chk_ppm);
    }
    const char *le = getenv("A7RC_EP_LINE_ERRORS");
    ep_line_err    = le && !strcmp(le, "1");
    ep_inj_on      = ep_line_err;
    ep_inj_new     = !ep_line_err;
    if (ep_line_err)
    {
        VPrint("===> Checker: A7RC_EP_LINE_ERRORS=1: TLPs of the endpoint's the RC rejects (bad LCRC, Receiver Error) are "
               "expected, counted, and must come again whole\n");
    }
}

static ChkSum chk_sum = {R_NUM, 0, 0, 0};   // ChkReport()'s totals, for ChkSummary()

int ChkReport(void)
{
    // windows still open: the endpoint never came back from Hot Reset or Disabled
    if (hr_open)
    {
        Check(R_PL_HOT_RESET, false, "the endpoint never left Hot Reset (or the RC never did)");
    }
    if (dis_open)
    {
        Check(R_PL_DISABLED, false, "the endpoint never trained again after Disabled");
    }
    if (perst_open)
    {
        Check(R_PL_PERST, false, "no TS1 from the endpoint after PERST# was released (%.3f ms)", (Now() - perst_t0) / 1e6);
    }
    for (int em = 0; em < EM_NUM; em++)
    {
        Check(R_ERR_MSG, !err_pend[em], "no %s by the end, for an error it reports", err_msg_name[em]);
        err_pend[em] = false;
    }
    // TLPs still waiting for their Ack, and the time since each type's last UpdateFC
    uint32_t gen   = GetLinkSpeed(chk_node);
    for (int s = 0; s < 4096; s++)
    {
        if (rc_pending[s] && L0Now() - rc_tx_ns[s] > CHK_ACK_LIMIT_NS(rc_tx_gen[s], (int)gen))
        {
            Check(R_ACK_LAT, false, "TLP %d not Acked after %llu ns", s, (unsigned long long)(L0Now() - rc_tx_ns[s]));
        }
    }
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        bool finite = ep_init1_hdr[t] != FC_INFINITE_CREDITS || ep_init1_data[t] != FC_INFINITE_CREDITS;
        if (finite && ep_fc_last_ns[t])
        {
            uint64_t gap = L0Now() - ep_fc_last_ns[t];
            Check(R_FC_PERIOD, gap <= CHK_UPDATEFC_NS, "no UpdateFC of type %d for %llu ns, to the end", t, (unsigned long long)gap);
        }
    }

    CfgReport();

    // The RC's faults: each hit a TLP and was answered
    if (rc_fault_arm || rc_bad_seq >= 0 || rc_dup_seq >= 0 || rc_nak_owed)
    {
        Check(R_BAD_TLP, rc_bad_seq < 0 && !(rc_fault_arm & (FAULT_TX_BAD_LCRC | FAULT_TX_SEQ_SKIP | FAULT_TX_BAD_DISP | FAULT_TX_BAD_CODE)),
              "a TLP sent with a bad LCRC, a skipped sequence number or an 8b/10b error never Naked");
        Check(R_DUPLICATE, rc_dup_seq < 0 && !(rc_fault_arm & FAULT_TX_DUP), "a TLP sent twice never Acked");
        Check(R_REPLAY_ORDER, !rc_nak_owed, "the replay after the RC's Nak never came");
    }
    VPrint("===> Checker: the RC sent %u Nak(s); the endpoint sent %u TLP(s) again, in %u replay(s)\n", rc_naks,
           ep_rpl_tlps, ep_rpl_runs);
    // TLPs of the endpoint's the RC rejected: each must have come again whole
    Check(R_REPLAY_ORDER, !ep_inj_open, "TLP %d, rejected by the RC (bad LCRC or Receiver Error), never came again whole", ep_rej_seq);
    if (ep_rej[0] + ep_rej[1])
    {
        VPrint("===> Checker: the RC rejected %u TLP(s) of the endpoint's (%u bad LCRC: Bad TLP; %u Receiver Error), "
               "%u sent again whole\n", ep_rej[0] + ep_rej[1], ep_rej[0], ep_rej[1], ep_rej_again);
    }
#ifdef SIM_SERIAL
    // The line from the endpoint: a 95 % upper bound of its bit error rate
    // (Poisson: k errors in n bits, chi2(0.95, 2k + 2) / 2n), over the time in
    // L0, the TLPs it sent that the RC rejected unasked as the errors
    if (ber_bits > 0 && !ber_noise)
    {
        static const double up[4] = {3.00, 4.74, 6.30, 7.75};
        double k1 = ber_errs + 1.0, w = 1.0 / (9.0 * k1);
        double u  = (ber_errs < 4) ? up[ber_errs] : k1 * pow(1.0 - w + 1.645 * sqrt(w), 3.0);
        VPrint("===> Checker: the endpoint's line: %.3g bits in L0, %u TLP(s) rejected unasked: BER < %.2g (95 %% upper "
               "bound; 1e-12 needs 3e12 bits without an error)\n", ber_bits, ber_errs, u / ber_bits);
    }
#endif
    if (chk_slips)
    {
        VPrint("===> Checker: %u Nak(s) from the endpoint after its receive buffer slipped (A7RC_CLOCKING=common, "
               "%g ppm)\n", ep_slip_naks, chk_ppm);
    }

    // The probe: min to max ns, how many, and the limit
    auto probe = [](const char *what, const Probe &p, const char *limit) {
        if (p.n)
        {
            VPrint("===> Probe: %-34s %6llu to %6llu ns, %4u measured; %s\n", what, (unsigned long long)p.min,
                   (unsigned long long)p.max, p.n, limit);
        }
    };
    char a1[80], a2[80], t1[120], t2[120];
    snprintf(a1, sizeof a1, "limit %d ns with the link (3.5.3.1)", CHK_ACK_LIMIT_NS(1, 1));
    snprintf(a2, sizeof a2, "limit %d ns with the link (3.5.3.1)", CHK_ACK_LIMIT_NS(2, 2));
    snprintf(t1, sizeof t1, "timer %d ns, -0%%/+100%%, + %d ns slack: at most %d ns (3.5.2.1)", CHK_REPLAY_GEN1_SYM * 4,
             CHK_REPLAY_SLACK_NS, 2 * CHK_REPLAY_GEN1_SYM * 4 + CHK_REPLAY_SLACK_NS);
    snprintf(t2, sizeof t2, "timer %d ns, -0%%/+100%%, + %d ns slack: at most %d ns (3.5.2.1)", CHK_REPLAY_GEN2_SYM * 2,
             CHK_REPLAY_SLACK_NS, 2 * CHK_REPLAY_GEN2_SYM * 2 + CHK_REPLAY_SLACK_NS);
    probe("the endpoint's Ack latency, Gen1", pr_ack[0], a1);
    probe("the endpoint's Ack latency, Gen2", pr_ack[1], a2);
    probe("bad LCRC to the endpoint's Nak", pr_bad_nak, "the Ack latency limit (3.5.3.1)");
    probe("duplicate to the endpoint's Ack", pr_dup_ack, "the Ack latency limit (3.5.3.1)");
    probe("the RC's Nak to the replay", pr_nak_rpl, "no limit; the link's round trip and a TLP (3.5.2.1)");
    probe("replay timer, no Nak, Gen1", pr_timer[0], t1);
    probe("replay timer, no Nak, Gen2", pr_timer[1], t2);
    probe("UpdateFC period", pr_fc, "at most 45000 ns: 30 us +50% (2.6.1.2)");
    probe("posted TLP to its credit back (UpdateFC-P)", pr_p_cred, "no limit while credits are left");
    probe("no posted header credit to UpdateFC-P", pr_p_ret, "10 us with the link (2.3.1); longer: a slow consumer, a note");
    if (rc_p_block_ns && L0Now() - rc_p_block_ns > CHK_SLOW_MAX_NS)
    {
        Check(R_FC_RET_10US, false, "no posted header credit back %llu ns after the RC used its last, to the end: a leak",
              (unsigned long long)(L0Now() - rc_p_block_ns));
    }
    if (!rc_p_slow.empty())
    {
        std::vector<uint64_t> v(rc_p_slow);
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        VPrint("===> Note: FC.RETURN-10US: slow consumer, %.1f us a TLP (the median of %zu waits over 10 us, the longest "
               "%.1f us): the endpoint frees posted credits at its consumer's pace, not a failure\n", v[v.size() / 2] / 1000.0,
               v.size(), *std::max_element(v.begin(), v.end()) / 1000.0);
    }
    probe("read: MRd END to first CplD END", pr_rd_lat, "no limit; min is a single read, max with reads queued");

    // The RC's posted burst: payload rate, against the link's, framing only
    // (STP to END; no DLLPs or SKPs): what the endpoint's credits allowed
    for (int b = 0; b < 6; b++)
    {
        const PrBurst &pb = pr_burst[b];
        if (pb.n > 1 && pb.last > pb.first)
        {
            double ns    = (double)(pb.last - pb.first);
            double mbs   = pb.bytes * 1000.0 / ns;
            double limit = pb.bytes * 1000.0 * ChkWidth() * (pb.gen == 2 ? 0.5 : 0.25) / pb.sym;
            char   what[40];
            snprintf(what, sizeof what, "posted burst from the RC, BAR%d", b);
            VPrint("===> Probe: %-34s %6.1f MB/s, %4u writes; %.1f MB/s at Gen%d x%d, framing only (%.0f%%)\n", what, mbs, pb.n,
                   limit, pb.gen, ChkWidth(), 100.0 * mbs / limit);
        }
    }

    if (ep_reqs)
    {
        VPrint("===> Checker: the endpoint sent %u request(s); it had %u posted header credit(s) left at least\n", ep_reqs,
               ep_post_hdr_min);
    }

    // Initial credits, against Max_Payload_Size Supported (Device
    // Capabilities; 128 bytes until read); and every credit returned
    int      p      = PcieCapDw();
    uint32_t mps_cr = ((p >= 0 && cfg_seen[p + 1]) ? 128u << (cfg_first[p + 1] & 7) : 128u) / FC_DATA_CREDIT_BYTES;
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        if (!ep_init1_valid[t])
        {
            continue;
        }
        uint32_t need     = (t == FC_NONPOST) ? 1 : mps_cr;
        bool     hdr_inf  = ep_init1_hdr[t] == FC_INFINITE_CREDITS;
        bool     data_inf = ep_init1_data[t] == FC_INFINITE_CREDITS;
        Check(R_FC_INIT_MIN, data_inf || ep_init1_data[t] >= need, "InitFC1 type %d %u/%u: data at least %u",
              t, ep_init1_hdr[t], ep_init1_data[t], need);
        if ((!hdr_inf || !data_inf) && !((fc_return_off && t == FC_POST) || fc_mal_off))
        {
            uint32_t hdr_left  = (ep_lim_hdr[t] - rc_cons_hdr[t]) & 0xff;
            uint32_t data_left = (ep_lim_data[t] - rc_cons_data[t]) & 0xfff;
            Check(R_FC_RETURN, (hdr_inf || hdr_left == ep_init1_hdr[t]) && (data_inf || data_left == ep_init1_data[t]),
                  "type %d: %u/%u credits available at the end, %u/%u advertised", t, hdr_left, data_left,
                  ep_init1_hdr[t], ep_init1_data[t]);
        }
    }

    for (int tag = 0; tag < 256; tag++)
    {
        if (req[tag].live)
        {
            Check(R_CPL_ALL, false, "request tag %d never completed", tag);
        }
    }

    // SKP Ordered Sets: the last gap, and the average interval (4.2.7.1)
    PlTick();
    if (GetLtssmState(chk_node) == CHK_LTSSM_L0)
    {
        uint64_t gap = (GetLinkTimeNs(chk_node) - pl_skp_base) / PlSym();
        Check(R_PL_SKP, gap <= CHK_SKP_GAP_SYM, "no SKP Ordered Set for %llu Symbol Times at the end", (unsigned long long)gap);
    }
    // ... as many as the interval allows in the L0 time, give or take one per L0 period
    if (pl_l0_periods)
    {
        uint64_t t = pl_l0_sym + (L0Now() - pl_l0_from) / pl_l0_sym_ns;
        Check(R_PL_SKP, pl_skp_n + pl_l0_periods >= t / CHK_SKP_MAX_SYM && pl_skp_n <= t / CHK_SKP_MIN_SYM + pl_l0_periods,
              "%u SKP Ordered Sets in %llu Symbol Times of L0 (%u periods)", pl_skp_n, (unsigned long long)t, pl_l0_periods);
        VPrint("===> Checker: the endpoint sent %u SKP Ordered Sets in %llu Symbol Times of L0: one per %llu (%llu to %llu apart)"
               "%s\n", pl_skp_n, (unsigned long long)t, (unsigned long long)(pl_skp_n ? t / pl_skp_n : 0),
               (unsigned long long)(pl_skp_n > 1 ? pl_skp_min : 0), (unsigned long long)pl_skp_max,
               pl_skp_idle ? "; more at L0 entry, back to back from its Idle state, not counted" : "");
    }

    // The endpoint's training counts, the least of each (PL.TS-COUNT)
    if (pl_tsc_min_ts1 != ~0u || pl_tsc_min_ts2 != ~0u)
    {
        auto least = [](unsigned v) { return (v == ~0u) ? -1 : (int)v; };
        VPrint("===> Checker: the endpoint's training, lane 0, the least: %d TS1 in Polling.Active, %d TS2 from the "
               "RC's first, %d Idle data symbols (-1: none seen)\n", least(pl_tsc_min_ts1), least(pl_tsc_min_ts2),
               least(pl_tsc_min_idle));
    }

    int fails = 0, skipped = 0;
    VPrint("\n===> Checker: rule             PCIe 2.1   checks  fails  profile  what\n");
    for (int r = 0; r < R_NUM; r++)
    {
        const char *prof = (rules[r].profile == FULL) ? "full" : "lite";
        if (chk_lite && rules[r].profile == FULL)
        {
            VPrint("===>   %-18s %-8s %8s %6s  %-7s  full only, not judged: %s\n", rules[r].id, rules[r].sec, "-", "-", prof,
                   rules[r].what);
            skipped++;
            continue;
        }
        VPrint("===>   %-18s %-8s %8u %6u  %-7s  %s\n", rules[r].id, rules[r].sec, rules[r].checks, rules[r].fails, prof,
               rules[r].what);
        fails += rules[r].fails;
    }
    if (chk_lite)
    {
        VPrint("===> Checker: profile lite: %d rules judged, %d full only, not judged; %d violations\n", R_NUM - skipped,
               skipped, fails);
    }
    else
    {
        VPrint("===> Checker: profile full: %d rules, %d violations\n", R_NUM, fails);
    }
    if (model_errors)
    {
        VPrint("===> Checker: %d model self-check errors\n", model_errors);
    }

    chk_sum = {R_NUM, R_NUM - skipped, fails, model_errors};
    return fails + model_errors;
}

ChkSum ChkSummary(void)
{
    return chk_sum;
}

bool ChkLite(void)
{
    return chk_lite;
}

unsigned ChkFails(const char *id)
{
    for (int r = 0; r < R_NUM; r++)
    {
        if (!strcmp(rules[r].id, id))
        {
            return rules[r].fails;
        }
    }
    return ~0u;
}

ChkLinkCnt ChkLinkCounts(void)
{
    return {rc_naks, ep_naks, pr_timer[0].n + pr_timer[1].n, pl_l0_periods ? (unsigned)pl_l0_periods - 1 : 0};
}

bool ChkTagLive(const int tag)
{
    return req[tag & 0xff].live;
}

unsigned ChkTagGen(const int tag)
{
    return req_gen[tag & 0xff];
}

void ChkExpectUr(const int tag)
{
    ur_next[tag & 0xff] = R_UR + 1;
}

void ChkExpectUrState(const int tag)
{
    ur_next[tag & 0xff] = R_UR_STATE + 1;
}

void ChkMalformedDropped(const int tag)
{
    Req &r = req[tag & 0xff];
    if (r.live)
    {
        r.live      = false;                    // an optional check dropped it (6.2.3.4): Malformed, Fatal
        fatal_since = true;
        ErrExpect(EM_FATAL, r.sent_wall);
        Check(R_MALFORMED, true, "");
    }
}

void ChkSkpLen(const int n)
{
    if (n)
    {
        skp_rx_len  = n;
        skp_rx_naks = ep_naks;
        skp_rx_ts   = false;
        return;
    }
    Check(R_PL_SKP_RX, ep_naks == skp_rx_naks && !skp_rx_ts, "SKP Ordered Sets of %d SKP symbols: the endpoint %s", skp_rx_len,
          ep_naks != skp_rx_naks ? "Naked" : "went to Recovery (its TS1)");
    skp_rx_len = 0;
}

// The same window for SKP Ordered Sets the RC places (SkpPhase()): of 3 SKP,
// at every byte of the endpoint's word, back to back, between packets
void ChkSkpPlace(const char *what)
{
    static const char *place = "";
    if (what)
    {
        place       = what;
        skp_rx_len  = 3;
        skp_rx_naks = ep_naks;
        skp_rx_ts   = false;
        return;
    }
    Check(R_PL_SKP_RX, ep_naks == skp_rx_naks && !skp_rx_ts, "SKP Ordered Sets %s: the endpoint %s", place,
          ep_naks != skp_rx_naks ? "Naked" : "went to Recovery (its TS1)");
    skp_rx_len = 0;
}

void ChkDigestOpen(void)
{
    digest_msg_n = err_msg_n;
}

void ChkDigestRx(const char *what, const unsigned wrong, const uint32_t dev_status, const int credits)
{
    unsigned msgs = err_msg_n - digest_msg_n;
    Check(R_DIGEST_RX, wrong == 0 && msgs == 0 && (dev_status & 0xf) == 0 && credits != 0,
          "%s: %u read back wrong, %u error Message(s), Device Status errors 0x%x%s", what, wrong, msgs, dev_status & 0xf,
          credits == 0 ? ", posted credits not all returned" : "");
}

void ChkCplWait(const bool ok, const char *what)
{
    Check(R_CPL_WAIT, ok, "%s", what);
}

void ChkOrderPc(const bool ok, const char *what)
{
    Check(R_ORDER_PC, ok, "%s", what);
}

void ChkNpPass(const bool ok, const char *what)
{
    Check(R_NP_PASS, ok, "%s", what);
}

bool ChkNpFinite(void)
{
    return rc_fc_valid[FC_NONPOST] && !rc_inf_hdr[FC_NONPOST];
}

bool ChkFcFinite(const int t)
{
    return rc_fc_valid[t] && !rc_inf_hdr[t];
}

bool ChkFcOut(const int t)
{
    const uint32_t hdr  = (rc_lim_hdr[t] - ep_cons_hdr[t]) & 0xff;
    const uint32_t data = (rc_lim_data[t] - ep_cons_data[t]) & 0xfff;
    return ChkFcFinite(t) && (hdr == 0 || (t == FC_POST && !rc_inf_data[t] && data * 16 < (uint32_t)chk_mps));
}

ChkNp ChkNpState(void)
{
    return ChkNp{np_starve_ns != 0, np_starve_ns, np_posted, np_cpls, np_windows, np_posted_all, np_cpls_all};
}

void ChkTsShort(const bool on)
{
    ts_short_on = on;
}

void ChkCplEcho(const int k, const bool ok, const unsigned n)
{
    Check(R_CPL_RX, k == 0 && ok && n == 1, "the endpoint wrote back the data of its read %d (%s, %u time(s)): only read 0's, "
          "once, as the RC sent it in CplDs of 64 bytes", k, ok ? "as sent" : "not as sent", n);
}

void ChkUrPosted(void)
{
    ur_since |= UR_P;
    ErrExpect(EM_NF, Now(), true);
}

void ChkFault(const int fault)
{
    rc_fault_arm |= fault & ~CHK_FAULT_CPL_LOST;
    if (fault & CHK_FAULT_CPL_LOST)
    {
        cpl_lost_open = true;               // its Completion Timeout (Non-Fatal) may come any time
    }
    if (fault & CHK_FAULT_OVERFLOW)
    {
        fc_return_off = true;                   // credits past a Receiver Overflow are not defined
        ovf_at        = Now();
    }
}

void ChkOverflow(const unsigned lost)
{
    rc_fault_arm &= ~CHK_FAULT_OVERFLOW;
    if (lost)
    {
        fatal_since = true;                     // Receiver Overflow (2.6.1.2): Fatal
        ErrExpect(EM_FATAL, ovf_at);
    }
}

bool ChkErrMsgPending(void)
{
    return err_pend[EM_COR] || err_pend[EM_NF] || err_pend[EM_FATAL];
}

void ChkBarDmaOpen(const uint32_t bytes)
{
    bd_open   = bytes != 0;
    bd_need   = (bytes + 15) / 16;
    bd_last   = Now();
    bd_starve = 0;
    bd        = ChkBarDma{};
    BdCredits();
}

ChkBarDma ChkBarDmaTake(void)
{
    BdCredits();
    if (bd_starve)
    {
        bd.starved_ns += Now() - bd_starve;     // still short: counted up to now
        bd_starve = Now();
    }
    uint64_t gap = Now() - bd_last;             // no CplD since: a gap too
    bd.gap_ns    = (gap > bd.gap_ns) ? gap : bd.gap_ns;
    ChkBarDma r  = bd;
    bd           = ChkBarDma{};
    bd_last      = Now();
    return r;
}

unsigned ChkRcPostLeft(void)
{
    if (!rc_fc_valid[FC_POST] || rc_inf_hdr[FC_POST])
    {
        return 255;
    }
    return (rc_lim_hdr[FC_POST] - ep_cons_hdr[FC_POST]) & 0xff;
}

unsigned ChkEpPostLow(void)
{
    unsigned low    = ep_post_hdr_low;
    ep_post_hdr_low = 0xff;
    return low;
}

bool ChkEpPostCredits(unsigned *hdr, unsigned *data)
{
    *hdr  = ep_init1_hdr[FC_POST];
    *data = ep_init1_data[FC_POST];
    return ep_init1_valid[FC_POST];
}

int ChkEpNextSeq(void)
{
    return ep_next_seq;
}

void ChkBurst(const int bar)
{
    pr_burst_bar = bar;
}

void ChkIdleTimeout(const uint64_t ns)
{
    Check(R_PL_IDLE_TO, ns != 0, "no TS1s from the endpoint within twice the 2 ms timeout: it went to Detect, or stayed in Recovery.Idle");
    if (ns)
    {
        Check(R_PL_IDLE_TO, ns + CHK_IDLE_TO_EARLY_NS >= CHK_IDLE_TO_NS && ns <= CHK_IDLE_TO_NS + CHK_IDLE_TO_LATE_NS,
              "the endpoint's TS1s %.3f us after Recovery.Idle began: its timeout is 2000 us", ns / 1000.0);
    }
}

void ChkMsiExpect(const uint32_t addr)
{
    msi_mark_on   = (addr != 0);
    msi_mark_addr = addr;
    msi_mark_n    = 0;
    msi_mark_msis = 0;
}

unsigned ChkMsiSeen(void)
{
    return msi_seen;
}

unsigned ChkMsiMarks(void)
{
    return msi_mark_n;
}

unsigned ChkMsiBme0(void)
{
    return msi_bme0;
}

void ChkEpDma(unsigned *reqs, unsigned *np_left)
{
    *reqs    = ep_reqs;
    *np_left = ep_np - ep_np_done;
}

unsigned ChkEpReads(void)
{
    return ep_np;
}

int ChkOutstanding(void)
{
    int n = 0;
    for (const Req &r : req)
    {
        n += r.live;
    }
    return n;
}

bool ChkCreditsReturned(void)
{
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        if (!ep_init1_valid[t] || ((fc_return_off && t == FC_POST) || fc_mal_off))   // undefined past an overflow (posted) or a Malformed TLP
        {
            continue;
        }
        bool hdr_inf  = ep_init1_hdr[t] == FC_INFINITE_CREDITS;
        bool data_inf = ep_init1_data[t] == FC_INFINITE_CREDITS;
        if ((!hdr_inf && ((ep_lim_hdr[t] - rc_cons_hdr[t]) & 0xff) != ep_init1_hdr[t]) ||
            (!data_inf && ((ep_lim_data[t] - rc_cons_data[t]) & 0xfff) != ep_init1_data[t]))
        {
            return false;
        }
    }
    return true;
}

void ChkFcQuiet(const char *after)
{
    static const char *const fc_name[FC_NUMTYPES] = {"Posted", "Non-Posted", "Completion"};
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        if (!ep_init1_valid[t] || ((fc_return_off && t == FC_POST) || fc_mal_off))
        {
            continue;
        }
        bool     hdr_inf   = ep_init1_hdr[t] == FC_INFINITE_CREDITS;
        bool     data_inf  = ep_init1_data[t] == FC_INFINITE_CREDITS;
        uint32_t hdr_left  = (ep_lim_hdr[t] - rc_cons_hdr[t]) & 0xff;
        uint32_t data_left = (ep_lim_data[t] - rc_cons_data[t]) & 0xfff;
        bool     ok        = (hdr_inf || hdr_left == ep_init1_hdr[t]) && (data_inf || data_left == ep_init1_data[t]);
        Check(R_FC_LEAK, ok, "after %s: %s %u/%u credits available, InitFC %u/%u: %d header, %d data short", after, fc_name[t],
              hdr_left, data_left, ep_init1_hdr[t], ep_init1_data[t], hdr_inf ? 0 : (int)ep_init1_hdr[t] - (int)hdr_left,
              data_inf ? 0 : (int)ep_init1_data[t] - (int)data_left);
        if (!ok && rules[R_FC_LEAK].fails <= CHK_PRINT_MAX)
        {
            VPrint("****   the RC's last TLPs, the newest last:\n");
            for (unsigned i = (rc_hist_n > RC_HIST) ? rc_hist_n - RC_HIST : 0; i < rc_hist_n; i++)
            {
                const RcTlp &h = rc_hist[i % RC_HIST];
                VPrint("****     seq %4d  %-5s %4u DW  %3u data credits  at %.3f us\n", h.seq, TlpKind(h.type), h.len, h.credits,
                       h.ns / 1000.0);
            }
        }
    }
}

void ChkFnReset(void)
{
    int pc = PcieCapDw(), m = MsiCapDw(), pm = PmCapDw();
    cfg_reset_pend[1] = true;
    devctl_pend       = true;                   // CFG.DEV-CTL
    chk_mrrs          = CHK_MRRS_BYTES;
    chk_mps           = 128;                    // Device Control's default (7.8.4)
    dc_mps_wr         = 0;
    if (pc >= 0)
    {
        cfg_reset_pend[pc + 2] = true;
    }
    if (m >= 0)
    {
        cfg_reset_pend[m] = true;
    }
    if (pm >= 0)
    {
        cfg_reset_pend[pm + 1] = true;
    }
    ep_bme = msi_en = false;
    pm_dstate = 0;
    // Device Status error bits back to 0 (7.8.5): a UR before the reset is not owed
    ur_since    = 0;
    ur_clear    = false;
    corr_since  = fatal_since = false;
    poison_dev  = poison_np = false;
    rxcpl_err_nf = false;
}

void ChkFnKeep(void)
{
    for (int k : {1, 4})
    {
        cfg_keep_pend[k] = cfg_seen[k];
        cfg_keep_val[k]  = cfg_val[k];
    }
}

void ChkDirected(const int state)
{
    if (state == CHK_LTSSM_HOTRESET)
    {
        hr_open = true;
        hr_echo = false;
        hr_nums = true;
        hr_end  = 0;
    }
    else if (state == CHK_LTSSM_DISABLED)
    {
        dis_open  = true;
        dis_eios  = dis_after = false;
        dis_n     = 0;
    }
}

void ChkPmMissing(const int l23)
{
    Check(l23 ? R_PM_L23 : R_PM_L1_ENTRY, false, l23 ? "no PM_Enter_L23 within 100 us of its PME_TO_Ack: L2/L3 Ready not entered"
                                                     : "no PM_Enter_L1 within 100 us in D3hot: L1 not entered");
}

void ChkRxL0s(const bool on)
{
    if (on)
    {
        l0s_open = true;
        l0s_ts   = false;
        l0s_naks = ep_naks;
        return;
    }
    Check(R_PL_RX_L0S, !l0s_ts && ep_naks == l0s_naks, "the RC in and out of L0s: the endpoint %s",
          l0s_ts ? "went to Recovery (its TS1/TS2)" : "Naked");
    l0s_open = false;
}

void ChkLoopback(const bool on, const unsigned n)
{
    if (on)
    {
        lb_open  = true;
        lb_bad   = lb_in = false;
        lb_next  = 1;
        lb_got   = 0;
        lb_entry = n;
        return;
    }
    if (!lb_open)
    {
        return;                                 // judged already (PlWindows())
    }
    Check(R_PL_LOOPBACK, n && !lb_bad && lb_got >= n, "the RC sent %u TS1 in Loopback.Active (0: no echo of its Loopback.Entry "
          "TS1s): %u came back%s", n, lb_got, lb_bad ? ", not in order" : "");
    lb_open = false;
}

void ChkCompliance(const bool on)
{
    if (on)
    {
        cp_open  = true;
        cp_n     = 0;
        cp_t0    = cp_first = 0;
        return;
    }
    Check(R_PL_COMPLIANCE, cp_n && cp_t0 && cp_first >= cp_t0 + CHK_COMPLIANCE_NS - 1000000,
          "the RC electrically idle from %.3f us: %u compliance patterns from the endpoint, the first at %.3f us", cp_t0 / 1000.0,
          cp_n, cp_first / 1000.0);
    cp_open = false;
}

void ChkRsvdRx(const bool ok, const char *what)
{
    Check(R_TL_RSVD_RX, ok, "%s", what);
}

void ChkBeRx(const bool ok, const char *what)
{
    Check(R_BE_RX, ok, "%s", what);
}

void ChkMsi64(const bool got, const uint64_t addr)
{
    Check(R_MSI_64, got, "no MSI to the Message Address 0x%llx (Message Upper Address set) after its doorbell",
          (unsigned long long)addr);
}

void ChkCplLost(const int tag)
{
    cpl_lost_open = true;                       // its Completion Timeout (Non-Fatal) may come any time
    EpReq &e      = ep_req[tag & 0xff];
    if (e.live && !e.lost && ep_np_done < ep_np)
    {
        ep_np_done++;                           // ChkEpDma(): no longer outstanding, it times out
    }
    e.lost        = true;                       // TL.REQ-TAG: its tag free once it may have timed out
    if (cto_arm && !cto_n++)
    {
        cto_t0   = e.live ? e.sent : Now();     // TL.CPL-TO: timed from the first one dropped
        cto_addr = e.addr;
    }
}

void ChkCtoArm(const bool on)
{
    if (on)
    {
        cto_arm   = true;
        cto_n     = 0;
        cto_seen  = 0;
        cto_nf    = cto_retry = false;
        return;
    }
    if (cto_arm && cto_n && !cto_seen)
    {
        if (Now() >= cto_t0 + CHK_CTO_MAX_NS + CHK_CTO_SLACK_NS)
        {
            Check(R_CPL_TO, false, "no sign of a Completion Timeout %.3f ms after the request the RC never completed (%u dropped): "
                  "no Device Status Non-Fatal, no ERR_NONFATAL, not sent again", (Now() - cto_t0) / 1e6, cto_n);
        }
        else
        {
            VPrint("===> Checker: Completion Timeout: the window closed %.1f us after the request, before 50 ms: not judged\n",
                   (Now() - cto_t0) / 1000.0);
        }
    }
    else if (cto_arm && cto_n)
    {
        // Non-Fatal; Advisory only for a request it sends again, with
        // Role-Based Error Reporting (6.2.3.2.4.4)
        Check(R_CPL_TO, cto_nf || (cto_retry && EpRber()), "its Completion Timeout not reported: no Device Status Non-Fatal, no "
              "ERR_NONFATAL (Advisory only for a request sent again, with Role-Based Error Reporting)");
    }
    cto_arm = false;
}

bool ChkCtoSeen(uint64_t *t0)
{
    *t0 = cto_n ? cto_t0 : 0;
    return cto_seen != 0;
}

void ChkDllpRsvdRx(const bool ok, const char *what)
{
    rc_fault_arm &= ~CHK_FAULT_DLLP_RSVD;
    Check(R_DL_RSVD_RX, ok && dllp_rsvd_sent, "%s", dllp_rsvd_sent ? what : "no DLLP of a reserved Type or VC1-7 sent");
    dllp_rsvd_sent = 0;
}

void ChkReqD3(const bool ok, const char *what)
{
    Check(R_REQ_D3, ok, "%s", what);
}

void ChkSrcOverflow(const bool ok, const char *what)
{
    Check(R_SRC_OVERFLOW, ok, "%s", what);
}

void ChkDmaResume(const bool ok, const char *what)
{
    Check(R_DMA_RESUME, ok, "%s", what);
}

void ChkMsiBme(const bool ok, const char *what)
{
    Check(R_MSI_BME, ok, "%s", what);
}

void ChkBmeDrops(const bool ok, const char *what)
{
    Check(R_BME_DROPS, ok, "%s", what);
}

// The board report: one fixed text format, README.md (Board reports). The
// board fills the same lines from the endpoint's own counters
void ChkBoardReport(const int code_errors, const char *code_from)
{
    static const char *dir[2] = {"rx", "tx"};   // as the endpoint sees them
    VPrint("BOARD-REPORT v1 begin src=sim\n");
    for (int d = 0; d < 2; d++)
    {
        const FcGap &g = fc_gap[d];
        std::string  b;
        for (unsigned i = 0; i < FC_GAP_BINS; i++)
        {
            char s[40];
            if (i == FC_GAP_BINS - 1)
            {
                snprintf(s, sizeof s, "%u+:%u", fc_gap_us[i - 1], g.bin[i]);
            }
            else
            {
                snprintf(s, sizeof s, "%u-%u:%u,", i ? fc_gap_us[i - 1] : 0, fc_gap_us[i], g.bin[i]);
            }
            b += s;
        }
        VPrint("BOARD-REPORT v1 fc-p-gap dir=%s n=%u max_us=%.1f bins_us=%s\n", dir[d], g.n, g.max / 1000.0, b.c_str());
    }
    const unsigned recs = ChkLinkCounts().recoveries;
    char           ce[16] = "na";
    if (code_errors >= 0)
    {
        snprintf(ce, sizeof ce, "%d", code_errors);
    }
    VPrint("BOARD-REPORT v1 recovery n=%u lost_lock=%u ts1_rx=%u code_errors=%s code_from=%s\n", recs,
           std::min(ep_rec_began, recs), recs - std::min(ep_rec_began, recs), ce, code_from);
    VPrint("BOARD-REPORT v1 end\n");
}

void ChkAckRsvd(void)
{
    if (ack_rsvd_open)
    {
        Check(R_DL_RSVD_RX, true, "");
        ack_rsvd_open = false;
    }
}

void ChkFcResync(void)
{
    // After Malformed TLPs whose credits the endpoint counts its own way. What
    // it advertises now is all back, so credits are judged again from here
    // (FC.RETURN, FC.RANGE).
    if (!fc_mal_off)
    {
        return;
    }
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        if (ep_init1_valid[t])
        {
            rc_cons_hdr[t]  = ep_lim_hdr[t] - ep_init1_hdr[t];
            rc_cons_data[t] = ep_lim_data[t] - ep_init1_data[t];
        }
    }
    fc_mal_off = false;
}

// PL.PERST: the endpoint's first ordered set or packet after PERST# (a
// Fundamental Reset), or one while it is asserted. A TS1 of Polling: Link
// and Lane PAD, at 2.5 GT/s
static void PlPerst(const char *what, const pTS_t ts, const bool ts1)
{
    bool ts1_poll = ts1 && ts && ts->linknum == CHK_PAD && ts->lanenum == CHK_PAD && GetLinkSpeed(chk_node) == 1;
    if (GetLtssmPerst(chk_node))
    {
        if (Now() - perst_t0 > CHK_PERST_GRACE_NS)
        {
            Check(R_PL_PERST, false, "a %s from the endpoint %.3f us after PERST# was asserted", what, (Now() - perst_t0) / 1000.0);
            perst_open = false;
        }
        return;
    }
    uint64_t rel = GetLtssmPerstNs(chk_node);
    Check(R_PL_PERST, ts1_poll && Now() - rel <= CHK_PERST_DETECT_NS,
          "its first after PERST# was released (%.3f us before): a %s%s (Link 0x%x, Lane 0x%x, Gen%d), a TS1 of Polling (Link "
          "and Lane PAD) at 2.5 GT/s expected, by 20 ms", (Now() - rel) / 1000.0, what, ts1_poll ? " too late" : "",
          ts ? ts->linknum : 0, ts ? ts->lanenum : 0, GetLinkSpeed(chk_node));
    perst_open = false;
}

void ChkPerst(void)
{
    perst_open     = true;
    perst_t0       = Now();
    link_off_until = perst_t0 + CHK_PERST_GRACE_NS;
}

void ChkVolatile(const uint64_t addr, const uint32_t n)
{
    if (std::find(volatiles.begin(), volatiles.end(), std::make_pair(addr, n)) == volatiles.end())
    {
        volatiles.push_back({addr, n});         // once: enumerated again, the same BARs
    }
    for (uint32_t i = 0; i < n; i++)
    {
        mem.erase(addr + i);
        maybe.erase(addr + i);
    }
}

// PL.NOISE: the link back in L0 in time
static void PlNoiseDue(void)
{
    if (noise_on && noise_due && Now() > noise_due && GetLtssmState(chk_node) != CHK_LTSSM_L0)
    {
        Check(R_PL_NOISE, false, "the link not back in L0 %.3f us after the line noise ended (LTSSM state %d)",
              CHK_NOISE_L0_NS / 1000.0, GetLtssmState(chk_node));
        noise_due = 0;
    }
}

void ChkNoise(const bool on, const uint64_t end_ns)
{
    if (on)
    {
        noise_on  = true;
        noise_due = end_ns + CHK_NOISE_L0_NS;
        return;
    }
    // the link quiet again: what the link rules time starts from here
    noise_on  = false;
    noise_due = 0;
    uint64_t l0 = L0Now();
    for (int s = 0; s < 4096; s++)
    {
        rc_tx_ns[s]   = rc_pending[s] ? l0 : rc_tx_ns[s];
        rc_tx_wall[s] = rc_pending[s] ? Now() : rc_tx_wall[s];
        ep_tx_ns[s]   = l0;
    }
    ep_ack_ns = ep_ack_prev_ns = l0;
    rc_p_block_ns = rc_p_block_ns ? l0 : 0;     // FC.RETURN-10US: still out, timed from here
    ep_last_rpl   = -1;
    rc_nak_owed   = rc_nak_since = false;
    ep_rpl_noprog[0] = ep_rpl_noprog[1] = 0;
    ep_rpl_ok[0]     = ep_rpl_ok[1]     = true;
    ep_ts_since   = false;
    rc_bad_seq    = -1;
    rc_bad_frame  = false;
    for (int t = 0; t < FC_NUMTYPES; t++)
    {
        ep_fc_last_ns[t] = ep_fc_last_ns[t] ? l0 : 0;
    }
    pl_skp_base    = Now();
    pl_skp_first   = true;
    pl_ep_training = false;
    pl_ep_eidle    = false;
    pl_tsc_run     = false;
    pl_eios_n      = 0;
}

void ChkNoiseResult(const bool ok, const char *what)
{
    Check(R_PL_NOISE, ok, "%s", what);
}

void ChkEpErrInj(const bool on, const bool new_only)
{
    ep_inj_on  = on || ep_line_err;
    ep_inj_new = on ? new_only : !ep_line_err;
}

unsigned ChkExtSynch(const bool on)
{
    xs_on  = on;
    xs_ts1 = 0;
    unsigned n = xs_judged;
    xs_judged  = 0;
    return n;
}

ChkRejected ChkRejectedCounts(void)
{
    return {ep_rej[0], ep_rej[1], ep_rej_again, ep_inj_open};
}

unsigned ChkEpErrInjSeen(void)
{
    return ep_inj_seen;
}

void ChkCplPass(const bool ok, const char *what)
{
    Check(R_CPL_PASS, ok, "%s", what);
}

void ChkAer(const bool ok, const char *what)
{
    Check(R_CFG_AER, ok, "%s", what);
}

void ChkErrMsgs(unsigned n[3])
{
    for (int k = 0; k < 3; k++)
    {
        n[k] = err_msg_by[k];
    }
}
