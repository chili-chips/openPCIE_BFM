// SPDX-FileCopyrightText: 2025-2026 Chili.CHIPS
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// Copyright (c) 2025-2026 Chili.CHIPS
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
//   The Artix-7 RC model (make RC=model, tb_rc.sv): pcieVHost on node 2 as
//   the root complex, set up the way the Artix-7 PCIE_2_1 root port behaves
//   on the link (5.sim/README.md, "Profile: Artix-7 RC against pcieVHost").
//   It trains the link, brings up flow control, then runs our RC firmware
//   (3.sw/RC-direct): the same requests, paced as the firmware sends them
//   through the hard macro. It checks every Completion: tag, Requester ID,
//   status, byte count, and the values read back. With A7RC=1 one request
//   is outstanding at a time, as with the firmware; the tester also sends
//   them back to back. make PROFILE=lite (A7RC_PROFILE) leaves out the
//   stimulus a Linux host never sends (FullOnly()).
//==========================================================================

#include <stdarg.h>
#include <stdio.h>
#include <functional>
#include <vector>
#include <random>
#include <stdlib.h>
#include <string.h>
#include <string>
#include <unistd.h>

#include "VProcClass.h"
#include "pcieModelClass.h"

extern "C"
{
#include "ltssm.h"
}

#include "a7rc_check.h"
#define EP_DMA_CONSTANTS_ONLY
#include "ep_dma.h"
#include "ep_cam.h"                     // the camera source: its numbers and words
#define EP_MSI_CONSTANTS_ONLY
#include "ep_msi.h"


// ---- Artix-7 RC profile -------------------------------------------------
// Polling.Active TS1s: 1025 with real timers, 17 with SIM_FAST_TRAIN.
// Our hard macro runs use SIM_FAST_TRAIN.
#define A7RC_POLL_ACTIVE_TS1  17
#define A7RC_N_FTS            255
// Scrambling, as the lab RC: on the serial line, and at the PIPE against an
// endpoint that scrambles there (A7RC_PIPE_SCRAMBLE, openCologne-PCIE's EP RTL).
// Our hard macro and the pcieVHost endpoint scramble at the PIPE only on
// hardware (SIM_PIPE_CODING). Against them the RC sets Disable Scrambling.
#if defined(SIM_SERIAL) || defined(A7RC_PIPE_SCRAMBLE)
#define A7RC_TS_CTL           0x00
#else
#define A7RC_TS_CTL           0x08
#endif
#define A7RC_SKP_INTERVAL     1474  // symbols
#define A7RC_ACK_TICKS        92    // Ack 98 symbol times after the TLP's END: with the link, the hard macro's 222 ns at Gen2 (make HM_PROBE=1)
#define A7RC_ACK_TICKS_X2     112   // x2: under Table 3-6's 128 symbol times (Gen1; Gen2 179) with the Ack's own; not measured
#define A7RC_ACK_TICKS_X4     64    // x4: under Table 3-6's 73 symbol times (Gen1; Gen2 124) with the Ack's own; the hard macro's not measured
static int a7rc_ack_ticks = A7RC_ACK_TICKS;   // by the link's width (VUserMain2())
static int a7rc_width     = 1;                // the trained width (VUserMain2())
// Rates the RC advertises: 1 or 2 (make SIM_RC_GEN)
#ifndef RC_GEN
#define RC_GEN 2
#endif

// The tester may reverse its lanes (make LANE_REV_RC=1, or A7RC_LANE_REV=1
// at run time; openPCIE: make SIM_LANE_REV=rc or both)
#ifndef LANE_REV_RC
#define LANE_REV_RC 0
#endif

// The tester: TS counts and idle times up to so many more than the least (SetLtssmVary())
#define A7RC_VARY             8

#define START_MAX_US          100   // the start-up offset, at most (seeds other than 1)
#define A7RC_CFG_IDLE_TICKS   17    // L0 (InitLinkGen() returns) to the Configuration.Idle SKP
#define A7RC_INITFC_TICKS     88    // then to the first InitFC: 657 ns after the last training TS
#define A7RC_P_HDR_CR         32
#define A7RC_P_DATA_CR        437
#define A7RC_NP_HDR_CR        12
#define A7RC_NP_DATA_CR       24    // Cpl: infinite, the model's default

// Mode:
//   0 (default): the tester. The lab RC's sequence, then stimulus the spec
//     allows but the lab RC never sends (Stress()).
//   1 (make A7RC=1): literal. Only what the lab RC sends.
#ifndef A7RC_LITERAL
#define A7RC_LITERAL          0
#endif

// ---- the RC firmware (3.sw/RC-direct/main.c, 3.sw/common/pcie.c) ---------
#define FW_REQUESTER_ID       0x10ee
#define FW_EP                 (1 << 24)     // Configuration address: bus 1, device 0, function 0
#define FW_WINDOW_BASE        0x80000000    // the window the BARs are placed in
#define FW_WINDOW_SIZE        0x80000000
// -DA7RC_BAR64_HI places a 64-bit BAR other than BAR0 4 GB up (Address[63:32] 1).
// Requests to it then use 4-DW headers. The lab firmware does not do this.
#ifdef A7RC_BAR64_HI
#define FW_BAR64_HI           1u
#else
#define FW_BAR64_HI           0u
#endif
#define FW_TEST_DATA         0x00000006    // the self-test: written to BAR0, read back
#define FW_NUM_BARS           6
#define FW_CRS_RETRIES        100

#define CFG_ID                0x00
#define CFG_COMMAND           0x04
#define CFG_BAR0              0x10
#define CMD_MEM_BUS_MASTER    0x00000006

// Results, as the firmware writes them to PCIE_RESULT
#define RESULT_PASS           0x0000face
#define RESULT_FAIL           0x0000dead
#define RESULT_NO_DEVICE      0xbad00000
#define RESULT_CFG_FAILED     0xbad00002
#define RESULT_BAR0_FAILED    0xbad00003

#define CPL_TIMEOUT           8             // not a PCIE status: no Completion

// Firmware time, measured with the hard macro and eduBOS5. Each is ns from the
// END of the endpoint's last TLP to the STP of the next request, at Gen2.
// At Gen1 the hard macro adds FW_GEN1_NS to each.
// First request: timed from L0 (the last training TS). The SOC leaves reset at
// DL_Active (core_rst_n follows trn_link_up), boots, then waits STARTUP_US.
// Our runs build the firmware with SIM=1, so STARTUP_US is 75.
// On hardware it is 100000 (100 ms, 6.6.1), timed with rdcycle.
#define FW_FIRST_NS           80958
#define FW_FIRST_GEN1_NS      74      // more at Gen1
#define FW_GEN1_NS            996
#define FW_CMD_OFF_NS         12172   // ID read, then Command = 0
#define FW_BAR_FIRST_NS       10084   // Command = 0, then BAR0 all ones
#define FW_SIZE_RD_NS         8996    // a BAR all ones, then its read back
#define FW_HI_RD_NS           9060    // the same, upper half of a 64-bit BAR
#define FW_PLACE_NS           14452   // read back, then the BAR's base
#define FW_HI_ONES_NS         12892   // read back, then the upper half all ones
#define FW_PARK_NS            12716   // upper half read back, then the lower half parked at 0
#define FW_PARK_HI_NS         9812    // then the upper half, parked above 4 GB
#define FW_NEXT_PLACED_NS     10724   // a BAR placed, then the next one all ones
#define FW_NEXT_BAR0_NS       256     // more, after BAR0
#define FW_NEXT_PARKED_NS     10484   // a 64-bit BAR parked, then the next one all ones
#define FW_NEXT_EMPTY_NS      12556   // a BAR not implemented, then the next one all ones
#define FW_CMD_ON_NS          12732   // the last BAR, then Command = Memory + Bus Master
#define FW_MWR_NS             6292    // then the self-test write
#define FW_MRD_NS             3984    // its read, from the write's STP: no Completion between
// Not measured, as our endpoint takes none of these paths: an I/O BAR, a 64-bit
// BAR placed, a BAR that does not fit. They use the nearest time above.
#define FW_CRS_NS             373876  // CRS, then the request again (make SIM_FAULT=crs): CRS_WAIT_US, 374 in the SIM=1 build

// The model's own latency, taken off the firmware times.
// RX_TX: a Completion's END on the wire to VUserInput_2(), plus a request call to its STP.
// L0: the last training TS on the wire to InitLinkGen()'s return, plus that call-to-STP time.
#define FW_MODEL_RX_TX_NS     ((GetLinkSpeed(rc_node) == 1) ? 24 : 8)
#define FW_MODEL_L0_NS        194

// ---- the endpoint: what the checks expect ---------------------------------
// Another project's endpoint brings its own file: -DA7RC_EP_EXPECT='"file.h"'.
// It defines EP_VENDOR_ID, EP_DEVICE_ID and ep_bar_size[FW_NUM_BARS].
// The default is ours, usercode/VUserMain1.cpp.
#ifdef A7RC_EP_EXPECT
#include A7RC_EP_EXPECT
#else
#define EP_VENDOR_ID          0x14fc
#define EP_DEVICE_ID          0x0002

// BAR sizing reads: BAR0 4 KB, BAR1 1 KB, 32-bit; BAR2/3 64-bit 8 GB, prefetchable;
// BAR4, BAR5 not implemented
static const uint32_t ep_bar_size[FW_NUM_BARS] = {0xfffff000, 0xfffffc00, 0x0000000c, 0xfffffffe, 0x00000000, 0x00000000};
#endif

// The tester's largest request, in DWs. An endpoint whose registers take less
// than a whole packet sets it in its file (EP_MAX_DW 1 for one-DW registers).
#ifndef EP_MAX_DW
#define EP_MAX_DW             1024
#endif

// The tester's memory requests stay in the first EP_SCRATCH_BYTES of each
// BAR. Ours is memory throughout. Another project's endpoint sets its own;
// the default 32 covers what Stress() writes.
#ifndef EP_SCRATCH_BYTES
#ifdef A7RC_EP_EXPECT
#define EP_SCRATCH_BYTES      32
#else
#define EP_SCRATCH_BYTES      4096
#endif
#endif

// The firmware's Completion wait, from the request's STP to its 0xBAD00002
// (make SIM_FAULT=nocpl). CPL_TIMEOUT_US is 2180 in the SIM=1 build.
#define FW_CPL_TIMEOUT_NS     2178670

static int          rc_node   = 2;     // set by VUserMain2()
static int          tx_tag    = 0;     // the firmware's request count: tag = its low 5 bits
static bool         gen1_seen = false; // the link ran at Gen1 while the firmware ran

// The last Completion: count, tag, Requester ID, status, byte count and data,
// and the link time it came in
static int      cpl_count  = 0;
static int      cpl_tag    = 0;
static int      cpl_rid    = 0;
static int      cpl_status = 0;
static int      cpl_bytes  = 0;
static uint8_t  cpl_data[4096];
static int      cpl_mark   = 0;            // cpl_count before the request WaitForCpl() waits for
static int      cpl_want_rid = FW_REQUESTER_ID;   // the Requester ID WaitForCpl() expects (Headers())
static unsigned pme_acks   = 0;            // PME_TO_Ack Messages from the endpoint (Messages())

// The tag of the next request that waits in WaitForCpl(). Taken before the
// request is sent, since memRead() returns only once the TLP is out.
// Its Completion may come in while the RC is still sending.
static int NewTag(void)
{
    cpl_mark = cpl_count;
    return tx_tag++ & 0x1f;
}
static uint64_t cpl_ns     = 0;
static uint64_t l0_ns      = 0;     // the link time training ended

// Per tag, for requests sent back to back (Stress()): read data and tags seen
static uint32_t cpl_tag_data[32];
static uint32_t cpl_tag_seen = 0;
// ... and per tag its status, and the link time since the Completion before it (CfgRace())
static int      cpl_tag_status[32];
static uint64_t cpl_tag_after[32];
static uint64_t cpl_tag_ns[32];             // ... and the link time it came in (CfgDma())
static uint8_t  cpl_tag_bytes[32][64];       // ... and the first 64 bytes of its data

static int      errors     = 0;
static unsigned goals_met  = 0, goals_missed = 0, goals_skipped = 0;   // Goal(), GoalSkip()

// The BARs the firmware placed in the window: base and size (0: not placed)
static uint64_t bar_base[FW_NUM_BARS];
static uint32_t bar_size[FW_NUM_BARS];
static uint32_t bar_wr[FW_NUM_BARS];         // each BAR DW as the firmware left it, placed or parked
static bool     bar_wr_set[FW_NUM_BARS];

static void CfgWr32(pcieModelClass *pcie, const int reg, const uint32_t val, const int wait_ns, const char *what);

// The firmware's last write of a BAR DW, for Reenumerate()
static void BarWr(pcieModelClass *pcie, const int i, const uint32_t val, const int wait_ns, const char *what)
{
    CfgWr32(pcie, CFG_BAR0 + 4 * i, val, wait_ns, what);
    bar_wr[i]     = val;
    bar_wr_set[i] = true;
}

// Random stimulus: one seed for all of it, make SEED=N (A7RC_SEED)
static std::mt19937 rng;

static uint32_t Rand(const uint32_t n)
{
    return rng() % n;
}

// Profiles: make PROFILE=lite|full (A7RC_PROFILE; README, "Profiles: lite and full").
// True, and a log line, when stimulus 'what' is full only and the profile is lite.
// The caller then leaves it out.
static inline bool FullOnly(const char *what)
{
    if (!ChkLite())
    {
        return false;
    }
    VPrint("===> RC model: %s not tried: full profile only (PROFILE=lite)\n", what);
    return true;
}

// Stimulus coverage: how often each kind ran, printed at the end
enum
{
    S_FW, S_CFG_RD, S_CFG_WR, S_B2B_WR, S_B2B_RD, S_FILL, S_MIX_WR, S_MIX_RD, S_MULTI_DW, S_PARTIAL_BE, S_AT_4KB,
    S_GAP_NONE, S_GAP_RANDOM, S_BURST, S_OUT_MAX, S_UR_NP, S_UR_P, S_VDM1, S_ERR_CLR, S_ECRC, S_POISON, S_TC_ATTR, S_NAK, S_ACK_HOLD, S_ACK_SLOW, S_BURST_WR, S_BURST_ROUND, S_BAD_LCRC, S_DUP, S_BAD_DLLP,
    S_DROP, S_NULLIFY, S_SEQ_SKIP, S_BAD_ECRC, S_ACK_UNSENT, S_NAK_ACKS, S_REPLAY_NUM, S_BAD_DISP, S_BAD_CODE, S_EP_REQ, S_FC_HOLD,
    S_SPEED, S_RETRAIN, S_RETRAIN_SPEED, S_ERR_EN, S_MALFORMED, S_OVERFLOW, S_SOAK_RD, S_SOAK_WR, S_STREAM_WR, S_STREAM_RD, S_STREAM_HOLD, S_IDLE_TO,
    S_MSI, S_LITEPCIE, S_LINK_CNT, S_LOCK_TO, S_NO_SKP, S_MSG_PME, S_MSG_SSPL, S_MSG_IGNORED,
    S_UR_MSE, S_UR_D3, S_UR_ATOMIC, S_SKP_LEN, S_TS_SHORT, S_BAD_FRAME, S_MAL_KIND, S_MAL_OPT, S_CPL_RX,
    S_RETRAIN_BURST, S_RETRAIN_DMA,
    S_DISABLE, S_HOT_RESET, S_LOOPBACK, S_COMPLIANCE, S_REENUM, S_D3_L1, S_L1_EXIT, S_L23, S_TX_L0S, S_DEV_NUM,
    S_RSVD_TLP, S_RSVD_ACK, S_MSG_TC,
    S_ZERO_LEN, S_BE_NC, S_CPL_TO, S_MSI_64,
    S_CPL_PASS, S_MRRS, S_PERST, S_NOISE,
    S_DLLP_RSVD, S_MSI_BE, S_MSI_OFF, S_MPS_OVER, S_CPL_UNEXP, S_CSR_RD, S_LP_STOP, S_LP_SHORT, S_REQ_D3,
    S_CFG_RACE_RD, S_CFG_RACE_CFG, S_SERR, S_EXT_SYNCH, S_SKP_PHASE,
    S_DIGEST_WR, S_DIGEST_FLOOD, S_CFG_DMA, S_ORDER_PC, S_BAR_DMA, S_NP_HOLD, S_NP_CFG, S_BME_DMA, S_TXN_PEND,
    S_DMA_BOARD, S_DMA_NOISE, S_STALE, S_CAM, S_AER, S_HDR_WR, S_HDR_RD, S_REC_BURST,
    S_NUM
};

static const char *stim_name[S_NUM] =
{
    "lab RC firmware requests", "config sweep reads", "config sweep writes", "back-to-back writes",
    "back-to-back reads", "mix: fill writes", "mix: writes", "mix: reads", "mix: more than 1 DW", "mix: partial Byte Enables",
    "mix: ending at a 4 KB boundary", "mix: no gap before", "mix: a random gap before", "mix: bursts (4-12, mostly reads)",
    "mix: most requests outstanding", "unsupported: non-posted (UR)",
    "unsupported: posted (dropped)", "vendor message type 1 (dropped)", "error status cleared (RW1C)", "ECRC (TD 1) requests",
    "poisoned writes", "reads with TC 1-7, RO/NS", "Naks of good TLPs", "Acks held past the replay timer", "Acks late within the limit", "posted burst: writes", "posted burst: rounds read back",
    "TLPs with a bad LCRC", "duplicate TLPs", "DLLPs with a bad CRC", "the endpoint's TLPs lost",
    "nullified TLPs", "sequence numbers skipped", "TLPs with a bad ECRC", "Acks for a TLP never sent", "Naks that acknowledge", "Acks held through a REPLAY_NUM rollover", "TLPs with a disparity error (serial)", "TLPs whose END is a code error (at the PIPE: RxStatus 100)",
    "the endpoint's requests (DMA)",
    "UpdateFCs held (credit starvation)", "speed changes, reads outstanding",
    "Recovery at a random point", "... with a speed change", "error Messages enabled (Device Control)",
    "writes over Max_Payload_Size (Malformed)", "posted writes lost to an overflow",
    "soak: reads", "soak: writes", "stream: writes", "stream: reads", "stream: reads, the Acks held", "Recovery.Idle without Idle data (IDLE_TO=1)",
    "MSI doorbells (MSI)", "LitePCIe DMA buffers, each way", "link counters compared", "Recovery.RcvrLock disturbed for 24 ms (LOCK_TO=1)", "SKP Ordered Sets stopped (NO_SKP=1)",
    "PME_Turn_Off (PME_TO_Ack)", "Set_Slot_Power_Limit (captured)", "Unlock, Ignored Messages (dropped)",
    "Memory Space Enable 0: requests (UR)", "D3hot: memory requests (UR)", "AtomicOps unsupported (UR)",
    "SKP Ordered Sets of 1, 2, 4, 5 SKP", "Recoveries with TS cut short", "TLPs with a framing error",
    "Malformed TLPs (must be dropped)", "Malformed by an optional check", "the endpoint's reads: odd Completions",
    "Recovery, bursts in flight", "Recovery, the LitePCIe DMA running",
    "Link Disable (Disabled, Detect)", "Hot Reset", "Loopback, the RC as master", "Polling.Compliance (COMPLIANCE=1)",
    "enumerated again after a reset", "D3hot: L1 entered (PM_Enter_L1)", "L1 left for a TLP (Recovery)",
    "L2/L3 Ready (PM_Enter_L23)", "the RC's Tx_L0s", "Type 0 Cfg to Device Numbers 7, 5",
    "requests with reserved bits set", "Acks and Naks with reserved bits set", "PM/Error Messages on TC 1-7 (Malformed)",
    "zero-length reads and writes", "non-contiguous Byte Enables", "the endpoint's requests never completed",
    "MSIs to a 64-bit Message Address",
    "reads behind the endpoint's writes (D2a)", "the endpoint's reads, MRRS 128 or 256", "PERST# (Fundamental Reset)",
    "line noise, each way (NOISE=US)",
    "DLLPs of a reserved Type or VC1", "doorbells with partial Byte Enables", "MSI/Bus Master Enable off, an MSI waiting",
    "Max_Payload_Size over Supported", "Unexpected Completions, nothing read", "LitePCIe register reads, > 1 DW or partial",
    "LitePCIe Writer stopped mid-transfer", "LitePCIe descriptors of 4 bytes", "D3hot, the DMA running",
    "cfg race: memory reads (CFG_RACE=N)", "cfg race: config reads among them",
    "SERR# Enable: an ERR_FATAL (Signaled System Error)", "Recoveries with Extended Synch set",
    "SKP Ordered Sets placed (every word byte, back to back, between packets)",
    "MWr with a digest (TD 1): 3- and 4-DW headers, odd lengths", "MWr with a digest: every posted credit at once",
    "cfg dma: config reads, the DMA running (CFG_DMA=N)", "order pc: reads of the producer's count (ORDER_PC=N)",
    "bar dma: writes into BAR0, the DMA reading (BAR_DMA=N)", "non-posted UpdateFCs held, the DMA running",
    "config reads, the endpoint out of non-posted credits", "Bus Master Enable 0, a DMA read waiting",
    "Transactions Pending reads (txn-pend)",
    "DMA as on a board: buffers (host_dma.h)", "line error bursts, the DMA running", "host buffers refilled late or early",
    "camera lines through the DMA (CAM=N)", "AER: errors injected, status checked",
    "headers: writes, random Requester ID, Tag, Byte Enables (HDR=N)", "headers: reads, the same",
    "Recovery bursts: code errors, idle, noise, TS1 (REC_BURST=1)",
};

static unsigned stim[S_NUM];

// The firmware's halt(): thrown with the result marker
struct Halt
{
    uint32_t marker;
};

// make CASE=<name>: the chosen testcases ran, the rest are left out
struct Done
{
};

// The endpoint answers no more. The tester ends, and the run gets a verdict
// instead of hitting the test bench's time limit. Thrown at the third request
// in a row without its Completion, or at once where many wait and none moves.
struct Silent
{
    const char *where;
};

#define CPL_LOST_MAX          3

static bool tester_on = false;          // the lab firmware has its own timeouts
static int  cpl_lost  = 0;

static void CplLost(const char *where, const bool all = false)
{
    if (tester_on && (all || ++cpl_lost >= CPL_LOST_MAX))
    {
        throw Silent{where};
    }
}

static uint32_t ReqMax(const uint32_t bytes)
{
    return (bytes > 4 * EP_MAX_DW) ? 4 * EP_MAX_DW : bytes;
}

// openPCIE: the reset level, read in a delta cycle (no clock).
// Upstream waited for an interrupt on the release edge, registered after setup.
// An earlier release was lost and the model waited forever (issue 57).
static bool InReset(VProc *vp)
{
    unsigned rst;

    vp->read(RESET_STATE, &rst, 1);
    return rst & 1;
}

//-------------------------------------------------------------
// VUserInput_2()
//
// Keeps the fields of each Completion for WaitForCpl()
//-------------------------------------------------------------

extern "C" void CalcLcrc(PktData_t *pkt);

// CplRx(): with the RC's memory off (CONFIG_DISABLE_MEM), the endpoint's reads
// of EP_CPL_BASE come here. The RC answers read k by kind:
//   0: two CplDs of 64 bytes (a Root Port's RCB, 2.3.1.1)
//   1: UR;  2: CA;  3: a poisoned CplD;  4: none
// Its write-backs to EP_CPL_ECHO are compared.
static bool            cplrx_on    = false;
static pcieModelClass *cplrx_pcie  = NULL;
static int             cplrx_reads = 0;
static int             cplrx_tag0  = -1;
static uint32_t        cplrx_rid0  = 0;
static unsigned        cplrx_echo[EP_CPL_N];
static bool            cplrx_bad[EP_CPL_N];

static PktData_t CplRxByte(const int k, const int i)
{
    return (PktData_t)((k * 29 + i * 7 + 3) & 0xff);
}

static void CplRxIn(const pPkt_t pkt)
{
    int      type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    uint64_t addr = GET_TLP_ADDRESS(pkt->data);
    bool     rd   = type == TL_MRD32 || type == TL_MRD64;
    int      k    = (int)((addr - (rd ? EP_CPL_BASE : EP_CPL_ECHO)) >> 12);
    if ((!rd && type != TL_MWR32 && type != TL_MWR64) || k < 0 || k >= EP_CPL_N)
    {
        VPrint("**** ERROR: RC model: the endpoint's TLP of type 0x%02x at 0x%llx while its reads are answered\n", type,
               (unsigned long long)addr);
        errors++;
        return;
    }
    if (!rd)
    {
        cplrx_echo[k]++;
        for (int i = 0; i < pkt->ByteCount; i++)
        {
            cplrx_bad[k] |= pkt->ByteCount != EP_CPL_BYTES || (GET_TLP_PAYLOAD_PTR(pkt->data)[i] & 0xff) != CplRxByte(k, i);
        }
        return;
    }
    PktData_t d[EP_CPL_BYTES];
    for (int i = 0; i < EP_CPL_BYTES; i++)
    {
        d[i] = CplRxByte(k, i);
    }
    int      tag = GET_TLP_TAG(pkt->data);
    uint32_t rid = GET_TLP_RID(pkt->data);
    int      dw  = EP_CPL_BYTES / 4;
    cplrx_reads++;
    switch (k)
    {
    case 0:                                     // good, in two CplDs
        cplrx_tag0 = tag;
        cplrx_rid0 = rid;
        cplrx_pcie->partCompletionDelay(addr, d, CPL_SUCCESS, 0xf, 0xf, dw, dw / 2, tag, FW_REQUESTER_ID, rid, false, false, true);
        cplrx_pcie->partCompletionDelay(addr + 64, &d[64], CPL_SUCCESS, 0xf, 0xf, dw / 2, dw / 2, tag, FW_REQUESTER_ID, rid, false,
                                        false, true);
        break;
    case 1:
    case 2:
        cplrx_pcie->partCompletionDelay(0, NULL, (k == 1) ? CPL_UNSUPPORTED : CPL_ABORT, 0, 0, 0, 0, tag, FW_REQUESTER_ID, rid,
                                        false, false, true);
        break;
    case 3:
    {
        PktData_t *p = cplrx_pcie->partCompletionDelay(addr, d, CPL_SUCCESS, 0xf, 0xf, dw, dw, tag, FW_REQUESTER_ID, rid, false,
                                                       false, true);
        p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;    // poisoned
        CalcLcrc(p);
        break;
    }
    default:
        ChkCplLost(tag);                        // never answered: its Completion Timeout
        break;
    }
}

// CtoWindow(): with the RC's memory off, the endpoint's requests come here.
// None is answered (its Completion Timeout, TL.CPL-TO).
// Its posted writes are counted, not stored.
static bool     cto_drop    = false;
static unsigned cto_dropped = 0, cto_posted = 0;

static void CtoIn(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (type == TL_MWR32 || type == TL_MWR64)
    {
        cto_posted++;
        return;
    }
    cto_dropped++;
    ChkCplLost(GET_TLP_TAG(pkt->data));
}

static void VUserInput_2(pPkt_t pkt, int status, void* usrptr)
{
    // Not the endpoint's TLP: nullified, or dropped by the Data Link Layer.
    // Dropped means a bad LCRC or a length its framing does not match (Noise()).
    if (status & (PKT_STATUS_BAD_LCRC | PKT_STATUS_NULLIFIED))
    {
        DISCARD_PACKET(pkt);
        return;
    }
    if (pkt->seq != DLLP_SEQ_ID && (cplrx_on || cto_drop) && ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) & 0x1e) != 0x0a &&
        ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) & 0x38) != 0x30)
    {
        if (cto_drop)
        {
            CtoIn(pkt);                         // a request of the endpoint's (CtoWindow())
        }
        else
        {
            CplRxIn(pkt);                       // a request of the endpoint's (CplRx())
        }
        DISCARD_PACKET(pkt);
        return;
    }
    if (pkt->seq != DLLP_SEQ_ID)
    {
        int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;

        if (type == TL_CPL || type == TL_CPLD || type == TL_CPLLK || type == TL_CPLDLK)   // CplLk: an MRdLk's UR
        {
            uint64_t prev_ns = cpl_ns;
            cpl_tag    = GET_CPL_TAG(pkt->data);
            cpl_rid    = (pkt->data[CPL_RID_OFFSET] << 8) | pkt->data[CPL_RID_OFFSET + 1];
            cpl_status = GET_CPL_STATUS(pkt->data);
            cpl_bytes  = pkt->ByteCount;
            cpl_ns     = GetLinkTimeNs(rc_node);
            cpl_tag_status[cpl_tag & 0x1f] = cpl_status;
            cpl_tag_after[cpl_tag & 0x1f]  = cpl_ns - prev_ns;
            cpl_tag_ns[cpl_tag & 0x1f]     = cpl_ns;

            for (int idx = 0; idx < pkt->ByteCount && idx < (int)sizeof(cpl_data); idx++)
            {
                cpl_data[idx] = GET_TLP_PAYLOAD_PTR(pkt->data)[idx];
            }
            memcpy(cpl_tag_bytes[cpl_tag & 0x1f], cpl_data, sizeof(cpl_tag_bytes[0]));
            cpl_tag_data[cpl_tag & 0x1f] = (cpl_bytes >= 4) ? (((uint32_t)cpl_data[0] << 24) | (cpl_data[1] << 16) |
                                                         (cpl_data[2] << 8) | cpl_data[3]) : 0;
            cpl_tag_seen |= 1u << (cpl_tag & 0x1f);
            cpl_count++;
        }
        else if ((type & 0x38) == 0x30 &&
                 (pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_ERR_COR || pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_ERR_NONFATAL ||
                  pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_ERR_FATAL))
        {
            // the endpoint's error Messages, which the checker judges (TL.ERR-MSG)
        }
        else if ((type & 0x38) == 0x30 && pkt->data[TLP_TYPE_BYTE_OFFSET + 7] == MSG_PME_TO_ACK)
        {
            // Messages(): routed Gather (5.3.3.2.1, Table 2-21), no data
            if (type != (TL_MSG | MSG_ROUTE_GATHER))
            {
                VPrint("**** ERROR: RC model: PME_TO_Ack with Fmt/Type 0x%02x, 0x%02x expected\n", type,
                       TL_MSG | MSG_ROUTE_GATHER);
                errors++;
            }
            pme_acks++;
        }
        else
        {
            VPrint("**** ERROR: RC model: unexpected TLP of type 0x%02x from the endpoint\n", type);
            errors++;
        }
    }

    DISCARD_PACKET(pkt);
}

//-------------------------------------------------------------
// FwWait()
//
// The firmware's time: waits until 'wait_ns' after link time 'from',
// less the model's own latency 'model_ns'
//-------------------------------------------------------------

static void FwWait(const uint64_t from, const int wait_ns, const int model_ns)
{
    while (GetLinkTimeNs(rc_node) + model_ns < from + wait_ns)
    {
        LinkIdle(1, rc_node);    // follows the endpoint into Recovery
        gen1_seen |= (GetLinkSpeed(rc_node) == 1);
    }
}

//-------------------------------------------------------------
// WaitForCpl()
//
// Waits for the Completion of the request with 'tag', and checks it:
// one Completion, its tag and Requester ID, and on success 'bytes' of data
// (0 for a write). Returns its status, or CPL_TIMEOUT.
//-------------------------------------------------------------

static int WaitForCpl(const int tag, const int bytes, const char *what)
{
    int      start   = cpl_mark;
    uint64_t sent_ns = GetLinkTimeNs(rc_node);

    while (cpl_count == start)
    {
        if (GetLinkTimeNs(rc_node) >= sent_ns + FW_CPL_TIMEOUT_NS)
        {
            VPrint("**** ERROR: RC model: no Completion for %s (tag %d)\n", what, tag);
            errors++;
            CplLost("a single request");
            return CPL_TIMEOUT;
        }
        LinkIdle(1, rc_node);
        gen1_seen |= (GetLinkSpeed(rc_node) == 1);
    }

    if (cpl_count != start + 1 || cpl_tag != tag || cpl_rid != cpl_want_rid ||
        (cpl_status == CPL_SUCCESS && cpl_bytes != bytes))
    {
        VPrint("**** ERROR: RC model: %s: %d Completion(s), tag %d (expected %d), Requester ID 0x%04x (expected 0x%04x), status %d, "
               "%d bytes (expected %d)\n", what, cpl_count - start, cpl_tag, tag, cpl_rid, cpl_want_rid, cpl_status, cpl_bytes, bytes);
        errors++;
    }

    return cpl_status;
}

//-------------------------------------------------------------
// Request()
//
// pcie_request(): one non-posted request and its Completion. Sent 'wait_ns'
// of firmware time after the endpoint's last TLP. Re-issued with a new tag
// while the endpoint answers CRS. Configuration data travels little-endian
// (the firmware's bswap32()), memory data big-endian.
// Returns the Completion Status, with the data read in *rdata.
//-------------------------------------------------------------

static void LogRcTlp(const char *type, uint32_t addr, int len_dw, const PktData_t *data, int nbytes)
{
    static int enabled = -1;
    if (enabled < 0)
    {
        const char *env = getenv("RC_TLP_LOG");
        enabled = (env && env[0] == '1') ? 1 : 0;
    }
    if (!enabled)
    {
        return;
    }
    char hex[128] = "";
    int pos = 0;
    for (int i = 0; i < nbytes && pos < (int)sizeof(hex) - 3; i++)
    {
        pos += snprintf(hex + pos, sizeof(hex) - pos, "%02x", data[i]);
    }
    VPrint("RC_TLP type=%s addr=0x%08x len=%d data=%s\n", type, addr, len_dw, hex);
}

static int Request(pcieModelClass *pcie, const int type, const uint32_t addr, const uint32_t wdata,
                   uint32_t *rdata, int wait_ns, const char *what)
{
    const bool cfg    = (type == TL_CFGRD0 || type == TL_CFGWR0);
    const int  bytes  = (type == TL_CFGWR0) ? 0 : 4;
    int        status = CPL_TIMEOUT;

    for (int retry = 0; retry <= FW_CRS_RETRIES; retry++)
    {
        FwWait(cpl_ns, wait_ns + ((GetLinkSpeed(rc_node) == 1) ? FW_GEN1_NS : 0), FW_MODEL_RX_TX_NS);

        int tag = NewTag();

        switch (type)
        {
        case TL_CFGRD0:
            LogRcTlp("CfgRd0", addr, 1, NULL, 0);
            pcie->cfgRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
            break;
        case TL_CFGWR0:
        {
            PktData_t buf[4] = {(PktData_t)(wdata & 0xff), (PktData_t)((wdata >> 8) & 0xff),
                                (PktData_t)((wdata >> 16) & 0xff), (PktData_t)(wdata >> 24)};
            LogRcTlp("CfgWr0", addr, 1, buf, 4);
            pcie->cfgWrite(addr, buf, 4, tag, FW_REQUESTER_ID, SEND);
            break;
        }
        default:
            LogRcTlp("MRd32", addr, 1, NULL, 0);
            pcie->memRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
            break;
        }

        status = WaitForCpl(tag, bytes, what);

        if (status != CPL_CRS)
        {
            break;
        }
        wait_ns = FW_CRS_NS;
    }

    if (status == CPL_SUCCESS && rdata)
    {
        *rdata = cfg ? (cpl_data[0] | (cpl_data[1] << 8) | (cpl_data[2] << 16) | ((uint32_t)cpl_data[3] << 24))
                     : (((uint32_t)cpl_data[0] << 24) | (cpl_data[1] << 16) | (cpl_data[2] << 8) | cpl_data[3]);
    }

    return status;
}

//-------------------------------------------------------------
// CfgWr32() / CfgRd32()
//
// The firmware's checked Configuration write and read. Any status
// other than success halts it with RESULT_CFG_FAILED.
//-------------------------------------------------------------

static void CfgWr32(pcieModelClass *pcie, const int reg, const uint32_t val, const int wait_ns, const char *what)
{
    if (Request(pcie, TL_CFGWR0, FW_EP | reg, val, NULL, wait_ns, what) != CPL_SUCCESS)
    {
        throw Halt{RESULT_CFG_FAILED};
    }
}

static uint32_t CfgRd32(pcieModelClass *pcie, const int reg, const int wait_ns, const char *what)
{
    uint32_t val = 0;

    if (Request(pcie, TL_CFGRD0, FW_EP | reg, 0, &val, wait_ns, what) != CPL_SUCCESS)
    {
        throw Halt{RESULT_CFG_FAILED};
    }

    return val;
}

static void Check(const char *what, const uint32_t got, const uint32_t expected)
{
    if (got != expected)
    {
        VPrint("**** ERROR: RC model: %s = 0x%08x, expected 0x%08x\n", what, got, expected);
        errors++;
    }
    else
    {
        VPrint("===> RC model: %s = 0x%08x\n", what, got);
    }
}

//-------------------------------------------------------------
// RegRegions()
//
// The BAR space that holds registers, not memory: a read there need not
// return what was written (control and status bits, write 1 to clear,
// bits that clear themselves). TL.ORDER does not judge it (ChkVolatile()).
// The rest of every BAR is memory, read back as written: hw_pio's RAM,
// Burst PIO's BAR2, a SOC's memory. From, in this order:
//   - LitePCIe's CSR window (EP_LITEPCIE_CSR): BAR0 from there to its end
//   - the endpoint's adapter: EP_REG_REGIONS, "bar:offset:bytes,..."
//   - the test: A7RC_REG_REGIONS (make REG_REGIONS=), the same form
// Called once the BARs are placed.
//-------------------------------------------------------------

static void RegList(const char *s, const char *from)
{
    while (s && *s)
    {
        char    *e;
        unsigned bar = (unsigned)strtoul(s, &e, 0);
        uint64_t off = (*e == ':') ? strtoull(e + 1, &e, 0) : 0;
        uint64_t len = (*e == ':') ? strtoull(e + 1, &e, 0) : 0;
        if (bar >= FW_NUM_BARS || !len || (*e && *e != ','))
        {
            VPrint("**** ERROR: RC model: %s: \"bar:offset:bytes,...\" expected at \"%s\"\n", from, s);
            errors++;
            return;
        }
        if (bar_size[bar] && off + len <= bar_size[bar])
        {
            ChkVolatile(bar_base[bar] + off, (uint32_t)len);
            VPrint("===> RC model: BAR%u 0x%llx-0x%llx: registers, not memory (%s)\n", bar, (unsigned long long)off,
                   (unsigned long long)(off + len - 1), from);
        }
        s = (*e == ',') ? e + 1 : e;
    }
}

static void RegRegions(void)
{
#ifdef EP_LITEPCIE_CSR
    if (bar_size[0] > EP_LITEPCIE_CSR)
    {
        char s[64];
        snprintf(s, sizeof s, "0:0x%x:0x%x", (unsigned)EP_LITEPCIE_CSR, (unsigned)(bar_size[0] - EP_LITEPCIE_CSR));
        RegList(s, "LitePCIe's CSR window");
    }
#endif
#ifdef EP_REG_REGIONS
    RegList(EP_REG_REGIONS, "EP_REG_REGIONS");
#endif
    RegList(getenv("A7RC_REG_REGIONS"), "A7RC_REG_REGIONS");
}

//-------------------------------------------------------------
// AssignBars()
//
// assign_bars(): sizes the six BARs and packs them into the window in
// order. A BAR that does not fit is parked. Memory decoding is off
// meanwhile. Returns BAR0's address, or 0 when BAR0 could not be placed.
// Also checks each sizing read against this endpoint (ep_bar_size).
//-------------------------------------------------------------

static uint32_t AssignBars(pcieModelClass *pcie)
{
    uint32_t next = 0;                         // first free offset in the window
    uint32_t bar0 = 0;
    int      wait = FW_BAR_FIRST_NS;           // firmware time to the next BAR, by the path through this one
    char     what[32];

    CfgWr32(pcie, CFG_COMMAND, 0, FW_CMD_OFF_NS, "Command off");

    for (int i = 0; i < FW_NUM_BARS; i++)
    {
        int reg = CFG_BAR0 + 4 * i;

        snprintf(what, sizeof(what), "BAR%d size", i);
        CfgWr32(pcie, reg, 0xffffffff, wait, what);
        uint32_t lo = CfgRd32(pcie, reg, FW_SIZE_RD_NS, what);
        Check(what, lo, ep_bar_size[i]);

        if (lo == 0)                           // not implemented
        {
            wait = FW_NEXT_EMPTY_NS;
            continue;
        }
        if (lo & 1)                            // I/O: left unassigned
        {
            BarWr(pcie, i, 0, FW_PLACE_NS, what);
            wait = FW_NEXT_PLACED_NS;
            continue;
        }

        bool     is64 = (((lo >> 1) & 3) == 2) && (i < FW_NUM_BARS - 1);
        uint32_t hi   = 0xffffffff;            // upper half of the size mask

        if (is64)
        {
            snprintf(what, sizeof(what), "BAR%d size", i + 1);
            CfgWr32(pcie, reg + 4, 0xffffffff, FW_HI_ONES_NS, what);
            hi = CfgRd32(pcie, reg + 4, FW_HI_RD_NS, what);
            Check(what, hi, ep_bar_size[i + 1]);
        }

        uint32_t size = ~(lo & 0xfffffff0) + 1; // 0 when 4 GB or more
        uint32_t base = 0;
        bool     fits = false;

        if (hi == 0xffffffff && size != 0 && size <= FW_WINDOW_SIZE)
        {
            base = (next + size - 1) & ~(size - 1);
            fits = (base <= FW_WINDOW_SIZE - size);
        }

        snprintf(what, sizeof(what), "BAR%d address", i);
        if (fits)
        {
            uint32_t up = (is64 && i > 0) ? FW_BAR64_HI : 0;   // Address[63:32]
            BarWr(pcie, i, FW_WINDOW_BASE + base, is64 ? FW_PARK_NS : FW_PLACE_NS, what);
            if (is64)
            {
                BarWr(pcie, i + 1, up, FW_PARK_HI_NS, what);
            }
            next = base + size;
            bar_base[i] = ((uint64_t)up << 32) + FW_WINDOW_BASE + base;
            bar_size[i] = size;
            if (i == 0)
            {
                bar0 = FW_WINDOW_BASE + base;
            }
            wait = is64 ? FW_NEXT_PARKED_NS : FW_NEXT_PLACED_NS + ((i == 0) ? FW_NEXT_BAR0_NS : 0);
        }
        else if (is64)
        {
            // Base = size (aligned to itself), but never below 4 GB
            BarWr(pcie, i, 0, FW_PARK_NS, what);
            BarWr(pcie, i + 1, (hi == 0xffffffff) ? 1 : ~hi + 1, FW_PARK_HI_NS, what);
            wait = FW_NEXT_PARKED_NS;
        }
        else
        {
            BarWr(pcie, i, 0, FW_PLACE_NS, what);
            wait = FW_NEXT_PLACED_NS;
        }

        if (is64)
        {
            i++;                               // upper half done
        }
    }

    RegRegions();
    return bar0;
}

//-------------------------------------------------------------
// Firmware()
//
// main() of 3.sw/RC-direct: finds the endpoint, places its BARs,
// enables it, then writes FW_TEST_DATA to BAR0 and reads it back.
// Returns the result marker.
//-------------------------------------------------------------

static uint32_t Firmware(pcieModelClass *pcie)
{
    uint32_t id;

    FwWait(l0_ns, FW_FIRST_NS + ((GetLinkSpeed(rc_node) == 1) ? FW_FIRST_GEN1_NS : 0), FW_MODEL_L0_NS);
    if (Request(pcie, TL_CFGRD0, FW_EP | CFG_ID, 0, &id, 0, "Vendor/Device ID") != CPL_SUCCESS || id == 0xffffffff)
    {
        return RESULT_NO_DEVICE;
    }
    Check("Vendor/Device ID", id, (EP_DEVICE_ID << 16) | EP_VENDOR_ID);

    uint32_t test_addr = AssignBars(pcie);
    if (test_addr == 0)
    {
        return RESULT_BAR0_FAILED;
    }
    Check("BAR0 address", test_addr, FW_WINDOW_BASE);

    CfgWr32(pcie, CFG_COMMAND, CMD_MEM_BUS_MASTER, FW_CMD_ON_NS, "Command");

    // The self-test: a posted write, then its read
    PktData_t buf[4] = {0, 0, 0, FW_TEST_DATA};    // big-endian
    uint32_t  readback;

    FwWait(cpl_ns, FW_MWR_NS + ((GetLinkSpeed(rc_node) == 1) ? FW_GEN1_NS : 0), FW_MODEL_RX_TX_NS);
    uint64_t mwr_ns = GetLinkTimeNs(rc_node);
    LogRcTlp("MWr32", test_addr, 1, buf, 4);
    pcie->memWrite(test_addr, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);

    FwWait(mwr_ns, FW_MRD_NS, 0);
    if (Request(pcie, TL_MRD32, test_addr, 0, &readback, 0, "BAR0 self-test") == CPL_SUCCESS &&
        readback == FW_TEST_DATA)
    {
        return RESULT_PASS;
    }

    return RESULT_FAIL;
}

#if !A7RC_LITERAL
//-------------------------------------------------------------
// CfgSweep()
//
// The tester (not A7RC=1), after the firmware:
//   reads: every DW of 00h-FFh, and the extended capability chain from 100h
//   writes: to read-only registers and RW1C status bits, each read back
//   function 1: one read, if the endpoint is single-function
// Any status is taken. The checker's CFG. rules (a7rc_check.cpp) judge the answers.
//-------------------------------------------------------------

#define CFG_SWEEP_DWS         64              // 00h-FFh: the header and the capabilities

static uint32_t CfgSweepRd(pcieModelClass *pcie, const int reg)
{
    uint32_t val = 0;
    stim[S_CFG_RD]++;
    Request(pcie, TL_CFGRD0, FW_EP | reg, 0, &val, 0, "config sweep read");
    return val;
}

static void CfgSweepWr(pcieModelClass *pcie, const int reg, const uint32_t val)
{
    stim[S_CFG_WR]++;
    Request(pcie, TL_CFGWR0, FW_EP | reg, val, NULL, 0, "config sweep write");
    CfgSweepRd(pcie, reg);
}

static void CfgSweep(pcieModelClass *pcie)
{
    uint32_t hdr[CFG_SWEEP_DWS];

    for (int i = 0; i < CFG_SWEEP_DWS; i++)
    {
        hdr[i] = CfgSweepRd(pcie, 4 * i);
    }

    // The extended capability chain, at most 16 entries
    uint32_t off = 0x100;
    for (int n = 0; n < 16 && off; n++)
    {
        uint32_t next = CfgSweepRd(pcie, off) >> 20;
        off           = (next >= 0x100 && !(next & 3)) ? next : 0;
    }

    // Read-only: the IDs, Class Code, Subsystem IDs, Capabilities Pointer.
    // In 00Ch only Latency Timer and Header Type, as BIST could start a test.
    static const int ro_regs[] = {0x00, 0x08, 0x2c, 0x34};
    for (int reg : ro_regs)
    {
        CfgSweepWr(pcie, reg, 0xffffffff);
    }
    CfgSweepWr(pcie, 0x0c, (hdr[3] & 0xff0000ff) | 0x00ffff00);

    // RW1C: Status here, the PCIe Capability's Device Status below.
    // The control halves are written back as read.
    CfgSweepWr(pcie, CFG_COMMAND, 0xffff0000 | (hdr[1] & 0xffff));

    // PCI compatibility (CFG.PCI-COMPAT): Command's hardwired 0 bits written 1,
    // and Cache Line Size another value (BIST not started). Then both as read.
    CfgSweepWr(pcie, CFG_COMMAND, (hdr[1] & 0xffff) | 0x02b8);
    CfgSweepWr(pcie, CFG_COMMAND, hdr[1] & 0xffff);
    CfgSweepWr(pcie, 0x0c, (hdr[3] & 0xbfffff00) | (((hdr[3] & 0xff) == 0x10) ? 0x20 : 0x10));
    CfgSweepWr(pcie, 0x0c, hdr[3] & 0xbfffffff);

    uint32_t ptr = hdr[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        if ((hdr[ptr / 4] & 0xff) == 0x10)
        {
            CfgSweepWr(pcie, ptr + 8, 0xffff0000 | (hdr[ptr / 4 + 2] & 0xffff));
            // Extended Tag Field Enable, Phantom Functions Enable written 1,
            // then as read (CFG.DEV-CAP)
            CfgSweepWr(pcie, ptr + 8, (hdr[ptr / 4 + 2] & 0xffff) | 0x0300);
            CfgSweepWr(pcie, ptr + 8, hdr[ptr / 4 + 2] & 0xffff);
            // Link Control: Common Clock Configuration, Extended Synch, Enable
            // Clock Power Management, ASPM L0s if supported; then as read
            // (CFG.LINK-CTL)
            const uint32_t lc = hdr[ptr / 4 + 4] & 0xffff, aspm = (hdr[ptr / 4 + 3] >> 10) & 1;
            CfgSweepWr(pcie, ptr + 0x10, (lc & ~3u) | 0x01c0 | aspm);
            CfgSweepWr(pcie, ptr + 0x10, lc);
            // Link Control 2 Target Link Speed 2.5 GT/s, then as read
            // (CFG.V2-REGS; version 2, 5.0 GT/s supported)
            if (((hdr[ptr / 4] >> 16) & 0xf) >= 2 && (hdr[ptr / 4 + 3] & 0xf) >= 2)
            {
                const uint32_t lc2 = hdr[ptr / 4 + 12] & 0xffff;
                CfgSweepWr(pcie, ptr + 0x30, (lc2 & ~0xfu) | 1);
                CfgSweepWr(pcie, ptr + 0x30, lc2);
            }
            // read-only: PCIe Capabilities, Device and Link Capabilities (CFG.RO)
            CfgSweepWr(pcie, ptr, 0xffffffff);
            CfgSweepWr(pcie, ptr + 4, 0xffffffff);
            CfgSweepWr(pcie, ptr + 12, 0xffffffff);
            break;
        }
        ptr = (hdr[ptr / 4] >> 8) & 0xfc;
    }

    // The PM Capability:
    //   PMC: written as ones, it is read-only (CFG.RO)
    //   PMCSR: read-only bits as ones, PowerState and PME_En as read, PME_Status 0 (CFG.RO)
    //   PowerState D1, then D2, where PMC lacks it: the write is ignored (CFG.PM-CAP)
    // Then PMCSR as read.
    ptr = hdr[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        if ((hdr[ptr / 4] & 0xff) == 0x01)
        {
            const uint32_t pmc = hdr[ptr / 4] >> 16, csr = hdr[ptr / 4 + 1] & 0x0103;
            CfgSweepWr(pcie, ptr, 0xffffffff);
            CfgSweepWr(pcie, ptr + 4, 0xffff60fc | csr);
            for (uint32_t d = 1; d <= 2; d++)
            {
                if (!((pmc >> (8 + d)) & 1) && (csr & 3) == 0)
                {
                    CfgSweepWr(pcie, ptr + 4, (csr & ~3u) | d);
                }
            }
            CfgSweepWr(pcie, ptr + 4, csr);
            break;
        }
        ptr = (hdr[ptr / 4] >> 8) & 0xfc;
    }

    // The MSI Capability (CFG.RO): read-only bits written as ones, MSI Enable
    // and Multiple Message Enable as read. Message Address all ones (bits 1:0
    // read 0), then as read.
    ptr = hdr[0x0d] & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        if ((hdr[ptr / 4] & 0xff) == 0x05)
        {
            CfgSweepWr(pcie, ptr, hdr[ptr / 4] | 0x018effff);
            CfgSweepWr(pcie, ptr + 4, 0xffffffff);
            CfgSweepWr(pcie, ptr + 4, hdr[ptr / 4 + 1]);
            break;
        }
        ptr = (hdr[ptr / 4] >> 8) & 0xfc;
    }

    // Function 1 of a single-function device. Full only: Linux reads only
    // function 0 of such a device (pci_scan_slot()).
    if (!(hdr[3] & 0x00800000) && !FullOnly("a read of function 1"))
    {
        ChkExpectUr(tx_tag & 0x1f);              // a function the device lacks: UR (CFG.FN, TL.UR)
        Request(pcie, TL_CFGRD0, FW_EP | (1 << 16), 0, NULL, 0, "function 1");
    }
}

//-------------------------------------------------------------
// Stress()
//
// The tester (not A7RC=1), after the firmware: B2B_COUNT memory writes to
// BAR0, then B2B_COUNT reads of them, each TLP right after the one before.
// Then the data is checked. This is legal: the framing rules set no gap
// between packets, and only flow control limits the sender (the model waits
// for credits). The lab RC's firmware leaves microseconds between requests,
// so it never sends these.
//-------------------------------------------------------------

#define B2B_COUNT             8               // as many as our EP's P and NP header credits
#define B2B_DATA(_i)          (0xb2b00000 | (_i))

static void Stress(pcieModelClass *pcie, const uint32_t bar0)
{
    int  tags[B2B_COUNT];
    char what[32];

    for (int i = 0; i < B2B_COUNT; i++)
    {
        uint32_t  d      = B2B_DATA(i);
        PktData_t buf[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff),
                            (PktData_t)((d >> 8) & 0xff), (PktData_t)(d & 0xff)};    // big-endian
        pcie->memWrite(bar0 + 4 * i, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
        stim[S_B2B_WR]++;
    }

    bool lost    = false;
    cpl_tag_seen = 0;
    uint32_t want = 0;
    for (int i = 0; i < B2B_COUNT; i++)
    {
        tags[i] = tx_tag++ & 0x1f;
        want   |= 1u << tags[i];
        pcie->memRead(bar0 + 4 * i, 4, tags[i], FW_REQUESTER_ID, SEND);
        stim[S_B2B_RD]++;
    }

    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while ((cpl_tag_seen & want) != want && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }

    for (int i = 0; i < B2B_COUNT; i++)
    {
        snprintf(what, sizeof(what), "back-to-back read %d", i);
        if (!(cpl_tag_seen & (1u << tags[i])))
        {
            VPrint("**** ERROR: RC model: no Completion for %s (tag %d)\n", what, tags[i]);
            errors++;
            lost = true;
        }
        else
        {
            Check(what, cpl_tag_data[tags[i]], B2B_DATA(i));
        }
    }
    if (lost)
    {
        CplLost("reads back to back");
    }
}

//-------------------------------------------------------------
// Unsupported()
//
// The tester (not A7RC=1): requests the endpoint must not support (2.3.1),
// each legal on the link:
//   - IO read and write (no I/O BAR)
//   - MRdLk (a PCI Express Endpoint supports no locks, 6.5)
//   - a memory read and write outside the BARs
//   - a Type 1 Configuration Read
//   - Vendor-Defined Messages Type 0 (UR) and Type 1 (dropped silently, 2.2.8.6)
// Device Status: UR Detected must be set (7.8.5). A write of 0 keeps it, a
// write of 1 clears it (RW1C, 7.4). A last ordinary read shows the endpoint
// still works. Rules: TL.UR, CFG.ERR-STATUS, CFG.RW1C, and TL.CPL-MATCH
// (no Completion for posted).
//-------------------------------------------------------------

#ifndef BIT7MASK
#define BIT7MASK              0x80      // TLP_HAS_DIGEST(); pcie_utils.h is C only
#endif
extern "C" void CalcLcrc(PktData_t *pkt);
extern "C" void CalcEcrc(PktData_t *pkt);

#define UR_IO_ADDR            0x00001000

static int UrTag(void)
{
    int tag = NewTag();
    ChkExpectUr(tag);
    stim[S_UR_NP]++;
    return tag;
}

static void UrWait(const int tag, const char *what)
{
    int status = WaitForCpl(tag, 0, what);
    VPrint("===> RC model: %s: Completion status %d (%s)\n", what, status, status == CPL_UNSUPPORTED ? "UR" : "not UR");
}

// Device Status (PCIe Capability + 8): read for the checker (CFG.ERR-STATUS),
// then its RW1C bits cleared. A 0 written first must keep them.
static void DevStatusCheck(pcieModelClass *pcie, const int reg)
{
    uint32_t ds = CfgSweepRd(pcie, reg);
    if (ds >> 16)
    {
        CfgSweepWr(pcie, reg, ds & 0x0000ffff);                 // RW1C: a 0 keeps them
        CfgSweepWr(pcie, reg, (ds & 0x0000ffff) | 0x000f0000);  // a 1 clears them
        stim[S_ERR_CLR]++;
    }
}

// The PCIe Capability's Device Control/Status DW (Capability + 8), 0 if none
static int DevCtlDw(pcieModelClass *pcie)
{
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x10)
        {
            return ptr + 8;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

// Max_Payload_Size, as a host sets it: the largest both sides take, here 512
// bytes at most. make MPS=N (A7RC_MPS, 128, 256 or 512) asks for less. By
// default seeds 1, 5, 9, ... ask for 512, seeds 3, 7, ... for 256; even ones
// keep Device Control's default, 128.
#define MPS_MAX               512

static uint32_t a7rc_mps      = 128;          // in use, both ways
static uint32_t a7rc_mps_want = 128;

// How the host picks it (make MPS_POLICY=, RP_MPS=; README.md, Host profiles).
// Linux at enumeration (drivers/pci/probe.c pci_configure_mps(); pci.c):
//   default: the endpoint gets the root port's MPS (rp_mps); the root port
//     is lowered to the endpoint's Supported if that is less. MRRS kept.
//   perf (pci=pcie_bus_perf): the most both support; MRRS = MPS.
// Without a profile, by seed; max_perf: the most both support, MRRS kept.
enum { MPS_POL_SEED, MPS_POL_MAX, MPS_POL_DEFAULT, MPS_POL_PERF, MPS_POL_FIXED };
static const char *const mps_pol_name[] = {"by seed", "max", "default (Linux pci_configure_mps)",
                                           "perf (Linux pci=pcie_bus_perf)", "make MPS=N"};
static int      a7rc_mps_policy = MPS_POL_SEED;
static uint32_t a7rc_rp_mps     = 128;        // the root port's MPS at reset (its driver's)
static uint32_t a7rc_rp_mpss    = MPS_MAX;    // ... and its Max_Payload_Size Supported
static bool     a7rc_mrrs_given = false;      // make MRRS=N
// Max_Read_Request_Size, as the host sets it with MPS: make MRRS=N (A7RC_MRRS,
// 128, 256 or 512). Default 512, Device Control's reset value
static uint32_t a7rc_mrrs     = 512;

// The replay timer limit at Gen2 (Table 3-5), in symbol times: for waits.
// x1, the longest, unless another width is asked for (x2, x4)
static uint32_t RplSym(const int width = 1)
{
    static const uint32_t sym[3][3] = {{REPLAY_TIMER_GEN2, REPLAY_TIMER_GEN2_X2, REPLAY_TIMER_GEN2_X4},
                                       {REPLAY_TIMER_256_GEN2, REPLAY_TIMER_256_GEN2_X2, REPLAY_TIMER_256_GEN2_X4},
                                       {REPLAY_TIMER_512_GEN2, REPLAY_TIMER_512_GEN2_X2, REPLAY_TIMER_512_GEN2_X4}};
    return sym[(a7rc_mps > 256) ? 2 : (a7rc_mps > 128) ? 1 : 0][(width == 4) ? 2 : (width == 2) ? 1 : 0];
}

// Device Control's Max_Payload_Size field (7.8.4) for 'mps' bytes
static uint32_t MpsField(const uint32_t mps)
{
    return (mps >= 512) ? 2 : (mps >= 256) ? 1 : 0;
}

static void SetMps(pcieModelClass *pcie)
{
    int dc = DevCtlDw(pcie);
    if (!dc)
    {
        return;
    }
    // The endpoint gets the most both take: the root port's (lowered to the
    // endpoint's Supported, never raised), or what the policy asks for
    uint32_t sup = 128u << (CfgSweepRd(pcie, dc - 4) & 7);        // Device Capabilities
    uint32_t mps = (sup < a7rc_mps_want) ? sup : a7rc_mps_want;
    if (a7rc_mps_policy == MPS_POL_PERF && !a7rc_mrrs_given)
    {
        a7rc_mrrs = mps;                        // pcie_write_mrrs(): MRRS = MPS
    }
    if (a7rc_mrrs != 512)
    {
        // Device Status shares the DW, as below
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        uint32_t v = CfgSweepRd(pcie, dc);
        CfgSweepWr(pcie, dc, (v & 0x00008fff) | (MpsField(a7rc_mrrs) << 12));   // Device Status written 0: kept
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    }
    if (mps != 128)
    {
        // Device Status shares the DW. Read it once no replay is under way
        // (late Acks, make ACK=N), so the checker can judge it.
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        uint32_t v = CfgSweepRd(pcie, dc);
        ChkMps(mps);                            // before: CfgSweepWr() reads it back
        CfgSweepWr(pcie, dc, (v & 0x0000ff1f) | (MpsField(mps) << 5));   // Device Status written 0: kept
        a7rc_mps = mps;
        SetMaxPayload(mps, rc_node);
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        Check("Max_Payload_Size set", (CfgSweepRd(pcie, dc) >> 5) & 7, MpsField(mps));
    }
    bool rp = a7rc_mps_policy == MPS_POL_DEFAULT || a7rc_mps_policy == MPS_POL_PERF;
    VPrint("===> RC model: MPS policy %s: root port %s%u, Supported %u; endpoint Supported %u: MPS %u both ends; MRRS %u at the "
           "endpoint, %u at the root port\n", mps_pol_name[a7rc_mps_policy], rp ? "MPS at reset " : "asks for ",
           rp ? a7rc_rp_mps : a7rc_mps_want, a7rc_rp_mpss, sup, a7rc_mps, a7rc_mrrs,
           (a7rc_mps_policy == MPS_POL_PERF) ? a7rc_mps : 512);
}

// Device Control: Correctable, Non-Fatal, Fatal and UR Reporting Enable on,
// the rest kept. Device Status is written 0, so RW1C keeps it. From now on the
// endpoint sends its error Messages (TL.ERR-MSG). Returns Max_Payload_Size in
// bytes, read here, since a later read of the DW would judge Device Status.
static uint32_t ErrReporting(pcieModelClass *pcie)
{
    int      dc  = DevCtlDw(pcie);
    uint32_t mps = 128;
    if (dc)
    {
        uint32_t v = CfgSweepRd(pcie, dc);
        mps        = 128u << ((v >> 5) & 7);
        CfgSweepWr(pcie, dc, (v & 0x0000fff0) | 0x0000000f);
        stim[S_ERR_EN]++;
    }
    return mps;
}

// An address past every BAR placed, on a 1 MB boundary: an Unsupported Request
static uint32_t UrMemAddr(void)
{
    uint32_t top = FW_WINDOW_BASE;
    for (int i = 0; i < FW_NUM_BARS; i++)
    {
        if (bar_size[i] && (uint32_t)bar_base[i] + bar_size[i] > top)    // also past a BAR above 4 GB's lower half
        {
            top = (uint32_t)bar_base[i] + bar_size[i];
        }
    }
    return (top + 0xfffff) & ~0xfffffu;
}

static void Unsupported(pcieModelClass *pcie)
{
    PktData_t d4[4] = {0x12, 0x34, 0x56, 0x78};
    int       tag;

    const uint32_t ur_mem = UrMemAddr();

    // Device Status: found, then cleared, so each group below is judged alone
    int ds = 0;
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x10)
        {
            ds = ptr + 8;
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    if (ds)
    {
        DevStatusCheck(pcie, ds);
        CfgSweepRd(pcie, ds);
    }

    // Lite: only a read and a write outside the BARs, which a Root Port's
    // window (1 MB granular) lets through.
    // Full: also IO, MRdLk, Type 1 Configuration and Vendor-Defined Messages.
    // Linux never sends these to an endpoint without an IO BAR.
    const bool full = !FullOnly("IO, MRdLk, Type 1 Configuration and Vendor-Defined Message requests");

    // Non-posted: each gets UR
    if (full)
    {
        tag = UrTag(); pcie->ioRead(UR_IO_ADDR, 4, tag, FW_REQUESTER_ID, SEND);            UrWait(tag, "IO read");
        tag = UrTag(); pcie->ioWrite(UR_IO_ADDR, d4, 4, tag, FW_REQUESTER_ID, SEND);       UrWait(tag, "IO write");
        tag = UrTag(); pcie->memRead(FW_WINDOW_BASE, 4, tag, FW_REQUESTER_ID, SEND, false, true);
        UrWait(tag, "MRdLk");
    }
    tag = UrTag(); pcie->memRead(ur_mem, 4, tag, FW_REQUESTER_ID, SEND);               UrWait(tag, "memory read outside the BARs");

    // Type 1: built as a Type 0 read, queued, its type changed, the CRCs again
    if (full)
    {
        tag = UrTag();
        PktData_t *p = pcie->cfgRead(FW_EP | 0x00, 4, tag, FW_REQUESTER_ID, true);
        p[TLP_TYPE_BYTE_OFFSET] = (p[TLP_TYPE_BYTE_OFFSET] & 0xe0) | 0x05;
        if (TLP_HAS_DIGEST(p))
        {
            CalcEcrc(p);
        }
        CalcLcrc(p);
        pcie->sendPacket();
        UrWait(tag, "Type 1 Configuration Read");
    }
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }

    // Posted, one at a time: no Completion; UR Detected but for a Type 1 VDM
    pcie->memWrite(ur_mem, d4, 4, 0, FW_REQUESTER_ID, SEND);
    ChkUrPosted();
    stim[S_UR_P]++;
    LinkIdle(200, rc_node);
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }
    if (full)
    {
        pcie->message(MSG_VENDOR_0, NULL, 0, 0, FW_REQUESTER_ID, 0);
        ChkUrPosted();
        stim[S_UR_P]++;
        LinkIdle(200, rc_node);
        if (ds)
        {
            DevStatusCheck(pcie, ds);
        }
        pcie->message(MSG_VENDOR_1, NULL, 0, 0, FW_REQUESTER_ID, 0);
        stim[S_VDM1]++;
        LinkIdle(200, rc_node);
        if (ds)
        {
            DevStatusCheck(pcie, ds);                           // clear: the checker expects 0
        }
    }

    // Still working
    uint32_t v;
    Request(pcie, TL_MRD32, FW_WINDOW_BASE, 0, &v, 0, "a read after the Unsupported Requests");
}

//-------------------------------------------------------------
// Messages()
//
// The tester (not A7RC=1): Messages from the RC that an endpoint must act on
// or drop. None is an Unsupported Request (CFG.ERR-STATUS). The checker
// judges the rest:
//   - Set_Slot_Power_Limit, twice with other values, each time Device
//     Capabilities read back (CFG.SLOT-PWR).
//   - Unlock (2.2.8.4: an endpoint takes no lock) and the Ignored Messages
//     Attention_Indicator_On and Attention_Button_Pressed (2.2.8.7): dropped.
//   - PME_Turn_Off: its PME_TO_Ack waited for up to MSG_PME_ACK_NS
//     (TL.PME-ACK), and the endpoint still answers. An endpoint without
//     PME_TO_Ack sets A7RC_NO_PM_MSG.
//-------------------------------------------------------------

#define MSG_PME_ACK_NS        1000000       // the shortest wait the Root Port may give it
#define MSG_ATTN_IND_ON       0x41          // Ignored Messages (2.2.8.7), routed Local
#define MSG_ATTN_BUTTON       0x48
#define PM_ENTER_WAIT_NS      100000        // the wait for an endpoint's PM_Enter_L1 or PM_Enter_L23
#define CHK_LTSSM_L1_ST       9             // GetLtssmState() (ltssm.c): L1, L2
#define CHK_LTSSM_L2_ST       10

static void Reenumerate(pcieModelClass *pcie, const char *why);

// Waits up to PM_ENTER_WAIT_NS for the endpoint's PM_Enter_L1 (L1) or
// PM_Enter_L23 (L2). ltssm.c's PmRespond() answers it as a Root Port, and the
// link goes to that state. True once there; else the checker is told.
static bool PmEnterWait(const int l23)
{
    const int      want = l23 ? CHK_LTSSM_L2_ST : CHK_LTSSM_L1_ST;
    const uint32_t n0   = GetPmRx(l23 ? DL_PM_ENTER_L23 : DL_PM_ENTER_L1, rc_node);
    const uint64_t t0   = GetLinkTimeNs(rc_node);
    while (GetLtssmState(rc_node) != want && GetLinkTimeNs(rc_node) < t0 + PM_ENTER_WAIT_NS)
    {
        LinkIdle(10, rc_node);
    }
    if (GetLtssmState(rc_node) == want)
    {
        VPrint("===> RC model: the link in %s, %.1f us after the endpoint's first PM_Enter_%s\n", l23 ? "L2/L3 Ready" : "L1",
               (GetLinkTimeNs(rc_node) - t0) / 1000.0, l23 ? "L23" : "L1");
        return true;
    }
    if (GetPmRx(l23 ? DL_PM_ENTER_L23 : DL_PM_ENTER_L1, rc_node) == n0)
    {
        ChkPmMissing(l23);
    }
    VPrint("===> RC model: no %s within %d us\n", l23 ? "L2/L3 Ready" : "L1", PM_ENTER_WAIT_NS / 1000);
    return false;
}

static void Messages(pcieModelClass *pcie)
{
    const int ds = DevCtlDw(pcie);
    if (ds == 0)
    {
        return;
    }
    DevStatusCheck(pcie, ds);

    // Set_Slot_Power_Limit: value [7:0], scale [9:8] of the data
    static const PktData_t sspl[2][4] = {{0x5a, 0x02, 0x00, 0x00}, {0xa5, 0x01, 0x00, 0x00}};
    for (int i = 0; i < 2; i++)
    {
        pcie->message(MSG_SET_PWR_LIMIT, sspl[i], 4, 0, FW_REQUESTER_ID, 0);
        stim[S_MSG_SSPL]++;
        CfgSweepRd(pcie, ds - 4);               // Device Capabilities: the checker judges (CFG.SLOT-PWR)
    }

    // Lite: Set_Slot_Power_Limit only. A Root Port with a slot sends it at
    // every DL_Up, whatever the OS. Judging the captured value is full only
    // (CFG.SLOT-PWR).
    // Full: Unlock and the Ignored Messages (Linux sends neither), PME_Turn_Off
    // and L2/L3 Ready (system suspend, PM_Enter_L23).
    if (FullOnly("Unlock, the Ignored Messages, PME_Turn_Off and L2/L3 Ready"))
    {
        LinkIdle(200, rc_node);
        uint32_t v;
        Request(pcie, TL_MRD32, FW_WINDOW_BASE, 0, &v, 0, "a read after the Messages");
        DevStatusCheck(pcie, ds);
        return;
    }

    // Unlock, then the Ignored Messages. Each is built as an Unlock and queued;
    // then its code and routing change and the LCRC is recomputed.
    pcie->message(MSG_UNLOCK, NULL, 0, 0, FW_REQUESTER_ID, 0);
    stim[S_MSG_IGNORED]++;
    static const int ignored[2] = {MSG_ATTN_IND_ON, MSG_ATTN_BUTTON};
    for (int i = 0; i < 2; i++)
    {
        PktData_t *p = pcie->message(MSG_UNLOCK, NULL, 0, 0, FW_REQUESTER_ID, 0, true);
        p[TLP_TYPE_BYTE_OFFSET]     = TL_MSG | MSG_ROUTE_LOCAL;
        p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)ignored[i];
        CalcLcrc(p);
        pcie->sendPacket();
        stim[S_MSG_IGNORED]++;
    }
    LinkIdle(200, rc_node);
    DevStatusCheck(pcie, ds);                   // the checker expects no error

#ifndef A7RC_NO_PM_MSG
    // PME_Turn_Off: PME_TO_Ack
    const unsigned acks = pme_acks;
    const uint64_t t0   = GetLinkTimeNs(rc_node);
    pcie->message(MSG_PME_OFF, NULL, 0, 0, FW_REQUESTER_ID, 0);
    stim[S_MSG_PME]++;
    while (pme_acks == acks && GetLinkTimeNs(rc_node) < t0 + MSG_PME_ACK_NS)
    {
        LinkIdle(10, rc_node);
    }
    if (pme_acks != acks)                       // the checker judges it (TL.PME-ACK)
    {
        VPrint("===> RC model: PME_TO_Ack after %.1f us\n", (GetLinkTimeNs(rc_node) - t0) / 1000.0);

        // L2/L3 Ready next (5.3.2.3): PM_Enter_L23, the RC's PM_Request_Ack,
        // electrical idle (PM.L23, PM.L1-SEQ). Then the RC leaves electrical
        // idle, as the platform would after power off and on: Detect,
        // LinkUp 0 (2.9.1), the Function reset, enumerated again.
        if (PmEnterWait(1))
        {
            stim[S_L23]++;
            LinkIdle(1000, rc_node);            // in L2/L3 Ready a while
            RetrainLink(rc_node);
            LinkIdle(1, rc_node);               // Detect, training, flow control
            Reenumerate(pcie, "power back after L2/L3 Ready");
        }
    }
#endif

    // Still working
    uint32_t v;
    Request(pcie, TL_MRD32, FW_WINDOW_BASE, 0, &v, 0, "a read after the Messages");
    DevStatusCheck(pcie, ds);
}

//-------------------------------------------------------------
// Odd()
//
// The tester (not A7RC=1): legal TLPs our firmware never sends.
//   ECRC: a write and a read with TD 1 (2.7.1). The endpoint takes them and
//     answers without ECRC (no AER, so generation is off).
//   Poisoned write (2.7.2): its data may or may not land. Status Detected
//     Parity Error and its severity in Device Status are set. Both are
//     checked and cleared (RW1C) before the next.
//   Poisoned Configuration Write: UR, logged as its UR, changes nothing.
//   TC 1-7 and Relaxed Ordering / No Snoop on reads: all TCs map to VC0
//     without a VC Capability. The Completion carries the request's TC and
//     Attr (2.2.9).
// Rules: TL.ORDER, TL.ECRC, CFG.ERR-STATUS, TL.CPL-TC-ATTR.
//-------------------------------------------------------------

static void Odd(pcieModelClass *pcie)
{
    // Full only: a Linux host's MMIO is TC0, without ECRC (AER only) or RO/NS.
    // It never poisons a request, nor a Configuration Write.
    if (FullOnly("Odd() (ECRC, poisoned requests, TC 1-7, RO/NS)"))
    {
        return;
    }
    const uint32_t a = bar_base[0] + 0x10;      // inside every scratch span
    PktData_t      w[8], pw[4] = {0xde, 0xad, 0xbe, 0xef};
    int            tag;

    // Status and Device Status (PCIe Capability + 8): read for the checker
    // (CFG.ERR-STATUS), then cleared (RW1C)
    int ds = 0;
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x10)
        {
            ds = ptr + 8;
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    auto errs = [&]()
    {
        uint32_t st = CfgSweepRd(pcie, CFG_COMMAND);
        if (st >> 16)
        {
            CfgSweepWr(pcie, CFG_COMMAND, (st & 0x0000ffff) | 0xf9000000);   // RW1C: clear, read back (CFG.RW1C)
            stim[S_ERR_CLR]++;
        }
        if (ds)
        {
            DevStatusCheck(pcie, ds);
        }
    };

    for (int i = 0; i < 8; i++)
    {
        w[i] = Rand(256);
    }

    // ECRC
    pcie->memWriteDigest(a, w, ReqMax(8), 0, FW_REQUESTER_ID, true, SEND);
    tag = NewTag();
    pcie->memReadDigest(a, ReqMax(8), tag, FW_REQUESTER_ID, true, SEND);
    WaitForCpl(tag, ReqMax(8), "a read with ECRC");
    stim[S_ECRC] += 2;

    // Poisoned: built as a write, queued, its EP bit set, the LCRC again
    PktData_t *p = pcie->memWrite(a, pw, 4, 0, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;
    CalcLcrc(p);
    pcie->sendPacket();
    stim[S_POISON]++;
    tag = NewTag();
    pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
    WaitForCpl(tag, 4, "a read after a poisoned write");
    errs();                                     // the poisoned write alone

    // A poisoned Configuration Write is discarded with UR (2.7.2.2).
    // Interrupt Line (RW) must keep its value.
    uint32_t il = CfgSweepRd(pcie, 0x3c);
    PktData_t cw[4] = {(PktData_t)(~il & 0xff), (PktData_t)((il >> 8) & 0xff), (PktData_t)((il >> 16) & 0xff),
                       (PktData_t)(il >> 24)};
    tag = UrTag();
    p   = pcie->cfgWrite(FW_EP | 0x3c, cw, 4, tag, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x40;
    CalcLcrc(p);
    pcie->sendPacket();
    stim[S_POISON]++;
    UrWait(tag, "poisoned Configuration Write");
    if (CfgSweepRd(pcie, 0x3c) != il)
    {
        VPrint("**** ERROR: RC model: a poisoned Configuration Write changed Interrupt Line\n");
        errors++;
    }

    errs();                                     // the poisoned Configuration Write alone

    // Traffic Class and attributes, set in the queued request's header
    for (int tc = 1; tc < 8; tc++)
    {
        tag = NewTag();
        p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | (tc << 4);
        p[TLP_TYPE_BYTE_OFFSET + 2] = (p[TLP_TYPE_BYTE_OFFSET + 2] & 0xcf) | (Rand(4) << 4);
        CalcLcrc(p);
        pcie->sendPacket();
        WaitForCpl(tag, 4, "a read with TC and attributes");
        stim[S_TC_ATTR]++;
    }
}


//-------------------------------------------------------------
// Faults()
//
// The tester (not A7RC=1): Data Link faults from the RC, one at a time.
// Each sits among reads of the scratch span, whose Completions must arrive
// once (3.5.2.1, 3.5.3.1). Fault and expected answer:
//   Nak of a good Completion: the endpoint resends it and those after, in order
//   Acks held past its replay timer: the endpoint replays, on time
//   a TLP with a bad LCRC: the endpoint Naks it, the RC replays
//   a duplicate TLP: Acked, dropped
//   a DLLP with a bad CRC: ignored
//   a Completion Naked with its own sequence number: Acked, not sent again
// Rules: DL.REPLAY, DL.REPLAY-ORDER, DL.BAD-TLP, DL.DUPLICATE, TL.CPL-MATCH, TL.CPL-ALL.
//-------------------------------------------------------------

// A line per fault, with its time, to find it in the waveform
static void FaultMark(const char *what)
{
    VPrint("===> Fault at %.3f us: %s\n", GetLinkTimeNs(rc_node) / 1000.0, what);
}

//-------------------------------------------------------------
// Goal(), GoalSkip()
//
// What a stage achieved, a line each: "===> Goal <stage>: <what>". A stage
// that ran but achieved nothing proved nothing, so GOAL.<stage> fails: a
// tester error, "**** CHECK GOAL.<stage> (tester) at <t> us: ...". A stage
// whose endpoint lacks the feature is skipped, not failed. The counts go
// into the A7RC-RESULT line.
//-------------------------------------------------------------

static void Goal(const char *stage, const bool met, const char *fmt, ...)
{
    char    what[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(what, sizeof what, fmt, ap);
    va_end(ap);
    if (met)
    {
        goals_met++;
        VPrint("===> Goal %s: %s\n", stage, what);
        return;
    }
    goals_missed++;
    errors++;
    VPrint("**** CHECK GOAL.%s (tester) at %.3f us: the stage achieved nothing: %s\n", stage,
           GetLinkTimeNs(rc_node) / 1000.0, what);
}

static void GoalSkip(const char *stage, const char *why)
{
    goals_skipped++;
    VPrint("===> Goal %s: skipped, %s\n", stage, why);
}

//-------------------------------------------------------------
// PostHold
//
// The stages that starve the endpoint of the RC's posted header credits.
//   Start(): all UpdateFCs held, POST_WAIT_NS at most (2.6.1.2's 30 us),
//     plus 'ticks' symbol times. Again once End() is past: another hold.
//   Poll(), from the stage's wait loop: once the endpoint is out, the hold
//     ends POST_HOLD_NS later. It must wait, and gets a credit back within
//     2.3.1's 10 us. A call after the hold counts what came since the call
//     before, if that was in the hold: a wait loop blocked on a read
//     (D2a) still sees the endpoint run out.
//   Judge(): GOAL.<stage> met once it ran out. Skipped with infinite credits,
//     or when it never ran out but sent from the hold's first half to past
//     its end: slower than the hold, no tester can starve it. One that
//     started later, or stopped before the end, misses the goal.
//-------------------------------------------------------------

#define POST_WAIT_NS          30000
#define POST_HOLD_NS          5000

struct PostHold
{
    uint64_t t0  = 0, until = 0, prev = 0;     // the start, the end, the last Poll()
    uint64_t first = 0, last = 0;              // the first and last posted TLP seen
    unsigned c0  = 0, low = 0xff, outs = 0;    // credits at the start; the fewest left since; holds it ran out in
    bool     out = false;

    static int Tick()
    {
        return (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    }

    void Start(const int ticks = 0)
    {
        ChkEpPostLow();                         // counted from here
        c0    = ChkRcPostLeft();
        t0    = prev = GetLinkTimeNs(rc_node);
        until = t0 + POST_WAIT_NS + (uint64_t)ticks * Tick();
        first = last = 0;
        low   = 0xff;
        out   = false;
        HoldFc(POST_WAIT_NS / Tick() + ticks, rc_node);
        stim[S_FC_HOLD]++;
    }

    uint64_t End()
    {
        return until;
    }

    // True once the endpoint ran out in this hold
    bool Poll()
    {
        uint64_t now = GetLinkTimeNs(rc_node);
        unsigned l   = ChkEpPostLow();
        last         = (l != 0xff) ? now : last;
        first        = first ? first : last;
        if (prev <= until)
        {
            low = (l < low) ? l : low;
        }
        prev = now;
        if (!out && low == 0)
        {
            out = true;
            outs++;
            if (now < until)
            {
                until = now + POST_HOLD_NS;
                HoldFc(POST_HOLD_NS / Tick(), rc_node);
            }
        }
        return out;
    }

    void Judge(const char *stage, const char *what)
    {
        Poll();
        char why[256];
        if (c0 == 255)
        {
            GoalSkip(stage, "the RC's posted credits are infinite: none to run out of");
        }
        else if (!out && first && first <= t0 + POST_WAIT_NS / 2 && last > until)
        {
            snprintf(why, sizeof why, "%s: the endpoint used %u of its %u posted header credits in the %u us hold, the most "
                     "2.6.1.2 allows: slower than the hold", what, c0 - (low > c0 ? c0 : low), c0, POST_WAIT_NS / 1000);
            GoalSkip(stage, why);
        }
        else
        {
            Goal(stage, out, "%s: the endpoint out of the RC's posted header credits (%u left at least, of %u)", what,
                 low > c0 ? c0 : low, c0);
        }
    }
};

// Waits on the tags, not a Completion count, since a Completion may come in
// while the next read is still being sent. The checker judges each (TL.CPL-MATCH).
static void FaultReads(pcieModelClass *pcie, const int n, const char *what)
{
    bool     lost = false;
    int      tags[4];
    uint32_t want = 0;
    cpl_tag_seen  = 0;
    for (int i = 0; i < n; i++)
    {
        tags[i] = tx_tag++ & 0x1f;
        want   |= 1u << tags[i];
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while ((cpl_tag_seen & want) != want && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
        gen1_seen |= (GetLinkSpeed(rc_node) == 1);
    }
    for (int i = 0; i < n; i++)
    {
        if (!(cpl_tag_seen & (1u << tags[i])))
        {
            VPrint("**** ERROR: RC model: no Completion for %s (tag %d)\n", what, tags[i]);
            errors++;
            lost = true;
        }
    }
    if (lost)
    {
        CplLost(what);
    }
}

//-------------------------------------------------------------
// SlowAcks()
//
// The tester (not A7RC=1): the RC Acks late, but within the Ack latency
// limit (3/4 of Table 3-7's value). Meanwhile SLOW_ACK_READS reads keep the
// endpoint's Completions on the wire longer than its replay timer. Every Ack
// advances, so each must restart that timer (3.5.2.1). A replay is a
// violation (DL.REPLAY).
//-------------------------------------------------------------

#define SLOW_ACK_READS        24

static int FreeTag(void);

static void SlowAcks(pcieModelClass *pcie)
{
    int      w     = a7rc_width;
    bool     gen2  = GetLinkSpeed(rc_node) == 2;
    int      table = (w == 4) ? (gen2 ? 124 : 73) : (w == 2) ? (gen2 ? 179 : 128) : (gen2 ? 288 : 237);   // Ack latency, symbol times, MPS 128 (Table 3-7)
    FaultMark("the RC Acks late, within the limit, with Completions outstanding");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 3 * table / 4);

    uint32_t span = (bar_size[0] < EP_SCRATCH_BYTES) ? bar_size[0] : EP_SCRATCH_BYTES;   // filled by Mix()
    int      len  = ReqMax((span < 128) ? span : 128);                                  // a Completion each, MPS
    int      tags[SLOW_ACK_READS];
    uint32_t want = 0;
    bool     lost = false;
    cpl_tag_seen  = 0;
    for (int i = 0; i < SLOW_ACK_READS; i++)
    {
        tags[i] = FreeTag();
        want   |= 1u << tags[i];
        pcie->memRead(bar_base[0], len, tags[i], FW_REQUESTER_ID, SEND);
    }
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while ((cpl_tag_seen & want) != want && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }
    for (int i = 0; i < SLOW_ACK_READS; i++)
    {
        if (!(cpl_tag_seen & (1u << tags[i])))
        {
            VPrint("**** ERROR: RC model: no Completion for a read with slow Acks (tag %d)\n", tags[i]);
            errors++;
            lost = true;
        }
    }
    if (lost)
    {
        CplLost("reads with slow Acks");
    }
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(a7rc_ack_ticks + 100, rc_node);
    stim[S_ACK_SLOW]++;
}

//-------------------------------------------------------------
// Burst()
//
// The tester (not A7RC=1): burst_count posted 1-DW writes back to back over
// each BAR's scratch span, like a hardware posted-write burst.
//   make BURST=N (A7RC_BURST, default BURST_COUNT): writes per round
//   make BURST_ROUNDS=R (A7RC_BURST_ROUNDS, default 1): R rounds, each but the
//     last followed by a read; a flood as on a hardware test
// Only the endpoint's posted credits pace them, so its UpdateFCs must keep up
// (2.6.1). Then the span is read back, and the checker compares each read
// with the last write (TL.ORDER). The throughput probe takes the first round.
//-------------------------------------------------------------

#define BURST_COUNT           64

static int burst_count  = BURST_COUNT;
static int burst_rounds = 1;

// One read of the span after the burst, waited for
static void BurstRead(pcieModelClass *pcie, const uint64_t addr, const int len)
{
    int tag      = FreeTag();
    cpl_tag_seen = 0;
    pcie->memRead(addr, len, tag, FW_REQUESTER_ID, SEND);
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while (!(cpl_tag_seen & (1u << tag)) && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }
    if (!(cpl_tag_seen & (1u << tag)))
    {
        VPrint("**** ERROR: RC model: no Completion for a read after the posted burst (tag %d)\n", tag);
        errors++;
        CplLost("a read after the posted burst");
    }
}

static void Burst(pcieModelClass *pcie)
{
    if (burst_count <= 0)
    {
        return;
    }
    const uint32_t rd = ReqMax(16);
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        span          = (span < 128) ? span : 128;
        if (span < 16)
        {
            continue;
        }
        char what[64];
        snprintf(what, sizeof what, "the RC sends a burst of posted writes to BAR%d", b);
        FaultMark(what);
        ChkBurst(b);                                // the probe: its throughput, until the writes are out
        for (int round = 0, n = 0; round < burst_rounds; round++)
        {
            for (int i = 0; i < burst_count; i++, n++)
            {
                uint32_t  d      = (uint32_t)n * 0x9e3779b9u + b;
                PktData_t buf[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff), (PktData_t)((d >> 8) & 0xff),
                                    (PktData_t)(d & 0xff)};
                pcie->memWrite(bar_base[b] + (4 * n) % span, buf, 4, 0, FW_REQUESTER_ID, SEND);
                stim[S_BURST_WR]++;
            }
            if (round + 1 < burst_rounds)
            {
                BurstRead(pcie, bar_base[b] + (4 * (n - 1)) % span / rd * rd, rd);   // the round's last write, checked
                ChkBurst(-1);
                stim[S_BURST_ROUND]++;
            }
        }
        for (uint32_t off = 0; off < span; off += rd)
        {
            BurstRead(pcie, bar_base[b] + off, rd);     // the first follows the last write onto the wire
            ChkBurst(-1);
        }
    }
}

static void Faults(pcieModelClass *pcie)
{
    // Error Messages from here on, one per fault's error (TL.ERR-MSG).
    // First a posted UR, with its ERR_NONFATAL.
    const uint32_t mps = ErrReporting(pcie);
    const int      dc  = DevCtlDw(pcie);
    {
        PktData_t d4[4] = {0x12, 0x34, 0x56, 0x78};
        pcie->memWrite(UrMemAddr(), d4, 4, 0, FW_REQUESTER_ID, SEND);
        ChkUrPosted();
        stim[S_UR_P]++;
        LinkIdle(200, rc_node);
        if (dc)
        {
            DevStatusCheck(pcie, dc);           // judged and cleared, alone
        }
    }

    // Nak: the first of four Completions; the others follow it again
    FaultMark("the RC Naks the next Completion");
    InjectFault(FAULT_RX_NAK_NEXT, rc_node);
    FaultReads(pcie, 4, "a read around a Nak");
    stim[S_NAK]++;

    // Acks held past the replay timer (Gen2 864 symbols, 1401 at MPS 256, 1830 at 512): replays
    FaultMark("the RC holds its Acks");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 3 * RplSym());
    FaultReads(pcie, 2, "a read with the Acks held");
    LinkIdle(3 * RplSym(), rc_node);   // the Completions are in: hold their Acks on
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_ACK_HOLD]++;

    // A bad LCRC on the next request (the replay is good)
    FaultMark("the RC sends a TLP with a bad LCRC");
    ChkFault(FAULT_TX_BAD_LCRC);
    InjectFault(FAULT_TX_BAD_LCRC, rc_node);
    FaultReads(pcie, 1, "a read sent with a bad LCRC");
    stim[S_BAD_LCRC]++;

    // A request sent again after its Ack: a duplicate, to Ack and drop
    InjectFault(FAULT_TX_DUP, rc_node);
    FaultReads(pcie, 1, "a read later sent again");
    LinkIdle(2 * RplSym(), rc_node);
    FaultMark("the RC sends a TLP again after its Ack");
    ChkFault(FAULT_TX_DUP);
    SendDuplicate(rc_node);
    LinkIdle(2 * RplSym(), rc_node);
    stim[S_DUP]++;

    // A bad CRC on the next DLLP (an Ack or an UpdateFC)
    FaultMark("the RC sends a DLLP with a bad CRC");
    ChkFault(FAULT_TX_BAD_DLLP);
    InjectFault(FAULT_TX_BAD_DLLP, rc_node);
    FaultReads(pcie, 2, "a read around a bad DLLP");
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_BAD_DLLP]++;

    // The endpoint's next TLP lost, as if its STP or END were hit. No Ack, no
    // Nak: the endpoint replays on its timer.
    FaultMark("the RC drops the endpoint's next TLP");
    InjectFault(FAULT_RX_DROP_NEXT, rc_node);
    FaultReads(pcie, 1, "a read whose Completion is lost once");
    stim[S_DROP]++;

    // A nullified TLP (the LCRC inverted, EDB), then the TLP. The endpoint
    // drops the first without a Nak (3.5.2.1).
    FaultMark("the RC sends a nullified TLP, then the TLP");
    InjectFault(FAULT_TX_NULLIFY, rc_node);
    FaultReads(pcie, 1, "a read sent nullified first");
    stim[S_NULLIFY]++;

    // A sequence number one ahead, the LCRC good. The endpoint Naks it with
    // the last good one, and the RC replays (3.5.3.1).
    FaultMark("the RC sends a TLP one sequence number ahead");
    ChkFault(FAULT_TX_SEQ_SKIP);
    InjectFault(FAULT_TX_SEQ_SKIP, rc_node);
    FaultReads(pcie, 1, "a read sent one sequence number ahead");
    stim[S_SEQ_SKIP]++;

    // A read with a bad ECRC, the LCRC good. Without AER, ECRC checking
    // cannot be enabled, so the endpoint answers it as usual (2.7.1).
    // Full only: Linux turns ECRC on only with AER (pcie_set_ecrc_checking()).
    if (!FullOnly("a read with a bad ECRC"))
    {
        FaultMark("the RC sends a read with a bad ECRC");
        int        tag = NewTag();
        PktData_t *p   = pcie->memReadDigest(bar_base[0] + 0x10, 4, tag, FW_REQUESTER_ID, true, true);
        int        at  = 3 + ((p[TLP_TYPE_BYTE_OFFSET] & 0x20) ? 16 : 12);   // after the header: no data
        p[at] ^= 0xff;
        CalcLcrc(p);
        pcie->sendPacket();
        WaitForCpl(tag, 4, "a read with a bad ECRC");
        stim[S_BAD_ECRC]++;
    }

    // An Ack for a TLP the endpoint never sent: a Data Link Protocol Error.
    // It is discarded and logged Fatal (3.5.2.1, 6.2.7); the link goes on.
    // Full only: SERR# Enable is set, so its ERR_FATAL also sets Signaled
    // System Error (7.5.1.2, CFG.SERR). That is judged at the next read of
    // Status, then cleared, and SERR# Enable restored.
    FaultMark("the RC Acks a TLP the endpoint never sent");
    const bool     serr = !FullOnly("SERR# Enable set around the Data Link Protocol Error");
    const uint32_t cmd  = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    if (serr)
    {
        CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x0100);
    }
    ChkFault(CHK_FAULT_ACK_UNSENT);
    SendAck((ChkEpNextSeq() + 100) & 0xfff, rc_node);
    FaultReads(pcie, 2, "a read after an Ack for a TLP never sent");
    stim[S_ACK_UNSENT]++;
    if (serr)
    {
        LinkIdle(4 * RplSym(), rc_node);        // its ERR_FATAL out
        CfgSweepRd(pcie, CFG_COMMAND);
        CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x40000000);
        stim[S_SERR]++;
    }

    // The endpoint's next TLP gets a Nak of its own sequence number in place
    // of its Ack. That acknowledges it and leaves nothing to send again
    // (3.5.2.1). The retry buffer is empty, so no replay at all (DL.REPLAY,
    // DL.REPLAY-ORDER). First an idle gap: the endpoint's late TLPs (its
    // ERR_FATAL after the Ack above) go out and get Acked, so the TLP Naked
    // is the read's Completion.
    LinkIdle(4 * RplSym(), rc_node);
    FaultMark("the RC Naks the endpoint's next TLP with its own number");
    InjectFault(FAULT_RX_NAK_SAME, rc_node);
    FaultReads(pcie, 1, "a read whose Completion is Naked with its own number");
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_NAK_ACKS]++;

    // Acks held through four replay timeouts. REPLAY_NUM rolls over, and the
    // endpoint retrains the link before its 4th replay (3.5.2.1, DL.REPLAY-NUM).
    // Held for 10 timers, to cover a timer up to twice the table's.
    FaultMark("the RC holds its Acks through four replays");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 10 * RplSym());
    FaultReads(pcie, 1, "a read with the Acks held through a retraining");
    LinkIdle(10 * RplSym(), rc_node);
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_REPLAY_NUM]++;

#ifdef SIM_SERIAL
    // A header symbol of the next request from the wrong disparity column,
    // the byte right, so the LCRC is good. That is a Receiver Error: the
    // endpoint drops the TLP and Naks it (4.2.1.3, 3.5.3.1; DL.BAD-TLP).
    // A header with no symbol that can take it (1 in 28) passes the fault on.
    // Serial only: at the PIPE, RxStatus would carry it.
    FaultMark("the RC sends a TLP with a disparity error");
    ChkFault(FAULT_TX_BAD_DISP);
    InjectFault(FAULT_TX_BAD_DISP, rc_node);
    for (int n = 0; n < 8 && (GetFaults(rc_node) & FAULT_TX_BAD_DISP); n++)
    {
        FaultReads(pcie, 1, "a read sent with a disparity error");
    }
    stim[S_BAD_DISP]++;
#endif

    // The END of the next request as a code in no column: a Receiver Error
    // that takes the END too. The endpoint must end that TLP without it, drop
    // it and Nak (4.2.1.3, 3.5.3.1; DL.BAD-TLP), log it Correctable (6.2.7,
    // CFG.ERR-STATUS), and take the next one.
    // At the PIPE the PHY reports it: EDB in its place, RxStatus 100
    // (BAD_CODE_PIPE, pipe_phy_core). A model on the PIPE takes it the same.
    // The link stays up. A Recovery for it is allowed (4.2.4.6: Link Errors
    // may also start one), so it is reported, not judged.
    {
        FaultMark("the RC sends a TLP whose END is a code error");
        const unsigned rec = ChkLinkCounts().recoveries;
        const uint32_t dn  = GetLinkDowns(rc_node);
        ChkFault(FAULT_TX_BAD_CODE);
        InjectFault(FAULT_TX_BAD_CODE, rc_node);
        FaultReads(pcie, 2, "a read after a TLP whose END is a code error");
        stim[S_BAD_CODE]++;
        LinkIdle(4 * RplSym(), rc_node);
        const unsigned rec_n = ChkLinkCounts().recoveries - rec;
        VPrint("===> RC model: a code error (%s): the endpoint %s, %s\n",
#ifdef SIM_SERIAL
               "serial line",
#else
               "PIPE, RxStatus 100",
#endif
               rec_n ? "went to Recovery (allowed, 4.2.4.6)" : "stayed in L0",
               GetLinkDowns(rc_node) == dn ? "LinkUp held" : "LinkUp lost");
        if (GetLinkDowns(rc_node) != dn)
        {
            VPrint("**** ERROR: RC model: the link went down after a code error (4.2.4.6: Recovery at most)\n");
            errors++;
        }
    }

    // A write one DW over the endpoint's Max_Payload_Size (Device Control).
    // It is Malformed: discarded, Fatal (2.2.2, 6.2.7), its credits returned.
    // Sent only if the endpoint's posted data credits can take it at all.
    unsigned hdr, data;
    if (dc && mps < 4096 && ChkEpPostCredits(&hdr, &data) && (data == 0 || data * 16 >= mps + 4))
    {
        FaultMark("the RC sends a write over Max_Payload_Size (Malformed)");
        PktData_t big[MAX_PAYLOAD_BYTES];
        for (uint32_t i = 0; i < mps + 4; i++)
        {
            big[i] = Rand(256);
        }
        ChkFault(CHK_FAULT_MALFORMED);
        pcie->memWrite(bar_base[0], big, mps + 4, 0, FW_REQUESTER_ID, SEND);
        FaultReads(pcie, 1, "a read after a Malformed TLP");
        stim[S_MALFORMED]++;
    }

    // The endpoint's Correctable and Fatal errors: Device Status
    // (CFG.ERR-STATUS)
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
}

#ifdef EP_LINK_COUNTERS
// What the checker had seen when Noise() cleared the endpoint's link counters
static ChkLinkCnt lc_base = {0, 0, 0, 0};

// The endpoint's link counters: its Vendor-Specific Capability (ID 09h).
// Revisions:
//   4: 16 bytes. Five 16-bit counters that wrap, two to a DW, each cleared by
//      a write of its bytes.
//   5: 24 bytes. Those of 4, then the error injection's control word and
//      count (ErrInj()).
// Older ones (1 to 3, twelve counters) are not read.
// Returns its offset, or 0 if it has none.
static const int LC_N = 5, LC_DWS = 3;

static uint32_t LinkCountersFind(pcieModelClass *pcie)
{
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xffff00ff) == 0x04100009 || (cap & 0xffff00ff) == 0x05180009)
        {
            return ptr;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

// Clears the endpoint's link counters after the line noise; LinkCounters()
// then counts from here
static void LinkCountersClear(pcieModelClass *pcie)
{
    uint32_t ptr = LinkCountersFind(pcie);
    if (ptr)
    {
        for (int i = 0; i < LC_DWS; i++)
        {
            CfgSweepWr(pcie, ptr + 4 + 4 * i, 0);
        }
        lc_base = ChkLinkCounts();
    }
}
#endif

#ifdef EP_LINK_COUNTERS
//-------------------------------------------------------------
// LinkCounters()
//
// The tester (not A7RC=1), for an endpoint with openCologne-PCIE's link
// counters (its a7rc_ep.h), revision 4 or 5 (LinkCountersFind()).
// They must agree with the faults the RC injected and with what the checker
// saw. Once cleared, they must read 0.
//-------------------------------------------------------------

static void LinkCounters(pcieModelClass *pcie)
{
    uint32_t ptr = LinkCountersFind(pcie);
    Check("link counters: the Vendor-Specific Capability, revision 4 or 5", ptr != 0, 1);
    if (!ptr)
    {
        return;
    }
    LinkIdle(4 * RplSym(), rc_node);            // the last Acks, and a replay due

    uint32_t c[LC_N + 1];
    ChkLinkCnt base = lc_base;                  // what the line noise made: Noise() cleared them after it
    for (int i = 0; i < LC_DWS; i++)
    {
        uint32_t v   = CfgSweepRd(pcie, ptr + 4 + 4 * i);
        c[2 * i]     = v & 0xffff;              // two 16-bit counters a DW
        c[2 * i + 1] = v >> 16;
    }
    Check("link counters: ACh [31:16] reads 0", c[LC_N], 0);

    // What must be there, exact or at least that many, counted since Noise()
    // cleared them (lc_base: what the checker had seen by then)
    ChkLinkCnt s = ChkLinkCounts();
    s.recoveries  -= base.recoveries;
    s.rc_naks     -= base.rc_naks;
    s.ep_timeouts -= base.ep_timeouts;
    const struct { const char *name; unsigned want; bool exact; } k[LC_N] =
    {
        {"code errors",     stim[S_BAD_CODE] + stim[S_BAD_DISP], stim[S_BAD_DISP] == 0},  // more may follow a disparity error
        {"Naks received",   s.rc_naks,                           true},
        {"Recoveries",      s.recoveries,                        true},
        {"replay timeouts", s.ep_timeouts,                       false},                  // one the Ack overtook too
        {"link downs",      0,                                   true},
    };
    VPrint("===> Link counters of the endpoint, and what the RC saw:");
    for (int i = 0; i < LC_N; i++)
    {
        VPrint("%s %s %u (%s%u)", i ? "," : "", k[i].name, c[i], k[i].exact ? "" : ">= ", k[i].want);
    }
    VPrint("\n");
    for (int i = 0; i < LC_N; i++)
    {
        unsigned want = k[i].want & 0xffff;     // they wrap
        if (k[i].exact ? c[i] != want : c[i] < want)
        {
            VPrint("**** ERROR: RC model: link counter \"%s\" = %u, expected %s%u\n", k[i].name, c[i],
                   k[i].exact ? "" : "at least ", want);
            errors++;
        }
    }

    for (int i = 0; i < LC_DWS; i++)
    {
        CfgSweepWr(pcie, ptr + 4 + 4 * i, 0);   // reads it back too
        Check("link counters cleared", CfgSweepRd(pcie, ptr + 4 + 4 * i), 0);
    }
    stim[S_LINK_CNT]++;
}

#endif

//-------------------------------------------------------------
// ErrInj()
//
// The tester (not A7RC=1): the endpoint's own error injection, which tests the
// host. An adapter per endpoint (err_inj_adapters[]) locates its control word
// and count in a Vendor-Specific Capability, found on the capability list.
// The endpoint corrupts one new TLP in ERR_INJ_EVERY during ERR_INJ_ROUNDS
// rounds of 4 reads of BAR0. Modes, as the line allows:
//   1: an LCRC bit flipped (the RC sees a Bad TLP)
//   2: serial line only, an invalid 8b/10b code (a Receiver Error)
// The RC must reject and Nak each. The endpoint must send it again whole,
// before newer TLPs (ChkEpErrInj(), DL.LCRC, DL.REPLAY-ORDER, TL.CPL-MATCH).
// Pass: the endpoint's count, the TLPs the RC rejected (of that kind), the
// RC's Naks and the TLPs sent again whole all grew by the same, not 0.
// Where the adapter has them, the endpoint's Naks received grew by the same
// too, and its replay timeouts not at all.
// An endpoint without an adapter is skipped ("no injection support").
//-------------------------------------------------------------

#define ERR_INJ_EVERY         3
#define ERR_INJ_ROUNDS        8

// The control word, the same in every adapter: [31:16] corrupt one new TLP
// in N; [1:0] the mode (0 off)
struct ErrInjAdapter
{
    const char *name;
    uint32_t    id;                             // Vendor and Device ID (config 00h); 0: any
    uint32_t    cap, cap_mask;                  // its Vendor-Specific Capability's first DW, as matched
    int         ctl, cnt;                       // offsets in it: the control word, the TLPs corrupted
    int         nak, rto;                       // ... the endpoint's Naks received, its replay timeouts (-1: none)
    int         bits;                           // ... their width: 32, or 16 (a half DW, nak and rto byte offsets)
};

static const ErrInjAdapter err_inj_adapters[] = {
    // openCologne-PCIE (PLUS_ERR_INJ): its link counters, revision 5 (24 bytes)
    {"openCologne-PCIE, link counters revision 5", 0, 0x05180009, 0xffff00ff, 0x10, 0x14, 0x06, 0x0a, 16},
    // the pcieVHost endpoint (5.sim-regression/usercode/VUserMain1.cpp): 12 bytes, byte 3 B1h
    {"the pcieVHost endpoint", 0x000214fc, 0xb10c0009, 0xffff00ff, 0x04, 0x08, -1, -1, 32},
};

// An adapter's counter: a DW, or 16 bits of one
static uint32_t ErrInjCnt(pcieModelClass *pcie, const ErrInjAdapter &a, uint32_t ptr, int off)
{
    if (a.bits == 32)
    {
        return CfgSweepRd(pcie, ptr + off);
    }
    return (CfgSweepRd(pcie, ptr + (off & ~3)) >> (8 * (off & 3))) & 0xffff;
}

// Its growth: mod 2^32 or 2^16
static uint32_t ErrInjGrew(const ErrInjAdapter &a, uint32_t now, uint32_t then)
{
    return (a.bits == 32) ? now - then : (now - then) & 0xffff;
}

// The adapter's capability: its offset, or 0
static uint32_t ErrInjFind(pcieModelClass *pcie, const ErrInjAdapter &a)
{
    if (a.id && CfgSweepRd(pcie, 0) != a.id)
    {
        return 0;
    }
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & a.cap_mask) == a.cap)
        {
            return ptr;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

static void ErrInj(pcieModelClass *pcie)
{
    const ErrInjAdapter *a   = NULL;
    uint32_t             ptr = 0;
    for (const auto &x : err_inj_adapters)
    {
        if ((ptr = ErrInjFind(pcie, x)) != 0)
        {
            a = &x;
            break;
        }
    }
    if (!a)
    {
        VPrint("===> Error injection: no injection support (no adapter for this endpoint): skipped\n");
        return;
    }
    VPrint("===> Error injection: %s, its capability at %03Xh\n", a->name, ptr);
    const uint32_t ctl = ptr + a->ctl, cnt = ptr + a->cnt;
#ifdef SIM_SERIAL
    const int modes = 2;
#else
    const int modes = 1;                        // at the PIPE no 8b/10b: mode 2 changes nothing there
#endif
    for (int mode = 1; mode <= modes; mode++)
    {
        LinkIdle(4 * RplSym(), rc_node);
        uint32_t    cnt0 = CfgSweepRd(pcie, cnt);
        uint32_t    nak0 = (a->nak >= 0) ? ErrInjCnt(pcie, *a, ptr, a->nak) : 0;
        uint32_t    rto0 = (a->rto >= 0) ? ErrInjCnt(pcie, *a, ptr, a->rto) : 0;
        unsigned    seen0 = ChkEpErrInjSeen(), rc0 = ChkLinkCounts().rc_naks;
        ChkRejected rj0   = ChkRejectedCounts();

        ChkEpErrInj(true, true);
        CfgSweepWr(pcie, ctl, (ERR_INJ_EVERY << 16) | mode);
        Check("error injection: its control word", CfgSweepRd(pcie, ctl), (ERR_INJ_EVERY << 16) | mode);
        for (int r = 0; r < ERR_INJ_ROUNDS; r++)
        {
            FaultReads(pcie, 4, "a read, the endpoint's error injection on");
        }
        CfgSweepWr(pcie, ctl, 0);
        LinkIdle(4 * RplSym(), rc_node);        // the last Naks and replays
        ChkEpErrInj(false);

        ChkRejected rj   = ChkRejectedCounts();
        uint32_t    made = CfgSweepRd(pcie, cnt) - cnt0;
        unsigned    seen = ChkEpErrInjSeen() - seen0, rc = ChkLinkCounts().rc_naks - rc0;
        unsigned    lcrc  = rj.bad_lcrc - rj0.bad_lcrc, rxe = rj.rx_err - rj0.rx_err;
        unsigned    again = rj.again - rj0.again;
        VPrint("===> Error injection, mode %d (%s): the endpoint corrupted %u TLPs; the RC rejected %u (Bad TLP %u, Receiver "
               "Error %u), Naked %u, took %u again whole\n", mode, mode == 1 ? "LCRC bit" : "invalid 8b/10b code", made, seen,
               lcrc, rxe, rc, again);
        Check("error injection: TLPs corrupted, not 0", made != 0, 1);
        Check("error injection: corrupted TLPs the RC rejected", seen, made);
        if (mode == 1)
        {
            Check("error injection: rejected as Bad TLP (LCRC)", lcrc, made);   // mode 2: where the code lands decides
        }
        Check("error injection: the RC's Naks", rc, made);
        Check("error injection: TLPs sent again whole", again, made);
        Check("error injection: none still owed", rj.owed, false);
        if (a->nak >= 0)
        {
            uint32_t naks = ErrInjGrew(*a, ErrInjCnt(pcie, *a, ptr, a->nak), nak0);
            VPrint("===> Error injection, mode %d: the endpoint counted %u Naks received\n", mode, naks);
            Check("error injection: the endpoint's Naks received", naks, made);
        }
        if (a->rto >= 0)
        {
            uint32_t tos = ErrInjGrew(*a, ErrInjCnt(pcie, *a, ptr, a->rto), rto0);
            Check("error injection: the endpoint's replay timeouts", tos, 0);
        }
    }
}

//-------------------------------------------------------------
// UrState()
//
// The tester (not A7RC=1): requests the endpoint must not carry out in its
// state (2.3.1), each judged by TL.UR-STATE, with Device Status after each
// group (CFG.ERR-STATUS) and the data read back:
//   - Memory Space Enable 0 (7.5.1.1): a read gets UR, a write is dropped.
//   - D3hot (5.3.1.4.1): the same; Configuration Requests are completed. Only
//     with No_Soft_Reset set: else D3hot to D0 resets the function. The RC
//     waits none of the 10 ms PCI PM gives software.
//   - AtomicOps (FetchAdd, Swap, CAS, 6.15) to an endpoint whose Device
//     Capabilities 2 has no AtomicOp Completer Supported bit (7.8.15): UR.
//-------------------------------------------------------------

static void UrState(pcieModelClass *pcie)
{
    // Full only: Linux sends no memory request with Memory Space Enable 0 or
    // in D3hot (its driver suspends first), nor an AtomicOp to an endpoint.
    if (FullOnly("UrState() (Memory Space Enable 0, D3hot, AtomicOps)"))
    {
        return;
    }
    const int      ds = DevCtlDw(pcie);
    const uint32_t a  = bar_base[0] + 0x20;
    if (!ds || bar_size[0] < 0x40)
    {
        return;
    }
    DevStatusCheck(pcie, ds);
    PktData_t keep[4] = {0x11, 0x22, 0x33, 0x44}, drop[4] = {0xee, 0xdd, 0xcc, 0xbb};
    pcie->memWrite(a, keep, 4, 0, FW_REQUESTER_ID, SEND);
    uint32_t v;
    int      tag;

    // Memory Space Enable 0, Bus Master Enable kept
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    FaultMark("Memory Space Enable 0: a read and a write, both UR");
    CfgSweepWr(pcie, CFG_COMMAND, cmd & ~2u);
    tag = NewTag();
    ChkExpectUrState(tag);
    pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
    UrWait(tag, "a read with Memory Space Enable 0");
    ChkFault(CHK_FAULT_UR_DROP);
    pcie->memWrite(a, drop, 4, 0, FW_REQUESTER_ID, SEND);
    stim[S_UR_MSE] += 2;
    LinkIdle(200, rc_node);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    Request(pcie, TL_MRD32, a, 0, &v, 0, "a read after the write with Memory Space Enable 0");
    DevStatusCheck(pcie, ds);

    // D3hot: the PM Capability's PowerState 11b
    uint32_t pm = 0;
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == 0x01)
        {
            pm = ptr;
            break;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    uint32_t pmcsr = pm ? CfgSweepRd(pcie, pm + 4) : 0;
    if (pm && (pmcsr & 8))
    {
        FaultMark("D3hot: a read and a write UR, a Configuration Read completed");
        CfgSweepWr(pcie, pm + 4, (pmcsr & 0x0000fffc & ~0x8000u) | 3);      // PME_Status (RW1C) written 0
        tag = NewTag();
        ChkExpectUrState(tag);
        pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
        UrWait(tag, "a read in D3hot");
        ChkFault(CHK_FAULT_UR_DROP);
        pcie->memWrite(a, drop, 4, 0, FW_REQUESTER_ID, SEND);
        stim[S_UR_D3] += 2;
        LinkIdle(200, rc_node);
        if (Request(pcie, TL_CFGRD0, FW_EP | 0x00, 0, &v, 0, "a Configuration Read in D3hot") != CPL_SUCCESS)
        {
            VPrint("**** ERROR: RC model: a Configuration Read in D3hot not completed successfully\n");
            errors++;
        }
        CfgSweepWr(pcie, pm + 4, pmcsr & 0x0000fffc & ~0x8000u);              // back to D0
        Request(pcie, TL_MRD32, a, 0, &v, 0, "a read after the write in D3hot");
        DevStatusCheck(pcie, ds);
    }
    else
    {
        VPrint("===> RC model: D3hot not tried: %s\n", pm ? "No_Soft_Reset 0 (D0 would reset the function)" : "no PM Capability");
    }

    // AtomicOps, if Device Capabilities 2 has no AtomicOp Completer Supported
    // bit (9:7). The operands differ from the data there.
    uint32_t dc2 = CfgSweepRd(pcie, ds - 8 + 0x24);
    if (!(dc2 & 0x380))
    {
        static const struct { int type, dws; const char *what; } op[3] =
            {{0x0c, 1, "FetchAdd"}, {0x0d, 1, "Swap"}, {0x0e, 2, "CAS"}};
        PktData_t opnd[8] = {0x5a, 0x5a, 0x5a, 0x5a, 0x11, 0x22, 0x33, 0x44};
        FaultMark("AtomicOps to an endpoint without AtomicOp Completer support: UR");
        for (int i = 0; i < 3; i++)
        {
            tag = NewTag();
            ChkExpectUrState(tag);
            PktData_t *p = pcie->memWrite(a, opnd, 4 * op[i].dws, 0, FW_REQUESTER_ID, true);
            p[TLP_TYPE_BYTE_OFFSET] = (p[TLP_TYPE_BYTE_OFFSET] & 0xe0) | op[i].type;   // Fmt 010 kept
            p[TLP_TYPE_BYTE_OFFSET + 6] = tag;
            CalcLcrc(p);
            // An AtomicOp is non-posted (2.6.1). Its credits, counted as an
            // MWr's, move to NP. Otherwise the model later sends that many NP
            // requests past the endpoint's credits: a Receiver Overflow there
            // (RetrainBurst()). No NP request is outstanding here, so NP credits are free.
            TxCreditsMove(p, FC_POST, FC_NONPOST, rc_node);
            pcie->sendPacket();
            char what[48];
            snprintf(what, sizeof what, "a 32-bit %s", op[i].what);
            UrWait(tag, what);
            stim[S_UR_ATOMIC]++;
        }
        Request(pcie, TL_MRD32, a, 0, &v, 0, "a read after the AtomicOps");
        DevStatusCheck(pcie, ds);
    }
    else
    {
        VPrint("===> RC model: AtomicOps not tried: the endpoint completes them (Device Capabilities 2 0x%08x)\n", dc2);
    }
}

//-------------------------------------------------------------
// RxFaults()
//
// The tester (not A7RC=1), after the link counters: what an endpoint's
// receiver must take or reject, each around reads that must complete:
//   - SKP Ordered Sets of COM and 1, 2, 4 and 5 SKP symbols, a few SKP
//     intervals each: taken, with no Nak and no Recovery (4.2.7.2, PL.SKP-RX).
//   - A Recovery in which the RC cuts every 8th TS short, 3 times: the
//     endpoint counts whole ones only (4.2.4.1, 4.2.6.4.1; PL.TS-SHORT).
//   - A TLP whose END goes as PAD: a framing error, a Receiver Error, so the
//     TLP is dropped and Naked (4.2.2, 3.5.3.1; PL.FRAMING-RX), and
//     Correctable (CFG.ERR-STATUS, TL.ERR-MSG).
//-------------------------------------------------------------

static void RxFaults(pcieModelClass *pcie)
{
    static const int lens[4] = {1, 2, 4, 5};
    for (int i = 0; i < 4; i++)
    {
        char what[64];
        snprintf(what, sizeof what, "the RC sends SKP Ordered Sets of %d SKP", lens[i]);
        FaultMark(what);
        SetSkpLen(lens[i], rc_node);
        ChkSkpLen(lens[i]);
        for (int r = 0; r < 3; r++)
        {
            FaultReads(pcie, 2, "a read with SKP Ordered Sets of another length");
            LinkIdle(A7RC_SKP_INTERVAL, rc_node);
        }
        SetSkpLen(0, rc_node);
        LinkIdle(a7rc_ack_ticks + 200, rc_node);
        ChkSkpLen(0);
        stim[S_SKP_LEN]++;
    }

    FaultMark("a Recovery: the RC cuts every 8th TS short, 3 times");
    ChkTsShort(true);
    SetTsShort(8, 3, rc_node);
    RetrainLink(rc_node);
    LinkIdle(1, rc_node);                       // the Recovery
    SetTsShort(0, 0, rc_node);
    ChkTsShort(false);
    stim[S_TS_SHORT]++;
    FaultReads(pcie, 2, "a read after a Recovery with TS cut short");

    FaultMark("the RC sends a TLP whose END is PAD (a framing error)");
    ChkFault(FAULT_TX_BAD_FRAME);
    InjectFault(FAULT_TX_BAD_FRAME, rc_node);
    FaultReads(pcie, 1, "a read sent with a framing error");   // one: a TLP after it would draw a Nak anyway
    LinkIdle(4 * RplSym(), rc_node);
    stim[S_BAD_FRAME]++;
    int dc = DevCtlDw(pcie);
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
}

//-------------------------------------------------------------
// SkpPhase()
//
// The tester (not A7RC=1), after RxFaults(): SKP Ordered Sets where the RC's
// own schedule does not put them, each right before a write the endpoint must
// descramble behind it. SKP symbols are not scrambled and do not advance the
// LFSR; COM resets it (4.2.3). A receiver takes SKP Ordered Sets anywhere
// between packets, back to back too (4.2.7.2). A receiver that takes several
// symbols per clock must find them in any byte of its word. Placements:
//   - 0 to 15 idle symbols after a write's END. At x1 the COM lands on every
//     byte of a PIPE word up to 16 bytes, whatever the word's alignment.
//   - two back to back, right after an END
//   - between two writes sent back to back (after an END, before an STP)
//   - between three DLLPs sent back to back. They are UpdateFC-Cpl with 0,
//     which the RC sends anyway: its Completion credits are infinite.
// Each placed SKP counts as the RC's scheduled one (SendSkpOs() restarts its
// SKP timer). The next follows SKP_PLACE_GAP symbol times later, so the
// interval stays within 1180 to 1538 Symbol Times. Each write is read back
// intact, with no Nak and no Recovery meanwhile (PL.SKP-RX).
//-------------------------------------------------------------

#define SKP_PLACE_GAP 1250   // symbol times from one placed SKP Ordered Set to the next

static void SkpPhase(pcieModelClass *pcie)
{
    if (bar_size[0] < 0x80)
    {
        return;
    }
    const uint32_t a = bar_base[0] + 0x40;
    PktData_t      w[8];
    int            bad = 0;

    // Two writes, the second right behind the SKP Ordered Sets that 'place'
    // puts down, then both read back
    auto round = [&](const char *what, const std::function<void()> &place)
    {
        for (int i = 0; i < 8; i++)
        {
            w[i] = Rand(256);
        }
        pcie->memWrite(a, w, 4, 0, FW_REQUESTER_ID, SEND);
        place();
        const uint32_t t0 = GetCycleCount(rc_node);
        pcie->memWrite(a + 4, w + 4, 4, 0, FW_REQUESTER_ID, SEND);
        SetSkpBetween(0, rc_node);
        int  tag = NewTag();
        pcie->memRead(a, 8, tag, FW_REQUESTER_ID, SEND);
        int  st  = WaitForCpl(tag, 8, what);
        bool ok  = st == CPL_SUCCESS;
        for (int i = 0; i < 8; i++)
        {
            ok &= cpl_data[i] == w[i];
        }
        if (!ok)
        {
            VPrint("**** ERROR: RC model: %s: the writes read back wrong\n", what);
            errors++;
            bad++;
        }
        // The next placed one comes SKP_PLACE_GAP after this one: within
        // 1180-1538, before the RC's own timer (restarted by it) falls due
        const int left = SKP_PLACE_GAP - (int)(GetCycleCount(rc_node) - t0);
        if (left > 0)
        {
            LinkIdle(left, rc_node);
        }
        stim[S_SKP_PHASE]++;
    };

    FaultMark("the RC places SKP Ordered Sets: 0 to 15 symbols after an END, back to back, between TLPs and DLLPs");
    ChkSkpPlace("placed by the RC");
    for (int g = 0; g < 16; g++)
    {
        char what[64];
        snprintf(what, sizeof what, "an SKP Ordered Set %d symbols after an END", g);
        round(what, [&]()
        {
            if (g)
            {
                LinkIdle(g, rc_node);
            }
            SendSkpOs(1, rc_node);
        });
    }
    round("two SKP Ordered Sets back to back", [&]() { SendSkpOs(2, rc_node); });
    round("an SKP Ordered Set between two TLPs", [&]()
    {
        SetSkpBetween(1, rc_node);
        pcie->memWrite(a, w, 4, 0, FW_REQUESTER_ID, QUEUE);   // the same data again: the next one follows back to back
    });
    round("SKP Ordered Sets between three DLLPs", [&]()
    {
        SetSkpBetween(2, rc_node);
        pcie->sendFC(DL_UPDATEFC_CPL, 0, 0, 0, QUEUE);
        pcie->sendFC(DL_UPDATEFC_CPL, 0, 0, 0, QUEUE);
        pcie->sendFC(DL_UPDATEFC_CPL, 0, 0, 0, SEND);
    });
    ChkSkpPlace(nullptr);
    VPrint("===> RC model: SKP Ordered Sets placed: %u rounds, %d with the data wrong\n", stim[S_SKP_PHASE], bad);
}

//-------------------------------------------------------------
// Digest()
//
// The tester (not A7RC=1), after SkpPhase(): MWr with TD 1 and a digest
// (ECRC, 2.7.1), which the endpoint must take as any other TLP (2.2.3).
// An endpoint that does not check ECRC needs no ECRC logic. But its receiver
// must count the digest DW in the TLP's length, and its queues must hold it.
//   - MWr of 1, 2, 3, 5, 7, 8 and 13 DW, then read back. 3-DW headers to
//     BAR0; 4-DW headers to the first BAR above 4 GB (make BAR_HI=1; below
//     4 GB a request takes a 3-DW header, 2.2.4.1).
//   - Every posted credit of the endpoint's at once, back to back, then read
//     back. One MWr per header credit, the data credits spread over them (odd
//     lengths too). 4-DW headers where a BAR is above 4 GB: the most queue
//     space a posted TLP takes. The credits must all come back (UpdateFC).
// No error Message and no error bit in Device Status meanwhile
// (TL.DIGEST-RX). A7RC_CPL_ECRC=1 puts a digest on the RC's Completions too.
//-------------------------------------------------------------

#define DIGEST_SPAN           4096      // of each BAR, at most: the writes wrap in it

static void Digest(pcieModelClass *pcie)
{
    // Lite too: with pcie_ecrc=on, or ECRC set up by the firmware, Linux turns
    // on ECRC generation in the Root Port. It then sends a digest to every
    // endpoint, also one without AER.
    if (bar_size[0] < 64)
    {
        return;
    }
    int hi = -1;                                // the first BAR above 4 GB: 4-DW headers
    for (int b = 1; b < FW_NUM_BARS && hi < 0; b++)
    {
        hi = (bar_size[b] && (bar_base[b] >> 32)) ? b : -1;
    }

    // What each BAR's scratch should read: its bytes, and which were written
    static uint8_t img[FW_NUM_BARS][DIGEST_SPAN];
    static bool    set[FW_NUM_BARS][DIGEST_SPAN];
    uint32_t       span[FW_NUM_BARS], next[FW_NUM_BARS] = {};
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        span[b] = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        span[b] = (span[b] < DIGEST_SPAN) ? span[b] : DIGEST_SPAN;
        memset(set[b], 0, sizeof set[b]);
    }

    // One MWr of 'dw' DWs with a digest, random data, at the BAR's next free
    // place (back to the start when it does not fit)
    auto write = [&](const int b, const int dw)
    {
        PktData_t d[4 * EP_MAX_DW];
        uint32_t  len = 4 * dw;
        if (next[b] + len > span[b])
        {
            next[b] = 0;
        }
        for (uint32_t i = 0; i < len; i++)
        {
            d[i]                = Rand(256);
            img[b][next[b] + i] = d[i];
            set[b][next[b] + i] = true;
        }
        pcie->memWriteDigest(bar_base[b] + next[b], d, len, 0, FW_REQUESTER_ID, true, SEND);
        next[b] += len;
    };

    // Each BAR's scratch read back, ReqMax(64) at a time (one Completion
    // each). Returns the DWs read wrong.
    auto readback = [&]()
    {
        unsigned       wrong = 0;
        const uint32_t rd    = ReqMax(64);
        for (int b = 0; b < FW_NUM_BARS; b++)
        {
            for (uint32_t o = 0; o + rd <= span[b]; o += rd)
            {
                bool any = false;
                for (uint32_t i = 0; i < rd; i++)
                {
                    any |= set[b][o + i];
                }
                if (!any)
                {
                    continue;
                }
                int tag = NewTag();
                pcie->memRead(bar_base[b] + o, rd, tag, FW_REQUESTER_ID, SEND);
                bool ok = WaitForCpl(tag, rd, "a read after MWr with a digest") == CPL_SUCCESS;
                for (uint32_t i = 0; i < rd; i += 4)
                {
                    bool dw_ok = true;
                    for (uint32_t k = i; k < i + 4; k++)
                    {
                        dw_ok &= !set[b][o + k] || (ok && cpl_data[k] == img[b][o + k]);
                    }
                    wrong += !dw_ok;
                }
            }
        }
        return wrong;
    };

    // Let the error Messages of earlier stages drain; Device Status cleared
    const int dc = DevCtlDw(pcie);
    ErrReporting(pcie);
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
    {
        LinkIdle(100, rc_node);
    }
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }

    // MWr of odd and even lengths, 3-DW and 4-DW headers
    FaultMark("the RC sends MWr with a digest (TD 1)");
    ChkDigestOpen();
    static const int lens[] = {1, 2, 3, 5, 7, 8, 13};
    const int        max_dw = (int)ReqMax(a7rc_mps) / 4;
    for (int b : {0, hi})
    {
        for (int k = 0; b >= 0 && k < (int)(sizeof lens / sizeof lens[0]); k++)
        {
            if (lens[k] <= max_dw && 4u * lens[k] <= span[b])
            {
                write(b, lens[k]);
                stim[S_DIGEST_WR]++;
            }
        }
    }
    unsigned wrong = readback();
    ChkDigestRx(hi < 0 ? "MWr with a digest, 3-DW headers (no BAR above 4 GB: make BAR_HI=1 for 4-DW)"
                       : "MWr with a digest, 3- and 4-DW headers", wrong, 0, -1);
    VPrint("===> RC model: %u MWr with a digest (BAR0%s), %u DW read back wrong\n", stim[S_DIGEST_WR],
           hi < 0 ? ", 3-DW headers" : " and a BAR above 4 GB", wrong);

    // Every posted credit at once. First wait until all are back from the endpoint.
    unsigned hdr, data;
    if (!ChkEpPostCredits(&hdr, &data) || hdr == 0)
    {
        VPrint("===> RC model: infinite posted header credits: no posted flood with a digest\n");
        return;
    }
    from_ns = GetLinkTimeNs(rc_node);
    while (!ChkCreditsReturned() && GetLinkTimeNs(rc_node) < from_ns + 45000)
    {
        LinkIdle(100, rc_node);
    }
    // The data credits spread over the header credits. Each TLP's length in
    // DW is at most Max_Payload_Size and the endpoint's largest request.
    const int      b    = (hi >= 0) ? hi : 0;
    const unsigned cmax = ((unsigned)max_dw * 4 + FC_DATA_CREDIT_BYTES - 1) / FC_DATA_CREDIT_BYTES;
    unsigned       cr   = data ? data : hdr * cmax;             // infinite data credits: full TLPs
    unsigned       n    = (cr < hdr) ? cr : hdr;                // at least a credit each
    unsigned       used = 0;
    std::vector<int> dws(n);
    for (unsigned i = 0; i < n; i++)
    {
        unsigned c = cr / n + (i < cr % n);                     // this TLP's data credits
        c          = (c > cmax) ? cmax : c;
        int dw     = 4 * (int)c - ((i & 1) ? 1 + (int)(i & 2) : 0);   // 4c, 4c-1, 4c, 4c-3: the same credits, odd lengths
        dws[i]     = (dw < 1) ? 1 : (dw > max_dw) ? max_dw : dw;
        used      += (dws[i] * 4 + FC_DATA_CREDIT_BYTES - 1) / FC_DATA_CREDIT_BYTES;
    }
    memset(set[b], 0, sizeof set[b]);
    next[b] = 0;
    char what[200];
    snprintf(what, sizeof what, "every posted header credit at once (%u MWr, %u data credits of %u, 0: infinite) with a digest, %d-DW headers to BAR%d",
             n, used, data, hi >= 0 ? 4 : 3, b);
    FaultMark(what);
    ChkDigestOpen();
    for (unsigned i = 0; i < n; i++)
    {
        write(b, dws[i]);
        stim[S_DIGEST_FLOOD]++;
    }
    from_ns = GetLinkTimeNs(rc_node);
    while (!ChkCreditsReturned() && GetLinkTimeNs(rc_node) < from_ns + 45000)
    {
        LinkIdle(100, rc_node);
    }
    const bool back = ChkCreditsReturned();
    wrong           = readback();
    uint32_t ds     = dc ? CfgSweepRd(pcie, dc) >> 16 : 0;
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
    ChkDigestRx(what, wrong, ds, back ? 1 : 0);
    VPrint("===> RC model: %s: %u DW read back wrong, the credits %s, Device Status 0x%x\n", what, wrong,
           back ? "all returned" : "NOT all returned within 45 us", ds);
}

//-------------------------------------------------------------
// Malformed()
//
// The tester (not A7RC=1). Runs late, since after some of these the credits
// are not judged. Malformed TLPs the endpoint must drop, each followed by a
// read of the data there (TL.MALFORMED, 2.3), with error Messages on (Faults()):
//   - an MWr whose Length is one DW more than its payload, and one with one
//     DW less (2.2.2)
//   - an MRd with TD 1 and no digest (2.2.3)
//   - an MWr and an MRd of undefined Fmt/Type (2.3)
//   - PM and Error Messages on TC 1-7 (2.2.8.2, 2.2.8.3)
// Then a Configuration Read with Traffic Class 1, Malformed by an optional
// check (2.2.7, 6.2.3.4): completed or dropped. Device Status: Fatal
// (CFG.ERR-STATUS).
//-------------------------------------------------------------

static void MalSend(pcieModelClass *pcie, PktData_t *p, const char *what)
{
    CalcLcrc(p);
    FaultMark(what);
    ChkFault(CHK_FAULT_MALFORMED);
    pcie->sendPacket();
    stim[S_MAL_KIND]++;
    LinkIdle(4 * RplSym(), rc_node);
}

static void Malformed(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || bar_size[0] < 0x80)
    {
        return;
    }
    const uint32_t a = bar_base[0] + 0x40;
    PktData_t keep[16], bad[16];
    for (int i = 0; i < 16; i++)
    {
        keep[i] = (PktData_t)(0x30 + i);
        bad[i]  = (PktData_t)(0xc0 + i);
    }
    pcie->memWrite(a, keep, 16, 0, FW_REQUESTER_ID, SEND);
    uint32_t   v;
    int        tag;
    PktData_t *p;
    auto readback = [&]()
    {
        int t = NewTag();
        pcie->memRead(a, 16, t, FW_REQUESTER_ID, SEND);
        WaitForCpl(t, 16, "a read after a Malformed TLP");
    };

    p = pcie->memWrite(a, bad, 8, 0, FW_REQUESTER_ID, true);   // 2 DW sent, Length 3
    p[TLP_TYPE_BYTE_OFFSET + 3] = 3;
    MalSend(pcie, p, "an MWr whose Length is one DW more than its payload (Malformed)");
    readback();
    p = pcie->memWrite(a + 8, bad + 8, 8, 0, FW_REQUESTER_ID, true);   // 2 DW sent, Length 1; its own bytes
    p[TLP_TYPE_BYTE_OFFSET + 3] = 1;
    MalSend(pcie, p, "an MWr whose Length is one DW less than its payload (Malformed)");
    readback();
    tag = NewTag();
    p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);      // TD 1, no digest
    p[TLP_TYPE_BYTE_OFFSET + 2] |= 0x80;
    MalSend(pcie, p, "an MRd with TD 1 and no digest (Malformed)");
    p = pcie->memWrite(a + 8, bad, 4, 0, FW_REQUESTER_ID, true);  // Fmt 010 Type 00011: undefined
    p[TLP_TYPE_BYTE_OFFSET] = 0x43;
    MalSend(pcie, p, "an MWr of undefined Fmt/Type 43h (Malformed)");
    readback();
    tag = NewTag();
    p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);      // Fmt 000 Type 11011: undefined
    p[TLP_TYPE_BYTE_OFFSET] = 0x1b;
    MalSend(pcie, p, "an MRd of undefined Fmt/Type 1Bh (Malformed)");

    // Full from here: PME_Turn_Off and error Messages are full only, and Linux
    // sends Configuration Requests on TC0 only.
    if (!FullOnly("PM and Error Messages on TC 1-7, a Configuration Read on TC 1"))
    {
        // PM and Error Messages on a TC other than 0 are Malformed; receivers
        // must check (2.2.8.2, 2.2.8.3). Such a PME_Turn_Off gets no PME_TO_Ack.
        p = pcie->message(MSG_PME_OFF, NULL, 0, 0, FW_REQUESTER_ID, 0, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | 0x10;
        MalSend(pcie, p, "a PME_Turn_Off on TC 1 (Malformed: PM Messages use TC0 only)");
        p = pcie->message(MSG_ERR_NONFATAL, NULL, 0, 0, FW_REQUESTER_ID, 0, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | 0x30;
        MalSend(pcie, p, "an ERR_NONFATAL on TC 3 (Malformed: Error Messages use TC0 only)");
        stim[S_MSG_TC] += 2;

        // Optional: a Configuration Read with Traffic Class 1
        FaultMark("a Configuration Read with TC 1 (Malformed by an optional check)");
        tag = NewTag();
        cpl_tag_seen = 0;
        p   = pcie->cfgRead(FW_EP | 0x00, 4, tag, FW_REQUESTER_ID, true);
        p[TLP_TYPE_BYTE_OFFSET + 1] = (p[TLP_TYPE_BYTE_OFFSET + 1] & 0x8f) | 0x10;
        CalcLcrc(p);
        pcie->sendPacket();
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (!(cpl_tag_seen & (1u << (tag & 0x1f))) && GetLinkTimeNs(rc_node) < t0 + 50000)
        {
            LinkIdle(10, rc_node);
        }
        VPrint("===> RC model: a Configuration Read with TC 1: %s\n", (cpl_tag_seen & (1u << (tag & 0x1f))) ? "completed" : "dropped");
        if (!(cpl_tag_seen & (1u << (tag & 0x1f))))
        {
            ChkMalformedDropped(tag);
        }
        stim[S_MAL_OPT]++;
    }

    Request(pcie, TL_CFGRD0, FW_EP | 0x00, 0, &v, 0, "a read after the Malformed TLPs");
    DevStatusCheck(pcie, dc);

    // The credits: UpdateFCs come at most 45 us apart (2.6.1.2). After 50 us
    // all are back as the endpoint counts them, and judging starts again.
    uint64_t t1 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t1 + 50000)
    {
        LinkIdle(100, rc_node);
    }
    ChkFcResync();
}

//-------------------------------------------------------------
// CplRx()
//
// The tester (not A7RC=1), for an endpoint with ep_dma.h's program. One that
// reads nothing within 20 us of the kick is left out. The RC answers its
// reads itself (CplRxIn()): CplDs of 64 bytes, UR, CA, a poisoned CplD, none.
// Then read 0's tag is answered once more: an Unexpected Completion.
// Parity Error Response is on. The endpoint writes back the data of each
// read that completed good. Then Status and Device Status are judged
// (TL.CPL-RX, CFG.ERR-STATUS).
//-------------------------------------------------------------

static void CplRx(pcieModelClass *pcie)
{
    const int      ds  = DevCtlDw(pcie);
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x46 | 0xf9000000);   // Parity Error Response, Bus Master; Status cleared
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }
    FaultMark("the RC answers the endpoint's reads: CplDs of 64 bytes, UR, CA, poisoned, none");
    cplrx_reads = 0;                            // fresh each run: Aer() runs it again
    cplrx_tag0  = -1;
    memset(cplrx_echo, 0, sizeof cplrx_echo);
    memset(cplrx_bad, 0, sizeof cplrx_bad);
    cplrx_pcie = pcie;
    cplrx_on   = true;
    pcie->configurePcie(CONFIG_DISABLE_MEM);
    uint32_t il = CfgSweepRd(pcie, 0x3c);
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_CPL_KICK);
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while ((cplrx_reads < EP_CPL_N || !cplrx_echo[0]) && GetLinkTimeNs(rc_node) < t0 + 100000 &&
           (cplrx_reads || GetLinkTimeNs(rc_node) < t0 + 20000))
    {
        LinkIdle(10, rc_node);
    }
    if (!cplrx_reads)
    {
        pcie->configurePcie(CONFIG_ENABLE_MEM);
        cplrx_on = false;
        VPrint("===> RC model: the endpoint read nothing on EP_CPL_KICK: its Completions not tried\n");
        CfgSweepWr(pcie, CFG_COMMAND, cmd | 0xf9000000);
        CfgSweepWr(pcie, 0x3c, il);
        return;
    }
    if (cplrx_tag0 >= 0)                        // an Unexpected Completion: read 0's tag, after its Completion
    {
        PktData_t d[4] = {0x55, 0xaa, 0x55, 0xaa};
        ChkFault(CHK_FAULT_CPL_UNEXP);
        pcie->partCompletionDelay(EP_CPL_BASE, d, CPL_SUCCESS, 0xf, 0x0, 1, 1, cplrx_tag0, FW_REQUESTER_ID, cplrx_rid0, false, false,
                                  false);
    }
    while (GetLinkTimeNs(rc_node) < t0 + 200000)   // past the endpoint model's Completion Timeout
    {
        LinkIdle(100, rc_node);
    }
    pcie->configurePcie(CONFIG_ENABLE_MEM);
    cplrx_on = false;
    VPrint("===> RC model: the endpoint's reads: %d of %d seen, write-backs %u %u %u %u %u\n", cplrx_reads, EP_CPL_N,
           cplrx_echo[0], cplrx_echo[1], cplrx_echo[2], cplrx_echo[3], cplrx_echo[4]);
    for (int k = 0; k < EP_CPL_N; k++)
    {
        if (k == 0 || cplrx_echo[k])
        {
            ChkCplEcho(k, !cplrx_bad[k], cplrx_echo[k]);
        }
    }
    CfgSweepRd(pcie, CFG_COMMAND);              // Status: the checker judges (TL.CPL-RX)
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0xf9000000);
    if (ds)
    {
        DevStatusCheck(pcie, ds);
    }
    CfgSweepWr(pcie, 0x3c, il);
    stim[S_CPL_RX]++;
}

//-------------------------------------------------------------
// CtoWindow()
//
// The endpoint's Completion Timeout (2.8, TL.CPL-TO).
// Setup: Device Status read and cleared, Non-Fatal Error Reporting Enable on
// (an ERR_NONFATAL times it), the RC's memory off.
// 'kick' starts the endpoint's reads, which the RC never answers (CtoIn()).
// Device Status is read every 5 us up to 60 us after the first drop, so an
// early timeout shows, then every 100 us. This runs until the timeout's first
// sign, at most 50 ms plus the report's slack.
// Returns the requests dropped; 0 if none within 20 us of the kick.
//-------------------------------------------------------------

#define CTO_WAIT_NS           50400000ull   // 50 ms (2.8), and the report's slack

template <typename K>
static unsigned CtoWindow(pcieModelClass *pcie, const K &kick, const char *what)
{
    const int ds = DevCtlDw(pcie);
    if (!ds)
    {
        return 0;
    }
    DevStatusCheck(pcie, ds);
    const uint32_t dc = CfgSweepRd(pcie, ds) & 0xffff;
    CfgSweepWr(pcie, ds, dc | 0x2);             // Non-Fatal Error Reporting Enable
    FaultMark(what);
    cto_dropped = cto_posted = 0;
    ChkCtoArm(true);
    pcie->configurePcie(CONFIG_DISABLE_MEM);
    cto_drop = true;
    kick();
    uint64_t t_kick = GetLinkTimeNs(rc_node), t0 = 0, next = 0;
    bool     seen   = false;
    for (;;)
    {
        LinkIdle(10, rc_node);
        uint64_t now = GetLinkTimeNs(rc_node);
        seen         = ChkCtoSeen(&t0);
        if (seen || (!t0 && now > t_kick + 20000) || (t0 && now > t0 + CTO_WAIT_NS))
        {
            break;
        }
        if (t0 && now >= next)
        {
            CfgSweepRd(pcie, ds);               // Device Status: the checker looks for Non-Fatal Error Detected
            next = now + ((now < t0 + 60000) ? 5000 : 100000);
        }
    }
    cto_drop = false;
    pcie->configurePcie(CONFIG_ENABLE_MEM);
    ChkCtoArm(false);
    VPrint("===> RC model: %s: %u request(s) never completed, %u posted write(s) not stored; its timeout %s\n", what,
           cto_dropped, cto_posted, seen ? "seen" : t0 ? "not seen" : "not tried: no request");
    DevStatusCheck(pcie, ds);
    CfgSweepWr(pcie, ds, dc);
    stim[S_CPL_TO] += cto_dropped;
    return cto_dropped;
}

//-------------------------------------------------------------
// CplTimeout()
//
// The tester (not A7RC=1), for an endpoint with ep_dma.h's program. One that
// reads nothing within 20 us of the kick is left out. The RC never answers
// its read on EP_CTO_KICK. Expected: its Completion Timeout alone, no other
// error (CtoWindow(), TL.CPL-TO). A read of BAR0 then shows the endpoint
// still answers.
//-------------------------------------------------------------

static void CplTimeout(pcieModelClass *pcie)
{
    const uint32_t il  = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
    unsigned n = CtoWindow(pcie, [&]() { CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_CTO_KICK); },
                           "the RC never answers the endpoint's read (EP_CTO_KICK): its Completion Timeout");
    CfgSweepWr(pcie, 0x3c, il);
    if (n && bar_size[0])
    {
        uint32_t v;
        Request(pcie, TL_MRD32, (uint32_t)bar_base[0], 0, &v, 0, "a read after the endpoint's Completion Timeout");
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
}

//-------------------------------------------------------------
// CplPass()
//
// The tester (not A7RC=1), for an endpoint with ep_dma.h's program. One that
// writes nothing within 20 us of the kick is left out (LitePCIe's DMA: see
// LitePcie()). On EP_PASS_KICK it writes EP_PASS_N blocks to the RC's memory.
// It counts each in BAR0 + EP_PASS_COUNT once its write is queued.
// The RC holds its UpdateFCs for 10 us, so the writes wait for credits, and
// reads the count all along. A read Completion must not pass the posted
// writes before it (2.4.1, Table 2-34 D2a). So every block a Completion counts
// is in the RC's memory when it arrives (TL.CPL-PASS). A driver's flush read
// relies on this.
//-------------------------------------------------------------

static PktData_t PassByte(const unsigned b, const unsigned i)
{
    return (PktData_t)((b * 29 + i * 13 + 7) & 0xff);
}

// The blocks 0 to n-1 in the RC's memory
static bool PassIn(pcieModelClass *pcie, const unsigned n)
{
    for (unsigned b = 0; b < n && b < EP_PASS_N; b++)
    {
        for (unsigned i = 0; i < EP_PASS_BYTES; i++)
        {
            if ((pcie->readRamByte(EP_PASS_BASE + b * EP_PASS_BYTES + i) & 0xff) != PassByte(b, i))
            {
                return false;
            }
        }
    }
    return true;
}

static void CplPass(pcieModelClass *pcie)
{
    if (EP_SCRATCH_BYTES < EP_PASS_COUNT + 4 || !bar_size[0])
    {
        return;
    }
    for (unsigned b = 0; b < EP_PASS_N; b++)
    {
        for (unsigned i = 0; i < EP_PASS_BYTES; i++)
        {
            pcie->writeRamByte(EP_PASS_BASE + b * EP_PASS_BYTES + i, ~PassByte(b, i) & 0xff);
        }
    }
    const uint32_t il   = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd  = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    const uint32_t cnt  = (uint32_t)bar_base[0] + EP_PASS_COUNT;
    const int      tick = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
    ChkVolatile(cnt, 4);                        // the endpoint's own count, not memory (TL.ORDER)
    PktData_t zero[4] = {0, 0, 0, 0};
    pcie->memWrite(cnt, zero, 4, 0, FW_REQUESTER_ID, SEND);
    unsigned reqs0, left;
    ChkEpDma(&reqs0, &left);
    FaultMark("the endpoint writes blocks, the RC reads their count all along: no Completion before its writes");
    HoldFc(10000 / tick, rc_node);
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_PASS_KICK);
    unsigned c = 0, reads = 0, bad = 0, mid = 0;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (c < EP_PASS_N && GetLinkTimeNs(rc_node) < t0 + 300000)
    {
        int tag = NewTag();
        pcie->memRead(cnt, 4, tag, FW_REQUESTER_ID, SEND);
        if (WaitForCpl(tag, 4, "the count of the endpoint's writes") != CPL_SUCCESS)
        {
            break;
        }
        c = ((unsigned)cpl_data[0] << 24) | ((unsigned)cpl_data[1] << 16) | ((unsigned)cpl_data[2] << 8) | cpl_data[3];
        bool ok = c <= EP_PASS_N && PassIn(pcie, c);
        reads++;
        mid += c > 0 && c < EP_PASS_N;          // blocks still on their way: the point
        if (!ok && bad++ < 4)
        {
            VPrint("===> RC model: a read Completion counts %u block(s) written, not all in memory\n", c);
        }
        char what[128];
        snprintf(what, sizeof what, "a read's Completion counts %u block(s) of the endpoint's writes, before they are all in memory", c);
        if (c)                                  // 0: nothing to judge yet
        {
            ChkCplPass(ok, what);
        }
        unsigned reqs;
        ChkEpDma(&reqs, &left);
        if (reqs == reqs0 && GetLinkTimeNs(rc_node) > t0 + 20000)
        {
            break;                              // it writes nothing on the kick
        }
        LinkIdle(Rand(40), rc_node);
    }
    CfgSweepWr(pcie, 0x3c, il);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    if (!reads || (c == 0 && GetLinkTimeNs(rc_node) > t0 + 20000))
    {
        VPrint("===> RC model: the endpoint wrote nothing on EP_PASS_KICK: its read ordering not tried\n");
        GoalSkip("cpl-pass", "the endpoint wrote nothing on EP_PASS_KICK");
        return;
    }
    VPrint("===> RC model: %u reads of the count behind the endpoint's writes, %u blocks, %u too early\n", reads, c, bad);
    Goal("cpl-pass", mid > 0, "%u of %u reads of the count came with blocks still to write", mid, reads);
    if (c != EP_PASS_N)
    {
        VPrint("**** ERROR: RC model: the endpoint's count stopped at %u of %u blocks\n", c, EP_PASS_N);
        errors++;
    }
    stim[S_CPL_PASS] += reads;
}

//-------------------------------------------------------------
// Mrrs()
//
// The tester (not A7RC=1): Device Control (7.8.4) written as a driver does.
//   - Enable Relaxed Ordering and Enable No Snoop written 1 and read back
//     (CFG.DEV-CTL: their default is 1, or hardwired 0).
//   - Max_Read_Request_Size 128, then 256 bytes, each with the endpoint's
//     reads. ep_dma.h's program on EP_MRRS_KICK reads EP_MRRS_BYTES from the
//     RC's memory and writes them back. One that reads nothing within 20 us
//     is left out. LitePCIe's DMA: its Reader, in LitePcie().
//     Every MRd must be at most the size set (TL.LENGTH), and the data must
//     come back.
// Then Device Control as before (MRRS 512 bytes, or make MRRS=N).
//-------------------------------------------------------------

#define MRRS_WAIT_NS          200000

static PktData_t MrrsByte(const unsigned f, const unsigned i)
{
    return (PktData_t)((f * 101 + i * 7 + 3) & 0xff);
}

static void Mrrs(pcieModelClass *pcie)
{
    const int ds = DevCtlDw(pcie);
    if (!ds)
    {
        return;
    }
    const uint32_t dc = CfgSweepRd(pcie, ds) & 0xffff;
    CfgSweepWr(pcie, ds, dc | 0x0810);          // Enable Relaxed Ordering, Enable No Snoop
    CfgSweepRd(pcie, ds);                       // CFG.DEV-CTL: 1, or 0 if it read 0 at reset
    CfgSweepWr(pcie, ds, dc);
#ifndef EP_LITEPCIE_CSR
    const uint32_t il  = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);
    for (unsigned f = 0; f < 2; f++)
    {
        unsigned mrrs = 128u << f;
        for (unsigned i = 0; i < EP_MRRS_BYTES; i++)
        {
            pcie->writeRamByte(EP_MRRS_BASE + i, MrrsByte(f, i));
            pcie->writeRamByte(EP_MRRS_ECHO + i, ~MrrsByte(f, i) & 0xff);
        }
        CfgSweepWr(pcie, ds, (dc & ~0x7000u) | (f << 12));
        char what[96];
        snprintf(what, sizeof what, "Max_Read_Request_Size %u bytes: the endpoint reads %u bytes", mrrs, EP_MRRS_BYTES);
        FaultMark(what);
        unsigned reqs0, reqs, left;
        ChkEpDma(&reqs0, &left);
        CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_MRRS_KICK);
        uint64_t t0   = GetLinkTimeNs(rc_node);
        bool     back = false;
        while (!back && GetLinkTimeNs(rc_node) < t0 + MRRS_WAIT_NS)
        {
            LinkIdle(100, rc_node);
            ChkEpDma(&reqs, &left);
            if (reqs == reqs0 && GetLinkTimeNs(rc_node) > t0 + 20000)
            {
                break;
            }
            back = true;
            for (unsigned i = 0; back && i < EP_MRRS_BYTES; i++)
            {
                back = (pcie->readRamByte(EP_MRRS_ECHO + i) & 0xff) == MrrsByte(f, i);
            }
        }
        CfgSweepWr(pcie, 0x3c, il);
        if (reqs == reqs0)
        {
            VPrint("===> RC model: the endpoint read nothing on EP_MRRS_KICK: Max_Read_Request_Size not tried\n");
            break;
        }
        if (!back)
        {
            VPrint("**** ERROR: RC model: %s: the data not written back within %u us\n", what, MRRS_WAIT_NS / 1000);
            errors++;
        }
        stim[S_MRRS]++;
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
#endif
    CfgSweepWr(pcie, ds, dc);                   // Max_Read_Request_Size as before: 512 bytes, or make MRRS=N
}

//-------------------------------------------------------------
// ByteEnables()
//
// The tester (not A7RC=1): the endpoint as Completer of Byte Enables that a
// CPU's loads and stores never make (2.2.5). 16 bytes into each BAR, within
// EP_SCRATCH_BYTES:
//   - a zero-length write (1 DW, Byte Enables 0000b) changes nothing
//   - a zero-length read (a flush) gets one DW, Byte Count 1 (2.3.1.1)
//   - 1-DW writes with Byte Enables 0101b, 1010b, 1001b
//   - 2-DW writes in one QW, First/Last 0110b/0110b and 0101b/1010b
//   - reads with 1010b and 0110b/0110b, their enabled bytes checked
// Then the 16 bytes are read back, each as the enabled bytes left it
// (TL.BE-RX). The checker's TL.CPL-FIELDS and TL.ORDER judge every
// Completion too.
//-------------------------------------------------------------

#define BE_OFF                0x10          // QW aligned, the bytes BE_OFF to BE_OFF + 15

static void ByteEnables(pcieModelClass *pcie)
{
    if (EP_SCRATCH_BYTES < BE_OFF + 16)
    {
        return;
    }
    char msg[160];
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        if (bar_size[b] < BE_OFF + 16)
        {
            continue;
        }
        const uint64_t a = bar_base[b] + BE_OFF;
        uint8_t        exp[16];
        PktData_t      buf[16];
        // One write of 1 DW (or of 2 in one QW) with these Byte Enables
        auto wr = [&](const uint32_t off, const unsigned dws, const uint32_t fbe, const uint32_t lbe, const uint8_t seed)
        {
            for (unsigned i = 0; i < 4 * dws; i++)
            {
                buf[i]    = (PktData_t)((seed + 37 * i) & 0xff);
                uint32_t be = (i < 4) ? fbe : lbe;
                if ((be >> (i & 3)) & 1)
                {
                    exp[off + i] = buf[i];
                }
            }
            PktData_t *p = pcie->memWrite(a + off, buf, 4 * dws, 0, FW_REQUESTER_ID, true);
            p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)((lbe << 4) | fbe);
            CalcLcrc(p);
            pcie->sendPacket();
        };
        // ... and a read, its enabled bytes checked (a zero-length one: its DW only)
        auto rd = [&](const uint32_t off, const unsigned dws, const uint32_t fbe, const uint32_t lbe, const char *what)
        {
            int        tag = NewTag();
            PktData_t *p   = pcie->memRead(a + off, 4 * dws, tag, FW_REQUESTER_ID, true);
            p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)((lbe << 4) | fbe);
            CalcLcrc(p);
            pcie->sendPacket();
            int  st  = WaitForCpl(tag, 4 * dws, what);
            int  bad = -1;
            for (unsigned i = 0; st == CPL_SUCCESS && bad < 0 && i < 4 * dws; i++)
            {
                uint32_t be = (i < 4) ? fbe : lbe;
                bad = (((be >> (i & 3)) & 1) && cpl_data[i] != exp[off + i]) ? (int)i : -1;
            }
            snprintf(msg, sizeof(msg), "BAR%d + 0x%x: %s: status %d, %d bytes; byte %d 0x%02x, 0x%02x expected", b, BE_OFF + off,
                     what, st, cpl_bytes, bad, bad >= 0 ? cpl_data[bad] : 0, bad >= 0 ? exp[off + bad] : 0);
            ChkBeRx(st == CPL_SUCCESS && cpl_bytes == (int)(4 * dws) && bad < 0, msg);
        };

        // the bytes known first
        for (int i = 0; i < 16; i++)
        {
            exp[i] = buf[i] = (PktData_t)(0x5a + 16 * b + i);
        }
        for (unsigned off = 0; off < 16; off += 4 * ((EP_MAX_DW < 4) ? 1 : 4))
        {
            pcie->memWrite(a + off, &buf[off], (EP_MAX_DW < 4) ? 4 : 16, 0, FW_REQUESTER_ID, SEND);
        }
        FaultMark("zero-length and non-contiguous Byte Enables (2.2.5)");
        wr(0, 1, 0x0, 0x0, 0xf0);               // zero-length: nothing written
        rd(4, 1, 0x0, 0x0, "a zero-length read");
        stim[S_ZERO_LEN] += 2;
        wr(0, 1, 0x5, 0x0, 0x11);
        wr(4, 1, 0xa, 0x0, 0x22);
        wr(8, 1, 0x9, 0x0, 0x33);
        rd(4, 1, 0xa, 0x0, "a 1-DW read, Byte Enables 1010b");
        stim[S_BE_NC] += 4;
        if (EP_MAX_DW >= 2)
        {
            wr(0, 2, 0x6, 0x6, 0x44);
            wr(8, 2, 0x5, 0xa, 0x55);
            rd(0, 2, 0x6, 0x6, "a 2-DW read in one QW, Byte Enables 0110b/0110b");
            stim[S_BE_NC] += 3;
        }
        // All 16 read back, as the enabled bytes left them
        for (unsigned off = 0; off < 16; off += 4)
        {
            rd(off, 1, 0xf, 0x0, "a DW read back");
        }
    }
}

//-------------------------------------------------------------
// Headers()
//
// make HDR=N (A7RC_HDR; default 0, off; CASE=headers alone: 200). N rounds
// of a write, then a read, each with its own random header fields:
//   - Requester ID: bus 1-255, bus bit 6 set in every other request
//   - Tag 0-255, any Byte Enables (1 DW, or 2 DW in one QW)
// So DW1 differs from DW0 bit by bit. A header reader that takes one DW for
// the other then decides wrong. Fmt[1] sits where DW1 has Requester ID bit
// 14 (bus bit 6), EP where it has Tag bit 6. The firmware's 0x10EE and
// 5-bit tags leave both 0. Each BAR in turn; 4-DW headers to a BAR above
// 4 GB (make BAR_HI=1). Checked: each Completion carries its read's
// Requester ID and Tag, the enabled bytes read as written, a write gets no
// Completion. The checker's TL.CPL-MATCH judges the Completions too.
//-------------------------------------------------------------

#define HDR_ROUNDS            200           // CASE=headers without HDR=N
#define HDR_SPAN              32            // the bytes of each BAR used

static int hdr_rounds = 0;                  // make HDR=N

static void Headers(pcieModelClass *pcie, const int rounds)
{
    const uint32_t span = (EP_SCRATCH_BYTES < HDR_SPAN) ? EP_SCRATCH_BYTES : HDR_SPAN;
    int            bars[FW_NUM_BARS], nb = 0;
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        if (bar_size[b] >= span)
        {
            bars[nb++] = b;
        }
    }
    if (rounds <= 0 || nb == 0)
    {
        return;
    }
    char      msg[160];
    uint8_t   exp[FW_NUM_BARS][HDR_SPAN];
    PktData_t buf[8];
    unsigned  bad = 0, n_rd = 0, n_wr = 0, n_4dw = 0;
    // A Requester ID: a bus other than 0, its bit 6 as asked; any device and function
    auto rid = [&](const bool bit6) -> uint32_t
    {
        uint32_t bus = (1 + Rand(255)) & ~0x40u;
        bus          = bit6 ? (bus | 0x40) : (bus ? bus : 0x80);
        return (bus << 8) | Rand(256);
    };
    // One write of 1 DW (or 2 in one QW), with these Byte Enables, Requester ID and Tag
    auto wr = [&](const int b, const uint32_t off, const unsigned dws, const uint32_t fbe, const uint32_t lbe,
                  const uint32_t r, const uint32_t tag)
    {
        for (unsigned i = 0; i < 4 * dws; i++)
        {
            buf[i]      = (PktData_t)Rand(256);
            uint32_t be = (i < 4) ? fbe : lbe;
            if ((be >> (i & 3)) & 1)
            {
                exp[b][off + i] = buf[i];
            }
        }
        PktData_t *p = pcie->memWrite(bar_base[b] + off, buf, 4 * dws, tag, r, true);
        p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)((lbe << 4) | fbe);
        CalcLcrc(p);
        pcie->sendPacket();
        n_wr++;
    };
    // ... and a read: its Completion's Requester ID, Tag and enabled bytes checked
    auto rd = [&](const int b, const uint32_t off, const unsigned dws, const uint32_t fbe, const uint32_t lbe,
                  const uint32_t r, const uint32_t tag)
    {
        cpl_want_rid = (int)r;
        PktData_t *p = pcie->memRead(bar_base[b] + off, 4 * dws, tag, r, true);
        p[TLP_TYPE_BYTE_OFFSET + 7] = (PktData_t)((lbe << 4) | fbe);
        CalcLcrc(p);
        pcie->sendPacket();
        snprintf(msg, sizeof(msg), "headers: BAR%d + 0x%x, %u DW, Byte Enables %x/%x, Requester ID 0x%04x, tag %u", b, off, dws,
                 lbe, fbe, r, tag);
        int st  = WaitForCpl((int)tag, 4 * dws, msg);
        int bye = -1;
        for (unsigned i = 0; st == CPL_SUCCESS && bye < 0 && i < 4 * dws; i++)
        {
            uint32_t be = (i < 4) ? fbe : lbe;
            bye         = (((be >> (i & 3)) & 1) && cpl_data[i] != exp[b][off + i]) ? (int)i : -1;
        }
        if (st != CPL_SUCCESS || bye >= 0)
        {
            VPrint("**** ERROR: RC model: %s: status %d, byte %d 0x%02x, 0x%02x expected\n", msg, st, bye,
                   bye >= 0 ? cpl_data[bye] : 0, bye >= 0 ? exp[b][off + bye] : 0);
        }
        bad += (st != CPL_SUCCESS || bye >= 0 || cpl_count != cpl_mark + 1 || cpl_tag != (int)tag || cpl_rid != (int)r);
        cpl_want_rid = FW_REQUESTER_ID;
        n_rd++;
        n_4dw += (bar_base[b] >> 32) ? 1 : 0;
    };

    FaultMark("random Requester IDs, Tags and Byte Enables: DW0 told from DW1");
    // Each BAR's bytes known first, then N rounds, then all read back
    for (int k = 0; k < nb; k++)
    {
        for (uint32_t off = 0; off < span; off += 4)
        {
            wr(bars[k], off, 1, 0xf, 0x0, rid(off & 4), Rand(256));
        }
    }
    for (int i = 0; i < rounds; i++)
    {
        const int      b   = bars[i % nb];
        const unsigned dws = (EP_MAX_DW >= 2 && Rand(2)) ? 2 : 1;
        const uint32_t off = (4 * Rand(span / 4)) & ((dws == 2) ? ~7u : ~0u);
        cpl_mark           = cpl_count;         // a Completion for the write: two before the read's
        wr(b, off, dws, 1 + Rand(15), (dws == 2) ? 1 + Rand(15) : 0, rid(i & 1), Rand(256));
        rd(b, off, dws, 1 + Rand(15), (dws == 2) ? 1 + Rand(15) : 0, rid(!(i & 1)), Rand(256));
    }
    for (int k = 0; k < nb; k++)
    {
        for (uint32_t off = 0; off < span; off += 4)
        {
            cpl_mark = cpl_count;
            rd(bars[k], off, 1, 0xf, 0x0, rid(off & 4), Rand(256));
        }
    }
    stim[S_HDR_WR] += n_wr;
    stim[S_HDR_RD] += n_rd;
    VPrint("===> RC model: headers: %u writes, %u reads (%u with 4-DW headers), %d BAR(s), %u wrong\n", n_wr, n_rd, n_4dw, nb,
           bad);
    errors += bad;
}
static void HeadersCase(pcieModelClass *pcie) { Headers(pcie, hdr_rounds ? hdr_rounds : HDR_ROUNDS); }

//-------------------------------------------------------------
// Overflow()
//
// The tester's last stage (not A7RC=1): posted writes past the endpoint's
// posted header credits, back to back, with the RC's credit check off.
// Then each is read back. Skipped with infinite posted header credits.
// One lost is a Receiver Overflow (2.6.1.2), Fatal: Device Status and
// ERR_FATAL (CFG.ERR-STATUS, TL.ERR-MSG). The check is optional; an endpoint
// without it builds with A7RC_NO_OVERFLOW_CHECK. An endpoint that drains
// fast enough loses none and owes nothing. The credits are not judged after
// this (FC.RETURN): the spec leaves them undefined past an overflow.
//-------------------------------------------------------------

static void Overflow(pcieModelClass *pcie)
{
    // Full only: an optional check (2.6.1.2), and a Root Port keeps to the credits
    if (FullOnly("Overflow() (posted writes past the credits)"))
    {
        return;
    }
    unsigned hdr, data;
    if (!ChkEpPostCredits(&hdr, &data) || hdr == 0 || bar_size[0] < 4)
    {
        return;
    }
    const uint32_t span = (bar_size[0] < 4096) ? bar_size[0] : 4096;
    const uint32_t n    = (2 * hdr + 16 < span / 4) ? 2 * hdr + 16 : span / 4;   // each DW written once
    FaultMark("the RC sends posted writes past the endpoint's credits");
    ChkFault(CHK_FAULT_OVERFLOW);
    SetTxFcIgnore(true, rc_node);               // the RC's credit check off, its own flow control on
    for (uint32_t i = 0; i < n; i++)
    {
        uint32_t  v      = 0x0f1f0000 | i;
        PktData_t buf[4] = {(PktData_t)(v >> 24), (PktData_t)((v >> 16) & 0xff), (PktData_t)((v >> 8) & 0xff),
                            (PktData_t)(v & 0xff)};
        pcie->memWrite(bar_base[0] + 4 * i, buf, 4, 0, FW_REQUESTER_ID, SEND);
    }
    SetTxFcIgnore(false, rc_node);
    LinkIdle(4 * RplSym(), rc_node);
    unsigned lost = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        int tag = NewTag();
        pcie->memRead(bar_base[0] + 4 * i, 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 4, "a read after the overflow");
        lost += cpl_tag_data[tag] != (0x0f1f0000 | i);
    }
    VPrint("===> RC model: %u of %u writes past the credits lost (Receiver Overflow)\n", lost, n);
#ifndef A7RC_NO_OVERFLOW_CHECK                   // an endpoint without the optional check (2.6.1.2) owes nothing
    ChkOverflow(lost);
#else
    ChkOverflow(0);
#endif
    int dc = DevCtlDw(pcie);
    if (dc)
    {
        DevStatusCheck(pcie, dc);
    }
    stim[S_OVERFLOW] += lost;
}

//-------------------------------------------------------------
// Dma()
//
// The tester (not A7RC=1): the endpoint's own requests. The RC writes
// EP_DMA_KICK to Interrupt Line, and the endpoint program (ep_dma.h) writes a
// block to the RC's memory and reads it back. The RC holds its UpdateFCs
// until the endpoint runs out of posted credits and must wait (PostHold).
// Rules: TL.REQ-*, FC.EP-CREDITS.
//-------------------------------------------------------------

static void Dma(pcieModelClass *pcie)
{
    uint32_t il = CfgSweepRd(pcie, 0x3c);
    PostHold hold;
    FaultMark("the RC holds its UpdateFCs; the endpoint's DMA");
    hold.Start();
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_DMA_KICK);

    unsigned reqs = 0, left = 1;
    uint64_t t0   = GetLinkTimeNs(rc_node);
    while ((reqs < 2 * EP_DMA_N || left) && GetLinkTimeNs(rc_node) < t0 + 300000)
    {
        LinkIdle(100, rc_node);
        ChkEpDma(&reqs, &left);
        hold.Poll();
    }
    stim[S_EP_REQ] += reqs;
    if (reqs < 2 * EP_DMA_N || left)
    {
        VPrint("**** ERROR: RC model: the endpoint's DMA: %u request(s) seen, %u not completed\n", reqs, left);
        errors++;
    }
    hold.Judge("dma", "the endpoint's DMA, UpdateFCs held");
}

//-------------------------------------------------------------
// Msi()
//
// The tester (not A7RC=1): the endpoint's MSI (6.1.4). The RC programs the
// MSI Capability (Message Address and Data, MSI Enable) and rings the
// doorbell (ep_msi.h). The endpoint writes a marker to the RC's memory, then
// sends its MSI.
//   1. One ring; the RC waits for its MSI.
//   2. MSI_BURST rings back to back, its UpdateFCs held from before the first
//      until the endpoint runs out (PostHold).
//      Two posted TLPs each are more than the RC's posted header credits
//      (A7RC_P_HDR_CR). So markers wait in the endpoint for credits, and each
//      MSI must stay behind its marker (2.4.1).
//   3. A 64-bit Message Address, if the capability has one (TL.MSI-64).
//   4. MSI Enable off, one more ring: no MSI may follow.
// Rules: TL.MSI, CFG.MSI-CAP, TL.REQ-BME. An endpoint without the doorbell
// builds with -DA7RC_NO_MSI.
//-------------------------------------------------------------

#define MSI_BURST             20
#define MSI_ADDR64            0xffffffffcull   // a Message Address above 4 GB (TL.MSI-64)
#define MSI_WAIT_NS           300000
#define MSI_MARK(_i)          (0x4d530000u | (_i))

// Rings doorbell slot 'slot' with 'mark', the marker the endpoint writes back
static void MsiRing(pcieModelClass *pcie, const uint32_t bar0, const unsigned slot, const uint32_t mark)
{
    PktData_t buf[4] = {(PktData_t)(mark >> 24), (PktData_t)((mark >> 16) & 0xff), (PktData_t)((mark >> 8) & 0xff),
                        (PktData_t)(mark & 0xff)};    // big-endian
    pcie->memWrite(bar0 + EP_MSI_DOORBELL + 4 * (slot % EP_MSI_SLOTS), buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
    stim[S_MSI]++;
}

static void Msi(pcieModelClass *pcie)
{
    // The MSI Capability
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, ctl = 0;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        ctl = CfgSweepRd(pcie, ptr);
        if ((ctl & 0xff) == 0x05)
        {
            break;
        }
        ptr = (ctl >> 8) & 0xfc;
    }
    if (ptr < 0x40 || (ctl & 0xff) != 0x05)
    {
        VPrint("**** ERROR: RC model: no MSI Capability (build with -DA7RC_NO_MSI for an endpoint without MSI)\n");
        errors++;
        return;
    }
    bool     b64  = (ctl >> 23) & 1;
    uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    uint32_t cmd  = CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepWr(pcie, CFG_COMMAND, (cmd & 0xffff) | 0x6);   // Memory Space and Bus Master Enable
    CfgSweepWr(pcie, ptr + 4, EP_MSI_ADDR);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, 0);
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (ctl & ~0x00700000u) | 0x00010000);   // MSI Enable, one vector

    ChkMsiExpect(EP_MSI_MARKER);
    bool     ok = true;
    PostHold hold;
    for (unsigned round = 0; round < 2; round++)
    {
        unsigned n    = round ? MSI_BURST : 1;
        unsigned seen = ChkMsiSeen();
        // The hold starts before the rings: the endpoint's first markers
        // already count. A ring stuck behind the starved endpoint waits at
        // most until the hold ends.
        if (round)
        {
            FaultMark("the RC holds its UpdateFCs; MSI doorbells back to back");
            hold.Start();
        }
        for (unsigned i = 0; i < n; i++)
        {
            MsiRing(pcie, bar0, i, MSI_MARK(round * 0x100 + i));
        }
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (ChkMsiSeen() < seen + n && GetLinkTimeNs(rc_node) < t0 + MSI_WAIT_NS)
        {
            LinkIdle(100, rc_node);
            hold.Poll();
        }
        LinkIdle(1000, rc_node);                   // an MSI too many would come now
        if (ChkMsiSeen() != seen + n)
        {
            VPrint("**** ERROR: RC model: %u doorbell(s), %u MSI(s) within %u us\n", n, ChkMsiSeen() - seen,
                   MSI_WAIT_NS / 1000);
            errors++;
            ok = false;
            break;
        }
        if (round)
        {
            hold.Judge("msi", "MSI doorbells back to back");
        }
    }

    // A Message Address above 4 GB (6.1.4, TL.MSI-64): one ring, its MSI to
    // the whole address in a 4-DW header. Then FEE00000h again. Skipped once
    // an MSI is already missing.
    if (b64 && ok)
    {
        CfgSweepWr(pcie, ptr + 4, (uint32_t)MSI_ADDR64);
        CfgSweepWr(pcie, ptr + 8, (uint32_t)(MSI_ADDR64 >> 32));
        unsigned seen = ChkMsiSeen();
        MsiRing(pcie, bar0, 0, MSI_MARK(0x300));
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (ChkMsiSeen() == seen && GetLinkTimeNs(rc_node) < t0 + MSI_WAIT_NS)
        {
            LinkIdle(100, rc_node);
        }
        ChkMsi64(ChkMsiSeen() != seen, MSI_ADDR64);
        CfgSweepWr(pcie, ptr + 4, EP_MSI_ADDR);
        CfgSweepWr(pcie, ptr + 8, 0);
        stim[S_MSI_64]++;
    }

    // MSI Enable off: the doorbell sends nothing. TL.MSI allows no write to
    // the Message Address with MSI Enable 0.
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
    unsigned seen = ChkMsiSeen();
    MsiRing(pcie, bar0, 0, MSI_MARK(0x200));
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + 20000)
    {
        LinkIdle(100, rc_node);
    }
    if (ChkMsiSeen() != seen)
    {
        VPrint("**** ERROR: RC model: an MSI after MSI Enable was cleared\n");
        errors++;
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd & 0xffff);
}

//-------------------------------------------------------------
// RetrainNow() / RetrainGen2()
//
// RetrainNow(): one Recovery the RC directs (4.2.6.5), whatever is in flight.
// To Gen 'gen', or without a speed change (0); counted in stim[kind].
// RetrainGen2(): back to Gen2, when both sides advertised it ('g2', BothGen2()).
//-------------------------------------------------------------

static bool BothGen2(pcieModelClass *pcie)
{
    return (GetLtssmRates(rc_node) & pcie->getTS(0).datarate & TS_DATA_RATE_GEN2) == TS_DATA_RATE_GEN2;
}

static void RetrainNow(const int gen, const int kind)
{
    if (gen)
    {
        ChangeLinkSpeed(gen, rc_node);
    }
    else
    {
        RetrainLink(rc_node);
    }
    LinkIdle(1, rc_node);                       // the Recovery
    stim[kind]++;
    if (gen && GetLinkSpeed(rc_node) != gen)
    {
        VPrint("**** ERROR: RC model: the link at Gen%d after the change to Gen%d\n", GetLinkSpeed(rc_node), gen);
        errors++;
    }
}

static void RetrainGen2(const bool g2)
{
    if (g2 && GetLinkSpeed(rc_node) != 2)
    {
        ChangeLinkSpeed(2, rc_node);
        LinkIdle(1, rc_node);
        if (GetLinkSpeed(rc_node) != 2)
        {
            VPrint("**** ERROR: RC model: the link at Gen%d after the change back to Gen2\n", GetLinkSpeed(rc_node));
            errors++;
        }
    }
}

#ifdef EP_LITEPCIE_CSR
//-------------------------------------------------------------
// LitePcie()
//
// The tester (not A7RC=1), for an endpoint with LitePCIe's DMA
// (EP_LITEPCIE_CSR in its usercode, litepcie_host.h): what LitePCIe's Linux
// driver and litepcie_util dma_test do, on the RC's memory.
//   - Probe: ctrl reset, the identifier, scratch; the PHY registers against
//     the Command register, MSI Enable and Device Control.
//   - Prog mode, Writer IRQs only: lp_bufs buffers through Reader, loopback
//     and Writer, an IRQ every lp_per_irq (MSI_EVERY). At its n-th MSI the first
//     n * lp_per_irq RX buffers must be in memory (2.4.1: the MSI after the
//     data). After each loop status read, every buffer it counts must be
//     there too (a Completion does not pass the posted writes before it).
//   - Loop mode, both IRQs, as dma_test: the driver's start, its interrupt
//     handler (vector, loop status, clear), LP_LOOPS passes, its stop. Each
//     RX buffer is checked at its Writer IRQ. Each TX slot is refilled with
//     new data once the Reader's loop status counts it read.
//   - Loop mode again, the RC retraining the link RETRAIN_DMA_COUNT times at
//     random moments (LpLoop()), with the endpoint's MemWr and MRd and the
//     RC's CplDs in flight.
//   - Max_Read_Request_Size 128 and 256 bytes; with make CPL_TO=1 also a
//     Completion Timeout (LpCplTimeout()).
//   - The data: one 32-bit counter through all buffers, wrapping in Loop mode.
//   - Buffers: the Reader's at A7RC_LP_BASE (default 0x01000000), the
//     Writer's 16 MB on. They may lie at or above 4 GB, as on a host with RAM
//     there, for an endpoint with 64-bit DMA addresses (LitePCIe's
//     DMA_ADDR_WIDTH 64). Then each descriptor's address [63:32] goes with its
//     table_we write, as the driver writes it. The MSI then goes above 4 GB
//     too (LP_MSI_ADDR64).
//-------------------------------------------------------------

#include "litepcie_host.h"

#define LP_RING_BYTES         65536         // a table's buffers, at least (dma_test: 2 MB)
#define LP_BUFS_MAX           256           // descriptors a table, at most (dma_test: 256)
#define LP_LOOPS              3             // Loop mode passes, each way
#define LP_BASE               0x01000000ull // the RC's memory: the Reader's buffers (A7RC_LP_BASE)
#define LP_RX_OFFSET          0x01000000ull // ... the Writer's, from there
#define LP_MSI_ADDR64         0xffffffffcull  // the MSI's Message Address with buffers above 4 GB
#define LP_POISON             0xdeadbeefu
#define LP_WAIT_NS            1000000
#define LP_HOLDS              8             // Prog mode: UpdateFCs held this often (PostHold) ...
#define LP_HOLD_GAP_NS        2000          // ... this long apart

static uint32_t lp_csr   = 0;               // BAR0 + EP_LITEPCIE_CSR
static unsigned lp_bytes = 512;             // a buffer, A7RC_LP_BYTES (dma_test: 8192)
static unsigned lp_bufs    = 8;             // descriptors a table (dma_test: 256)
static unsigned lp_per_irq = 2;             // an IRQ every lp_per_irq buffers, MSI_EVERY (dma_test: 32, 8 a table)
static uint64_t lp_tx_base = LP_BASE;       // the Reader's buffers, A7RC_LP_BASE
static uint64_t lp_rx_base = LP_BASE + LP_RX_OFFSET;   // the Writer's

// The interrupt rate, the driver's choice, not the host's: an IRQ every N
// buffers each way, MSI_EVERY (A7RC_MSI_EVERY), 1 to LP_BUFS_MAX / 2.
// Default 32, as LitePCIe's driver; 64 under RC_HOST=max_perf, any profile
// with any N
static unsigned LpMsiEvery(void)
{
    const char *host_env = getenv("A7RC_HOST");
    unsigned    n        = (host_env && !strcmp(host_env, "max_perf")) ? 64 : 32;
    const char *env      = getenv("A7RC_MSI_EVERY");
    if (env && *env)
    {
        unsigned v = (unsigned)strtoul(env, NULL, 10);
        if (v < 1 || v > LP_BUFS_MAX / 2)
        {
            VPrint("**** ERROR: RC model: A7RC_MSI_EVERY %s: 1 to %u; %u taken\n", env, LP_BUFS_MAX / 2, n);
            errors++;
        }
        else
        {
            n = v;
        }
    }
    return n;
}

static uint32_t LpRd(pcieModelClass *pcie, const uint32_t off)
{
    uint32_t v = 0;
    Request(pcie, TL_MRD32, lp_csr + off, 0, &v, 0, "LitePCIe register read");
    return __builtin_bswap32(v);            // readl(): little-endian
}

static void LpWr(pcieModelClass *pcie, const uint32_t off, const uint32_t v)
{
    PktData_t buf[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff),
                        (PktData_t)(v >> 24)};                       // writel(): little-endian
    pcie->memWrite(lp_csr + off, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
}

// The data: one 32-bit counter through every buffer of the stage, Prog mode's
// buffers 0 to lp_bufs - 1, then Loop mode's. Its start makes it wrap in the
// middle of Loop mode. A wrong word tells where it came from.
static uint32_t lp_seq0 = 0;

static uint32_t LpPattern(const unsigned n, const unsigned w)    // buffer n, word w
{
    return lp_seq0 + n * (lp_bytes / 4) + w;
}

// Buffer n into its TX slot
static void LpPut(pcieModelClass *pcie, const unsigned n)
{
    for (unsigned w = 0; w < lp_bytes / 4; w++)
    {
        pcie->writeRamWord(lp_tx_base + n % lp_bufs * lp_bytes + 4 * w, LpPattern(n, w), 1);
    }
}

// Buffers first.. into the TX slots, the RX slots poisoned
static void LpFill(pcieModelClass *pcie, const unsigned first)
{
    for (unsigned b = 0; b < lp_bufs; b++)
    {
        LpPut(pcie, first + b);
        for (unsigned w = 0; w < lp_bytes / 4; w++)
        {
            pcie->writeRamWord(lp_rx_base + b * lp_bytes + 4 * w, LP_POISON, 1);
        }
    }
}

// Buffers first.., in a row, in the RX slots
static unsigned LpRxDone(pcieModelClass *pcie, const unsigned first)
{
    unsigned b = 0;
    for (; b < lp_bufs; b++)
    {
        for (unsigned w = 0; w < lp_bytes / 4; w++)
        {
            if (pcie->readRamWord(lp_rx_base + b * lp_bytes + 4 * w, 1) != LpPattern(first + b, w))
            {
                return b;
            }
        }
    }
    return b;
}

// Checks every word of buffer n in its RX slot. The first wrong ones are
// printed with the buffer and word their value belongs to. False if any is wrong.
static bool LpCheck(pcieModelClass *pcie, const unsigned n)
{
    const unsigned words = lp_bytes / 4;
    unsigned       bad   = 0;
    for (unsigned w = 0; w < words; w++)
    {
        uint32_t got = pcie->readRamWord(lp_rx_base + n % lp_bufs * lp_bytes + 4 * w, 1);
        if (got != LpPattern(n, w) && bad++ < 4)
        {
            uint32_t at = got - lp_seq0;
            if (got == LP_POISON)
            {
                VPrint("**** ERROR: RC model: LitePCIe buffer %u word %u: never written\n", n, w);
            }
            else if (at < (lp_bufs + LP_LOOPS * lp_bufs) * words)
            {
                VPrint("**** ERROR: RC model: LitePCIe buffer %u word %u: 0x%08x, buffer %u word %u's\n", n, w, got,
                       at / words, at % words);
            }
            else
            {
                VPrint("**** ERROR: RC model: LitePCIe buffer %u word %u: 0x%08x, 0x%08x expected\n", n, w, got,
                       LpPattern(n, w));
            }
        }
    }
    if (bad)
    {
        VPrint("**** ERROR: RC model: LitePCIe buffer %u: %u of %u words wrong\n", n, bad, words);
        errors++;
    }
    return bad == 0;
}

// The driver's start of one engine (4.2 of the port spec): disable, table
// reset, Prog mode, the descriptors, Loop mode if 'loop', enable.
static void LpStart(pcieModelClass *pcie, const uint32_t eng, const uint64_t base, const bool loop, const bool irqs,
                    const unsigned bufs = 0)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_ENABLE, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, 0);
    for (unsigned i = 0; i < (bufs ? bufs : lp_bufs); i++)
    {
        bool     irq = irqs && (i % lp_per_irq) == lp_per_irq - 1;
        uint64_t a   = base + (uint64_t)i * lp_bytes;
        LpWr(pcie, b + LP_DMA_TABLE_VALUE_HI, LP_DMA_LAST_DISABLE | (irq ? 0 : LP_DMA_IRQ_DISABLE) | lp_bytes);
        LpWr(pcie, b + LP_DMA_TABLE_VALUE_LO, (uint32_t)a);
        LpWr(pcie, b + LP_DMA_TABLE_WE, (uint32_t)(a >> 32));   // the push; address [63:32], as the driver
    }
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, loop ? 1 : 0);
    LpWr(pcie, b + LP_DMA_ENABLE, 1);
}

// The driver's stop (4.4)
static void LpStop(pcieModelClass *pcie, const uint32_t eng)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
    LinkIdle(1000, rc_node);
    LpWr(pcie, b + LP_DMA_ENABLE, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
}

// Buffers done, from a loop status.
// Loop mode: count * table + index + 1, as the driver counts (the first one
// retired gives 0, 0). Prog mode: the index counts every one retired.
static unsigned LpCount(const uint32_t ls)
{
    return (ls >> 16) * lp_bufs + (ls & 0xffff) + 1;
}

static unsigned LpProgCount(const uint32_t ls)
{
    return (ls >> 16) * 0x10000u + (ls & 0xffff);
}

#define RETRAIN_DMA_COUNT     6             // Recoveries in the second Loop mode pass

static unsigned LpLoop(pcieModelClass *pcie, const uint64_t lp_wait, const int retrains);

// A7RC_CPL_TO=1 (make CPL_TO=1). Off by default, as it takes up to 50 ms of
// link time. The Reader in Prog mode gets one buffer, and its reads are never
// answered: the endpoint's Completion Timeout (2.8; CtoWindow(), TL.CPL-TO).
// Then the driver's stop. Then one buffer through Reader, loopback and Writer,
// the RC answering, its data checked: the DMA did not hang.
static void LpCplTimeout(pcieModelClass *pcie, const uint64_t lp_wait)
{
    const char *env = getenv("A7RC_CPL_TO");
    if (!env || !atoi(env))
    {
        return;
    }
    unsigned n = CtoWindow(pcie, [&]() { LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false, 1); },
                           "the RC never answers the LitePCIe Reader's reads: its Completion Timeout");
    LpStop(pcie, LP_DMA_READER);
    if (!n)
    {
        VPrint("**** ERROR: RC model: LitePCIe: the Reader sent no read\n");
        errors++;
        return;
    }
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, false, 1);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false, 1);
    unsigned w   = 0;
    uint64_t t0  = GetLinkTimeNs(rc_node);
    while (w < 1 && GetLinkTimeNs(rc_node) < t0 + lp_wait)
    {
        LinkIdle(100, rc_node);
        w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
    }
    Check("LitePCIe after the Completion Timeout: a buffer through Reader and Writer", w, 1);
    LpCheck(pcie, 0);
    VPrint("===> LitePCIe: after the Completion Timeout, %u buffer of %u bytes through Reader and Writer\n", w, lp_bytes);
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
}

static void LitePcie(pcieModelClass *pcie)
{
    lp_csr = (bar_base[0] ? bar_base[0] : FW_WINDOW_BASE) + EP_LITEPCIE_CSR;
    const char *bytes_env = getenv("A7RC_LP_BYTES");
    if (bytes_env && *bytes_env)
    {
        lp_bytes = (unsigned)strtoul(bytes_env, NULL, 10);
        if (lp_bytes < 8 || lp_bytes > 65536 || lp_bytes % 8)
        {
            VPrint("**** ERROR: RC model: A7RC_LP_BYTES %s: 8 to 65536, a multiple of 8; 512 taken\n", bytes_env);
            errors++;
            lp_bytes = 512;
        }
    }
    // The table: LP_RING_BYTES at least, 2 IRQs' worth at least, 8 to
    // LP_BUFS_MAX buffers.
    // In Loop mode LitePCIe's Reader runs on by itself. The driver refills a
    // TX buffer after the Reader's loop status counts it read, and keeps half
    // its 256 buffers ahead (litepcie_dma.c, "Writing too late" in main.c).
    // The RC's interrupt handler takes some 30 us. A table of 8 small buffers
    // (4 KB in 512-byte buffers, about 30 us) would be read again before it
    // is refilled. With 2 IRQs a table, the handler refills one half while
    // the engines run on the other.
    lp_per_irq = LpMsiEvery();
    lp_bufs    = LP_RING_BYTES / lp_bytes;
    lp_bufs    = (lp_bufs < 2 * lp_per_irq) ? 2 * lp_per_irq : lp_bufs;
    lp_bufs    = (lp_bufs < 8) ? 8 : (lp_bufs > LP_BUFS_MAX) ? LP_BUFS_MAX : lp_bufs;
    VPrint("===> LitePCIe: an IRQ every %u buffers (MSI_EVERY), %u buffers a table\n", lp_per_irq, lp_bufs);
    const char *base_env = getenv("A7RC_LP_BASE");
    if (base_env && *base_env)
    {
        lp_tx_base = (uint64_t)strtoull(base_env, NULL, 0);
        if (lp_tx_base % 4096 || lp_tx_base == 0 || lp_tx_base + LP_RX_OFFSET + lp_bufs * 65536ull < lp_tx_base)
        {
            VPrint("**** ERROR: RC model: A7RC_LP_BASE %s: page aligned, not 0, not at the top; 0x%llx taken\n", base_env,
                   (unsigned long long)LP_BASE);
            errors++;
            lp_tx_base = LP_BASE;
        }
        lp_rx_base = lp_tx_base + LP_RX_OFFSET;
    }
    const bool hi = (lp_tx_base + (uint64_t)lp_bufs * lp_bytes - 1) >> 32;   // buffers at or above 4 GB
    VPrint("===> LitePCIe: buffers at 0x%llx (Reader) and 0x%llx (Writer)\n", (unsigned long long)lp_tx_base,
           (unsigned long long)lp_rx_base);
    const uint64_t lp_wait = LP_WAIT_NS + (uint64_t)LP_LOOPS * lp_bufs * lp_bytes * 20;   // at least 50 MB/s
    lp_seq0 = 0u - (lp_bufs + LP_LOOPS * lp_bufs / 2) * (lp_bytes / 4);
    uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepWr(pcie, CFG_COMMAND, (cmd & 0xffff) | 0x6);   // Memory Space and Bus Master Enable

    // ---- Probe ----
    LpWr(pcie, LP_CTRL_RESET, 1);
    LinkIdle(1000, rc_node);
    char id[257];
    unsigned n = 0;
    for (; n < 256; n++)
    {
        id[n] = (char)(LpRd(pcie, LP_IDENTIFIER + 4 * n) & 0xff);
        if (id[n] == 0)
        {
            break;
        }
    }
    id[n] = 0;
    VPrint("===> LitePCIe: identifier \"%s\"\n", id);
    if (n == 0 || n == 256)
    {
        VPrint("**** ERROR: RC model: LitePCIe identifier: %s\n", n ? "no NUL in 256 bytes" : "empty");
        errors++;
    }
    Check("LitePCIe scratch", LpRd(pcie, LP_CTRL_SCRATCH), LP_SCRATCH_RESET);
    LpWr(pcie, LP_CTRL_SCRATCH, 0x5a5aa5a5u);
    Check("LitePCIe scratch written", LpRd(pcie, LP_CTRL_SCRATCH), 0x5a5aa5a5u);

    // MSI, as Msi() programs it; no markers here
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, ctl = 0;
    for (int k = 0; k < 48 && ptr >= 0x40; k++)
    {
        ctl = CfgSweepRd(pcie, ptr);
        if ((ctl & 0xff) == 0x05)
        {
            break;
        }
        ptr = (ctl >> 8) & 0xfc;
    }
    if (ptr < 0x40 || (ctl & 0xff) != 0x05)
    {
        VPrint("**** ERROR: RC model: LitePCIe: no MSI Capability\n");
        errors++;
        return;
    }
    // With buffers above 4 GB, the MSI goes above it too (a 64-bit Message Address)
    bool     b64      = (ctl >> 23) & 1;
    uint64_t msi_addr = (hi && b64) ? LP_MSI_ADDR64 : EP_MSI_ADDR;
    CfgSweepWr(pcie, ptr + 4, (uint32_t)msi_addr);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, (uint32_t)(msi_addr >> 32));
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (ctl & ~0x00700000u) | 0x00010000);
    if (hi)
    {
        VPrint("===> LitePCIe: MSI to 0x%llx\n", (unsigned long long)msi_addr);
    }
    ChkMsiExpect(0);

    // The PHY registers: link up, MSI and Bus Master Enable, MRRS and MPS at
    // most what Device Control allows
    uint32_t pc = CfgSweepRd(pcie, 0x34) & 0xfc, pcd = 0;
    for (int k = 0; k < 48 && pc >= 0x40; k++)
    {
        pcd = CfgSweepRd(pcie, pc);
        if ((pcd & 0xff) == 0x10)
        {
            break;
        }
        pc = (pcd >> 8) & 0xfc;
    }
    uint32_t dc   = (pc >= 0x40) ? CfgSweepRd(pcie, pc + 8) : 0;
    uint32_t mps  = LpRd(pcie, LP_PHY_MAX_PAYLOAD), mrrs = LpRd(pcie, LP_PHY_MAX_REQUEST);
    Check("LitePCIe link status [0]", LpRd(pcie, LP_PHY_LINK_STATUS) & 1, 1);
    Check("LitePCIe MSI enable", LpRd(pcie, LP_PHY_MSI_ENABLE) & 1, 1);
    Check("LitePCIe bus master enable", LpRd(pcie, LP_PHY_BUS_MASTER) & 1, 1);
    if (mps < 128 || (mps & (mps - 1)) || mps > (128u << ((dc >> 5) & 7)) ||
        mrrs < 128 || (mrrs & (mrrs - 1)) || mrrs > (128u << ((dc >> 12) & 7)))
    {
        VPrint("**** ERROR: RC model: LitePCIe MPS %u, MRRS %u bytes; Device Control 0x%04x\n", mps, mrrs, dc & 0xffff);
        errors++;
    }
    VPrint("===> LitePCIe: MPS %u, MRRS %u bytes\n", mps, mrrs);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 1);

    // ---- Prog mode: the MSI after its data; the loop status behind it ----
    // The RC holds its UpdateFCs (PostHold), LP_HOLDS times, so the
    // Writer's MemWr queue up behind them. An MSI due meanwhile must still
    // wait for its buffer's MemWr: one that passes them arrives with the
    // buffer not yet in memory. With MSI_EVERY=1 one is due in each hold.
    // Each hold is a symbol time longer than the one before: the credits
    // come back at another moment of the endpoint's clock, so a race in its
    // TX arbiter goes both ways. Infinite posted credits leave nothing to
    // hold. The RC reads the Writer's loop status all along. Its Completion
    // must not pass the MemWr before it (2.4.1, D2a), so the buffers it
    // counts are in memory as it arrives (TL.CPL-PASS).
    LpFill(pcie, 0);
    LpWr(pcie, LP_MSI_ENABLE, 1u << LP_WRITER_IRQ);
    PostHold hold;
    unsigned holds = 1;
    hold.Start();
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, true);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false);
    unsigned msis = 0, seen = ChkMsiSeen(), done = 0, w_cnt = 0, pass_rd = 0, pass_cnt = 0;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (w_cnt < lp_bufs && GetLinkTimeNs(rc_node) < t0 + lp_wait)
    {
        LinkIdle(10, rc_node);
        hold.Poll();
        if (holds < LP_HOLDS && GetLinkTimeNs(rc_node) >= hold.End() + LP_HOLD_GAP_NS)
        {
            hold.Start(holds++);
        }
        if (pass_cnt < lp_bufs)
        {
            pass_cnt = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
            unsigned in = LpRxDone(pcie, 0);
            char     what[128];
            snprintf(what, sizeof what, "the LitePCIe Writer's loop status counts %u buffer(s), %u in memory at its Completion",
                     pass_cnt, in);
            if (pass_cnt)                       // 0: nothing to judge yet
            {
                ChkCplPass(in >= ((pass_cnt < lp_bufs) ? pass_cnt : lp_bufs), what);
                pass_rd++;
            }
        }
        if (ChkMsiSeen() == seen + msis)
        {
            continue;
        }
        msis = ChkMsiSeen() - seen;
        done = LpRxDone(pcie, 0);
        unsigned need = msis * lp_per_irq;
        if (done < ((need < lp_bufs) ? need : lp_bufs))
        {
            VPrint("**** ERROR: RC model: LitePCIe: MSI %u with %u RX buffer(s) in memory, %u expected\n", msis, done,
                   need);
            errors++;
        }
        uint32_t v = LpRd(pcie, LP_MSI_VECTOR);
        if (v & (1u << LP_WRITER_IRQ))
        {
            w_cnt = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
            done  = LpRxDone(pcie, 0);
            if (done < w_cnt)
            {
                VPrint("**** ERROR: RC model: LitePCIe: loop status says %u buffer(s), %u in memory\n", w_cnt, done);
                errors++;
            }
        }
        LpWr(pcie, LP_MSI_CLEAR, v);
    }
    Check("LitePCIe Prog mode: RX buffers", LpRxDone(pcie, 0), lp_bufs);
    for (unsigned b = LpRxDone(pcie, 0); b < lp_bufs; b++)
    {
        LpCheck(pcie, b);                   // what came instead
    }
    Check("LitePCIe Prog mode: Reader loop status", LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LOOP_STATUS)),
          lp_bufs);
    if (msis == 0 || msis > lp_bufs / lp_per_irq)
    {
        VPrint("**** ERROR: RC model: LitePCIe Prog mode: %u MSI(s), 1 to %u expected\n", msis, lp_bufs / lp_per_irq);
        errors++;
    }
    VPrint("===> LitePCIe: Prog mode, %u buffers of %u bytes, %u MSI(s); %u loop status reads behind the Writer; the "
           "endpoint out of posted credits in %u of %u holds\n", lp_bufs, lp_bytes, msis, pass_rd, hold.outs, holds);
    stim[S_CPL_PASS] += pass_rd;
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
    stim[S_LITEPCIE] += lp_bufs;

    // ---- Loop mode, as dma_test; then again, with Recoveries ----
    stim[S_LITEPCIE] += LpLoop(pcie, lp_wait, 0);
    lp_seq0 += 0x40000000u;                 // other data than the pass before
    stim[S_LITEPCIE] += LpLoop(pcie, lp_wait, RETRAIN_DMA_COUNT);
    LpCplTimeout(pcie, lp_wait);            // make CPL_TO=1

    // ---- Max_Read_Request_Size 128 and 256 bytes (7.8.4) ----
    // The PHY's register follows Device Control, and the Reader's MRd keep to
    // it (TL.LENGTH). A table goes through Reader, loopback and Writer, checked.
    for (unsigned f = 0; pc >= 0x40 && f < 2; f++)
    {
        uint32_t m = 128u << f;
        CfgSweepWr(pcie, pc + 8, (dc & 0x8fffu) | (f << 12));
        Check("LitePCIe max_request_size after Device Control's MRRS", LpRd(pcie, LP_PHY_MAX_REQUEST), m);
        char what[96];
        snprintf(what, sizeof what, "Max_Read_Request_Size %u bytes: the LitePCIe Reader in Prog mode, %u buffers", m, lp_bufs);
        FaultMark(what);
        LpFill(pcie, 0);
        LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, false);
        LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false);
        unsigned w  = 0;
        uint64_t t1 = GetLinkTimeNs(rc_node);
        while (w < lp_bufs && GetLinkTimeNs(rc_node) < t1 + lp_wait)
        {
            LinkIdle(100, rc_node);
            w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
        }
        Check(m == 128 ? "LitePCIe with MRRS 128: RX buffers" : "LitePCIe with MRRS 256: RX buffers", LpRxDone(pcie, 0), lp_bufs);
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
        stim[S_MRRS]++;
    }
    if (pc >= 0x40)
    {
        CfgSweepWr(pcie, pc + 8, dc & 0xffffu);    // Max_Read_Request_Size back to 512 bytes, or make MRRS=N
    }

    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);    // MSI Enable off
    CfgSweepWr(pcie, CFG_COMMAND, cmd & 0xffff);
}

// Loop mode, both engines, as dma_test. Returns the buffers written.
// RX: each buffer back is checked at its Writer IRQ (the MSI after its data).
// TX: a slot gets the buffer lp_bufs on, which the Reader reads next pass.
// That happens once a Reader IRQ's loop status counts it read, as the driver
// refills it. LitePCIe's Reader retires a descriptor when its last Completion
// is in. A slot the Reader reads again before that is the host's error (the
// driver's "Writing too late").
// 'retrains': that many Recoveries (4.2.6.5), to a random rate or none, at
// random moments over the pass. Meanwhile the Writer sends MemWr, the Reader
// MRd and the RC its CplDs. The data (LpCheck()) and the counts must come
// through; the checker judges the link (DL.SEQ, DL.NAK, DL.REPLAY, TL.CPL-ALL).
static unsigned LpLoop(pcieModelClass *pcie, const uint64_t lp_wait, const int retrains)
{
    LpFill(pcie, lp_bufs);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, true);
    LpWr(pcie, LP_MSI_ENABLE, LpRd(pcie, LP_MSI_ENABLE) | (1u << LP_WRITER_IRQ));
    LpStart(pcie, LP_DMA_READER, lp_tx_base, true, true);
    LpWr(pcie, LP_MSI_ENABLE, LpRd(pcie, LP_MSI_ENABLE) | (1u << LP_READER_IRQ));
    unsigned r_hw = 0, w_hw = 0, r_msi = 0, w_msi = 0, w_chk = 0, w_bad = 0, r_put = 0;
    uint64_t r_end = 0, w_end = 0;
    unsigned msis = 0;
    unsigned seen = ChkMsiSeen();
    uint64_t t0   = GetLinkTimeNs(rc_node);
    // The Recoveries: each next one at most an even share of the pass on, at 100 MB/s
    const bool     g2   = retrains && BothGen2(pcie);
    const uint32_t gap  = (uint32_t)((uint64_t)LP_LOOPS * lp_bufs * lp_bytes * 10 / (retrains ? retrains : 1));
    int            done = 0;
    uint64_t       next = retrains ? t0 + 1000 + Rand(gap) : 0;
    while ((r_hw < LP_LOOPS * lp_bufs || w_hw < LP_LOOPS * lp_bufs) && GetLinkTimeNs(rc_node) < t0 + lp_wait)
    {
        LinkIdle(10, rc_node);
        if (done < retrains && GetLinkTimeNs(rc_node) >= next)
        {
            int  gen = (g2 && Rand(3)) ? 1 + Rand(2) : 0;
            char what[96];
            snprintf(what, sizeof what, "Recovery%s, the LitePCIe DMA running (Reader %u, Writer %u buffers)",
                     gen == 1 ? " to Gen1" : gen == 2 ? " to Gen2" : "", r_hw, w_hw);
            FaultMark(what);
            RetrainNow(gen, S_RETRAIN_DMA);
            done++;
            next = GetLinkTimeNs(rc_node) + 1000 + Rand(gap);
        }
        if (ChkMsiSeen() == seen + msis)
        {
            continue;
        }
        msis = ChkMsiSeen() - seen;
        uint32_t v = LpRd(pcie, LP_MSI_VECTOR) & LpRd(pcie, LP_MSI_ENABLE);    // the interrupt handler
        if (v & (1u << LP_READER_IRQ))
        {
            unsigned c = LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LOOP_STATUS));
            if (c < r_hw)
            {
                VPrint("**** ERROR: RC model: LitePCIe Reader count back from %u to %u\n", r_hw, c);
                errors++;
            }
            r_hw = c;
            r_msi++;
            for (; r_put < r_hw && r_put + lp_bufs < LP_LOOPS * lp_bufs; r_put++)
            {
                if (r_hw > r_put + lp_bufs)
                {
                    VPrint("**** ERROR: RC model: LitePCIe: TX slot %u refilled after the Reader read it again (%u buffers)\n",
                           r_put % lp_bufs, r_hw);
                    errors++;
                }
                LpPut(pcie, 2 * lp_bufs + r_put);
            }
            if (r_hw >= LP_LOOPS * lp_bufs && !r_end)
            {
                r_end = GetLinkTimeNs(rc_node);
            }
        }
        if (v & (1u << LP_WRITER_IRQ))
        {
            unsigned c = LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
            if (c < w_hw)
            {
                VPrint("**** ERROR: RC model: LitePCIe Writer count back from %u to %u\n", w_hw, c);
                errors++;
            }
            w_hw = c;
            w_msi++;
            for (; w_chk < w_hw && w_chk < LP_LOOPS * lp_bufs; w_chk++)
            {
                w_bad += !LpCheck(pcie, lp_bufs + w_chk);
            }
            if (w_hw >= LP_LOOPS * lp_bufs && !w_end)
            {
                w_end = GetLinkTimeNs(rc_node);
            }
        }
        LpWr(pcie, LP_MSI_CLEAR, v);
    }
    if (r_hw < LP_LOOPS * lp_bufs || w_hw < LP_LOOPS * lp_bufs || r_msi == 0 || w_msi == 0)
    {
        VPrint("===> LitePCIe: Reader enable 0x%x status 0x%08x level %u, Writer enable 0x%x status 0x%08x level %u, "
               "MSI enable 0x%x vector 0x%x, %u RX buffers checked\n",
               LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_ENABLE), LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LOOP_STATUS),
               LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_LEVEL), LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_ENABLE),
               LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS), LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LEVEL),
               LpRd(pcie, LP_MSI_ENABLE), LpRd(pcie, LP_MSI_VECTOR), w_chk);
        VPrint("**** ERROR: RC model: LitePCIe Loop mode: Reader %u, Writer %u buffers (%u expected), %u/%u IRQs\n",
               r_hw, w_hw, LP_LOOPS * lp_bufs, r_msi, w_msi);
        errors++;
    }
    LpWr(pcie, LP_MSI_ENABLE, 0);
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
    LinkIdle(5000, rc_node);
    if (retrains)
    {
        RetrainGen2(g2);
        Check("LitePCIe Loop mode, Recoveries: RX buffers checked", w_chk, LP_LOOPS * lp_bufs);
        Check("LitePCIe Loop mode, Recoveries: RX buffers wrong", w_bad, 0);
        VPrint("===> LitePCIe: Loop mode with %d Recoveries, Reader %u, Writer %u buffers, %u MSI(s) (Reader %u, Writer %u)\n",
               done, r_hw, w_hw, msis, r_msi, w_msi);
        if (done == 0)
        {
            VPrint("**** ERROR: RC model: LitePCIe Loop mode over before its first Recovery\n");
            errors++;
        }
        return w_hw;
    }
    Check("LitePCIe Loop mode: RX buffers checked", w_chk, LP_LOOPS * lp_bufs);
    Check("LitePCIe Loop mode: RX buffers wrong", w_bad, 0);
    VPrint("===> LitePCIe: Loop mode, Reader %u, Writer %u buffers, %u MSI(s) (Reader %u, Writer %u)\n", r_hw, w_hw,
           msis, r_msi, w_msi);
    // Throughput, both engines at once, as dma_test: from their start to the
    // MSI of the last buffer, data only. The Writer gets what the Reader read.
    if (r_end > t0 && w_end > t0)
    {
        const double lp_data = (double)LP_LOOPS * lp_bufs * lp_bytes * 1000.0;
        VPrint("===> LitePCIe: Loop mode, %u buffers of %u bytes: Reader %.1f MB/s, Writer %.1f MB/s\n", LP_LOOPS * lp_bufs,
               lp_bytes, lp_data / (double)(r_end - t0), lp_data / (double)(w_end - t0));
    }
    return w_hw;
}
#endif

// A tag no request has outstanding. With all 32 in use, the link runs on
// until a Completion frees one.
static int FreeTag(void)
{
    int tag = tx_tag++ & 0x1f;
    for (int n = 1; ChkTagLive(tag); n++)
    {
        if (n % 32 == 0)
        {
            LinkIdle(1, rc_node);
        }
        tag = tx_tag++ & 0x1f;
    }
    return tag;
}

// Waits up to 100 us for the reads on 'tags'. Their Completions may come
// before, in or after a Recovery.
static void WaitTags(const int *tags, const int n, const char *what)
{
    auto     live = [&]() { int k = 0; for (int i = 0; i < n; i++) { k += ChkTagLive(tags[i]); } return k; };
    uint64_t t0   = GetLinkTimeNs(rc_node);
    while (live() && GetLinkTimeNs(rc_node) < t0 + 100000)
    {
        LinkIdle(1, rc_node);
    }
    if (live())
    {
        VPrint("**** ERROR: RC model: %d read(s) across %s not completed\n", live(), what);
        errors++;
    }
}

//-------------------------------------------------------------
// Speed()
//
// Link speed changes the RC directs with 4 reads outstanding: to Gen1 and back
// (4.2.6.4: Recovery, speed_change). Only on a Gen2 link. The endpoint must:
//   - stop its TLPs and DLLPs at its first TS1, send the Completions after (PL.L0-ONLY)
//   - echo speed_change (PL.SPEED)
//   - keep its Link and Lane Numbers (PL.TS-FIELDS)
// The reads complete (TL.CPL-ALL).
//-------------------------------------------------------------

static void Speed(pcieModelClass *pcie)
{
    int top = GetLinkSpeed(rc_node);
    for (int gen : {1, 2})
    {
        if (top != 2)
        {
            break;
        }
        int tags[4];
        FaultMark(gen == 1 ? "the RC changes the link to Gen1, reads outstanding" : "the RC changes the link back to Gen2, reads outstanding");
        for (int i = 0; i < 4; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
        }
        ChangeLinkSpeed(gen, rc_node);
        LinkIdle(1, rc_node);                   // the Recovery
        stim[S_SPEED]++;
        WaitTags(tags, 4, "the speed change");
        if (GetLinkSpeed(rc_node) != gen)
        {
            VPrint("**** ERROR: RC model: the link at Gen%d after the change to Gen%d\n", GetLinkSpeed(rc_node), gen);
            errors++;
        }
    }
}

//-------------------------------------------------------------
// Retrain()
//
// Recovery at random points, RETRAIN_COUNT times (4.2.6.5: directed).
// Each: a few reads and writes, a random gap, then a Recovery. When both sides
// advertise Gen2, it mostly changes to a random rate; else no speed change.
// The endpoint's Completions and Acks may be on the wire, queued or not yet
// due. The reads complete (TL.CPL-ALL); the PL. rules judge the Recovery.
// 4-byte requests to BAR0 only: RetrainBurst() and LitePcie() retrain with
// large TLPs in flight.
//-------------------------------------------------------------

#define RETRAIN_COUNT          8
#define RETRAIN_GAP_MAX_TICKS  400     // up to 0.8 us at Gen2: past the Completions

static void Retrain(pcieModelClass *pcie)
{
    bool g2 = BothGen2(pcie);
    for (int r = 0; r < RETRAIN_COUNT; r++)
    {
        int  gen = (g2 && Rand(3)) ? 1 + Rand(2) : 0;   // 0: no speed change
        int  n   = 1 + Rand(4), tags[4];
        char what[96];
        snprintf(what, sizeof what, "Recovery%s, %d read(s) outstanding",
                 gen == 1 ? " to Gen1" : gen == 2 ? " to Gen2" : "", n);
        FaultMark(what);
        for (int i = 0; i < n; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
            if (Rand(2))
            {
                PktData_t buf[4] = {(PktData_t)Rand(256), (PktData_t)Rand(256), (PktData_t)Rand(256), (PktData_t)Rand(256)};
                pcie->memWrite(bar_base[0] + 0x10, buf, 4, 0, FW_REQUESTER_ID, SEND);
            }
        }
        LinkIdle(Rand(RETRAIN_GAP_MAX_TICKS), rc_node);
        RetrainNow(gen, gen ? S_RETRAIN_SPEED : S_RETRAIN);
        WaitTags(tags, n, what);
    }
    RetrainGen2(g2);
}

//-------------------------------------------------------------
// ExtSynch()
//
// Full only, as Linux never sets it. Extended Synch is set in the endpoint's
// Link Control (7.8.7), then a Recovery. Its Recovery.RcvrLock must send at
// least 1024 TS1 before the first TS2 (4.2.6.4.1, PL.TS-COUNT). Reads complete
// after it, and Extended Synch is cleared again.
//-------------------------------------------------------------

static void ExtSynch(pcieModelClass *pcie)
{
    int dc = DevCtlDw(pcie);
    if (FullOnly("Extended Synch: a Recovery with 1024 TS1") || !dc)
    {
        return;
    }
    FaultMark("Extended Synch set, then a Recovery: at least 1024 TS1 in Recovery.RcvrLock");
    const uint32_t lc = CfgSweepRd(pcie, dc + 8) & 0xffff;
    CfgSweepWr(pcie, dc + 8, lc | 0x0080);
    LinkIdle(1000, rc_node);                    // the endpoint takes it up (a model: in its idle loop)
    ChkExtSynch(true);
    RetrainNow(0, S_EXT_SYNCH);
    FaultReads(pcie, 2, "a read after a Recovery with Extended Synch");
    unsigned n = ChkExtSynch(false);
    Check("Recoveries with Extended Synch judged (the endpoint's TS1 then TS2)", n >= 1, 1);
    CfgSweepWr(pcie, dc + 8, lc);
}

//-------------------------------------------------------------
// IdleTimeout()
//
// make IDLE_TO=1 (A7RC_IDLE_TO, read at run time). Off by default, as it takes
// 2-4 ms of link time. A Recovery in which the RC sends TS2s in Recovery.Idle,
// no Idle data. The endpoint's Recovery.Idle times out after 2 ms, the first
// time to Recovery.RcvrLock, not Detect (4.2.6.4.4, PL.IDLE-TO). The link
// retrains from there and the reads complete (TL.CPL-ALL).
//-------------------------------------------------------------

static void IdleTimeout(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_IDLE_TO");
    if (!env || strtol(env, NULL, 10) == 0)
    {
        return;
    }
    // First the error Messages owed (TL.ERR-MSG): 2 ms of Recovery would hold them past their limit
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
    {
        LinkIdle(1, rc_node);
    }
    int tags[2];
    FaultMark("the RC withholds Idle data in Recovery.Idle, 2 read(s) outstanding");
    for (int i = 0; i < 2; i++)
    {
        tags[i] = FreeTag();
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    SetLtssmIdleWithhold(rc_node);
    RetrainLink(rc_node);
    LinkIdle(1, rc_node);                       // the Recovery, to its Idle timeout and back
    ChkIdleTimeout(GetLtssmIdleToNs(rc_node));
    stim[S_IDLE_TO]++;
    WaitTags(tags, 2, "the Recovery.Idle timeout");
}

//-------------------------------------------------------------
// LockTimeout()
//
// make LOCK_TO=1 (A7RC_LOCK_TO, read at run time). Off by default, as it takes
// 24 ms of link time. A disturbed link: a Recovery in which the RC's TS1s
// reach the endpoint, but never eight in a row. Its Recovery.RcvrLock times
// out after 24 ms to Configuration, not Detect, as it got good ones
// (4.2.6.4.1). LinkUp holds (Table 4-7): the reads outstanding complete, the
// BARs stay placed, and nothing is initialised again.
//-------------------------------------------------------------

#define LOCK_TO_MIN_NS  23900000        // 24 ms, the endpoint's RcvrLock maybe a little before ours
#define LOCK_TO_MAX_NS  25300000        // ... plus 5%

static void LockTimeout(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_LOCK_TO");
    if (!env || strtol(env, NULL, 10) == 0)
    {
        return;
    }
    // First the error Messages owed (TL.ERR-MSG): a long Recovery would hold them past their limit
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
    {
        LinkIdle(1, rc_node);
    }
    int tags[2];
    FaultMark("the RC's TS1s broken in Recovery.RcvrLock, 2 read(s) outstanding");
    for (int i = 0; i < 2; i++)
    {
        tags[i] = FreeTag();
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    SetLtssmLockBreak(rc_node);
    RetrainLink(rc_node);
    LinkIdle(1, rc_node);                       // the Recovery, Configuration and back
    uint64_t ns = GetLtssmLockToNs(rc_node);
    VPrint("===> RC model: the endpoint's Recovery.RcvrLock timed out to Configuration after %.3f ms\n", ns / 1e6);
    if (ns < LOCK_TO_MIN_NS || ns > LOCK_TO_MAX_NS)
    {
        VPrint("**** ERROR: RC model: the endpoint's TS1s with PAD after %.3f ms, 24 expected (4.2.6.4.1)\n", ns / 1e6);
        errors++;
    }
    stim[S_LOCK_TO]++;
    WaitTags(tags, 2, "the Recovery.RcvrLock timeout");
}

//-------------------------------------------------------------
// NoSkp()
//
// make NO_SKP=1 (A7RC_NO_SKP, read at run time). Off by default, as an
// endpoint need not do it. The RC sends no SKP Ordered Set in L0, as if its
// signal had gone bad. After 128 us the endpoint may infer Electrical Idle
// (Table 4-6) and go to Recovery by itself (4.2.6.5); here it must. The link
// must then work again.
//-------------------------------------------------------------

#define NO_SKP_MIN_NS   121000          // 128 us, less the time since the last one
#define NO_SKP_MAX_NS   145000
#define NO_SKP_GIVE_UP  300000

static void NoSkp(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_NO_SKP");
    if (!env || strtol(env, NULL, 10) == 0 || FullOnly("no SKP from the RC"))   // full: optional (4.2.6.5); a Root Port sends SKP
    {
        return;
    }
    FaultMark("the RC sends no SKP Ordered Set");
    pcie->configurePcie(CONFIG_DISABLE_SKIPS, 0);
    uint64_t from_ns = GetLinkTimeNs(rc_node);
    uint64_t rec_ns  = GetLinkRecoveryNs(rc_node);
    while (GetLinkRecoveryNs(rc_node) == rec_ns && GetLinkTimeNs(rc_node) < from_ns + NO_SKP_GIVE_UP)
    {
        LinkIdle(1, rc_node);
    }
    uint64_t took = GetLinkTimeNs(rc_node) - from_ns - (GetLinkRecoveryNs(rc_node) - rec_ns);
    pcie->configurePcie(CONFIG_ENABLE_SKIPS, A7RC_SKP_INTERVAL);
    if (GetLinkRecoveryNs(rc_node) == rec_ns)
    {
        VPrint("**** ERROR: RC model: no SKP Ordered Set for %.0f us, and the endpoint stays in L0\n", took / 1e3);
        errors++;
    }
    else
    {
        VPrint("===> RC model: the endpoint went to Recovery %.1f us after the RC's last SKP Ordered Sets\n", took / 1e3);
        if (took < NO_SKP_MIN_NS || took > NO_SKP_MAX_NS)
        {
            VPrint("**** ERROR: RC model: 128 us expected (4.2.6.5, Table 4-6)\n");
            errors++;
        }
    }
    stim[S_NO_SKP]++;
    int tags[2];
    for (int i = 0; i < 2; i++)
    {
        tags[i] = FreeTag();
        pcie->memRead(bar_base[0] + 0x10, 4, tags[i], FW_REQUESTER_ID, SEND);
    }
    WaitTags(tags, 2, "the Recovery without SKP Ordered Sets");
}

//-------------------------------------------------------------
// Noise()
//
// make NOISE=US (A7RC_NOISE, read at run time; off by default). Line noise:
// random symbols in place of the line's for US microseconds (SetLineNoise(),
// pcie.c; on the serial line any 10-bit code), at a random moment with reads
// outstanding. make NOISE=20 is past four replay timers, a REPLAY_NUM
// rollover: at Gen2, and at Gen1 with Max_Payload_Size 128. At Gen1 the
// timer is 2.8 us at 128 bytes, 6.7 us at 512 (Table 3-4): 20 us is too short.
//   Towards the endpoint, the RC's reads sent in it: the endpoint loses
//     symbol lock and must recover (4.2.4.6). The RC replays the reads it
//     never got until REPLAY_NUM rolls over and the RC retrains. The endpoint
//     must follow into Recovery (3.5.2.1, 4.2.6.5).
//   Towards the RC, reads outstanding and more sent in it: the endpoint's
//     Completions are lost. It replays them, and retrains on its own rollover.
// Pass: the link back in L0 within 1 ms of the noise's end, LinkUp held,
// every read completed with its data (PL.NOISE; TL.ORDER for the data).
// The link rules (PL., DL., FC.) are not judged from the noise on until the
// link is quiet again (ChkNoise()).
//-------------------------------------------------------------

#define NOISE_READS           4             // towards the RC 2 before the noise, 2 in it; towards the endpoint all in it
#define NOISE_WAIT_NS         2000000

static void Noise(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_NOISE");
    const int   us  = (env && *env) ? (int)strtol(env, NULL, 10) : 0;
    if (us <= 0 || !bar_size[0])
    {
        return;
    }
    for (int dir = 0; dir < 2; dir++)
    {
        // First the error Messages owed (TL.ERR-MSG): a long Recovery would hold them past their limit
        uint64_t from_ns = GetLinkTimeNs(rc_node);
        while (ChkErrMsgPending() && GetLinkTimeNs(rc_node) < from_ns + 145000)
        {
            LinkIdle(1, rc_node);
        }
        char what[128];
        snprintf(what, sizeof what, "line noise towards the %s for %d us, %d reads outstanding or sent in it", dir ? "RC" : "endpoint", us,
                 NOISE_READS);
        int      tags[NOISE_READS];
        uint32_t d = 0x4e510000u | (dir << 8);
        for (int i = 0; i < NOISE_READS; i++)
        {
            PktData_t w[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff), (PktData_t)((d >> 8) & 0xff), (PktData_t)i};
            pcie->memWrite(bar_base[0] + 0x10 + 4 * (i & 3), w, 4, 0, FW_REQUESTER_ID, SEND);
        }
        // Towards the RC: reads outstanding as it starts, at a random moment
        // (their Completions on the wire, queued or not yet due).
        // Towards the endpoint: all sent in it, so the RC replays them, not the endpoint.
        const int before = dir ? NOISE_READS / 2 : 0;
        LinkIdle(dir ? 0 : 4 * RplSym() + a7rc_ack_ticks, rc_node);
        for (int i = 0; i < before; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10 + 4 * (i & 3), 4, tags[i], FW_REQUESTER_ID, SEND);
        }
        LinkIdle(Rand(400) + 1, rc_node);
        FaultMark(what);
        uint32_t downs = GetLinkDowns(rc_node);
        int      sym   = us * ((GetLinkSpeed(rc_node) == 2) ? 500 : 250);
        uint64_t end   = GetLinkTimeNs(rc_node) + (uint64_t)us * 1000;
        ChkNoise(true, end);
        SetLineNoise(dir ? 0 : sym, dir ? sym : 0, (uint32_t)Rand(0x7fffffff) + 1, rc_node);
        LinkIdle(Rand(sym / 4) + 1, rc_node);
        for (int i = before; i < NOISE_READS; i++)
        {
            tags[i] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10 + 4 * (i & 3), 4, tags[i], FW_REQUESTER_ID, SEND);
            LinkIdle(Rand(100) + 1, rc_node);
        }
        while (GetLineNoise(rc_node) > 0 && GetLinkTimeNs(rc_node) < end + NOISE_WAIT_NS)
        {
            LinkIdle(1, rc_node);
        }
        // every read completed, the link back in L0
        auto     live = [&]() { int k = 0; for (int i = 0; i < NOISE_READS; i++) { k += ChkTagLive(tags[i]); } return k; };
        uint64_t t1   = GetLinkTimeNs(rc_node);
        while (live() && GetLinkTimeNs(rc_node) < t1 + NOISE_WAIT_NS)
        {
            LinkIdle(1, rc_node);
        }
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // replays and Acks done: the link quiet
        int  left = live();
        bool up   = GetLinkDowns(rc_node) == downs;
        ChkNoise(false, 0);
        char res[160];
        snprintf(res, sizeof res, "after %s: %d read(s) not completed in %.1f ms, LinkUp %s", what, left,
                 NOISE_WAIT_NS / 1e6, up ? "held" : "lost");
        ChkNoiseResult(!left && up, res);
#ifdef EP_LINK_COUNTERS
        // The noise's counts in the endpoint's link counters are not the RC's
        // faults: cleared, and LinkCounters() counts from here
        LinkCountersClear(pcie);
#endif
        VPrint("===> RC model: %s: the link back in L0 %.1f us after it, LinkUp %s, %d read(s) not completed\n", what,
               (GetLtssmL0Ns(rc_node) > end) ? (GetLtssmL0Ns(rc_node) - end) / 1000.0 : 0.0, up ? "held" : "lost", left);
        if (left)
        {
            CplLost(what, true);
        }
        stim[S_NOISE]++;
    }
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read after the line noise");
}

//-------------------------------------------------------------
// Mix()
//
// The tester (not A7RC=1): the BARs filled, then mix_count memory writes and
// reads at random to the placed BARs (their first EP_SCRATCH_BYTES).
//   Size: 1 byte to Max_Payload_Size (writes) or Max_Read_Request_Size (reads).
//   Address: any byte, so partial Byte Enables. Some end at a 4 KB boundary,
//     none cross it (2.2.7).
//   Pacing: back to back, after a random gap, or in bursts.
//   Tags: random free ones, up to MIX_MAX_OUT reads outstanding (2.2.6.3).
// The checker judges the answers: TL.ORDER the data, TL.CPL-FIELDS the splits.
//-------------------------------------------------------------

#define MIX_COUNT             64              // the default; make MIX=N (A7RC_MIX), read at run time
#define MIX_MAX_OUT          32              // tags 0-31: Extended Tag Field off
#define MIX_GAP_MAX_TICKS     500             // up to 2 us at Gen1
#define MIX_MRRS_BYTES        512

static int mix_count = MIX_COUNT;

// Each placed BAR's span filled with random data, Max_Payload_Size at a time.
// Every read then has data to check. Our endpoint model must not read memory
// it never wrote: its sparse memory stops the run on that. Mix() fills them;
// a CASE run before its stages, as they may read where Mix() wrote.
static void FillBars(pcieModelClass *pcie)
{
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        if (!bar_size[b])
        {
            continue;
        }
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        for (uint32_t off = 0; off < span; off += ReqMax(a7rc_mps))
        {
            PktData_t buf[MPS_MAX];
            uint32_t  len = (span - off < ReqMax(a7rc_mps)) ? span - off : ReqMax(a7rc_mps);
            for (uint32_t i = 0; i < len; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(bar_base[b] + off, buf, len, 0, FW_REQUESTER_ID, SEND);
            stim[S_FILL]++;
        }
    }
    // The endpoint's counts in BAR0 (ep_dma.h) back to 0: no blocks written yet
    if (bar_size[0] && EP_SCRATCH_BYTES >= EP_PC_COUNT + 4)
    {
        PktData_t zero[8] = {0};
        pcie->memWrite(bar_base[0] + EP_PASS_COUNT, zero, EP_PC_COUNT + 4 - EP_PASS_COUNT, 0, FW_REQUESTER_ID, SEND);
    }
}

static void Mix(pcieModelClass *pcie)
{
    int bars[FW_NUM_BARS], nbars = 0;
    for (int i = 0; i < FW_NUM_BARS; i++)
    {
        if (bar_size[i])
        {
            bars[nbars++] = i;
        }
    }
    if (!nbars)
    {
        return;
    }
    FillBars(pcie);

    // A read's tag is busy from the call until its last Completion. That
    // includes time in the queue (Recovery), before the checker sees it.
    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };

    int burst = 0;                            // requests left in a burst: mostly reads, no gaps
    for (int n = 0; n < mix_count; n++)
    {
        if (!burst && !Rand(8))
        {
            burst = 4 + Rand(9);
            stim[S_BURST]++;
        }
        int      b    = bars[Rand(nbars)];
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;
        bool     wr   = burst ? !Rand(4) : Rand(2);
        uint32_t max  = ReqMax(wr ? a7rc_mps : MIX_MRRS_BYTES);
        max           = (max < span) ? max : span;
        uint32_t len  = 1 + Rand(max);
        uint32_t off  = (!(span & 0xfff) && !Rand(4)) ? span - len : Rand(span - len + 1);
        uint64_t addr = bar_base[b] + off;
        if ((addr & 3) + len > max)
        {
            len = max - (addr & 3);             // the Length counts DWs from addr's DW: within MPS/MRRS (2.2.2, 7.8.4)
        }
        if ((addr & 0xfff) + len > 0x1000)
        {
            len = 0x1000 - (addr & 0xfff);      // never across 4 KB (2.2.7); spans inside size-aligned BARs: a guard
        }

        stim[wr ? S_MIX_WR : S_MIX_RD]++;
        stim[S_MULTI_DW]   += ((addr & 3) + len + 3) / 4 > 1;
        stim[S_PARTIAL_BE] += (addr & 3) || ((addr + len) & 3);
        stim[S_AT_4KB]     += !((addr + len) & 0xfff);

        if (burst)
        {
            burst--;
            stim[S_GAP_NONE]++;
        }
        else if (Rand(2))
        {
            stim[S_GAP_NONE]++;
        }
        else
        {
            LinkIdle(1 + Rand(MIX_GAP_MAX_TICKS), rc_node);
            stim[S_GAP_RANDOM]++;
        }

        // A free tag; wait for one while MIX_MAX_OUT are outstanding
        uint64_t wait_ns = GetLinkTimeNs(rc_node);
        while (nbusy() >= MIX_MAX_OUT && GetLinkTimeNs(rc_node) < wait_ns + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        if (nbusy() >= MIX_MAX_OUT)
        {
            VPrint("**** ERROR: RC model: %d requests still outstanding, no tag free; the mix stops\n", nbusy());
            errors++;
            CplLost("the mix", true);
        }
        int tag = Rand(MIX_MAX_OUT);
        for (int k = 0; k < MIX_MAX_OUT && busy(tag); k++)
        {
            tag = (tag + 1) % MIX_MAX_OUT;      // the next free one
        }

        if (wr)
        {
            PktData_t buf[MPS_MAX];
            for (uint32_t i = 0; i < len; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(addr, buf, len, tag, FW_REQUESTER_ID, SEND);
        }
        else
        {
            issued[tag]++;
            pcie->memRead(addr, len, tag, FW_REQUESTER_ID, SEND);
        }
        stim[S_OUT_MAX] = (ChkOutstanding() > (int)stim[S_OUT_MAX]) ? ChkOutstanding() : stim[S_OUT_MAX];
    }

    // Every read must complete, also those still queued for credits at the
    // loop's end. The wait restarts with each Completion: an endpoint that
    // serves them in firmware needs milliseconds for all 32.
    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    int      left    = nbusy();
    while (nbusy() && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
        if (nbusy() != left)
        {
            left    = nbusy();
            sent_ns = GetLinkTimeNs(rc_node);
        }
    }
    if (nbusy())
    {
        VPrint("**** ERROR: RC model: the mix ends with %d read(s) never completed\n", nbusy());
        errors++;
        CplLost("the mix", true);       // their tags stay busy: every stage after would wait for them
    }
}

//-------------------------------------------------------------
// Soak()
//
// The tester, make SOAK=N (A7RC_SOAK, read at run time; default 0, off).
// A hardware-like read stress: N 1-DW reads of BAR0's scratch span (Mix()
// filled it) at the highest rate, back to back, all MIX_MAX_OUT tags busy.
// A 1-DW posted write after every SOAK_WR_EVERY reads changes the data
// (TL.ORDER checks every read). A read not completed within FW_CPL_TIMEOUT_NS
// stops it: the endpoint went silent. Prints its progress and the rate.
//-------------------------------------------------------------

#define SOAK_WR_EVERY 16
#define SOAK_REPORT   10000                   // a progress line every SOAK_REPORT reads

static int soak_count = 0;

static void Soak(pcieModelClass *pcie)
{
    uint32_t span = (bar_size[0] < EP_SCRATCH_BYTES) ? bar_size[0] : EP_SCRATCH_BYTES;
    if (!soak_count || span < 4)
    {
        return;
    }

    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy  = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };

    uint64_t t0_ns = GetLinkTimeNs(rc_node);
    int      tag   = 0;
    for (int n = 0; n < soak_count; n++)
    {
        uint32_t addr = bar_base[0] + 4 * Rand(span / 4);
        if (n && !(n % SOAK_WR_EVERY))
        {
            PktData_t buf[4];
            for (int i = 0; i < 4; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(addr, buf, 4, 0, FW_REQUESTER_ID, SEND);
            stim[S_SOAK_WR]++;
        }

        // the next free tag; wait for one while all are outstanding
        uint64_t wait_ns = GetLinkTimeNs(rc_node);
        while (nbusy() >= MIX_MAX_OUT && GetLinkTimeNs(rc_node) < wait_ns + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        if (nbusy() >= MIX_MAX_OUT)
        {
            VPrint("**** ERROR: RC model: soak: the endpoint went silent after %d reads, %d outstanding\n", n, nbusy());
            errors++;
            return;
        }
        for (int k = 0; k < MIX_MAX_OUT && busy(tag); k++)
        {
            tag = (tag + 1) % MIX_MAX_OUT;
        }
        issued[tag]++;
        pcie->memRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
        stim[S_SOAK_RD]++;
        tag = (tag + 1) % MIX_MAX_OUT;

        if (!((n + 1) % SOAK_REPORT))
        {
            double us = (GetLinkTimeNs(rc_node) - t0_ns) / 1000.0;
            VPrint("---> RC model: soak: %d of %d reads, %.3f reads/us\n", n + 1, soak_count, (n + 1) / us);
        }
    }

    uint64_t sent_ns = GetLinkTimeNs(rc_node);
    while (nbusy() && GetLinkTimeNs(rc_node) < sent_ns + FW_CPL_TIMEOUT_NS)
    {
        LinkIdle(1, rc_node);
    }
    if (nbusy())
    {
        VPrint("**** ERROR: RC model: soak: %d read(s) never completed\n", nbusy());
        errors++;
        return;
    }
    double us = (GetLinkTimeNs(rc_node) - t0_ns) / 1000.0;
    VPrint("===> RC model: soak: %d reads in %.1f us, %.3f reads/us (%.0f MRd/ms)\n",
           soak_count, us, soak_count / us, 1000.0 * soak_count / us);
}

//-------------------------------------------------------------
// CfgRace()
//
// The tester: the silent-endpoint trigger.
//   make CFG_RACE=N (A7RC_CFG_RACE, read at run time): N memory reads; default
//     0, off. CASE=cfg-race takes CFG_RACE_DEFAULT unless set.
//   make CFG_RACE_DW (A7RC_CFG_RACE_DW): a read's DWs at most; 1 for 1-DW reads
//   make CFG_RACE_GAP (A7RC_CFG_RACE_GAP): the sparse half's gap, below
// Memory reads go to BAR0 and BAR2 (those placed), 1 to CFG_RACE_DW DWs at
// random within a 64-byte block, all 32 tags busy. Longer CplDs keep the
// endpoint's transmit side busy, so its own Completions meet the user's there.
// Among them go Type 0 Configuration Reads of 00h-FFh, a DW each in turn, one
// outstanding at a time: a host's monitor (lspci, setpci) reading config
// space while a driver streams BAR reads.
// The bug: an endpoint whose transmit arbiter takes the user's Completion in
// the clock it gives the slot to its own CfgRd Completion stops answering.
// On the board (pci_eerie) it went silent within a second: BAR reads all ones,
// Completion Timeout, only PERST# brought it back.
// Pacing: in the first half a config read follows a random 0 to
// 2 x CFG_RACE_GAP memory reads and 0-7 symbol times, by seed. The second half
// is dense: a new config read as soon as the last one completed (CFG_RACE_GAP=0:
// all of them). Their Completions land at varying times against the memory
// reads'; the line prints the spread.
// Pass: every read completed with SC; each memory read with the data written
// before (the span filled first; TL.ORDER too); each config read not all ones,
// DW 00h-3Fh as read before the stream; at the end a config and a memory read
// still complete. A request without its Completion within the firmware timeout
// (a Completion Timeout) ends the tester: the endpoint went silent.
//-------------------------------------------------------------

#define CFG_RACE_DEFAULT      4000
#define CFG_RACE_GAP          8
#define CFG_RACE_REPORT       10000           // a progress line every CFG_RACE_REPORT memory reads
#define CFG_RACE_ERR_MAX      8               // error lines printed, at most

#define CFG_RACE_DW           16              // a memory read's DWs, at most (1 to 16, random)

static int cfg_race_reads = 0;
static int cfg_race_gap   = CFG_RACE_GAP;
static int cfg_race_dw    = CFG_RACE_DW;

static void CfgRace(pcieModelClass *pcie)
{
    if (cfg_race_reads <= 0)
    {
        return;
    }

    // BAR0 and BAR2, if placed with a scratch span, filled with random data
    int      bars[2];
    int      nbars = 0;
    uint32_t span[FW_NUM_BARS];
    static uint8_t fill[FW_NUM_BARS][EP_SCRATCH_BYTES];
    for (int b = 0; b < FW_NUM_BARS; b += 2)
    {
        span[b] = ((bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES) & ~3u;
        if (b < 4 && bar_base[b] && span[b] >= 4)
        {
            bars[nbars++] = b;
        }
    }
    if (!nbars)
    {
        VPrint("===> RC model: cfg race not run: no BAR0 or BAR2 placed with memory to read\n");
        return;
    }
    for (int i = 0; i < nbars; i++)
    {
        int b = bars[i];
        for (uint32_t off = 0; off < span[b]; off += a7rc_mps)
        {
            uint32_t  len = (span[b] - off < a7rc_mps) ? span[b] - off : a7rc_mps;
            PktData_t buf[MPS_MAX];
            for (uint32_t k = 0; k < len; k++)
            {
                fill[b][off + k] = (uint8_t)Rand(256);
                buf[k]           = fill[b][off + k];
            }
            pcie->memWrite(bar_base[b] + off, buf, len, 0, FW_REQUESTER_ID, SEND);
        }
    }

    // The config space before the stream
    uint32_t hdr[CFG_SWEEP_DWS];
    for (int k = 0; k < CFG_SWEEP_DWS; k++)
    {
        hdr[k] = 0;
        Request(pcie, TL_CFGRD0, FW_EP | (4 * k), 0, &hdr[k], 0, "cfg race: config space before the stream");
    }

    enum { T_FREE, T_MEM, T_CFG };
    int      kind[MIX_MAX_OUT];
    int      what[MIX_MAX_OUT];                 // T_MEM: BAR and DW offset (b << 16 | dw); T_CFG: the DW
    uint32_t want[MIX_MAX_OUT];                 // T_CFG: the DW before the stream
    int      lens[MIX_MAX_OUT];                 // T_MEM: its DWs
    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        kind[t]   = T_FREE;
        issued[t] = ChkTagGen(t);
    }
    auto busy = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };

    int      mem_sent = 0, mem_done = 0, cfg_sent = 0, cfg_done = 0, cfg_dense = 0, cfg_out = 0;
    int      dw_max = (cfg_race_dw < 1) ? 1 : (cfg_race_dw > 16) ? 16 : cfg_race_dw;
    dw_max          = ((int)ReqMax(4 * dw_max) / 4 < dw_max) ? (int)ReqMax(4 * dw_max) / 4 : dw_max;
    int      bad = 0, since = 0, gap = cfg_race_gap ? (int)Rand(2 * cfg_race_gap + 1) : 0, reg = 0, tag = 0;
    uint64_t after_min = ~0ull, after_max = 0;
    uint32_t after_seen[64] = {0};               // the times after the Completion before, in 4 ns steps, up to 8 us
    auto     err = [&](const int t, const char *msg) {
        if (++bad <= CFG_RACE_ERR_MAX)
        {
            char where[64];
            if (kind[t] == T_MEM)
            {
                snprintf(where, sizeof(where), "memory read of BAR%d + 0x%03x", what[t] >> 16, 4 * (what[t] & 0xffff));
            }
            else
            {
                snprintf(where, sizeof(where), "config read of DW %03xh", 4 * what[t]);
            }
            VPrint("**** ERROR: RC model: cfg race: %s (tag %d): %s\n", where, t, msg);
        }
        errors++;
    };

    // A request completed: check its status and data
    auto retire = [&](const int t) {
        bool     seen = (cpl_tag_seen >> t) & 1;
        int      st   = cpl_tag_status[t];
        uint32_t v    = cpl_tag_data[t];
        char     msg[96];
        if (!seen || st != CPL_SUCCESS)
        {
            snprintf(msg, sizeof(msg), "Completion status %d, not Successful", st);
            err(t, seen ? msg : "no Completion");
        }
        else if (kind[t] == T_MEM)
        {
            const uint8_t *exp = &fill[what[t] >> 16][4 * (what[t] & 0xffff)];
            for (int i = 0; i < 4 * lens[t]; i++)
            {
                if (cpl_tag_bytes[t][i] != exp[i])
                {
                    snprintf(msg, sizeof(msg), "%d DW, byte %d 0x%02x, expected 0x%02x", lens[t], i, cpl_tag_bytes[t][i], exp[i]);
                    err(t, msg);
                    break;
                }
            }
        }
        else if (kind[t] == T_CFG)
        {
            v = __builtin_bswap32(v);             // configuration data travels little-endian
            if ((v == 0xffffffff && want[t] != 0xffffffff) || (what[t] < 16 && v != want[t]))
            {
                snprintf(msg, sizeof(msg), "0x%08x, before the stream 0x%08x", v, want[t]);
                err(t, msg);
            }
            uint64_t a = cpl_tag_after[t];
            after_min  = (a < after_min) ? a : after_min;
            after_max  = (a > after_max) ? a : after_max;
            if (a / 4 < 64 * 32)
            {
                after_seen[a / 4 / 32] |= 1u << (a / 4 % 32);
            }
        }
        if (kind[t] == T_CFG)
        {
            cfg_done++;
            cfg_out--;
        }
        else
        {
            mem_done++;
        }
        kind[t] = T_FREE;
    };
    auto free_tag = [&]() {
        for (int k = 0; k < MIX_MAX_OUT; k++, tag = (tag + 1) % MIX_MAX_OUT)
        {
            if (kind[tag] == T_FREE && !busy(tag))
            {
                return true;
            }
        }
        return false;
    };
    auto issue = [&](const int k) {
        kind[tag] = k;
        cpl_tag_seen &= ~(1u << tag);
        issued[tag]++;
        if (k == T_CFG)
        {
            what[tag] = reg;
            want[tag] = hdr[reg];
            pcie->cfgRead(FW_EP | (4 * reg), 4, tag, FW_REQUESTER_ID, SEND);
            reg = (reg + 1) % CFG_SWEEP_DWS;
            stim[S_CFG_RACE_CFG]++;
        }
        else
        {
            int      b  = bars[Rand(nbars)];
            uint32_t dw = Rand(span[b] / 4);
            // 1 to dw_max DWs, within a 64-byte block: one Completion
            int room  = 16 - (int)(dw % 16);
            room      = (room < (int)(span[b] / 4 - dw)) ? room : (int)(span[b] / 4 - dw);
            room      = (room < dw_max) ? room : dw_max;
            what[tag] = (b << 16) | dw;
            lens[tag] = 1 + (int)Rand(room);
            pcie->memRead(bar_base[b] + 4 * dw, 4 * lens[tag], tag, FW_REQUESTER_ID, SEND);
            stim[S_CFG_RACE_RD]++;
        }
        tag = (tag + 1) % MIX_MAX_OUT;
    };

    uint64_t t0_ns   = GetLinkTimeNs(rc_node);
    uint64_t last_ns = t0_ns;                   // the last Completion
    while (mem_sent < cfg_race_reads || mem_done + cfg_done < mem_sent + cfg_sent)
    {
        for (int t = 0; t < MIX_MAX_OUT; t++)
        {
            if (kind[t] != T_FREE && !busy(t))
            {
                retire(t);
                last_ns = GetLinkTimeNs(rc_node);
            }
        }

        bool dense = !cfg_race_gap || 2 * mem_sent >= cfg_race_reads;
        bool sent  = false;
        if (mem_sent < cfg_race_reads && !cfg_out && (dense || since >= gap) && free_tag())
        {
            if (!dense)
            {
                uint32_t ticks = Rand(8);
                if (ticks)
                {
                    LinkIdle(ticks, rc_node);
                }
                gap = (int)Rand(2 * cfg_race_gap + 1);
            }
            issue(T_CFG);
            cfg_sent++;
            cfg_dense += dense;
            cfg_out++;
            since = 0;
            sent  = true;
        }
        if (mem_sent < cfg_race_reads && free_tag())
        {
            issue(T_MEM);
            mem_sent++;
            since++;
            sent = true;
            if (!(mem_sent % CFG_RACE_REPORT))
            {
                VPrint("---> RC model: cfg race: %d of %d memory reads, %d config reads\n", mem_sent, cfg_race_reads, cfg_sent);
            }
        }
        if (!sent)
        {
            LinkIdle(1, rc_node);
            if (GetLinkTimeNs(rc_node) >= last_ns + FW_CPL_TIMEOUT_NS)
            {
                int mem_out = mem_sent - mem_done;
                VPrint("**** ERROR: RC model: cfg race: the endpoint went silent after %d memory reads and %d config reads: "
                       "%d memory and %d config read(s) without a Completion for %.2f ms (a Completion Timeout)\n",
                       mem_done, cfg_done, mem_out, cfg_out, FW_CPL_TIMEOUT_NS / 1e6);
                errors++;
                CplLost("the cfg race", true);
                return;
            }
        }
    }
    double us = (GetLinkTimeNs(rc_node) - t0_ns) / 1000.0;

    // The endpoint still answers
    uint32_t id = 0, rd = 0;
    int      b  = bars[0];
    Request(pcie, TL_CFGRD0, FW_EP | CFG_ID, 0, &id, 0, "cfg race: ID after the stream");
    Request(pcie, TL_MRD32, (uint32_t)bar_base[b], 0, &rd, 0, "cfg race: BAR read after the stream");
    uint32_t rd_want = ((uint32_t)fill[b][0] << 24) | (fill[b][1] << 16) | (fill[b][2] << 8) | fill[b][3];
    if (id != hdr[0] || rd != rd_want)
    {
        VPrint("**** ERROR: RC model: cfg race: after the stream, ID 0x%08x (0x%08x before), BAR%d 0x%08x (0x%08x expected)\n",
               id, hdr[0], b, rd, rd_want);
        errors++;
    }

    int distinct = 0;
    for (uint32_t w : after_seen)
    {
        distinct += __builtin_popcount(w);
    }
    VPrint("===> RC model: cfg race: %d memory reads of 1-%d DW (BAR%d%s), %d config reads among them (%d at random gaps, %d dense), "
           "%d bad, in %.1f us, %.3f reads/us\n", mem_done, dw_max, bars[0], (nbars > 1) ? " and BAR2" : "", cfg_done,
           cfg_done - cfg_dense, cfg_dense, bad, us, (mem_done + cfg_done) / us);
    VPrint("===> RC model: cfg race: config Completions %llu to %llu ns after the Completion before them, %d distinct times (4 ns steps)\n",
           (unsigned long long)after_min, (unsigned long long)after_max, distinct);
}

static void CfgRaceCase(pcieModelClass *pcie)    // CASE=cfg-race: the default length unless make CFG_RACE=N
{
    cfg_race_reads = cfg_race_reads ? cfg_race_reads : CFG_RACE_DEFAULT;
    CfgRace(pcie);
}

//-------------------------------------------------------------
// Stream()
//
// The tester: a long transfer each way on every BAR that answers fast enough,
// as a DMA or a hardware burst would.
//   Writes: Max_Payload_Size, back to back, for stream_us of link time
//     (make STREAM=US, A7RC_STREAM; default STREAM_US; 0 skips it).
//   Reads: STREAM_RD_BYTES each, STREAM_RD_OUT outstanding, for as long.
// The reads get the written data (TL.ORDER). The endpoint's Acks, UpdateFCs
// and replay buffer must work at the line's rate.
//
// CPU first, on every BAR: STREAM_CPU_N writes of 4, 8 and 64 bytes
// (write-combined), back to back, timed until a read behind them is back
// (less one read's own time). Then as many reads, one at a time (the ===> CPU
// line). Then one read: a BAR served by firmware, slower than STREAM_SLOW_NS,
// is left out of the stream.
//
// EP_STREAM_HOLD: the endpoint asks for so many reads (32 at most) with the
// RC's Acks held past its replay timer. It then replays all it sent, from its
// buffer, with no gap between TLPs, for longer than the SKP interval. One
// that fits its SKP Ordered Sets only into gaps starves them (PL.SKP). Not for
// every endpoint: one that keeps more TLPs than it can send within its replay
// timer replays again before it is through.
//
// EP_STREAM_MIN_WR, EP_STREAM_MIN_RD: the MB/s the endpoint must reach on its
// fastest BAR (Gen1 x1), stated in its A7RC_EP_EXPECT file.
//-------------------------------------------------------------

#define STREAM_US             60
#define STREAM_RD_BYTES       512
#define STREAM_RD_OUT         8
#define STREAM_SLOW_NS        20000
#define STREAM_MAX_BYTES      65536           // each way, at most
#define STREAM_CPU_N          32             // CPU accesses timed, each size and way

static int stream_us = STREAM_US;

// The host behind the RC: make RC_HOST=name (A7RC_HOST). Each setting also
// on its own: A7RC_HOST_RD_NS, A7RC_HOST_RD_INFLIGHT, A7RC_HOST_WR_NS,
// A7RC_HOST_CPL_NS, A7RC_HOST_CPL_BYTES (README.md, Host profiles).
// The CPU, for Stream()'s CPU lines:
//   rd_ns: what the host adds to a CPU read's round trip (the CPU, its
//     interconnect and the root port). Spent before the read leaves the RC;
//     the Completion reaches the CPU at once.
//   rd_inflight: the CPU's reads in flight when it reads an array of 4- or
//     8-byte words (a further ===> CPU line when above 1). 64-byte reads stay
//     one at a time.
//   wr_ns: the least time from one CPU posted write to the next.
// Its memory, for the endpoint's reads (its DMA):
//   cpl_ns: from the endpoint's MRd to its first Completion. Each read
//     waits on its own, so reads in flight overlap.
//   cpl_bytes: the largest Completion, 64 to 512 (0: Max_Payload_Size);
//     splits end on multiples of it, so on the RCB (2.3.1.1)
// The link as the host sets it (make MPS=, ACK=, INITFC= override):
//   mps: the root port's Max_Payload_Size at reset, as its driver sets it
//     (make RP_MPS=N)
//   ack_ticks: its Ack delay in symbol times (0: the link's)
//   initfc: its credits, as make INITFC=N (-1: by seed)
// Its spread, for the DMA stages (host_dma.h; README.md, Host profiles):
//   irq_ns: an MSI to its handler's first access (0: at once)
//   fc_ns: its UpdateFCs held back, then sent together, this far apart (0:
//     as they come)
//   fc_eager: the types (FC_HOLD_* bits) that get an UpdateFC for each
//     credit freed, not only when they run out or on the timer (SetFcEager())
//   cpl_hist, irq_hist: the latencies as a histogram, "ns:weight,..."
//     (nullptr: cpl_ns, irq_ns always). A measured one goes here.
//   fc_stall_ns, fc_stall_period_ns: no UpdateFC-P for fc_stall_ns in every
//     period (SetFcStall()), as a CM5 in a night soak, 65 us once a second
//     (0: off, but in cm5_throttled; make FC_STALL_NS=, FC_STALL_PERIOD_NS=)
// Without RC_HOST: max_perf's host times, CPU reads one at a time, and the
// link by seed (the tester's coverage).
struct HostProfile
{
    const char *name;
    int         rd_ns;
    int         rd_inflight;
    int         wr_ns;
    int         cpl_ns;
    int         cpl_bytes;
    uint32_t    mps;
    int         ack_ticks;
    int         initfc;
    int         irq_ns;
    int         fc_ns;
    uint32_t    fc_eager;
    const char *cpl_hist;
    const char *irq_hist;
    int         mps_policy;     // MPS_POL_*: how it sets MPS and MRRS (make MPS_POLICY=)
    uint32_t    rp_mpss;        // its root port's Max_Payload_Size Supported
    int         fc_stall_ns;
    int         fc_stall_period_ns;
};
static const HostProfile host_profiles[] = {
    // no host limit: our endpoint's own rates
    {"max_perf", 0,   32, 0,   0,    0,   MPS_MAX, 0,    1, 0, 0, 0,          nullptr, nullptr, MPS_POL_MAX,     MPS_MAX, 0, 0},
    // a Cortex-A76 host (Raspberry Pi CM5), Gen1 x1: fitted to its board.
    // CplDs of MPS (brcmstb RCB_MPS_MODE 1): the board's DMA of 2026-12-24
    // moves 224.0 MB/s host to EP, 190.3 at MRRS 256. Its RCB of 64 only
    // aligns the splits; it is not the CplD size (2.3.1.1). For each MRd an
    // Ack and an UpdateFC-NP, as counted on the board. MRRS 256 pins the
    // memory read latency: 1050 ns. Linux's default MPS policy; its root
    // port at 256 (not yet confirmed: may be 512), Supported 512
    {"cm5_rpi",  950, 5,  204, 1050, 0,   256,     250,  0, 0, 0, FC_HOLD_NP, nullptr, nullptr, MPS_POL_DEFAULT, 512,     0, 0},
    // the same CM5 about 1.5 times slower (hot, throttled), and its night
    // soak's credit stall, 65 us, once every 2 ms, not a second (CASE=cm5-soak)
    {"cm5_throttled", 1425, 5, 306, 1575, 0, 256,  375,  0, 0, 0, FC_HOLD_NP, nullptr, nullptr, MPS_POL_DEFAULT, 512,     65000, 2000000},
    // an x86 desktop Root Port, Gen1 x1: estimated, not fitted to a board
    {"linux_pc", 550, 1,  0,   550,  64,  256,     0,    0, 0, 0, 0,          nullptr, nullptr, MPS_POL_DEFAULT, 256,     0, 0},
};
static HostProfile host = {"", 0, 1, 0, 0, 0, 128, 0, -1, 0, 0, 0, nullptr, nullptr, MPS_POL_SEED, MPS_MAX, 0, 0};    // RC_HOST not given

// The latency spread: bins of a histogram, drawn per request (per MSI) from
// their own generator, so the tester's stimulus stays as it was
struct LatBin
{
    int      ns;
    unsigned w;
};
static std::vector<LatBin> cpl_bins, irq_bins;
static std::mt19937        lat_rng;
static uint64_t            lat_drawn = 0, lat_slow = 0;   // Completions drawn, those above cpl_ns

// "ns:weight,..." into 'v'; false (and an error) if malformed
static bool LatParse(const char *s, std::vector<LatBin> &v, const char *what)
{
    v.clear();
    while (s && *s)
    {
        char *e;
        long  ns = strtol(s, &e, 10);
        long  w  = (*e == ':') ? strtol(e + 1, &e, 10) : -1;
        if (ns < 0 || w <= 0 || (*e && *e != ','))
        {
            VPrint("**** ERROR: RC model: %s: \"ns:weight,...\" expected at \"%s\"\n", what, s);
            errors++;
            v.clear();
            return false;
        }
        v.push_back({(int)ns, (unsigned)w});
        s = *e ? e + 1 : e;
    }
    return true;
}

// One latency from 'v'; 'fixed' without bins
static int LatDraw(const std::vector<LatBin> &v, const int fixed)
{
    if (v.empty())
    {
        return fixed;
    }
    unsigned sum = 0;
    for (const LatBin &b : v)
    {
        sum += b.w;
    }
    unsigned r = (unsigned)(lat_rng() % sum);
    for (const LatBin &b : v)
    {
        if (r < b.w)
        {
            return b.ns;
        }
        r -= b.w;
    }
    return v.back().ns;
}

// The checker's packet hook: each MRd of the endpoint's gets its own latency
static pcieModelClass *lat_pcie = nullptr;

static void HostCplHook(const pPkt_t pkt, const int rx)
{
    if (!rx || pkt->seq == DLLP_SEQ_ID)
    {
        return;
    }
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (type != TL_MRD32 && type != TL_MRD64)
    {
        return;
    }
    int ns = LatDraw(cpl_bins, host.cpl_ns);
    lat_drawn++;
    lat_slow += ns > host.cpl_ns;
    lat_pcie->configurePcie(CONFIG_CPL_DELAY_RATE, ns * ((GetLinkSpeed(rc_node) == 2) ? 500 : 250) / 1000);
}

// The host's memory for the endpoint's reads: the latency, in symbol times,
// and the Completion size (512: Max_Payload_Size, which the model keeps to)
static void SetHostCpl(pcieModelClass *pcie)
{
    if (!*host.name && !host.cpl_ns && !host.cpl_bytes && cpl_bins.empty())
    {
        return;                                 // the model's default: at once, 128 bytes
    }
    int split = host.cpl_bytes ? host.cpl_bytes : 512;
    int ticks = host.cpl_ns * ((GetLinkSpeed(rc_node) == 2) ? 500 : 250) / 1000;
    pcie->configurePcie(CONFIG_CPL_SPLIT_BYTES, split);
    pcie->configurePcie(CONFIG_CPL_DELAY_RATE, ticks);
    VPrint("===> RC model: host %s: the endpoint's reads answered after %d ns, in Completions of %s bytes at most\n",
           *host.name ? host.name : "max_perf", host.cpl_ns, host.cpl_bytes ? std::to_string(split).c_str() : "MPS");
    if (!cpl_bins.empty())
    {
        lat_pcie = pcie;
        ChkPktHook(HostCplHook);
        std::string h;
        for (const LatBin &b : cpl_bins)
        {
            h += (h.empty() ? "" : ", ") + std::to_string(b.ns) + " ns x" + std::to_string(b.w);
        }
        VPrint("===> RC model: host %s: read latency drawn per request: %s\n", *host.name ? host.name : "max_perf", h.c_str());
    }
}

// The host's credit stalls (make FC_STALL_NS=, FC_STALL_PERIOD_NS=; the
// profile's fc_stall_*): no UpdateFC of the types held for FC_STALL_NS in
// every FC_STALL_PERIOD_NS, the first FC_STALL_START_NS after enumeration
// (default: one period). FC_STALL_TYPES: p (default), np, cpl, comma-
// separated, or all. The credits are freed meanwhile; each stall's end
// returns them all (SetFcStall()). Off by default
static uint64_t fc_stall_t0 = 0;                // the first stall, link time
static uint32_t fc_stall_types = FC_HOLD_P;

static void SetHostFcStall(void)
{
    auto env_u = [](const char *var, const uint64_t dflt) {
        const char *e = getenv(var);
        return (e && *e) ? strtoull(e, NULL, 10) : dflt;
    };
    host.fc_stall_ns        = (int)env_u("A7RC_FC_STALL_NS", host.fc_stall_ns);
    host.fc_stall_period_ns = (int)env_u("A7RC_FC_STALL_PERIOD_NS", host.fc_stall_period_ns);
    const char *ty = getenv("A7RC_FC_STALL_TYPES");
    if (ty && *ty)
    {
        fc_stall_types = !strcmp(ty, "all") ? FC_HOLD_ALL : 0;
        for (const char *s = ty; *s && !fc_stall_types;)
        {
            size_t n = strcspn(s, ",");
            fc_stall_types |= (n == 1 && *s == 'p') ? FC_HOLD_P : (n == 2 && !strncmp(s, "np", 2)) ? FC_HOLD_NP
                            : (n == 3 && !strncmp(s, "cpl", 3)) ? FC_HOLD_CPL : 0;
            s += n + (s[n] == ',');
        }
        if (!fc_stall_types)
        {
            VPrint("**** ERROR: RC model: A7RC_FC_STALL_TYPES=%s: p, np, cpl (comma-separated) or all\n", ty);
            errors++;
            fc_stall_types = FC_HOLD_P;
        }
    }
    if (host.fc_stall_ns <= 0 || host.fc_stall_period_ns <= host.fc_stall_ns)
    {
        if (host.fc_stall_ns > 0)
        {
            VPrint("**** ERROR: RC model: FC_STALL_NS=%d needs FC_STALL_PERIOD_NS above it (got %d)\n", host.fc_stall_ns,
                   host.fc_stall_period_ns);
            errors++;
        }
        host.fc_stall_ns = 0;
        return;
    }
    const uint64_t start = env_u("A7RC_FC_STALL_START_NS", host.fc_stall_period_ns);
    const int      tick  = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;   // ns a symbol time
    fc_stall_t0          = GetLinkTimeNs(rc_node) + start;
    SetFcStall(host.fc_stall_ns / tick, host.fc_stall_period_ns / tick, (uint32_t)(start / tick), fc_stall_types, rc_node);
    VPrint("===> RC model: host %s: no UpdateFC%s%s%s for %d ns every %d ns, the first at %.1f us (make FC_STALL_NS=, "
           "FC_STALL_PERIOD_NS=)\n", *host.name ? host.name : "max_perf", (fc_stall_types & FC_HOLD_P) ? " P" : "",
           (fc_stall_types & FC_HOLD_NP) ? " NP" : "", (fc_stall_types & FC_HOLD_CPL) ? " Cpl" : "", host.fc_stall_ns,
           host.fc_stall_period_ns, fc_stall_t0 / 1000.0);
}

// The stall a link time is in (stall k from fc_stall_t0 on), or -1
static int64_t FcStallAt(const uint64_t ns)
{
    if (!host.fc_stall_ns || ns < fc_stall_t0)
    {
        return -1;
    }
    uint64_t k = (ns - fc_stall_t0) / host.fc_stall_period_ns;
    return (ns - fc_stall_t0 - k * host.fc_stall_period_ns < (uint64_t)host.fc_stall_ns) ? (int64_t)k : -1;
}

// The source probe (make SRC_MBS=r,...; A7RC_SRC_MBS), for the endpoint's
// DMA from a source of its own (host_dma.h, EP to host): a source at each
// rate r (MB/s) in front of the endpoint's DMA, and its queue: the bytes it
// makes less the endpoint's MemWr the RC takes (Lindley's recursion, at each
// MemWr). The endpoint's own source sends as fast as the link takes it, so
// what the RC takes is the link's rate. The queue is all the buffering a
// source at r needs, the DMA's own FIFO with it. Per stall: its peak, and the
// time to empty again after the stall ends. SRC_FIFO=bytes, the card's FIFO
// (default 16 KB): a window whose peak is over it fails SRC.OVERFLOW, the
// frames a camera would cut. Peak about R x G + 256 bytes, G about the
// stall less 19 us (README.md, FIFO in front of the DMA)
#define SRC_FIFO_DEFAULT      16384
struct SrcQ
{
    double   mbs, q, peak, peak_all;            // bytes
    uint64_t empty_ns, drain_max;               // the queue last empty; the longest drain after a stall
    bool     draining;
};
static std::vector<SrcQ> src_q;
static bool              src_on   = false;
static uint64_t          src_ns   = 0, src_fifo = 0;
static int64_t           src_win  = -1;         // the stall window open
static unsigned          src_over = 0, src_wins = 0;
static bool              src_parsed = false;

static void SrcWinEnd(void)
{
    if (src_win < -1)
    {
        return;                                 // none open yet
    }
    std::string s;
    bool        over = false;
    for (SrcQ &r : src_q)
    {
        char b[96];
        snprintf(b, sizeof b, "%s%.0f MB/s %.0f bytes%s", s.empty() ? "" : ", ", r.mbs, r.peak, r.draining ? " (not empty yet)" : "");
        s += b;
        over |= src_fifo && r.peak > src_fifo;
        r.peak_all = std::max(r.peak_all, r.peak);
        r.peak     = 0;
    }
    if (src_win >= 0)                           // a stall's window; -1: before the first, or none
    {
        src_over += over;
        src_wins++;
        VPrint("===> Source probe: stall %lld: peak %s\n", (long long)src_win, s.c_str());
    }
    if (src_fifo)                               // SRC.OVERFLOW, every window
    {
        char msg[256];
        snprintf(msg, sizeof msg, "source probe, %s %lld: peak %s, over the FIFO of %llu bytes (SRC_FIFO): data lost",
                 src_win >= 0 ? "stall" : "before the first stall, window", (long long)src_win, s.c_str(),
                 (unsigned long long)src_fifo);
        ChkSrcOverflow(!over, msg);
    }
}

static void SrcHook(const pPkt_t pkt, const int rx)
{
    if (pkt->seq == DLLP_SEQ_ID)
    {
        // self-check: no UpdateFC of a stalled type well inside a stall (2.5 us: one queued
        // before it may wait behind a TLP of 512 bytes at Gen1)
        int t = pkt->data[1] & 0xff, base = t & 0xf8;
        uint64_t now = GetLinkTimeNs(rc_node);
        if (!rx && (t & 7) == 0 && (base == DL_UPDATEFC_P || base == DL_UPDATEFC_NP || base == DL_UPDATEFC_CPL) &&
            (fc_stall_types & (1u << ((base >> 4) & 3))) && FcStallAt(now) >= 0 && FcStallAt(now - 2500) == FcStallAt(now))
        {
            VPrint("**** ERROR: RC model self-check at %.3f us: an UpdateFC (type 0x%02x) in credit stall %lld\n", now / 1000.0,
                   t, (long long)FcStallAt(now));
            errors++;
        }
        return;
    }
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (!src_on || !rx || (type != TL_MWR32 && type != TL_MWR64))
    {
        return;
    }
    uint64_t now   = GetLinkTimeNs(rc_node);
    uint32_t bytes = (GET_TLP_LENGTH(pkt->data) ? GET_TLP_LENGTH(pkt->data) : 1024) * 4;
    int64_t  w     = host.fc_stall_ns ? (int64_t)((now < fc_stall_t0) ? -1 : (now - fc_stall_t0) / host.fc_stall_period_ns) : -1;
    if (w != src_win)
    {
        SrcWinEnd();
        src_win = w;
    }
    if (!src_ns)
    {
        src_ns = now;                           // the source starts with the first MemWr: no start-up latency
    }
    uint64_t stall_end = (w >= 0) ? fc_stall_t0 + w * host.fc_stall_period_ns + host.fc_stall_ns : 0;
    for (SrcQ &r : src_q)
    {
        r.q   += r.mbs * (double)(now - src_ns) / 1000.0;   // MB/s = bytes a us
        r.peak = std::max(r.peak, r.q);
        r.q    = std::max(0.0, r.q - bytes);
        r.draining |= w >= 0 && r.q > 0 && src_ns < stall_end;   // the gap reached into the stall
        if (r.draining && r.q == 0 && now >= stall_end)
        {
            r.draining  = false;
            r.drain_max = std::max(r.drain_max, now - stall_end);
        }
    }
    src_ns = now;
}

// On while the endpoint's source runs (HdDrive()); off prints the summary
static void SrcProbe(const bool on, const char *what)
{
    // the environment read once (src_parsed false: again, SrcSoak())
    if (!src_parsed)
    {
        src_parsed = true;
        src_q.clear();
        const char *e = getenv("A7RC_SRC_MBS");
        for (const char *s = e; s && *s;)
        {
            char  *x;
            double v = strtod(s, &x);
            if (x == s || v <= 0)
            {
                VPrint("**** ERROR: RC model: A7RC_SRC_MBS=%s: MB/s, comma-separated\n", e);
                errors++;
                break;
            }
            src_q.push_back({v, 0, 0, 0, 0, 0, false});
            s = (*x == ',') ? x + 1 : x;
        }
        const char *f = getenv("A7RC_SRC_FIFO");
        src_fifo      = (f && *f) ? strtoull(f, NULL, 10) : SRC_FIFO_DEFAULT;   // 0: not judged
        ChkPktHook(SrcHook);                    // also the stalls' self-check
    }
    if (src_q.empty())
    {
        return;
    }
    if (on)
    {
        for (SrcQ &r : src_q)
        {
            r = {r.mbs, 0, 0, 0, 0, 0, false};
        }
        src_ns   = 0;                           // set by the first MemWr
        src_win  = -2;                          // the first MemWr opens a window
        src_over = src_wins = 0;
        src_on   = true;
        return;
    }
    SrcWinEnd();
    src_on = false;
    for (const SrcQ &r : src_q)
    {
        char d[64];
        snprintf(d, sizeof d, r.drain_max ? "empty again %.1f us after a stall at most" : r.draining ? "not empty again by the end"
                 : "no stall drained", r.drain_max / 1000.0);
        VPrint("===> Source probe, %s: a source at %.0f MB/s needs %.0f bytes (%.1f us of it), %s\n", what, r.mbs, r.peak_all,
               r.peak_all / r.mbs, d);
    }
    if (src_fifo)
    {
        VPrint("===> Source probe, %s: %u of %u stalls over a FIFO of %llu bytes\n", what, src_over, src_wins,
               (unsigned long long)src_fifo);
    }
}

// Waits until link time 'ns'
static void WaitUntilNs(const uint64_t ns)
{
    while (GetLinkTimeNs(rc_node) < ns)
    {
        LinkIdle(1, rc_node);
    }
}

static void Stream(pcieModelClass *pcie)
{
    if (stream_us <= 0)
    {
        return;
    }
    FaultMark("the RC streams writes, then reads, back to back");

    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy  = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };
    // Waits until fewer than 'out' reads are outstanding; false: the endpoint went silent
    auto room  = [&](const int out) {
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (nbusy() >= out && GetLinkTimeNs(rc_node) < t0 + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        return nbusy() < out;
    };
    auto read  = [&](const uint64_t addr, const int len) {
        int tag = 0;
        while (busy(tag))
        {
            tag++;
        }
        issued[tag]++;
        pcie->memRead(addr, len, tag, FW_REQUESTER_ID, SEND);
    };

    double best_wr = 0, best_rd = 0;
    for (int b = 0; b < FW_NUM_BARS; b++)
    {
        uint32_t span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;   // filled by Mix()
        if (span < STREAM_RD_BYTES || ReqMax(STREAM_RD_BYTES) < STREAM_RD_BYTES)
        {
            continue;
        }
        bool ok = room(1);

        // As a CPU: 4 and 8 bytes a TLP (loads and stores), 64 (stores
        // write-combined, a cache line). Writes back to back until a read
        // behind them completes; reads one at a time. Every BAR, slow ones too.
        static const int cpu_len[] = {4, 8, 64};
        uint64_t         rd4       = 0;           // a 4-byte read's own time
        for (int len : cpu_len)
        {
            if (!ok || ReqMax(len) < (uint32_t)len)
            {
                continue;
            }
            uint64_t c0 = GetLinkTimeNs(rc_node);
            uint64_t w0 = c0;                       // the last write's issue
            for (int i = 0; i < STREAM_CPU_N; i++)
            {
                PktData_t buf[64];
                for (int k = 0; k < len; k++)
                {
                    buf[k] = Rand(256);
                }
                if (i)
                {
                    WaitUntilNs(w0 + host.wr_ns);
                }
                w0 = GetLinkTimeNs(rc_node);
                pcie->memWrite(bar_base[b] + i * len % span, buf, len, 0, FW_REQUESTER_ID, SEND);
            }
            read(bar_base[b], 4);                   // completes behind the writes (a probe: no host time)
            ok = room(1);
            uint64_t c1r = GetLinkTimeNs(rc_node);
            for (int i = 0; ok && i < STREAM_CPU_N; i++)
            {
                WaitUntilNs(GetLinkTimeNs(rc_node) + host.rd_ns);
                read(bar_base[b] + i * len % span, len);
                ok = room(1);
            }
            uint64_t c2 = GetLinkTimeNs(rc_node);
            if (!ok)
            {
                VPrint("**** ERROR: RC model: CPU reads on BAR%d: the endpoint went silent\n", b);
                errors++;
                CplLost("the CPU reads", true);
            }
            // The writes' time: until the 4-byte read behind them is back, less its own time
            uint64_t rd = (c2 - c1r) / STREAM_CPU_N;
            rd4         = (len == 4) ? ((rd > (uint64_t)host.rd_ns) ? rd - host.rd_ns : 0) : rd4;
            uint64_t wr = c1r - c0;
            wr          = (wr > 2 * rd4) ? wr - rd4 : wr;
            VPrint("===> CPU: BAR%d, %d-byte TLPs: writes %.2f MB/s, reads one at a time %.2f MB/s\n", b, len,
                   STREAM_CPU_N * len * 1000.0 / wr, STREAM_CPU_N * len * 1000.0 / (c2 - c1r));

            // An array read: host.rd_inflight reads in the CPU's hands, each
            // leaving the RC host.rd_ns after the CPU issued it
            if (ok && host.rd_inflight > 1 && len <= 8)
            {
                uint64_t due[STREAM_CPU_N];
                int      cpu  = 0;                  // reads the CPU issued
                int      sent = 0;                  // reads on the link
                uint64_t c3   = GetLinkTimeNs(rc_node);
                uint64_t last = c3;                 // the last progress
                while (ok && (sent < STREAM_CPU_N || nbusy()))
                {
                    uint64_t now = GetLinkTimeNs(rc_node);
                    if (cpu < STREAM_CPU_N && cpu - sent + nbusy() < host.rd_inflight)
                    {
                        due[cpu++] = now + host.rd_ns;
                    }
                    else if (sent < cpu && now >= due[sent])
                    {
                        read(bar_base[b] + sent * len % span, len);
                        sent++;
                        last = now;
                    }
                    else
                    {
                        LinkIdle(1, rc_node);
                        ok = GetLinkTimeNs(rc_node) < last + FW_CPL_TIMEOUT_NS;
                    }
                }
                uint64_t c4 = GetLinkTimeNs(rc_node);
                if (!ok)
                {
                    VPrint("**** ERROR: RC model: CPU reads in flight on BAR%d: the endpoint went silent\n", b);
                    errors++;
                    CplLost("the CPU reads in flight", true);
                }
                VPrint("===> CPU: BAR%d, %d-byte TLPs: reads, %d in flight %.2f MB/s\n", b, len, host.rd_inflight,
                       STREAM_CPU_N * len * 1000.0 / (c4 - c3));
            }
        }

        uint64_t t0 = GetLinkTimeNs(rc_node);
        read(bar_base[b], STREAM_RD_BYTES);
        ok = ok && room(1);
        uint64_t one = GetLinkTimeNs(rc_node) - t0;
        if (ok && one > STREAM_SLOW_NS)
        {
            VPrint("===> Stream: BAR%d takes %.1f us for a read of %d bytes: left out\n", b, one / 1000.0, STREAM_RD_BYTES);
            continue;
        }

        uint32_t wr = 0, rd = 0;
        t0 = GetLinkTimeNs(rc_node);
        while (ok && wr < STREAM_MAX_BYTES && GetLinkTimeNs(rc_node) < t0 + 1000 * stream_us)
        {
            PktData_t buf[MPS_MAX];
            for (uint32_t i = 0; i < a7rc_mps; i++)
            {
                buf[i] = Rand(256);
            }
            pcie->memWrite(bar_base[b] + wr % span, buf, a7rc_mps, 0, FW_REQUESTER_ID, SEND);
            wr += a7rc_mps;
            stim[S_STREAM_WR]++;
        }
        if (ok)
        {
            read(bar_base[b], 4);               // completes behind the writes
            ok = room(1);
        }
        double wr_mbs = wr * 1000.0 / (GetLinkTimeNs(rc_node) - t0);

        t0 = GetLinkTimeNs(rc_node);
        while (ok && rd < STREAM_MAX_BYTES && GetLinkTimeNs(rc_node) < t0 + 1000 * stream_us)
        {
            ok = room(STREAM_RD_OUT);
            if (ok)
            {
                read(bar_base[b] + rd % (span / STREAM_RD_BYTES * STREAM_RD_BYTES), STREAM_RD_BYTES);
                rd += STREAM_RD_BYTES;
                stim[S_STREAM_RD]++;
            }
        }
        ok = ok && room(1);
        double rd_mbs = rd * 1000.0 / (GetLinkTimeNs(rc_node) - t0);
        if (!ok)
        {
            VPrint("**** ERROR: RC model: stream on BAR%d: the endpoint went silent, %d read(s) outstanding\n", b, nbusy());
            errors++;
            CplLost("the stream", true);
        }
        VPrint("===> Stream: BAR%d, %u bytes written at %.1f MB/s, %u read at %.1f MB/s, Max_Payload_Size %u\n", b, wr, wr_mbs, rd,
               rd_mbs, a7rc_mps);
        best_wr = (wr_mbs > best_wr) ? wr_mbs : best_wr;
        best_rd = (rd_mbs > best_rd) ? rd_mbs : best_rd;

#ifdef EP_STREAM_HOLD
        FaultMark("the RC holds its Acks, with a stream of Completions outstanding");
        // Long enough for a replay, too short for the 4th, by the width's own timer
        uint32_t hold = 3 * RplSym(a7rc_width);
        pcie->configurePcie(CONFIG_ENABLE_ACK, hold);
        for (int i = 0; i < EP_STREAM_HOLD; i++)
        {
            read(bar_base[b] + i * STREAM_RD_BYTES % (span / STREAM_RD_BYTES * STREAM_RD_BYTES), STREAM_RD_BYTES);
            stim[S_STREAM_HOLD]++;
        }
        ok = room(1);
        LinkIdle(hold, rc_node);                // the Completions are in: hold their Acks on
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        if (!ok)
        {
            VPrint("**** ERROR: RC model: stream on BAR%d, the Acks held: %d read(s) never completed\n", b, nbusy());
            errors++;
            return;
        }
#endif
    }
#if defined(EP_STREAM_MIN_WR) && defined(EP_STREAM_MIN_RD)
    if (stream_us >= STREAM_US && (best_wr < EP_STREAM_MIN_WR || best_rd < EP_STREAM_MIN_RD))
    {
        VPrint("**** ERROR: RC model: stream: %.1f MB/s written, %.1f read on the fastest BAR; the endpoint's own minimum is %d and %d\n",
               best_wr, best_rd, EP_STREAM_MIN_WR, EP_STREAM_MIN_RD);
        errors++;
    }
#endif
}

//-------------------------------------------------------------
// RetrainBurst()
//
// Recovery with large TLPs in flight, RETRAIN_BURST_COUNT times (4.2.6.5:
// directed). On the highest BAR that answers a STREAM_RD_BYTES read within
// STREAM_SLOW_NS (openCologne-PCIE: BAR2, Burst PIO); skipped without one.
// Each round the RC sends RETRAIN_BURST_TLPS requests in random order: reads
// of STREAM_RD_BYTES (the endpoint's CplDs of Max_Payload_Size) and writes of
// Max_Payload_Size. After a random one and a random gap it retrains, to a
// random rate or none, with CplDs and writes on the wire or queued.
// Then the span is read back. Rules: TL.ORDER the data; TL.CPL-ALL and
// TL.CPL-MATCH each read completed once; DL.SEQ, DL.NAK, DL.REPLAY the link.
//-------------------------------------------------------------

#define RETRAIN_BURST_COUNT      6
#define RETRAIN_BURST_TLPS       12
#define RETRAIN_BURST_GAP_TICKS  600     // up to 1.2 us at Gen2: into the CplDs

static void RetrainBurst(pcieModelClass *pcie)
{
    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        issued[t] = ChkTagGen(t);
    }
    auto busy  = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };
    auto nbusy = [&]() { int n = 0; for (int t = 0; t < MIX_MAX_OUT; t++) { n += busy(t); } return n; };
    auto room  = [&](const int out) {
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (nbusy() >= out && GetLinkTimeNs(rc_node) < t0 + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(1, rc_node);
        }
        if (nbusy() >= out)
        {
            VPrint("**** ERROR: RC model: Recovery with bursts in flight: %d read(s) never completed\n", nbusy());
            errors++;
            CplLost("the bursts across Recovery", true);
        }
    };
    auto read  = [&](const uint64_t addr) {
        int tag = 0;
        while (busy(tag))
        {
            tag++;
        }
        issued[tag]++;
        pcie->memRead(addr, STREAM_RD_BYTES, tag, FW_REQUESTER_ID, SEND);
    };

    // The BAR: the highest that has room for the reads and answers fast
    const uint32_t mps  = ReqMax(a7rc_mps);
    int            bar  = -1;
    uint32_t       span = 0;
    for (int b = FW_NUM_BARS - 1; b >= 0 && bar < 0; b--)
    {
        span = (bar_size[b] < EP_SCRATCH_BYTES) ? bar_size[b] : EP_SCRATCH_BYTES;   // filled by Mix()
        if (span < STREAM_RD_BYTES || ReqMax(STREAM_RD_BYTES) < STREAM_RD_BYTES || mps < a7rc_mps)
        {
            continue;
        }
        uint64_t t0 = GetLinkTimeNs(rc_node);
        read(bar_base[b]);
        room(1);
        bar = (GetLinkTimeNs(rc_node) - t0 <= STREAM_SLOW_NS) ? b : -1;
    }
    if (bar < 0)
    {
        VPrint("===> Retrain: no BAR answers a %d-byte read within %d us: no Recovery with bursts in flight\n",
               STREAM_RD_BYTES, STREAM_SLOW_NS / 1000);
        return;
    }

    const bool g2 = BothGen2(pcie);
    for (int r = 0; r < RETRAIN_BURST_COUNT; r++)
    {
        int  gen = (g2 && Rand(3)) ? 1 + Rand(2) : 0;
        int  at  = 1 + Rand(RETRAIN_BURST_TLPS);         // the Recovery after so many requests
        int  rds = 0;
        for (int i = 0; i < RETRAIN_BURST_TLPS; i++)
        {
            if (Rand(3))                                 // reads twice as often: the endpoint's CplDs
            {
                read(bar_base[bar] + Rand(span / STREAM_RD_BYTES) * STREAM_RD_BYTES);
                rds++;
            }
            else
            {
                PktData_t buf[MPS_MAX];
                for (uint32_t k = 0; k < mps; k++)
                {
                    buf[k] = Rand(256);
                }
                pcie->memWrite(bar_base[bar] + Rand(span / mps) * mps, buf, mps, 0, FW_REQUESTER_ID, SEND);
            }
            if (i + 1 == at)
            {
                char what[112];
                LinkIdle(Rand(RETRAIN_BURST_GAP_TICKS), rc_node);
                snprintf(what, sizeof what, "Recovery%s, bursts to BAR%d in flight (%d read(s), %d write(s) sent)",
                         gen == 1 ? " to Gen1" : gen == 2 ? " to Gen2" : "", bar, rds, at - rds);
                FaultMark(what);
                RetrainNow(gen, S_RETRAIN_BURST);
            }
        }
        room(1);
    }
    RetrainGen2(g2);

    // Every write in place: the span read back (TL.ORDER)
    for (uint32_t off = 0; off + STREAM_RD_BYTES <= span; off += STREAM_RD_BYTES)
    {
        room(STREAM_RD_OUT);
        read(bar_base[bar] + off);
    }
    room(1);
}
#endif

// The code errors of the Recovery bursts, for the board report: the
// endpoint's link counters, else those the RC sent (-1: no burst ran)
static int rec_code_errs = -1;

#if !A7RC_LITERAL
//-------------------------------------------------------------
// Reenumerate()
//
// The tester, after a Function reset: LinkUp lost (Hot Reset, Disabled,
// Loopback, L2/L3 Ready, 2.9.1), or D3hot to D0 with No_Soft_Reset 0 (5.3.1.4).
//   1. The link back at Gen2, if both sides have it.
//   2. The ID read, CRS retried as after any reset.
//   3. The registers a reset sets to defaults read first (CFG.RESET:
//      Command, Device Control, MSI, PMCSR).
//   4. The BARs placed where they were, Command on, Max_Payload_Size as before.
//   5. A write and a read at BAR0.
//-------------------------------------------------------------

#define REENUM_DATA           0x5e7e0000u

static int Cap(pcieModelClass *pcie, const uint32_t id)
{
    for (uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = CfgSweepRd(pcie, ptr);
        if ((cap & 0xff) == id)
        {
            return ptr;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

static void Reenumerate(pcieModelClass *pcie, const char *why)
{
    static unsigned n = 0;
    VPrint("===> RC model: %s: the endpoint enumerated again\n", why);
    RetrainGen2(BothGen2(pcie));
    a7rc_mps = 128;                             // Device Control back to its default
    ChkMps(128);
    SetMaxPayload(128, rc_node);

    uint32_t v;
    if (Request(pcie, TL_CFGRD0, FW_EP | CFG_ID, 0, &v, 0, "Vendor/Device ID, enumerated again") != CPL_SUCCESS)
    {
        VPrint("**** ERROR: RC model: no Vendor/Device ID after the reset\n");
        errors++;
        return;
    }
    CfgSweepRd(pcie, CFG_COMMAND);
    for (uint32_t id : {0x10u, 0x05u, 0x01u})   // Device Control, MSI Message Control, PMCSR
    {
        int c = Cap(pcie, id);
        if (c)
        {
            CfgSweepRd(pcie, c + ((id == 0x10) ? 8 : (id == 0x01) ? 4 : 0));
        }
    }
    for (int i = 0; i < FW_NUM_BARS; i++)       // placed or parked, as the firmware left them
    {
        if (bar_wr_set[i])
        {
            Request(pcie, TL_CFGWR0, FW_EP | (CFG_BAR0 + 4 * i), bar_wr[i], NULL, 0, "BAR placed again");
        }
    }
    Request(pcie, TL_CFGWR0, FW_EP | CFG_COMMAND, CMD_MEM_BUS_MASTER, NULL, 0, "Command, enumerated again");
    SetMps(pcie);
    stim[S_REENUM]++;

    // Traffic: a write and its read at BAR0
    uint32_t  d      = REENUM_DATA | (n++ & 0xffff);
    PktData_t buf[4] = {(PktData_t)(d >> 24), (PktData_t)((d >> 16) & 0xff), (PktData_t)((d >> 8) & 0xff), (PktData_t)(d & 0xff)};
    pcie->memWrite(bar_base[0] + 0x10, buf, 4, 0, FW_REQUESTER_ID, SEND);
    if (Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read at BAR0, enumerated again") == CPL_SUCCESS)
    {
        Check("BAR0 data, enumerated again", v, d);
    }
}

//-------------------------------------------------------------
// RxRules()
//
// The tester: what an endpoint's receiver must take as it is:
//   - Type 0 Configuration Requests to Device Numbers 7 and 5, answered
//     whatever the number (7.3.1). The write's numbers are captured (2.2.6.2),
//     so a Completion after it carries device 5 (TL.CPL-ID). Then back to
//     device 0 (CFG.DEV-NUM).
//   - A write and a read with reserved header bits set, which Receivers
//     ignore (2.3). The read returns the write's data (TL.RSVD-RX).
//   - An Ack with reserved bits set (3.4.1) is taken, so what it Acks is not
//     sent again past the replay timer (DL.RSVD-RX). The same for a Nak with
//     reserved bits set of the newest TLP, the RC's Ack held.
//-------------------------------------------------------------

static void RxRules(pcieModelClass *pcie)
{
    uint32_t v;
    int      tag;
    if (bar_size[0] < 0x20)
    {
        return;
    }
    // Full only: below a Root Port Linux scans Device 0 only (pci_scan_slot(), only_one_child())
    if (!FullOnly("Type 0 Configuration Requests to Device Numbers 7 and 5"))
    {
        FaultMark("Type 0 Configuration Requests to Device Numbers 7 and 5: answered, the write's number captured");
        tag = NewTag();
        pcie->cfgRead(FW_EP | (7 << 19), 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 4, "a Configuration Read to device 7");
        uint32_t il = CfgSweepRd(pcie, 0x3c);
        PktData_t ilb[4] = {(PktData_t)(il & 0xff), (PktData_t)((il >> 8) & 0xff), (PktData_t)((il >> 16) & 0xff), (PktData_t)(il >> 24)};
        tag = NewTag();
        pcie->cfgWrite(FW_EP | (5 << 19) | 0x3c, ilb, 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 0, "a Configuration Write to device 5");
        tag = NewTag();
        pcie->cfgRead(FW_EP | (5 << 19), 4, tag, FW_REQUESTER_ID, SEND);
        WaitForCpl(tag, 4, "a Configuration Read to device 5");
        Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read, device 5 captured");
        Request(pcie, TL_CFGWR0, FW_EP | 0x3c, il, NULL, 0, "Interrupt Line, device 0 again");
        stim[S_DEV_NUM] += 3;
    }

    FaultMark("a write and a read with reserved header bits set (DW0 byte 1 bits 7, 3, 1): handled as without them");
    const uint32_t a  = bar_base[0] + 0x18;
    PktData_t      w4[4] = {0x2b, 0x3c, 0x4d, 0x5e};
    PktData_t     *p  = pcie->memWrite(a, w4, 4, 0, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 1] |= 0x8a;
    CalcLcrc(p);
    pcie->sendPacket();
    tag = NewTag();
    p   = pcie->memRead(a, 4, tag, FW_REQUESTER_ID, true);
    p[TLP_TYPE_BYTE_OFFSET + 1] |= 0x8a;
    CalcLcrc(p);
    pcie->sendPacket();
    int  st = WaitForCpl(tag, 4, "a read with reserved bits set");
    bool ok = st == CPL_SUCCESS && cpl_data[0] == 0x2b && cpl_data[1] == 0x3c && cpl_data[2] == 0x4d && cpl_data[3] == 0x5e;
    ChkRsvdRx(ok, ok ? "" : "a write and a read with reserved bits set: the read did not return the write's data with SC");
    stim[S_RSVD_TLP] += 2;

    FaultMark("an Ack with reserved bits set: taken, what it Acks not sent again");
    ChkFault(FAULT_TX_ACK_RSVD);
    InjectFault(FAULT_TX_ACK_RSVD, rc_node);
    FaultReads(pcie, 1, "a read whose Completion the RC Acks with reserved bits set");
    LinkIdle(4 * RplSym(), rc_node);            // past the endpoint's replay timer
    ChkAckRsvd();
    stim[S_RSVD_ACK]++;

    // A Nak with reserved bits set (3.4.1), naming the endpoint's newest TLP,
    // with the RC's own Ack held back. It acknowledges that TLP and asks for
    // no replay, so nothing comes again past the replay timer (DL.RSVD-RX).
    FaultMark("a Nak with reserved bits set, of the newest TLP: taken, nothing sent again");
    pcie->configurePcie(CONFIG_ENABLE_ACK, 3 * RplSym());
    FaultReads(pcie, 1, "a read whose Completion the RC Naks with reserved bits set");
    ChkFault(FAULT_TX_ACK_RSVD);                // judged as the Ack's (TxPkt()): reserved bits set
    pcie->sendFC(DL_NAK, 0, 0xff, (ChkEpNextSeq() - 1) & 0xfff);   // hdrfc lands in the reserved bits
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    ChkAckRsvd();
    stim[S_RSVD_ACK]++;
}

//-------------------------------------------------------------
// RxL0s()
//
// The tester: the RC's transmitter in L0s, 3 times, reads before and after
// (4.2.6.6.2: EIOS, electrical idle, N_FTS FTS, an SKP Ordered Set).
// The endpoint's receiver must take it (Rx_L0s, 4.2.6.6.1), also with L0s
// disabled in its own Link Control (5.4.1.1.1). No Recovery, no Nak (PL.RX-L0S).
//-------------------------------------------------------------

static void RxL0s(pcieModelClass *pcie)
{
    // Full only: Linux enables L0s only where both ends advertise it (pcie_aspm)
    if (FullOnly("Rx_L0s"))
    {
        return;
    }
    // Optional (project decision: no L0s in a minimal endpoint). Only for an
    // endpoint whose Link Capabilities advertise L0s (ASPM Support bit 0).
    int pc = Cap(pcie, 0x10);
    if (!pc || !((CfgSweepRd(pcie, pc + 12) >> 10) & 1))
    {
        VPrint("===> RC model: Rx_L0s not tried: the endpoint advertises no L0s support (ASPM Support)\n");
        return;
    }
    FaultMark("the RC's transmitter in and out of L0s, 3 times (EIOS, idle, FTS, SKP)");
    ChkRxL0s(true);
    for (int r = 0; r < 3; r++)
    {
        FaultReads(pcie, 2, "a read before the RC's L0s");
        LinkIdle(a7rc_ack_ticks + 100, rc_node);    // the Acks out first
        LinkTxL0s(200 + Rand(400), rc_node);
        stim[S_TX_L0S]++;
    }
    FaultReads(pcie, 2, "a read after the RC's L0s");
    LinkIdle(1000, rc_node);
    ChkRxL0s(false);
}

//-------------------------------------------------------------
// PmL1()
//
// The tester: the endpoint to D3hot (PMCSR PowerState 11b).
//   1. It must initiate L1 (5.3.2.1: PM_Enter_L1 once its TLPs are Acked).
//      ltssm.c's PmRespond() answers with PM_Request_Ack, and both sides go
//      electrically idle (PM.L1-ENTRY, PM.L1-SEQ).
//   2. A while in L1, then the Configuration Write back to D0. It takes the
//      link out of L1 through Recovery first (5.3.2.2, PL.L1-EXIT).
//   3. No_Soft_Reset 0: the write resets the Function (5.3.1.4), so it is
//      enumerated again (CFG.RESET). No_Soft_Reset 1: Command and BAR0 kept.
// Lite runs the same stimulus, as Linux's pci_set_power_state() on suspend
// and unbind. Its L1 rules (PM.L1-ENTRY, PM.L1-SEQ, PL.L1-EXIT) are full only.
//-------------------------------------------------------------

static void PmL1(pcieModelClass *pcie)
{
    int pm = Cap(pcie, 0x01);
    if (!pm)
    {
        return;
    }
    uint32_t pmcsr = CfgSweepRd(pcie, pm + 4);
    bool     nsr   = (pmcsr & 8) != 0;
    FaultMark(nsr ? "D3hot: the endpoint must enter L1; back to D0 through Recovery (No_Soft_Reset 1: kept)"
                  : "D3hot: the endpoint must enter L1; back to D0 through Recovery (No_Soft_Reset 0: reset)");
    Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), (pmcsr & 0x0000fffc & ~0x8000u) | 3, NULL, 0, "PowerState D3hot");
    if (PmEnterWait(0))
    {
        stim[S_D3_L1]++;
        LinkIdle(500, rc_node);                 // in L1 a while
        stim[S_L1_EXIT]++;
    }
    Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), pmcsr & 0x0000fffc & ~0x8000u, NULL, 0, "PowerState D0, out of L1");
    LinkIdle(1000, rc_node);                    // the recovery time after D3hot (5.3.1.4: 10 ms; here 2-4 us)
    if (!nsr)
    {
        ChkFnReset();
        Reenumerate(pcie, "D3hot to D0, No_Soft_Reset 0");
        return;
    }
    ChkFnKeep();
    CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepRd(pcie, CFG_BAR0);
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read after D3hot and L1");
}

//-------------------------------------------------------------
// LinkReset()
//
// The tester: the RC directs Link Disable (4.2.6.9) or Hot Reset (4.2.6.11)
// from Recovery.Idle. Two reads' Completions wait in the endpoint's retry
// buffer (the RC's Acks held).
// LinkUp goes 0: DL_Down (2.9.1, 3.2.1). The endpoint's retry buffer, pending
// requests and flow control are gone, and its Function is reset (6.6.1).
// The link trains again from Detect, flow control starts again, and the RC
// enumerates it again (PL.DISABLED, PL.HOT-RESET, DL.DOWN, CFG.RESET,
// FC.INIT-ORDER). Hot Reset takes at least 2 ms of the endpoint's time; make
// HOT_RESET=0 (A7RC_HOT_RESET) leaves it out.
//-------------------------------------------------------------

#define CHK_ST_DISABLED       4             // GetLtssmState() (ltssm.c), ChkDirected()

// A stage of 2 ms or more of link time runs only when its environment variable
// is nonzero, else a line says so. This repo's Makefile sets them; another
// project's run, with its own time limit, leaves them out unless asked.
static bool StageOn(const char *var, const char *what, const char *how)
{
    const char *env = getenv(var);
    if (env && *env && strtol(env, NULL, 10) != 0)
    {
        return true;
    }
    VPrint("===> RC model: %s not tried (2 ms or more of link time): make %s (%s=1)\n", what, how, var);
    return false;
}
#define CHK_ST_HOTRESET       5

static void LinkReset(pcieModelClass *pcie, const bool hot)
{
    if (hot && !StageOn("A7RC_HOT_RESET", "Hot Reset", "HOT_RESET=1"))
    {
        return;
    }
    // Link Disable is full only: Linux sets it only in pciehp, on a hot-plug slot
    if (!hot && FullOnly("Link Disable"))
    {
        return;
    }
    const char *dis = getenv("A7RC_DISABLE");    // Link Disable: on unless set 0 (an endpoint that never trains again after it)
    if (!hot && dis && *dis && strtol(dis, NULL, 10) == 0)
    {
        VPrint("===> RC model: Link Disable not tried (A7RC_DISABLE=0)\n");
        return;
    }
    FaultMark(hot ? "the RC directs Hot Reset, Completions waiting in the endpoint's retry buffer"
                  : "the RC directs Link Disable, Completions waiting in the endpoint's retry buffer");
    if (hot)
    {
        if (GetLinkSpeed(rc_node) == 2)     // at 2.5 GT/s: the 2 ms are 2 ms on both sides
        {
            RetrainNow(1, S_SPEED);
        }
    }
    pcie->configurePcie(CONFIG_ENABLE_ACK, 4 * RplSym());
    for (int i = 0; i < 2; i++)
    {
        pcie->memRead(bar_base[0] + 0x10, 4, FreeTag(), FW_REQUESTER_ID, SEND);
    }
    LinkIdle(300, rc_node);                     // the Completions in, not Acked
    ChkDirected(hot ? CHK_ST_HOTRESET : CHK_ST_DISABLED);
    uint32_t downs = GetLinkDowns(rc_node);
    if (hot)
    {
        HotResetLink(rc_node);
    }
    else
    {
        DisableLink(rc_node);
    }
    LinkIdle(1, rc_node);                       // Recovery, the state, Detect, training, flow control
    pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    stim[hot ? S_HOT_RESET : S_DISABLE]++;
    if (GetLinkDowns(rc_node) == downs)
    {
        VPrint("**** ERROR: RC model: LinkUp never went 0 in the %s\n", hot ? "Hot Reset" : "Link Disable");
        errors++;
    }
    Reenumerate(pcie, hot ? "Hot Reset" : "Link Disable");
}

//-------------------------------------------------------------
// LoopbackStage()
//
// The tester: the RC as loopback master (4.2.6.10), from Recovery.Idle.
// TS1 with Loopback, then numbered TS1s in Loopback.Active, which the endpoint
// (the slave) must echo. Then EIOS and 2 ms of electrical idle on both sides,
// to Detect; LinkUp 0 (PL.LOOPBACK, DL.DOWN, CFG.RESET). Enumerated again.
//-------------------------------------------------------------

static void LoopbackStage(pcieModelClass *pcie)
{
    if (FullOnly("Loopback") || !StageOn("A7RC_LOOPBACK", "Loopback", "LOOPBACK=1"))
    {
        return;
    }
#ifdef SIM_SERIAL
    // The endpoint model's echo (SetLoopback()) re-encodes the symbols it decoded,
    // not the received 10-bit codes 4.2.6.10.2 asks for. So not on the serial line.
    VPrint("===> RC model: Loopback not tried: the endpoint model echoes at the PIPE only\n");
    return;
#endif
    FaultMark("the RC as loopback master: the endpoint must echo it");
    if (GetLinkSpeed(rc_node) == 2)         // at 2.5 GT/s: its 2 ms of idle are 2 ms on both sides
    {
        RetrainNow(1, S_SPEED);
    }
    ChkLoopback(true, A7RC_N_FTS);
    LoopbackLink(rc_node);
    LinkIdle(1, rc_node);                       // Recovery, Loopback, Detect, training, flow control
    ChkLoopback(false, GetLtssmLoopbackTs(rc_node));
    stim[S_LOOPBACK]++;
    Reenumerate(pcie, "Loopback");
}

//-------------------------------------------------------------
// Compliance()
//
// make COMPLIANCE=1 (A7RC_COMPLIANCE, read at run time). Off by default, as it
// takes 60 ms of link time. Hot Reset, then the RC electrically idle 60 ms in
// Detect. The endpoint's Detect and Polling.Active (24 ms, 4.2.6.2.1) find no
// exit from electrical idle. So it goes to Polling.Compliance and sends the
// compliance pattern (4.2.6.2.2, 4.2.8) until the RC leaves electrical idle.
// Then Polling.Active again and on to L0 (PL.COMPLIANCE). Enumerated again.
//-------------------------------------------------------------

#define COMPLIANCE_HOLD_US    60000

static void Compliance(pcieModelClass *pcie)
{
    const char *env = getenv("A7RC_COMPLIANCE");
    if (!env || strtol(env, NULL, 10) == 0 || FullOnly("Polling.Compliance"))
    {
        return;
    }
    FaultMark("Hot Reset, then the RC electrically idle 60 ms: the endpoint's Polling.Compliance");
    ChkDirected(CHK_ST_HOTRESET);
    ChkCompliance(true);
    SetLtssmDetectHold(COMPLIANCE_HOLD_US, rc_node);
    HotResetLink(rc_node);
    LinkIdle(1, rc_node);
    ChkCompliance(false);
    stim[S_COMPLIANCE]++;
    Reenumerate(pcie, "Polling.Compliance");
}

//-------------------------------------------------------------
// Perst()
//
// The tester: a second Fundamental Reset in the run (4.2.4.7.1, 6.6.1), as a
// host's slot power or reset control gives it. After traffic the RC asserts
// PERST# for PERST_US (PerstLink(); the CEM's T_PERST is 100 us at least),
// its own LinkUp 0, electrically idle. Then it releases PERST# and trains
// from Detect. The endpoint sends nothing meanwhile; its first ordered set
// after is a TS1 of Polling at 2.5 GT/s (PL.PERST). Its Data Link Layer and
// Function start over (DL.DOWN, FC.INIT-ORDER, CFG.RESET, CFG.DEV-CTL).
// Enumerated again, then a write and a read. Off with A7RC_PERST=0 (make
// PERST=0); another project's run has it only with A7RC_PERST=1.
//-------------------------------------------------------------

#define PERST_US              100

static void Perst(pcieModelClass *pcie)
{
    if (!StageOn("A7RC_PERST", "PERST# (a Fundamental Reset)", "PERST=1"))
    {
        return;
    }
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read before PERST#");
    FaultMark("the RC asserts PERST#: a Fundamental Reset of the endpoint, trained and enumerated again");
    uint32_t downs = GetLinkDowns(rc_node);
    ChkPerst();
    PerstLink(PERST_US, rc_node);
    LinkIdle(1, rc_node);                       // Detect, training, flow control
    stim[S_PERST]++;
    if (GetLinkDowns(rc_node) == downs)
    {
        VPrint("**** ERROR: RC model: LinkUp never went 0 with PERST#\n");
        errors++;
    }
    Reenumerate(pcie, "PERST#");
}

//-------------------------------------------------------------
// DllpRsvd()
//
// The tester: DLLPs the endpoint must discard without further action
// (3.5.2.2, Table 3-1):
//   - Types 01h and 11h, reserved: an Ack and a Nak with a VC bit set. Taken
//     as an Ack or Nak, they would name a TLP never sent, a Data Link
//     Protocol Error.
//   - Type 31h, reserved.
//   - UpdateFC-P, -NP and -Cpl of VC1 with 0 credits. Taken as VC0's, they
//     would stop the endpoint's requests and Completions.
// Then a write, reads, and the write read back: the link works on. Device
// Status logs no error (DL.RSVD-RX, CFG.ERR-STATUS).
//-------------------------------------------------------------

static void DllpRsvd(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || bar_size[0] < 0x40)
    {
        return;
    }
    DevStatusCheck(pcie, dc);                   // judged, cleared: what follows starts from 0
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    FaultMark("DLLPs of a reserved Type (01h, 11h, 31h) and UpdateFCs of VC1: discarded");
    ChkFault(CHK_FAULT_DLLP_RSVD);
    const int far = (ChkEpNextSeq() + 1000) & 0xfff;   // as an Ack or Nak: 1000 TLPs ahead, never sent
    // The Type byte is given whole, since sendFC() takes VC0 only. The layout
    // is an FC DLLP's: DataFC where an Ack or Nak has its sequence number.
    pcie->sendFC(DL_ACK | 1, 0, 0, far);        // 01h: Ack, VC bit set
    pcie->sendFC(DL_NAK | 1, 0, 0, far);        // 11h: Nak, VC bit set
    pcie->sendFC(0x31, 0, 0, 0);                // 31h: reserved (Vendor Specific 30h with bit 0 set)
    pcie->sendFC(DL_UPDATEFC_P | 1, 0, 0, 0);   // VC1
    pcie->sendFC(DL_UPDATEFC_NP | 1, 0, 0, 0);
    pcie->sendFC(DL_UPDATEFC_CPL | 1, 0, 0, 0);
    stim[S_DLLP_RSVD] += 6;
    LinkIdle(100, rc_node);

    const uint32_t a     = bar_base[0] + 0x20;
    PktData_t      w4[4] = {0x6c, 0x7d, 0x8e, 0x9f};
    pcie->memWrite(a, w4, 4, 0, FW_REQUESTER_ID, SEND);
    int  errs0 = errors;
    FaultReads(pcie, 2, "a read after DLLPs of a reserved Type");
    int  tag = NewTag();
    pcie->memRead(a, 4, tag, FW_REQUESTER_ID, SEND);
    int  st  = WaitForCpl(tag, 4, "the write after DLLPs of a reserved Type, read back");
    bool rd  = st == CPL_SUCCESS && cpl_data[0] == 0x6c && cpl_data[1] == 0x7d && cpl_data[2] == 0x8e && cpl_data[3] == 0x9f;
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // past the endpoint's replay timer
    uint32_t ds = CfgSweepRd(pcie, dc);         // CFG.ERR-STATUS judges it too
    bool     ok = rd && errors == errs0 && !(ds & 0x00060000);
    char     what[160];
    snprintf(what, sizeof what, "DLLPs of a reserved Type and of VC1: read back %s, Device Status 0x%04x (Non-Fatal or Fatal set: taken)",
             rd ? "good" : "wrong or missing", ds >> 16);
    ChkDllpRsvdRx(ok, what);
    DevStatusCheck(pcie, dc);
}

#ifndef A7RC_NO_MSI
//-------------------------------------------------------------
// MsiOn()
//
// Programs the MSI Capability as Msi() does (Message Address and Data, one
// vector), with MSI Enable and Bus Master Enable on and the markers expected.
// Returns its offset, or 0 without one. *ctl: its first DW as read; *cmd: Command.
//-------------------------------------------------------------

static uint32_t MsiOn(pcieModelClass *pcie, uint32_t *ctl, uint32_t *cmd)
{
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc;
    *ctl         = 0;
    for (int n = 0; n < 48 && ptr >= 0x40; n++)
    {
        *ctl = CfgSweepRd(pcie, ptr);
        if ((*ctl & 0xff) == 0x05)
        {
            break;
        }
        ptr = (*ctl >> 8) & 0xfc;
    }
    if (ptr < 0x40 || (*ctl & 0xff) != 0x05)
    {
        VPrint("**** ERROR: RC model: no MSI Capability (build with -DA7RC_NO_MSI for an endpoint without MSI)\n");
        errors++;
        return 0;
    }
    bool b64 = (*ctl >> 23) & 1;
    *cmd     = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, *cmd | 0x6);   // Memory Space and Bus Master Enable
    CfgSweepWr(pcie, ptr + 4, EP_MSI_ADDR);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, 0);
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (*ctl & ~0x00700000u) | 0x00010000);
    ChkMsiExpect(EP_MSI_MARKER);
    return ptr;
}

// MSIs within 'ns' after 'seen': waits for 'want' of them (0: the whole time)
static unsigned MsiWait(const unsigned seen, const unsigned want, const uint64_t ns)
{
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while ((!want || ChkMsiSeen() < seen + want) && GetLinkTimeNs(rc_node) < t0 + ns)
    {
        LinkIdle(100, rc_node);
    }
    return ChkMsiSeen() - seen;
}

//-------------------------------------------------------------
// MsiBe()
//
// The tester: the doorbell (ep_msi.h) takes a whole DW only. Writes with
// First DW BE 0011 and 1000 ring nothing: no marker, no MSI. A whole DW after
// them gives one MSI. Our choice (ep_msi.h): a partial write's other bytes
// are not the RC's.
//-------------------------------------------------------------

static void MsiBe(pcieModelClass *pcie)
{
    uint32_t ctl, cmd, ptr = MsiOn(pcie, &ctl, &cmd);
    if (!ptr)
    {
        return;
    }
    const uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    FaultMark("the MSI doorbell written with First DW BE 0011 and 1000: no MSI");
    unsigned  seen = ChkMsiSeen();
    PktData_t b[4] = {0x4d, 0x53, 0x42, 0x45};
    pcie->memWrite(bar0 + EP_MSI_DOORBELL + 4 * 5, b, 2, 0, FW_REQUESTER_ID, SEND);       // First DW BE 0011
    pcie->memWrite(bar0 + EP_MSI_DOORBELL + 4 * 6 + 3, b, 1, 0, FW_REQUESTER_ID, SEND);   // First DW BE 1000
    stim[S_MSI_BE] += 2;
    unsigned got = MsiWait(seen, 0, 20000);
    if (got)
    {
        VPrint("**** ERROR: RC model: %u MSI(s) after doorbell writes with First DW BE 0011 and 1000 (ep_msi.h: a whole DW rings)\n",
               got);
        errors++;
    }
    seen = ChkMsiSeen();
    MsiRing(pcie, bar0, 7, MSI_MARK(0x400));
    got = MsiWait(seen, 1, MSI_WAIT_NS);
    LinkIdle(1000, rc_node);
    if (ChkMsiSeen() - seen != 1)
    {
        VPrint("**** ERROR: RC model: a whole-DW doorbell after the partial ones: %u MSI(s), 1 expected\n", ChkMsiSeen() - seen);
        errors++;
    }
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
}

//-------------------------------------------------------------
// MsiOff()
//
// The tester: MSI Enable, then Bus Master Enable, cleared while an MSI waits
// in the endpoint. The RC holds its UpdateFCs and rings the doorbell once
// more than the RC's posted credits take (a marker and an MSI each). So the
// last MSI waits for a credit, and the Configuration Write that clears the
// bit follows at once.
//   - From that write's Completion on, no MSI may come (6.1.4, 7.5.1.1:
//     TL.MSI, TL.REQ-BME).
//   - The requests behind are answered: a BAR0 read, a Configuration Read,
//     the doorbell again. The waiting MSI holds nothing up.
//   - With the bit set again, the doorbell works.
//-------------------------------------------------------------

static void MsiOff(pcieModelClass *pcie)
{
    const uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    const int      tick = (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
    for (int round = 0; round < 2; round++)
    {
        uint32_t ctl, cmd, ptr = MsiOn(pcie, &ctl, &cmd);
        if (!ptr)
        {
            return;
        }
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // the credits back
        unsigned left  = ChkRcPostLeft();
        unsigned rings = (left > 2 * EP_MSI_SLOTS) ? EP_MSI_SLOTS : left / 2 + 1;
        FaultMark(round ? "Bus Master Enable cleared while an MSI waits for credits" : "MSI Enable cleared while an MSI waits for credits");
        HoldFc(20000 / tick, rc_node);
        stim[S_FC_HOLD]++;
        for (unsigned i = 0; i < rings; i++)
        {
            MsiRing(pcie, bar0, i, MSI_MARK(0x500 + 0x100 * round + i));
        }
        if (round)
        {
            CfgSweepWr(pcie, CFG_COMMAND, (cmd & ~0x4u) | 0x2);   // Bus Master Enable 0
        }
        else
        {
            CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);  // MSI Enable 0
        }
        stim[S_MSI_OFF]++;
        unsigned seen = ChkMsiSeen();               // from the Completion on: none
        uint32_t v;
        int      errs0 = errors;
        Request(pcie, TL_MRD32, bar0 + 0x10, 0, &v, 0, "a BAR0 read after the bit was cleared");
        CfgSweepRd(pcie, CFG_COMMAND);
        MsiRing(pcie, bar0, rings, MSI_MARK(0x5f0 + round));
        Request(pcie, TL_MRD32, bar0 + 0x10, 0, &v, 0, "a BAR0 read after a doorbell with the bit cleared");
        if (errors != errs0)
        {
            VPrint("**** ERROR: RC model: the endpoint held its MSI with %s Enable cleared: requests behind it not answered\n",
                   round ? "Bus Master" : "MSI");
        }
        unsigned got = MsiWait(seen, 0, 20000);
        VPrint("===> RC model: %u ring(s), %u posted header credits left; %u MSI(s) after the %s Enable write completed\n", rings, left,
               got, round ? "Bus Master" : "MSI");
        if (got)
        {
            VPrint("**** ERROR: RC model: %u MSI(s) after %s Enable was cleared\n", got, round ? "Bus Master" : "MSI");
            errors++;
        }
        // Set again: the doorbell works (a pending MSI may come first: TL.MSI-BME)
        ptr = MsiOn(pcie, &ctl, &cmd);
        seen = ChkMsiSeen();
        MsiRing(pcie, bar0, rings + 1, MSI_MARK(0x5f8 + round));
        if (MsiWait(seen, 1, MSI_WAIT_NS) < 1)
        {
            VPrint("**** ERROR: RC model: no MSI for a doorbell after %s Enable was set again\n", round ? "Bus Master" : "MSI");
            errors++;
        }
        LinkIdle(1000, rc_node);
        CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
        CfgSweepWr(pcie, CFG_COMMAND, cmd);
    }
}
#endif

//-------------------------------------------------------------
// MpsOver()
//
// The tester, full only: Device Control Max_Payload_Size written one step
// above Max_Payload_Size Supported, which software must not do (7.8.4).
//   - A read of that size: the endpoint's Completions are at most what it
//     supports (TL.MPS-SUPPORTED).
//   - A write one DW over Supported, within what was written: Malformed,
//     dropped, Fatal (TL.MALFORMED, CFG.ERR-STATUS; our choice).
// Then Device Control as before.
//-------------------------------------------------------------

static void MpsOver(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || bar_size[0] < 0x1000 || FullOnly("Max_Payload_Size written above Max_Payload_Size Supported"))
    {
        return;
    }
    uint32_t cap = CfgSweepRd(pcie, dc - 4) & 7;
    uint32_t big = 128u << (cap + 1);
    unsigned hdr = 0, data = 0;               // the print below may come before ChkEpPostCredits()
    uint32_t over = (128u << cap) + 4;
    if (cap >= 2 || !ChkEpPostCredits(&hdr, &data) || (data && data * 16 < over))
    {
        VPrint("===> RC model: Max_Payload_Size over Supported not tried: Supported %u bytes, posted data credits %u\n", 128u << cap,
               data);
        return;
    }
    FaultMark("Device Control Max_Payload_Size above Max_Payload_Size Supported");
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    uint32_t v = CfgSweepRd(pcie, dc);
    CfgSweepWr(pcie, dc, (v & 0x0000ff1f) | ((cap + 1) << 5));   // Device Status written 0: kept
    stim[S_MPS_OVER]++;

    // A read of 'big' bytes: the endpoint's Completions of what it supports
    int tag = FreeTag();
    pcie->memRead(bar_base[0], big, tag, FW_REQUESTER_ID, SEND);
    WaitTags(&tag, 1, "a read of Max_Payload_Size as written");

    // A write one DW over what it supports: Malformed
    PktData_t buf[MAX_PAYLOAD_BYTES];
    for (uint32_t i = 0; i < over; i++)
    {
        buf[i] = Rand(256);
    }
    FaultMark("a write one DW over Max_Payload_Size Supported, within Device Control's (Malformed)");
    ChkFault(CHK_FAULT_MALFORMED);
    pcie->memWrite(bar_base[0], buf, over, 0, FW_REQUESTER_ID, SEND);
    FaultReads(pcie, 1, "a read after a write over Max_Payload_Size Supported");
    tag = FreeTag();
    pcie->memRead(bar_base[0], 64, tag, FW_REQUESTER_ID, SEND);   // its data never read back (TL.MALFORMED)
    WaitTags(&tag, 1, "a read of the Malformed write's first bytes");
    CfgSweepWr(pcie, dc, v & 0x0000ffff);
    DevStatusCheck(pcie, dc);
}

//-------------------------------------------------------------
// CplUnexp()
//
// The tester: a CplD to the endpoint for a request it never sent (none of its
// reads outstanding). An Unexpected Completion: dropped, no answer, Non-Fatal
// or Advisory (2.3.2, 6.2.3.2.4; TL.CPL-RX, CFG.ERR-STATUS). A Completion
// back would match no request of the RC's (TL.CPL-MATCH). Then a read shows
// the endpoint works on.
//-------------------------------------------------------------

static void CplUnexp(pcieModelClass *pcie)
{
    const int dc = DevCtlDw(pcie);
    if (!dc)
    {
        return;
    }
    DevStatusCheck(pcie, dc);
    FaultMark("an Unexpected Completion: a CplD for a request the endpoint never sent");
    PktData_t d[4] = {0x55, 0xaa, 0x55, 0xaa};
    ChkFault(CHK_FAULT_CPL_UNEXP);
    pcie->partCompletionDelay(EP_CPL_BASE, d, CPL_SUCCESS, 0xf, 0x0, 1, 1, 0x1d, FW_REQUESTER_ID, (uint32_t)(FW_EP >> 16), false,
                              false, false);
    stim[S_CPL_UNEXP]++;
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    FaultReads(pcie, 2, "a read after an Unexpected Completion");
    DevStatusCheck(pcie, dc);
}

#ifdef EP_LITEPCIE_CSR
// The LitePCIe registers, Memory Space and Bus Master Enable, the loopback on
static void LpOn(pcieModelClass *pcie)
{
    lp_csr       = (bar_base[0] ? bar_base[0] : FW_WINDOW_BASE) + EP_LITEPCIE_CSR;
    uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND);
    CfgSweepWr(pcie, CFG_COMMAND, (cmd & 0xffff) | 0x6);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 1);
}

// One descriptor pushed in Prog mode: 'bytes' at 'a', no IRQ
static void LpPush(pcieModelClass *pcie, const uint32_t eng, const uint64_t a, const uint32_t bytes)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_TABLE_VALUE_HI, LP_DMA_LAST_DISABLE | LP_DMA_IRQ_DISABLE | bytes);
    LpWr(pcie, b + LP_DMA_TABLE_VALUE_LO, (uint32_t)a);
    LpWr(pcie, b + LP_DMA_TABLE_WE, (uint32_t)(a >> 32));
}

// Prog mode, the descriptors pushed: disable, table reset, then 'push'
template <typename P>
static void LpProg(pcieModelClass *pcie, const uint32_t eng, const P &push)
{
    const uint32_t b = LP_DMA0 + eng;
    LpWr(pcie, b + LP_DMA_ENABLE, 0);
    LpWr(pcie, b + LP_DMA_FLUSH, 1);
    LpWr(pcie, b + LP_DMA_LOOP_PROG_N, 0);
    push();
    LpWr(pcie, b + LP_DMA_ENABLE, 1);
}

// One buffer through Reader, loopback and Writer: its data checked
static void LpOne(pcieModelClass *pcie, const char *what)
{
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, false, false, 1);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, false, false, 1);
    unsigned w  = 0;
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (w < 1 && GetLinkTimeNs(rc_node) < t0 + LP_WAIT_NS)
    {
        LinkIdle(100, rc_node);
        w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
    }
    Check(what, w, 1);
    LpCheck(pcie, 0);
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
}

//-------------------------------------------------------------
// CsrRd()
//
// The tester, for an endpoint with LitePCIe's DMA: register reads longer than
// one DW (64, 40 and 128 DWs of the identifier), and with partial Byte Enables
// (1 and 2 bytes, 6 across two DWs). The checker judges each Completion:
//   - payload at most Max_Payload_Size, split only at the RCB (128 bytes)
//   - Byte Count and Lower Address by 2.2.9 and Table 2-21
//   - all bytes returned
// Rules: TL.LENGTH, TL.CPL-FIELDS, TL.CPL-ALL.
//-------------------------------------------------------------

static void CsrRd(pcieModelClass *pcie)
{
    LpOn(pcie);
    static const struct
    {
        uint32_t off, bytes;
    } rd[] = {{LP_IDENTIFIER, 256}, {LP_IDENTIFIER + 0x74, 160}, {LP_IDENTIFIER + 4, 512}, {LP_CTRL_SCRATCH + 1, 1},
              {LP_CTRL_SCRATCH, 2}, {LP_CTRL_SCRATCH + 2, 1}, {LP_IDENTIFIER + 1, 6}, {LP_IDENTIFIER + 3, 1}};
    FaultMark("LitePCIe register reads of 64, 40 and 128 DWs and with partial Byte Enables");
    for (const auto &r : rd)
    {
        int tag = FreeTag();
        pcie->memRead(lp_csr + r.off, r.bytes, tag, FW_REQUESTER_ID, SEND);
        WaitTags(&tag, 1, "a LitePCIe register read");
        stim[S_CSR_RD]++;
    }
}

//-------------------------------------------------------------
// LpStopRun()
//
// The tester, LitePCIe's DMA, LP_STOP_N times: Reader and Writer in Loop mode
// through the loopback. The Writer's enable is written 0 at a random moment,
// its MemWr in flight, as the driver stops it. A MemWr it began must end, so
// the register read after it is answered (TL.CPL-ALL); else every Completion
// waits behind it forever. Then the driver's stop. At the end one buffer goes
// through, its data checked.
//-------------------------------------------------------------

#define LP_STOP_N             16

static void LpStopRun(pcieModelClass *pcie)
{
    LpOn(pcie);
    LpFill(pcie, 0);
    FaultMark("LitePCIe: the Writer disabled at random moments, its MemWr in flight");
    for (int i = 0; i < LP_STOP_N; i++)
    {
        LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, false);
        LpStart(pcie, LP_DMA_READER, lp_tx_base, true, false);
        LinkIdle(Rand(2500), rc_node);
        LpWr(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_ENABLE, 0);   // the Reader still running
        stim[S_LP_STOP]++;
        LpRd(pcie, LP_CTRL_SCRATCH);            // answered: TX does not hang
        LpWr(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_ENABLE, 0);
        LpRd(pcie, LP_CTRL_SCRATCH);
        LpStop(pcie, LP_DMA_READER);
        LpStop(pcie, LP_DMA_WRITER);
    }
    LinkIdle(2000, rc_node);
    LpOne(pcie, "LitePCIe after the Writer was stopped mid-transfer: a buffer through Reader and Writer");
}

//-------------------------------------------------------------
// LpShort()
//
// The tester, LitePCIe's DMA: descriptors of 4 bytes, under the 8 bytes
// LitePCIe moves (its driver never writes one). First for the Writer, then
// for the Reader, each before an ordinary one. The endpoint must send no
// Malformed TLP for them: a Length 0 means 1024 DW (2.2.2; TL.LENGTH,
// TL.MALFORMED-like). It must go on, and the ordinary buffer goes through
// with its data checked.
//-------------------------------------------------------------

static void LpShort(pcieModelClass *pcie)
{
    LpOn(pcie);
    for (int eng = 0; eng < 2; eng++)          // 0: a short Writer descriptor, 1: a short Reader one
    {
        FaultMark(eng ? "LitePCIe: a Reader descriptor of 4 bytes, then an ordinary one" :
                        "LitePCIe: a Writer descriptor of 4 bytes, then an ordinary one");
        LpFill(pcie, 0);
        const uint64_t rx = lp_rx_base + (eng ? 0 : lp_bytes);   // where the buffer lands
        LpProg(pcie, LP_DMA_WRITER, [&]() {
            if (!eng)
            {
                LpPush(pcie, LP_DMA_WRITER, lp_rx_base, 4);
            }
            LpPush(pcie, LP_DMA_WRITER, rx, lp_bytes);
        });
        LpProg(pcie, LP_DMA_READER, [&]() {
            if (eng)
            {
                LpPush(pcie, LP_DMA_READER, lp_tx_base + lp_bytes, 4);
            }
            LpPush(pcie, LP_DMA_READER, lp_tx_base, lp_bytes);
        });
        stim[S_LP_SHORT]++;
        unsigned w  = 0;
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (w < 1 && GetLinkTimeNs(rc_node) < t0 + LP_WAIT_NS / 4)
        {
            LinkIdle(100, rc_node);
            w = LpProgCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
        }
        unsigned bad = 0;
        for (unsigned i = 0; i < lp_bytes / 4; i++)
        {
            bad += pcie->readRamWord(rx + 4 * i, 1) != LpPattern(0, i);
        }
        if (w < 1 || bad)
        {
            VPrint("**** ERROR: RC model: LitePCIe after a %s descriptor of 4 bytes: the ordinary buffer %s, %u of %u words wrong\n",
                   eng ? "Reader" : "Writer", w ? "done" : "never done", bad, lp_bytes / 4);
            errors++;
        }
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
    }
}
#endif

//-------------------------------------------------------------
// CfgDma()
//
// The tester: config reads while the endpoint's DMA runs both ways.
//   make CFG_DMA=N (A7RC_CFG_DMA, read at run time): N config reads; default
//     0, off. CASE=cfg-dma takes CFG_DMA_DEFAULT unless set.
// The DMA, by endpoint:
//   - LitePCIe's (EP_LITEPCIE_CSR): Reader and Writer in Loop mode through
//     the loopback. The Reader's MRd go up and the RC's CplDs down; the
//     Writer's MWr go up.
//   - ep_dma.h's program (EP_STREAM_KICK): its own writes and reads, back to
//     back. Without either (A7RC_NO_DMA) the stage is left out.
// The config reads: Type 0, 00h-FFh, a DW each in turn.
//   First half steady: one at a time, 0 to 2 x CFG_DMA_GAP_NS apart.
//   Second half in bursts: CFG_DMA_BURST back to back, all outstanding, as
//   host cores reading at once (lspci, a monitor, a driver).
// Why: on a board (a Raspberry Pi CM5 host) a config read during the
// endpoint's DMA got no Completion. The host read all ones and stalled for
// 0.28-0.49 s. The cause there: its TX arbiter's race between its own
// Completion and the user's TLP (CfgRace() has the same race with BAR reads).
// make MSI_EVERY=N (A7RC_MSI_EVERY): LitePCIe's IRQs on, an MSI every N
// buffers each way, at most 4: the config Completions meet MSIs.
// make CFG_DMA_C2H=1 (A7RC_CFG_DMA_C2H): the endpoint streams posted writes
// only, without pause, as a camera does.
//   - LitePCIe: the Writer alone in Loop mode, loopback off. Its data comes
//     from the endpoint's own source, started by BAR0 writes the endpoint
//     names: A7RC_C2H_SRC and A7RC_C2H_SRC_OFF, "offset=value,..." (make
//     C2H_SRC=, C2H_SRC_OFF=). Its data is not checked.
//   - ep_dma.h (EP_C2H_KICK): writes back to back; its last blocks checked.
// A Completion that waits for posted writes queued after its request starves
// while such a stream never pauses (TL.CPL-WAIT).
// Pass:
//   - each config read completes with SC within cfg_dma_limit_ns, default
//     CFG_DMA_CTO_NS: the shortest Completion Timeout a host may set (2.8,
//     Device Control 2). make CFG_DMA_LIMIT_US=N sets it (TL.CPL-WAIT)
//   - its data not all ones; 00h-3Fh as read before
//   - the DMA moves data in each half, and its data checks out: LitePCIe's
//     RX buffers (LpCheck()), the stream's own compare (ep_dma.h)
// The checker judges ordering and credits as always. A read without its
// Completion in the firmware timeout ends the tester: the endpoint went silent.
//-------------------------------------------------------------

#define CFG_DMA_DEFAULT       1000
#define CFG_DMA_GAP_NS        1000
#define CFG_DMA_BURST         8
#define CFG_DMA_CTO_NS        50000           // 50 us: the shortest Completion Timeout (2.8)
#define CFG_DMA_ERR_MAX       8               // error lines printed, at most

static int      cfg_dma_reads    = 0;
static bool     cfg_dma_c2h      = false;  // CFG_DMA_C2H=1: posted writes only, no pause
static uint64_t cfg_dma_limit_ns = CFG_DMA_CTO_NS;

#if defined(EP_LITEPCIE_CSR) || !defined(A7RC_NO_DMA)
#ifdef EP_LITEPCIE_CSR
// The endpoint's C2H source: BAR0 writes from env, "offset=value,..."
static void LpSrcWrites(pcieModelClass *pcie, const char *env)
{
    const char *s = getenv(env);
    while (s && *s)
    {
        char    *e;
        uint32_t off = (uint32_t)strtoul(s, &e, 0);
        if (*e != '=')
        {
            VPrint("**** ERROR: RC model: %s: \"offset=value,...\" expected at \"%s\"\n", env, s);
            errors++;
            return;
        }
        uint32_t v = (uint32_t)strtoul(e + 1, &e, 0);
        LpWr(pcie, off - EP_LITEPCIE_CSR, v);   // LpWr() counts from the LitePCIe registers
        s = (*e == ',') ? e + 1 : e;
    }
}
#endif

static void CfgDma(pcieModelClass *pcie)
{
    if (cfg_dma_reads <= 0)
    {
        return;
    }
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
#ifdef EP_LITEPCIE_CSR
    const unsigned bufs0 = lp_bufs, bytes0 = lp_bytes;
    lp_bufs              = 8;               // a short loop: every RX buffer written again soon
    LpOn(pcie);
    if (cfg_dma_c2h)
    {
        lp_bytes = 4096;                    // long buffers, as a camera driver's: few gaps between them
        LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
        LpSrcWrites(pcie, "A7RC_C2H_SRC");
    }
#else
    const uint32_t il = CfgSweepRd(pcie, 0x3c);
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
#endif

    // The config space before the DMA
    uint32_t hdr[CFG_SWEEP_DWS];
    for (int k = 0; k < CFG_SWEEP_DWS; k++)
    {
        hdr[k] = 0;
        Request(pcie, TL_CFGRD0, FW_EP | (4 * k), 0, &hdr[k], 0, "cfg dma: config space before the DMA");
    }

    // The DMA started; 'moved' counts its progress
#ifdef EP_LITEPCIE_CSR
    // MSI_EVERY given: the engines' IRQs on, an MSI every N buffers each way,
    // at most half the table. Nobody clears the vector, and each IRQ still
    // sends its MSI: the config Completions meet them in the endpoint.
    const char    *every_env = getenv("A7RC_MSI_EVERY");
    const bool     irqs      = every_env && *every_env;
    const unsigned per0      = lp_per_irq;
    const unsigned msis0     = ChkMsiSeen();
    uint32_t       msi_ctl = 0, msi_cmd = 0, msi_ptr = 0;
    if (irqs)
    {
        msi_ptr = MsiOn(pcie, &msi_ctl, &msi_cmd);  // MSI Enable on
        ChkMsiExpect(0);                            // no marker: LitePCIe's MSIs
        lp_per_irq = LpMsiEvery();
        lp_per_irq = (lp_per_irq > lp_bufs / 2) ? lp_bufs / 2 : lp_per_irq;
        LpWr(pcie, LP_MSI_ENABLE, (1u << LP_WRITER_IRQ) | (cfg_dma_c2h ? 0 : 1u << LP_READER_IRQ));
    }
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, irqs);
    if (!cfg_dma_c2h)
    {
        LpStart(pcie, LP_DMA_READER, lp_tx_base, true, irqs);
    }
    auto moved = [&]() { return LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS)); };
    char unit[64];
    snprintf(unit, sizeof unit, cfg_dma_c2h ? "buffers of %u bytes C2H" : "buffers of %u bytes each way", lp_bytes);
    const unsigned blk_bytes = lp_bytes;
    const unsigned reqs0     = moved();
    const char *what = cfg_dma_c2h ? "LitePCIe's Writer alone in Loop mode, the endpoint's source (C2H_SRC)"
                                   : "LitePCIe's Reader and Writer in Loop mode";
    // The RX buffers: right once the Writer went twice round since they were
    // poisoned. Each loop writes the same data, so a check may meet a write.
    unsigned poison_at = moved();
    auto rx_check = [&]() {
        if (cfg_dma_c2h)
        {
            return;                         // the source's data: the endpoint's own
        }
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (moved() - poison_at < 2 * lp_bufs && GetLinkTimeNs(rc_node) < t0 + LP_WAIT_NS)
        {
            LinkIdle(100, rc_node);
        }
        for (unsigned b = 0; b < lp_bufs; b++)
        {
            LpCheck(pcie, b);
            for (unsigned w = 0; w < lp_bytes / 4; w++)
            {
                pcie->writeRamWord(lp_rx_base + b * lp_bytes + 4 * w, LP_POISON, 1);
            }
        }
        poison_at = moved();
    };
#else
    const uint32_t kick = cfg_dma_c2h ? EP_C2H_KICK : EP_STREAM_KICK;
    auto moved = [&]() {
        unsigned reqs, left;
        ChkEpDma(&reqs, &left);
        return reqs;
    };
    const unsigned reqs0 = moved();         // before the kick: the stream counted from its first write
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | kick);
    hdr[0x3c / 4] = (il & ~0xffu) | kick;
    const char    *unit      = cfg_dma_c2h ? "writes" : "requests";
    const unsigned blk_bytes = cfg_dma_c2h ? EP_STREAM_BYTES : EP_STREAM_BYTES / 2;   // a write and a read a block
    const char    *what      = cfg_dma_c2h ? "the endpoint's own writes alone, back to back (EP_C2H_KICK)"
                                           : "the endpoint's own writes and reads (EP_STREAM_KICK)";
    auto           rx_check  = [&]() {};    // the endpoint compares its data itself
#endif
    FaultMark(cfg_dma_c2h ? "config reads, the endpoint streaming posted writes" : "config reads, the endpoint's DMA running both ways");
    LinkIdle(1000, rc_node);

    // Per tag: outstanding, its DW, sent at, late already
    bool     out[MIX_MAX_OUT], late[MIX_MAX_OUT];
    int      reg_of[MIX_MAX_OUT];
    uint64_t sent_ns[MIX_MAX_OUT];
    unsigned issued[MIX_MAX_OUT];
    for (int t = 0; t < MIX_MAX_OUT; t++)
    {
        out[t]    = false;
        late[t]   = false;
        issued[t] = ChkTagGen(t);
    }
    auto busy = [&](const int t) { return ChkTagLive(t) || ChkTagGen(t) != issued[t]; };

    int      done = 0, bad = 0, outs = 0, reg = 0, tag = 0, bursts = 0, after_stop = 0;
    uint64_t lat_min = ~0ull, lat_max = 0, lat_sum = 0;
    bool     streaming  = true;             // the stream runs; stop() ends it (below)
    uint64_t stop_ns    = 0;
    unsigned stop_moved = 0;                // moved() as it stopped ...
    bool     moved_ok   = true;             // ... if it could be read
    auto     err = [&](const int t, const char *msg) {
        if (++bad <= CFG_DMA_ERR_MAX)
        {
            VPrint("**** ERROR: RC model: cfg dma: config read of DW %03xh (tag %d): %s\n", 4 * reg_of[t], t, msg);
        }
        errors++;
    };
    auto retire = [&](const int t) {
        bool     seen = (cpl_tag_seen >> t) & 1;
        int      st   = cpl_tag_status[t];
        uint32_t v    = __builtin_bswap32(cpl_tag_data[t]);   // configuration data travels little-endian
        uint32_t want = hdr[reg_of[t]];
        uint64_t lat  = (cpl_tag_ns[t] > sent_ns[t]) ? cpl_tag_ns[t] - sent_ns[t] : 0;
        char     msg[96];
        if (!seen || st != CPL_SUCCESS)
        {
            snprintf(msg, sizeof(msg), "Completion status %d, not Successful", st);
            err(t, seen ? msg : "no Completion");
        }
        else if ((v == 0xffffffff && want != 0xffffffff) || (reg_of[t] < 16 && v != want))
        {
            snprintf(msg, sizeof(msg), "0x%08x, before 0x%08x", v, want);
            err(t, msg);
        }
        if (seen && !late[t])
        {
            char wmsg[192];
            snprintf(wmsg, sizeof(wmsg), "config read of DW %03xh (tag %d): its Completion after %.1f us, over %llu us, %s",
                     4 * reg_of[t], t, lat / 1000.0, (unsigned long long)cfg_dma_limit_ns / 1000, what);
            ChkCplWait(lat <= cfg_dma_limit_ns, wmsg);
            bad += lat > cfg_dma_limit_ns;
        }
        lat_min = (lat < lat_min) ? lat : lat_min;
        lat_max = (lat > lat_max) ? lat : lat_max;
        lat_sum += lat;
        after_stop += stop_ns && cpl_tag_ns[t] >= stop_ns;
        out[t] = false;
        done++;
        outs--;
    };

    // The stream stopped, at the end or early (CFG_DMA_C2H=1: reads waiting
    // FW_CPL_TIMEOUT_NS). A starved Completion then comes; a lost one not.
    auto stop = [&]() {
        if (!streaming)
        {
            return;
        }
        stop_ns   = GetLinkTimeNs(rc_node);
        streaming = false;
#ifdef EP_LITEPCIE_CSR
        // A register read would meet the late config Completions: not read then
        moved_ok   = !outs;
        stop_moved = moved_ok ? moved() : 0;
        LpStop(pcie, LP_DMA_WRITER);
        if (!cfg_dma_c2h)
        {
            LpStop(pcie, LP_DMA_READER);
        }
        LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
        if (cfg_dma_c2h)
        {
            LpSrcWrites(pcie, "A7RC_C2H_SRC_OFF");
        }
        if (irqs)
        {
            LpWr(pcie, LP_MSI_ENABLE, 0);
            LpWr(pcie, LP_MSI_CLEAR, 3);
            if (msi_ptr)
            {
                CfgSweepWr(pcie, msi_ptr, msi_ctl & ~0x00710000u);   // MSI Enable off
            }
        }
#else
        stop_moved = moved();
        CfgSweepWr(pcie, 0x3c, il);             // the stream ends; its last reads drain
#endif
    };

    uint64_t t0 = GetLinkTimeNs(rc_node);
    unsigned moved_half[2] = {0, 0};
    for (int half = 0; half < 2; half++)
    {
        const int n    = half ? cfg_dma_reads - cfg_dma_reads / 2 : cfg_dma_reads / 2;
        unsigned  m0   = moved();
        int       sent = 0;
        uint64_t  next = 0;
        while ((sent < n && streaming) || outs)
        {
            uint64_t now = GetLinkTimeNs(rc_node);
            for (int t = 0; t < MIX_MAX_OUT; t++)
            {
                if (out[t] && !busy(t))
                {
                    retire(t);
                }
                else if (out[t] && now >= sent_ns[t] + cfg_dma_limit_ns && !late[t])
                {
                    late[t] = true;
                    bad++;
                    char msg[192];
                    snprintf(msg, sizeof(msg), "config read of DW %03xh (tag %d): no Completion within %llu us, %s", 4 * reg_of[t],
                             t, (unsigned long long)cfg_dma_limit_ns / 1000, what);
                    ChkCplWait(false, msg);
                }
                else if (out[t] && now >= sent_ns[t] + FW_CPL_TIMEOUT_NS && cfg_dma_c2h && streaming)
                {
                    VPrint("===> RC model: cfg dma: %d config read(s) waiting %.2f ms: the stream stopped\n", outs,
                           FW_CPL_TIMEOUT_NS / 1e6);
                    stop();
                }
                else if (out[t] && now >= sent_ns[t] + FW_CPL_TIMEOUT_NS && (!stop_ns || now >= stop_ns + FW_CPL_TIMEOUT_NS))
                {
                    VPrint("**** ERROR: RC model: cfg dma: the endpoint went silent after %d config reads: %d without a "
                           "Completion for %.2f ms, %s\n", done, outs, FW_CPL_TIMEOUT_NS / 1e6, what);
                    errors++;
                    CplLost("the cfg dma", true);
                    return;
                }
            }
            if (sent < n && streaming && !outs && now >= next)
            {
                int k = half ? ((n - sent < CFG_DMA_BURST) ? n - sent : CFG_DMA_BURST) : 1;
                for (int i = 0; i < k; i++, sent++)
                {
                    while (out[tag] || busy(tag))
                    {
                        tag = (tag + 1) % MIX_MAX_OUT;
                    }
                    cpl_tag_seen &= ~(1u << tag);
                    issued[tag]++;
                    out[tag]    = true;
                    late[tag]   = false;
                    reg_of[tag] = reg;
                    pcie->cfgRead(FW_EP | (4 * reg), 4, tag, FW_REQUESTER_ID, SEND);
                    sent_ns[tag] = GetLinkTimeNs(rc_node);   // cfgRead() returns once the TLP is out
                    reg          = (reg + 1) % CFG_SWEEP_DWS;
                    tag          = (tag + 1) % MIX_MAX_OUT;
                    outs++;
                    stim[S_CFG_DMA]++;
                }
                bursts += half;
                next = GetLinkTimeNs(rc_node) + Rand(2 * CFG_DMA_GAP_NS + 1);
            }
            else
            {
                LinkIdle(1, rc_node);
            }
        }
        moved_half[half] = streaming ? moved() - m0 : moved_ok ? stop_moved - m0 : 0;
        if (!moved_half[half] && streaming)
        {
            VPrint("**** ERROR: RC model: cfg dma: the DMA stood still in the %s half (%s)\n", half ? "second" : "first", what);
            errors++;
        }
        rx_check();
    }
    const bool early = !streaming;
    double     us    = ((early ? stop_ns : GetLinkTimeNs(rc_node)) - t0) / 1000.0;
    unsigned   total = !early ? moved() - reqs0 : moved_ok ? stop_moved - reqs0 : 0;   // ... since the stream began

    // The DMA stopped
    stop();
#ifdef EP_LITEPCIE_CSR
    lp_bufs  = bufs0;
    lp_bytes = bytes0;
    if (irqs)
    {
        VPrint("===> RC model: cfg dma: %u MSI(s), an IRQ every %u buffers each way (MSI_EVERY)\n", ChkMsiSeen() - msis0,
               lp_per_irq);
    }
    lp_per_irq = per0;
#else
    unsigned reqs = 0, left = 1, last = ~0u;
    uint64_t t1 = GetLinkTimeNs(rc_node);
    while ((left || reqs != last) && GetLinkTimeNs(rc_node) < t1 + 300000)
    {
        last = reqs;                            // ... and its last writes are in
        LinkIdle(1000, rc_node);
        ChkEpDma(&reqs, &left);
    }
    if (left)
    {
        VPrint("**** ERROR: RC model: cfg dma: %u of the endpoint's reads not completed after the stream\n", left);
        errors++;
    }
    // EP_C2H_KICK: the last blocks in their slots, as written
    const unsigned writes = reqs - reqs0;
    for (unsigned j = 0, wrong = 0; cfg_dma_c2h && j < EP_STREAM_SLOTS && j < writes; j++)
    {
        unsigned k = writes - 1 - j;
        uint32_t a = EP_C2H_BASE + (k % EP_STREAM_SLOTS) * EP_STREAM_BYTES;
        for (unsigned i = 0; i < EP_STREAM_BYTES; i++)
        {
            if (((pcie->readRamWord(a + (i & ~3u), 1) >> (8 * (i & 3))) & 0xff) != EpStreamByte(k, i) && wrong++ == 0)
            {
                VPrint("**** ERROR: RC model: cfg dma: write %u, byte %u wrong in the RC's memory\n", k, i);
                errors++;
            }
        }
    }
    stim[S_EP_REQ] += moved_half[0] + moved_half[1];
#endif
    CfgSweepWr(pcie, CFG_COMMAND, cmd);

    VPrint("===> RC model: cfg dma: %d config reads during %s (%d steady, %d in %d bursts of up to %d), %d bad, "
           "Completions in %llu to %llu ns (mean %llu)\n", done, what, cfg_dma_reads / 2, cfg_dma_reads - cfg_dma_reads / 2,
           bursts, CFG_DMA_BURST, bad, (unsigned long long)(done ? lat_min : 0), (unsigned long long)lat_max,
           (unsigned long long)(done ? lat_sum / done : 0));
    VPrint("===> RC model: cfg dma: the DMA moved %u, then %u %s, in %.1f us: %.1f MB/s C2H\n", moved_half[0], moved_half[1],
           unit, us, us > 0 ? total * (double)blk_bytes / us : 0.0);
    if (early)
    {
        VPrint("===> RC model: cfg dma: the stream stopped early; %d Completion(s) came only after that%s\n", after_stop,
               moved_ok ? "" : "; the DMA's progress not read, config reads outstanding");
    }
}

static void CfgDmaCase(pcieModelClass *pcie)    // CASE=cfg-dma: the default length unless make CFG_DMA=N
{
    cfg_dma_reads = cfg_dma_reads ? cfg_dma_reads : CFG_DMA_DEFAULT;
    CfgDma(pcie);
}

//-------------------------------------------------------------
// The endpoint's DMA for NpPass(), BmeDma() and ReqD3(): writes and reads
// together, by endpoint.
//   - LitePCIe's (EP_LITEPCIE_CSR): Reader and Writer in Loop mode through
//     the loopback. Its RX buffers are checked once the Writer went twice
//     round since they were poisoned.
//   - ep_dma.h's program (EP_NP_KICK): writes, and reads of them once credits
//     let them; it compares its data itself.
//-------------------------------------------------------------

#define NP_WAIT_NS            30000           // non-posted UpdateFCs held until the endpoint is out of credits, at most ...
#define NP_HOLD_NS            15000           // ... then this long
#define NP_PASS_NS            10000           // a TLP, a config read's Completion, while non-posted credits are out
#define NP_PASS_READS         8
#define NP_DRAIN_NS           1000000         // the last reads of the endpoint's in, at most
#define DMA_RESUME_NS         200000          // DMA.RESUME: the longest stand-still (make DMA_RESUME_US=)
static uint64_t dma_resume_ns = DMA_RESUME_NS;

struct NpDma
{
    pcieModelClass *pcie;
    uint32_t        cmd = 0, il = 0;
    unsigned        poison_at = 0;
    unsigned        left0     = 0;      // ep_dma.h: reads left by earlier stages (never completed on purpose)
    uint32_t        enable    = 0;      // LitePCIe: the Reader's ENABLE register read back
    const char     *what = "";

    explicit NpDma(pcieModelClass *p) : pcie(p) {}

    unsigned Moved()
    {
#ifdef EP_LITEPCIE_CSR
        return LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS));
#else
        unsigned reqs, left;
        ChkEpDma(&reqs, &left);
        return reqs;
#endif
    }

    void Start()
    {
        cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
#ifdef EP_LITEPCIE_CSR
        LpOn(pcie);
        LpFill(pcie, 0);
        LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, false);
        LpStart(pcie, LP_DMA_READER, lp_tx_base, true, false);
        // A register written 1 that reads back more (its status bits), as a
        // driver reads it: no TL.ORDER there (RegRegions())
        enable = LpRd(pcie, LP_DMA0 + LP_DMA_READER + LP_DMA_ENABLE);
        VPrint("===> RC model: LitePCIe's Reader ENABLE written 1, reads 0x%x (a register: no TL.ORDER)\n", enable);
        poison_at = Moved();
        what      = "LitePCIe's Reader and Writer in Loop mode";
#else
        unsigned reqs;
        ChkEpDma(&reqs, &left0);
        il = CfgSweepRd(pcie, 0x3c);
        CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
        CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_NP_KICK);
        what = "the endpoint's own writes and reads (EP_NP_KICK)";
#endif
    }

#ifdef EP_LITEPCIE_CSR
    // The driver's restart: both stopped (4.4), then started again; the
    // Command register Stop() puts back stays the first Start()'s
    void Restart()
    {
        const uint32_t c = cmd;
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
        Start();
        cmd = c;
    }
#endif

    // DMA.RESUME: from Bus Master Enable back on (ResumeFrom()), its
    // progress: the count, when it last moved, the longest gap. Tick() at
    // each poll; Judge() ends the watch
    bool     rs_on = false;
    unsigned rs_m0 = 0, rs_m = 0;
    uint64_t rs_t = 0, rs_gap = 0;
    const char *rs_stage = "";

    void ResumeFrom(const char *stage)
    {
        const char *e = getenv("A7RC_DMA_RESUME_US");
        dma_resume_ns = (e && atoi(e) > 0) ? 1000ull * atoi(e) : DMA_RESUME_NS;
        rs_on    = true;
        rs_stage = stage;
        rs_m0 = rs_m = Moved();
        rs_t     = GetLinkTimeNs(rc_node);
        rs_gap   = 0;
    }

    void ResumeTick(const unsigned m)
    {
        uint64_t now = GetLinkTimeNs(rc_node);
        if (rs_on && m != rs_m)
        {
            rs_gap = std::max(rs_gap, now - rs_t);
            rs_t   = now;
            rs_m   = m;
        }
    }

    void ResumeJudge()
    {
        if (!rs_on)
        {
            return;
        }
        ResumeTick(Moved());
        rs_on        = false;
        uint64_t gap = std::max(rs_gap, GetLinkTimeNs(rc_node) - rs_t);
        char     msg[256];
        snprintf(msg, sizeof msg, "%s: after Bus Master Enable 0 and back on, the DMA moved %u %s, then none for %.1f us "
                 "(DMA_RESUME_US %llu): it stalled (%s)", rs_stage, rs_m - rs_m0,
#ifdef EP_LITEPCIE_CSR
                 "Writer buffers",
#else
                 "requests",
#endif
                 gap / 1000.0, (unsigned long long)dma_resume_ns / 1000, what);
        ChkDmaResume(rs_m != rs_m0 && gap <= dma_resume_ns, msg);
    }

    // Stopped; its data checked if 'check', else the abort reported.
    // LitePCIe: the check waits until the Writer went twice round since the
    // poison. The limit scales with the table: 50 MB/s at least.
    void Stop(const bool check)
    {
#ifdef EP_LITEPCIE_CSR
        const uint64_t limit = LP_WAIT_NS + 2ull * lp_bufs * lp_bytes * 20;
        uint64_t       t0    = GetLinkTimeNs(rc_node);
        unsigned       moved = check ? Moved() - poison_at : 0;
        while (check && moved < 2 * lp_bufs && GetLinkTimeNs(rc_node) < t0 + limit)
        {
            LinkIdle(100, rc_node);
            moved = Moved() - poison_at;
            ResumeTick(moved + poison_at);
        }
        ResumeJudge();
        if (check && moved < 2 * lp_bufs)
        {
            VPrint("===> RC model: %s: the Writer moved %u of %u buffers in %.1f us; the rest not rewritten\n", what, moved,
                   2 * lp_bufs, limit / 1000.0);
        }
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
        LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
        for (unsigned b = 0; check && b < lp_bufs; b++)
        {
            LpCheck(pcie, b);
        }
        if (!check)
        {
            VPrint("===> RC model: %s stopped: data not checked; a read dropped at the TX head must fail at once, "
                   "no Completion Timeout (TL.CTO-SENT)\n", what);
        }
#else
        ResumeJudge();                          // before the kick goes: the DMA still runs
        CfgSweepWr(pcie, 0x3c, il);             // the kick taken away: the last reads drain (EpNp())
        unsigned reqs, left = left0 + 1;
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (left > left0 && GetLinkTimeNs(rc_node) < t0 + NP_DRAIN_NS)
        {
            LinkIdle(100, rc_node);
            ChkEpDma(&reqs, &left);
        }
        if (left > left0)
        {
            VPrint("**** ERROR: RC model: %s: %u read(s) without their Completions at the end\n", what, left - left0);
            errors++;
        }
#endif
        CfgSweepWr(pcie, CFG_COMMAND, cmd);
    }
};

// Non-posted UpdateFCs held until the endpoint is out of non-posted header
// credits, at most NP_WAIT_NS. Then held NP_HOLD_NS more: 45 us at most, the
// 30 us of 2.6.1.2 and its +50%. How soon depends on the endpoint's read rate.
// NpHold() starts the hold, NpStarved() waits. Starvation counts only from
// NP_SETTLE_NS into the hold: an UpdateFC sent just before it may still
// arrive. With 1 header credit the endpoint runs out at every read.
#define NP_SETTLE_NS          2000

static uint64_t np_hold_ns = 0;

static int NpFcTick(void)
{
    return (GetLinkSpeed(rc_node) == 2) ? 2 : 4;
}

static void NpHold(void)
{
    HoldFcType(NP_WAIT_NS / NpFcTick(), FC_HOLD_NP, rc_node);
    stim[S_NP_HOLD]++;
    np_hold_ns = GetLinkTimeNs(rc_node);
}

static bool NpStarved(void)
{
    while ((!ChkNpState().starved || GetLinkTimeNs(rc_node) < np_hold_ns + NP_SETTLE_NS) &&
           GetLinkTimeNs(rc_node) < np_hold_ns + NP_WAIT_NS)
    {
        LinkIdle(100, rc_node);
    }
    if (!ChkNpState().starved)
    {
        return false;
    }
    HoldFcType(NP_HOLD_NS / NpFcTick(), FC_HOLD_NP, rc_node);
    return true;
}

// A config request sent, its Completion awaited up to 'limit_ns': the
// latency, or ~0 if none came. 'rd' takes a read's data.
static uint64_t CfgTimed(pcieModelClass *pcie, const bool wr, const uint32_t addr, const uint32_t v,
                         const uint64_t limit_ns, uint32_t *rd = NULL)
{
    int tag = NewTag();
    cpl_tag_seen &= ~(1u << tag);
    if (wr)
    {
        PktData_t buf[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff),
                            (PktData_t)(v >> 24)};
        LogRcTlp("CfgWr0", addr, 1, buf, 4);
        pcie->cfgWrite(addr, buf, 4, tag, FW_REQUESTER_ID, SEND);
    }
    else
    {
        LogRcTlp("CfgRd0", addr, 1, NULL, 0);
        pcie->cfgRead(addr, 4, tag, FW_REQUESTER_ID, SEND);
    }
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (!((cpl_tag_seen >> tag) & 1) && GetLinkTimeNs(rc_node) < t0 + limit_ns)
    {
        LinkIdle(10, rc_node);
    }
    if (!((cpl_tag_seen >> tag) & 1))
    {
        return ~0ull;
    }
    if (rd)
    {
        *rd = __builtin_bswap32(cpl_tag_data[tag]);
    }
    return (cpl_tag_ns[tag] > t0) ? cpl_tag_ns[tag] - t0 : 0;
}

//-------------------------------------------------------------
// NpPass()
//
// The tester: the endpoint's DMA runs both ways, and the RC holds its
// non-posted UpdateFCs until the endpoint runs out of non-posted header
// credits with a read to send, then NP_HOLD_NS more (NpHold(), NpStarved()).
// Then the RC sends NP_PASS_READS config reads (LitePCIe: every other one a
// register read).
// Posted requests must be able to pass a blocked non-posted one, and
// Completions may (2.4.1, Table 2-34 A3, A4, D3, D4). An endpoint whose TX
// queue waits behind the read stalls everything until the credits come.
// Pass (TL.NP-PASS):
//   - each read's Completion within NP_PASS_NS while the credits are out
//   - posted TLPs from the endpoint while the credits are out, in all the
//     stage's windows of starvation
//   - the DMA's data right afterwards (NpDma)
// The checker judges it passively too: a TLP within 10 us while it owes one.
// Skipped when the RC advertised infinite non-posted credits (seed % 4 == 3).
//-------------------------------------------------------------

static void NpPass(pcieModelClass *pcie)
{
    if (!ChkNpFinite())
    {
        VPrint("===> RC model: np pass: skipped, the RC's non-posted credits are infinite\n");
        return;
    }
    NpDma dma(pcie);
    dma.Start();
    LinkIdle(2000, rc_node);
    FaultMark("non-posted credits held, the DMA running: posted requests and Completions pass the read");
    NpHold();                                   // before the read below: the hold covers it
    const ChkNp    n0 = ChkNpState();           // the stage's windows counted from here
    const unsigned m0 = dma.Moved();
    char           msg[256];
    // Never out of credits: a DMA with fewer reads in flight than the RC's
    // credits; the rule cannot be set up, skipped. A DMA that moved nothing
    // meanwhile stood still: that fails
    unsigned r0, r1, left;
    ChkEpDma(&r0, &left);                       // the endpoint's requests, any DMA
    if (!NpStarved())
    {
        ChkEpDma(&r1, &left);
        const bool ran = r1 != r0;
        snprintf(msg, sizeof msg, "np pass: the endpoint never ran out of non-posted credits, %s (%s)",
                 ran ? "its reads in flight fewer than the RC's credits" : "its DMA stood still", dma.what);
        if (ran)
        {
            GoalSkip("np-pass", msg);
        }
        else
        {
            ChkNpPass(false, msg);
        }
        dma.Stop(true);
        return;
    }
    const uint64_t t0 = GetLinkTimeNs(rc_node);   // starved from here
    int      reads = 0, late = 0;
    uint64_t lat_max = 0;
    for (int i = 0; i < NP_PASS_READS && ChkNpState().starved; i++)
    {
        uint64_t lat;
        uint32_t v = 0;
#ifdef EP_LITEPCIE_CSR
        if (i & 1)
        {
            uint64_t t = GetLinkTimeNs(rc_node);
            v          = LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS);
            lat        = GetLinkTimeNs(rc_node) - t;
        }
        else
#endif
        {
            lat = CfgTimed(pcie, false, FW_EP | (4 * (i % 16)), 0, NP_PASS_NS * 3, &v);
        }
        stim[S_NP_CFG]++;
        reads++;
        late += lat > NP_PASS_NS;
        lat_max = (lat > lat_max) ? lat : lat_max;
        if (lat > NP_PASS_NS)
        {
            snprintf(msg, sizeof msg, "np pass: read %d's Completion %s, over %d us, the endpoint out of non-posted credits (%s)", i,
                     lat == ~0ull ? "missing" : "late", NP_PASS_NS / 1000, dma.what);
            ChkNpPass(false, msg);
        }
        else
        {
            ChkNpPass(true, "");
        }
    }
    while (GetLinkTimeNs(rc_node) < t0 + NP_HOLD_NS + 2000)
    {
        LinkIdle(100, rc_node);
    }
    // Every window of the stage counts, not just the last
    const ChkNp    n1      = ChkNpState();
    const unsigned posted  = n1.posted_all - n0.posted_all;
    const unsigned cpls    = n1.cpls_all - n0.cpls_all;
    const unsigned windows = n1.windows - n0.windows + (n0.starved ? 1 : 0);
    snprintf(msg, sizeof msg, "np pass: %u posted TLPs and %u Completions from the endpoint while out of non-posted credits, "
             "%u window(s) (%s)", posted, cpls, windows, dma.what);
    ChkNpPass(posted > 0, msg);
    const unsigned m1 = dma.Moved();
    dma.Stop(true);
    VPrint("===> RC model: np pass: %d reads, %d late, the slowest in %.1f us; %u posted, %u Completions while starved, "
           "%u window(s); the DMA moved %u, %s\n", reads, late, lat_max == ~0ull ? -1.0 : lat_max / 1000.0, posted, cpls, windows,
           m1 - m0, dma.what);
}

//-------------------------------------------------------------
// BmeDma(), ReqD3()
//
// The tester: the endpoint's DMA runs both ways, and the host's non-posted
// queue is full (SetFcFreeze(), as TxnPend()): no credit comes back, the
// UpdateFCs still go, so it may last any time. Once the endpoint has been
// out TXN_QUEUE_NS: its next read waits for a credit, writes behind it.
// Then a Configuration Write:
//   BmeDma(): Bus Master Enable 0, Memory Space kept (7.5.1.1)
//   ReqD3():  PowerState D3hot, Bus Master Enable kept (5.3.1.4.1), full only
// Its Completion must come within cfg_dma_limit_ns, 50 us (TL.CPL-WAIT): an
// endpoint that holds the read at its TX head may hold that Completion
// behind it for good. Then the credits back, and for 30 us no request of the
// endpoint's: TL.REQ-BME (passive), TL.REQ-D3 (from 2 us after the
// Completion, our choice). Then Bus Master Enable back, or D0 (enumerated
// again if No_Soft_Reset is 0).
// The waiting read may be dropped (an endpoint's choice). Never on the link,
// it must fail at once, with no Completion Timeout (TL.CTO-SENT, judged
// where AER is read; CHK_FAULT_CPL_LOST still lets Device Status show one).
// LitePCIe's data is not checked: the drop fails its Reader's pass.
// ep_dma.h's program checks what it read and reports the reads dropped.
// The goal: the endpoint out of non-posted credits at the write. Skipped
// with infinite non-posted credits.
//-------------------------------------------------------------

#define TXN_FREEZE_NS         1000000         // the endpoint out of credits within this, at most ...
#define TXN_QUEUE_NS          5000            // ... and out this long: its next request waits at its TX head

// The host's queue of 'type' full (SetFcFreeze()) until the endpoint is out
// of those credits for TXN_QUEUE_NS, at most TXN_FREEZE_NS. True if out
// then. With infinite credits nothing is frozen.
// Out once is not enough: credits freed before the freeze still come back,
// in the next UpdateFC on the timer (2.6.1.2). The endpoint takes them, its
// read goes, and it runs out again.
static bool FcFreezeOut(const int type)
{
    if (!ChkFcFinite(type))
    {
        return false;
    }
    SetFcFreeze(1u << type, rc_node);
    const uint64_t t0  = GetLinkTimeNs(rc_node);
    uint64_t       out = 0;                     // since when out, 0: not out
    while (GetLinkTimeNs(rc_node) < t0 + TXN_FREEZE_NS)
    {
        const uint64_t now = GetLinkTimeNs(rc_node);
        if (!ChkFcOut(type))
        {
            out = 0;
        }
        else if (!out)
        {
            out = now;
        }
        else if (now >= out + TXN_QUEUE_NS)
        {
            return true;
        }
        LinkIdle(100, rc_node);
    }
    return ChkFcOut(type);
}

// One credit more of the frozen 'type': the freeze lifted for one pace of
// the host, a header and a data credit freed every that many symbol times
// (4, or make FC_RATE=N)
static void FcGiveOne(const int type)
{
    const char *e = getenv("A7RC_FC_RATE");
    SetFcFreeze(0, rc_node);
    LinkIdle((e && atoi(e) > 0) ? atoi(e) : DEFAULT_HFC_CONSUMPTION_RATE, rc_node);
    SetFcFreeze(1u << type, rc_node);
}

static void DmaOff(pcieModelClass *pcie, const bool d3)
{
    const char *name = d3 ? "d3 dma" : "bme dma";
    int         pm   = d3 ? Cap(pcie, 0x01) : 0;
    if (d3 && (!pm || FullOnly("no request in D3hot, Bus Master Enable set")))
    {
        return;
    }
    uint32_t pmcsr = pm ? CfgSweepRd(pcie, pm + 4) : 0;
    bool     nsr   = (pmcsr & 8) != 0;
    NpDma    dma(pcie);
    dma.Start();
    LinkIdle(2000, rc_node);
    const bool held = FcFreezeOut(FC_NONPOST);   // else no read waits: the DMA running alone
    FaultMark(d3 ? "D3hot, a read waiting for credits, writes behind it: no request" :
                   "Bus Master Enable 0, a read waiting for credits, writes behind it: no request");
    ChkFault(CHK_FAULT_CPL_LOST);               // lenient: Device Status may show a Non-Fatal (AER: TL.CTO-SENT)
    const uint32_t addr = d3 ? FW_EP | (pm + 4) : FW_EP | CFG_COMMAND;
    const uint32_t v    = d3 ? (pmcsr & 0x0000fffc & ~0x8000u) | 3 : (dma.cmd | 0x2) & ~0x4u;
    uint64_t       lat  = CfgTimed(pcie, true, addr, v, cfg_dma_limit_ns);
    stim[d3 ? S_REQ_D3 : S_BME_DMA]++;
    char msg[256];
    snprintf(msg, sizeof msg, "%s: the %s write's Completion %s, over %llu us, a read waiting for credits%s (%s)", name,
             d3 ? "PMCSR D3hot" : "Command Bus Master Enable 0", lat == ~0ull ? "missing" : "late",
             (unsigned long long)cfg_dma_limit_ns / 1000, held ? "" : " (none: not out of credits)", dma.what);
    ChkCplWait(lat != ~0ull, msg);
    SetFcFreeze(0, rc_node);                    // the credits back: a read still held would go now
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + 2000)
    {
        LinkIdle(10, rc_node);
    }
    unsigned r0, r1, left;
    ChkEpDma(&r0, &left);
    while (GetLinkTimeNs(rc_node) < t0 + 32000)
    {
        LinkIdle(100, rc_node);
    }
    ChkEpDma(&r1, &left);
    if (d3)
    {
        snprintf(msg, sizeof msg, "%u request(s) of the endpoint's in 30 us of D3hot, Bus Master Enable set (%s)", r1 - r0, dma.what);
        ChkReqD3(r1 == r0, msg);
    }
    VPrint("===> RC model: %s: its Completion in %.1f us%s; %u request(s) of the endpoint's in the next 30 us\n", name,
           lat == ~0ull ? -1.0 : lat / 1000.0, held ? ", a read waiting for credits" : "", r1 - r0);
    if (!ChkFcFinite(FC_NONPOST))
    {
        GoalSkip(d3 ? "d3-dma" : "bme-dma", "the RC's non-posted credits are infinite: no read waits");
    }
    else
    {
        Goal(d3 ? "d3-dma" : "bme-dma", held, "a read of the endpoint's waiting for non-posted credits at the %s write",
             d3 ? "D3hot" : "Bus Master Enable 0");
    }
    if (lat == ~0ull)
    {
        VPrint("**** ERROR: RC model: %s: no Completion in %llu us; the endpoint's queue blocked?\n", name,
               (unsigned long long)cfg_dma_limit_ns / 1000);
    }
    if (d3)
    {
        Request(pcie, TL_CFGWR0, FW_EP | (pm + 4), pmcsr & 0x0000fffc & ~0x8000u, NULL, 0, "PowerState D0 after the DMA in D3hot");
        LinkIdle(1000, rc_node);
        if (!nsr)
        {
            ChkFnReset();
            Reenumerate(pcie, "D3hot to D0 after the DMA, No_Soft_Reset 0");
            return;
        }
    }
    else
    {
        Request(pcie, TL_CFGWR0, FW_EP | CFG_COMMAND, dma.cmd | 0x6, NULL, 0, "Bus Master Enable back after the DMA");
    }
#ifdef EP_LITEPCIE_CSR
    dma.Stop(false);
#else
    dma.Stop(true);
#endif
}

static void BmeDma(pcieModelClass *pcie)
{
    DmaOff(pcie, false);
}

static void ReqD3(pcieModelClass *pcie)
{
    DmaOff(pcie, true);
}

//-------------------------------------------------------------
// BmeDrops
//
// The endpoint's count of the requests it dropped at Bus Master Enable 0, a
// BAR0 register (DMA.BME-DROPS). Where it is depends on the endpoint: an
// adapter each (bme_drops_adapters[]). Without one, not judged.
// The register, the same in every adapter: two 8-bit counts, MemWr and MRd,
// that stop at 255. A write clears both.
// The RC sees only the link: a request waiting for credits, none sent after.
// Where it waited, the adapter says. Only one in the queue the endpoint
// drops from is counted; a DMA that holds a read until it has a credit never
// queues it.
//   Judge(): after a round, the count of each kind seen waiting there 1 at
//     least.
//   Cleared(): written, it reads 0. Call it with Bus Master Enable set, so
//     that nothing is dropped meanwhile.
//-------------------------------------------------------------

struct BmeDropsAdapter
{
    const char *name;
    uint32_t    id;                             // Vendor and Device ID (config 00h)
    uint32_t    off;                            // BAR0 offset
    bool        le;                             // little-endian (readl()), else big-endian
    int         wr, rd;                         // the MemWr and MRd counts: their lowest bit
    bool        wr_q, rd_q;                     // a MemWr, an MRd waiting for credits is in that queue
};

static const BmeDropsAdapter bme_drops_adapters[] = {
#ifdef EP_LITEPCIE_CSR
    // openCologne-PCIE with LitePCIe's DMA: bme_drops in the ctrl bank (its
    // 2.rtl/8.dma/README.md). Its DMA hands the TL an MRd only with a credit
    {"openCologne-PCIE's bme_drops", 0xcc001397, EP_LITEPCIE_CSR + 0x0c, true, 0, 8, true, false},
#endif
    // the pcieVHost endpoint (ep_dma.h): its parked reads
    {"the pcieVHost endpoint's EP_BME_DROPS", 0x000214fc, EP_BME_DROPS, false, 0, 8, true, true},
};

struct BmeDrops
{
    pcieModelClass        *pcie;
    const BmeDropsAdapter *a    = NULL;
    uint64_t               addr = 0;

    explicit BmeDrops(pcieModelClass *p) : pcie(p)
    {
        const uint32_t id = CfgSweepRd(pcie, 0);
        for (const auto &x : bme_drops_adapters)
        {
            if (x.id == id && bar_size[0] >= x.off + 4)
            {
                a    = &x;
                addr = (bar_base[0] ? bar_base[0] : FW_WINDOW_BASE) + x.off;
                ChkVolatile(addr, 4);           // the endpoint's own register, not memory (TL.ORDER)
                break;
            }
        }
    }

    void Clear()
    {
        if (a)
        {
            PktData_t zero[4] = {0, 0, 0, 0};
            pcie->memWrite(addr, zero, 4, 0, FW_REQUESTER_ID, SEND);
        }
    }

    // The counts: MemWr, MRd
    void Read(unsigned *wr, unsigned *rd)
    {
        uint32_t v = 0;
        Request(pcie, TL_MRD32, (uint32_t)addr, 0, &v, 0, "the endpoint's count of requests dropped at Bus Master Enable 0");
        v   = a->le ? __builtin_bswap32(v) : v;
        *wr = (v >> a->wr) & 0xff;
        *rd = (v >> a->rd) & 0xff;
    }

    void Judge(const char *round, const bool wr, const bool rd)
    {
        if (!a)
        {
            return;
        }
        unsigned w, r;
        Read(&w, &r);
        const bool need_w = wr && a->wr_q, need_r = rd && a->rd_q;
        char       msg[256];
        snprintf(msg, sizeof msg, "%s: %s counts %u MemWr, %u MRd dropped; the RC saw %s waiting, none sent after%s", round,
                 a->name, w, r, wr ? "a MemWr" : rd ? "an MRd" : "none", (wr || rd) && !need_w && !need_r ? " (held before "
                 "the queue: not counted)" : "");
        ChkBmeDrops((!need_w || w) && (!need_r || r), msg);
        VPrint("===> RC model: %s\n", msg);
    }

    void Cleared(const char *round)
    {
        if (!a)
        {
            return;
        }
        Clear();
        unsigned w, r;
        Read(&w, &r);
        char msg[256];
        snprintf(msg, sizeof msg, "%s: %s after a write: %u MemWr, %u MRd, not 0", round, a->name, w, r);
        ChkBmeDrops(!w && !r, msg);
    }
};

//-------------------------------------------------------------
// TxnPend()
//
// The tester: Device Status Transactions Pending (7.8.5), driven. The
// endpoint's DMA runs both ways (NpDma).
//   1. Device Status read TXN_PEND_READS times, the reads going: Transactions
//      Pending must read 1 at least once.
//   2. A request held at the endpoint's TX head, then Bus Master Enable 0,
//      twice. The host's queue of one type full (SetFcFreeze()): no credit of
//      it comes back, the UpdateFCs still go (2.6.1.2), so it may last any
//      time. Once the endpoint has been out of them TXN_QUEUE_NS:
//        a. non-posted: its DMA's next read waits for a credit;
//        b. posted: a write waits, and a read queued behind it (an endpoint
//           that queues a read only with its credit, as openCologne-PCIE).
//      Then Bus Master Enable 0, TXN_BME_NS later the credits back (a write
//      may still have to go before the Completion, D2a); its Completion
//      within cfg_dma_limit_ns (TL.CPL-WAIT). What waited may not go now
//      (TL.REQ-BME): it is dropped. Once the last Completion is in and
//      nothing is outstanding, Transactions Pending must read 0. Then Bus
//      Master Enable back (LitePCIe's DMA stopped and started again, as a
//      driver does), and the DMA must move again (DMA.RESUME).
//   3. The kick taken away. Once its reads completed, it must read 0 again.
//   4. With AER: a dropped read never reached the link, so it cannot time
//      out (TL.CTO-SENT). Its Completion Timeout Status (cleared at the
//      start) read every TXN_CTO_POLL_NS until CTO_SENT_US after the first
//      Bus Master Enable 0 (default 500). An endpoint whose timer runs
//      longer: make CTO_SENT_US=50000 (the longest default, 2.8) and a RUN_US
//      to fit.
//   5. An MSI waiting at Bus Master Enable 0 (TxnMsi(), TL.MSI-BME).
//   6. Data dropped before its MSI was asked for (TxnMsiDrop(), TL.MSI-BME).
// An endpoint that counts the requests it drops (BmeDrops) is read after
// each round: the kind dropped counted, then cleared (DMA.BME-DROPS).
// Each read waits TXN_SETTLE_NS after the last Completion, past the
// checker's 2 us. The checker judges every read (CFG.TXN-PENDING): 1 while a
// request sent before it is outstanding; a 1 with none owes a request within
// 2 us, and none may come here. The goal: a request dropped at Bus Master
// Enable 0, the endpoint out of credits then and nothing sent after it.
// Skipped when the endpoint sends nothing on its DMA kick, has no PCI
// Express Capability, or the RC's credits are infinite.
//-------------------------------------------------------------

#define TXN_PEND_READS        16
#define TXN_SETTLE_NS         3000
#define TXN_BME_NS            2000            // Bus Master Enable 0 sent, the credits back this long after
#define TXN_CTO_POLL_NS       50000           // AER's Completion Timeout Status read so often ...
#define TXN_CTO_SENT_NS       500000          // ... until this long after Bus Master Enable 0 (make CTO_SENT_US=)
#define AER_UNC_STS_CTO       0x00004000u     // Uncorrectable Error Status: Completion Timeout (7.10.2)

static uint32_t AerFind(pcieModelClass *pcie);
static void     TxnMsi(pcieModelClass *pcie, BmeDrops &bd);
static void     TxnMsiDrop(pcieModelClass *pcie, BmeDrops &bd);

static void TxnPend(pcieModelClass *pcie)
{
    const int pc = Cap(pcie, 0x10);
    if (!pc)
    {
        GoalSkip("txn-pend", "no PCI Express Capability");
        return;
    }
    auto tp = [&]() {
        uint32_t v = 0;
        Request(pcie, TL_CFGRD0, FW_EP | (pc + 8), 0, &v, 0, "txn pend: Device Status");
        stim[S_TXN_PEND]++;
        return (unsigned)((v >> 21) & 1);
    };
    // Nothing of the endpoint's outstanding, then TXN_SETTLE_NS. Reads the
    // RC dropped are not outstanding (ChkCplLost()). 'out': those still are
    auto drained = [&](const unsigned left0, unsigned *out) {
        unsigned reqs, left = left0 + 1;
        uint64_t t0 = GetLinkTimeNs(rc_node);
        while (left > left0 && GetLinkTimeNs(rc_node) < t0 + NP_DRAIN_NS)
        {
            LinkIdle(100, rc_node);
            ChkEpDma(&reqs, &left);
        }
        t0 = GetLinkTimeNs(rc_node);
        while (GetLinkTimeNs(rc_node) < t0 + TXN_SETTLE_NS)
        {
            LinkIdle(100, rc_node);
        }
        *out = (left > left0) ? left - left0 : 0;
        return left <= left0;
    };
    auto wait = [&](const uint64_t ns) {
        const uint64_t t0 = GetLinkTimeNs(rc_node);
        while (GetLinkTimeNs(rc_node) < t0 + ns)
        {
            LinkIdle(100, rc_node);
        }
    };
    // TL.CTO-SENT: AER's Completion Timeout Status cleared, so the stage's own shows
    const uint32_t aer = AerFind(pcie);
    if (aer && (CfgSweepRd(pcie, (int)aer + 4) & AER_UNC_STS_CTO))
    {
        CfgSweepWr(pcie, (int)aer + 4, AER_UNC_STS_CTO);
    }
    BmeDrops bd(pcie);

    // 1. The reads going
    NpDma    dma(pcie);
    unsigned ones = 0;
    dma.Start();                                // LitePCIe: its registers found here (LpOn())
    const unsigned m0 = dma.Moved();
    LinkIdle(2000, rc_node);
    for (int i = 0; i < TXN_PEND_READS; i++)
    {
        ones += tp();
        LinkIdle(Rand(200), rc_node);
    }
    if (dma.Moved() == m0)
    {
        dma.Stop(false);
        GoalSkip("txn-pend", "the endpoint sent nothing on its DMA kick");
        return;
    }

    // 2. A request held at the endpoint's TX head, then Bus Master Enable 0:
    // 'type' FC_NONPOST or FC_POST. Returns true if one waited and none went
    // after. 'all_ok': every round drained
    uint64_t t_first = 0;
    bool     all_ok  = true;
    unsigned bme0 = 0, late_all = 0;
    char     msg[256];
    auto     bme_off = [&](const int type) {
        const char *name = (type == FC_POST) ? "posted" : "non-posted";
        bd.Clear();
        FaultMark(type == FC_POST ?
                  "txn pend: a write waiting for posted credits, a read behind it, Bus Master Enable 0: both dropped" :
                  "txn pend: a read waiting for non-posted credits, Bus Master Enable 0: it is dropped");
        const bool held = FcFreezeOut(type);
        // Bus Master Enable 0; the credits back TXN_BME_NS later, before its Completion
        const int tag = NewTag();
        cpl_tag_seen &= ~(1u << tag);
        const uint32_t v      = (dma.cmd | 0x2) & ~0x4u;
        PktData_t      buf[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff),
                                 (PktData_t)(v >> 24)};
        LogRcTlp("CfgWr0", FW_EP | CFG_COMMAND, 1, buf, 4);
        pcie->cfgWrite(FW_EP | CFG_COMMAND, buf, 4, tag, FW_REQUESTER_ID, SEND);
        const uint64_t t_bme = GetLinkTimeNs(rc_node);
        t_first              = t_first ? t_first : t_bme;
        wait(TXN_BME_NS);
        const unsigned rd_bme = ChkEpReads();
        unsigned       r_bme, left;
        ChkEpDma(&r_bme, &left);
        SetFcFreeze(0, rc_node);                // the credits back: a request still held would go now (TL.REQ-BME)
        while (!((cpl_tag_seen >> tag) & 1) && GetLinkTimeNs(rc_node) < t_bme + cfg_dma_limit_ns)
        {
            LinkIdle(10, rc_node);
        }
        const bool cpl = (cpl_tag_seen >> tag) & 1;
        snprintf(msg, sizeof msg, "txn pend: the Command Bus Master Enable 0 write's Completion %s, over %llu us, out of %s "
                 "credits%s (%s)", cpl ? "late" : "missing", (unsigned long long)cfg_dma_limit_ns / 1000, name,
                 held ? "" : " (none: not out)", dma.what);
        ChkCplWait(cpl, msg);
        unsigned   out;
        const bool ok = drained(dma.left0, &out);
        unsigned   r_now;
        ChkEpDma(&r_now, &left);
        const unsigned late = ChkEpReads() - rd_bme;   // reads after Bus Master Enable 0 took effect
        all_ok &= ok;
        late_all += late;
        bme0 += tp();
        LinkIdle(1000, rc_node);                // past the checker's 2 us: a request now would come late
        VPrint("===> RC model: txn pend (%s): %s at Bus Master Enable 0; after it %u read(s), %u request(s); %s, %u left\n",
               name, held ? "out of credits, a request waiting" : "NOT out of credits", late, r_now - r_bme,
               ok ? "drained" : "NOT drained", out);
        const bool drop = held && r_now == r_bme;
        bd.Judge(type == FC_POST ? "txn pend (posted)" : "txn pend (non-posted)", drop && type == FC_POST, drop && type == FC_NONPOST);

        // Bus Master Enable back. LitePCIe: a read dropped at Bus Master
        // Enable 0 must fail at once, not leave its Reader waiting; the driver
        // stops and starts the DMA, as after any error. Then it must move
        // (DMA.RESUME)
        Request(pcie, TL_CFGWR0, FW_EP | CFG_COMMAND, dma.cmd | 0x6, NULL, 0, "txn pend: Bus Master Enable back");
        bd.Cleared(type == FC_POST ? "txn pend (posted)" : "txn pend (non-posted)");
#ifdef EP_LITEPCIE_CSR
        dma.Restart();
#endif
        dma.ResumeFrom(type == FC_POST ? "txn pend (posted)" : "txn pend (non-posted)");
        LinkIdle(2000, rc_node);
        for (int i = 0; i < TXN_PEND_READS / 2; i++)
        {
            ones += tp();
            LinkIdle(Rand(200), rc_node);
            dma.ResumeTick(dma.Moved());
        }
        return drop;
    };
    const bool drop_np = bme_off(FC_NONPOST);
    dma.ResumeJudge();
    const bool drop_p = bme_off(FC_POST);

    // 3. The kick taken away
    FaultMark("txn pend: the DMA's kick taken away: Transactions Pending 0 once its reads completed");
    dma.Stop(true);
    unsigned out_stop;
    bool     stop_ok = drained(dma.left0, &out_stop);
    unsigned stop0   = tp();

    // 4. TL.CTO-SENT: no Completion Timeout for a dropped read; the checker
    // judges each read of the status
    const char *e       = getenv("A7RC_CTO_SENT_US");
    uint64_t    cto_ns  = (e && atoi(e) > 0) ? 1000ull * atoi(e) : TXN_CTO_SENT_NS;
    bool        cto_set = false;
    unsigned    polls   = 0;
    while (aer && (drop_np || drop_p) && !cto_set && (!polls || GetLinkTimeNs(rc_node) < t_first + cto_ns))   // one read at least
    {
        wait(TXN_CTO_POLL_NS);
        cto_set = (CfgSweepRd(pcie, (int)aer + 4) & AER_UNC_STS_CTO) != 0;
        polls++;
    }
    if (polls)
    {
        VPrint("===> RC model: txn pend: AER's Completion Timeout Status %s %.1f us after the first Bus Master Enable 0 (%u "
               "reads)\n", cto_set ? "SET" : "still clear", (GetLinkTimeNs(rc_node) - t_first) / 1000.0, polls);
    }

    // 5. An MSI waiting at Bus Master Enable 0
    TxnMsi(pcie, bd);

    // 6. Data dropped before its MSI was asked for
    TxnMsiDrop(pcie, bd);

    VPrint("===> RC model: txn pend: Transactions Pending read 1 %u time(s) with the DMA running; after Bus Master Enable 0 "
           "%u time(s), after the kick %u; requests dropped at Bus Master Enable 0: %s (non-posted), %s (posted); %u read(s) "
           "after it\n", ones, bme0, stop0, drop_np ? "yes" : "no", drop_p ? "yes" : "no", late_all);
    // A 1 there: the checker judges it (CFG.TXN-PENDING), a lost read in mind
    if (!ChkFcFinite(FC_NONPOST) && !ChkFcFinite(FC_POST))
    {
        GoalSkip("txn-pend", "the RC's credits are infinite: no request waits at Bus Master Enable 0");
        return;
    }
    Goal("txn-pend", ones > 0 && all_ok && stop_ok && (drop_np || drop_p), "Transactions Pending read 1 %u time(s) with "
         "reads out; a request dropped at Bus Master Enable 0: %s waiting for non-posted credits, %s for posted; read with "
         "none outstanding after each (%s) and after the kick (%s, %u left)", ones, drop_np ? "one" : "NONE",
         drop_p ? "one" : "NONE", all_ok ? "drained" : "NOT drained", stop_ok ? "drained" : "NOT drained", out_stop);
}

//-------------------------------------------------------------
// TxnMsi()
//
// TxnPend() step 5, the DMA stopped: an MSI the endpoint asked for and could
// not send before Bus Master Enable 0. Through the doorbell (ep_msi.h).
//   1. The host's posted queue full (SetFcFreeze()). Doorbells one at a
//      time, each MSI awaited, until one cannot go: the endpoint is out of
//      posted credits, the ring's marker or its MSI waiting. A ring takes 2
//      credits, so an even count runs out at a marker. Then one credit more
//      (FcGiveOne(), TXN_MSI_GIVES tries): the marker goes, its MSI waits.
//   2. Bus Master Enable 0, the credits back TXN_BME_NS later, its
//      Completion within cfg_dma_limit_ns (TL.CPL-WAIT). A marker already
//      waiting may go before that Completion (D2a), or be dropped.
//   3. A doorbell at Bus Master Enable 0: nothing may come of it now.
//   4. Bus Master Enable back, then MSI_WAIT_NS for the MSIs owed.
// Pass (TL.MSI-BME): no MSI from the Completion in 2 until 4, the checker's
// count. In the end as many MSIs as markers: the waiting MSI came once, after
// its marker (TL.MSI), or never, its marker dropped. An endpoint with a drop
// count (BmeDrops) counts that marker.
// The goal: an MSI not yet sent at 2. Skipped without the doorbell
// (A7RC_NO_MSI), with infinite posted credits, or if the endpoint never ran
// out in EP_MSI_SLOTS doorbells.
//-------------------------------------------------------------

#define TXN_MSI_LATE_NS       20000           // after the MSIs owed: one more would come within this
#define TXN_MSI_GIVES         4               // tries of one credit more, for the MSI to wait, not its marker

static void TxnMsi(pcieModelClass *pcie, BmeDrops &bd)
{
#ifdef A7RC_NO_MSI
    (void)pcie;
    (void)bd;
    GoalSkip("msi-bme", "no MSI doorbell (A7RC_NO_MSI)");
#else
    if (!ChkFcFinite(FC_POST))
    {
        GoalSkip("msi-bme", "the RC's posted credits are infinite: no MSI waits");
        return;
    }
    uint32_t       ctl, cmd;
    const uint32_t ptr = MsiOn(pcie, &ctl, &cmd);
    if (!ptr)
    {
        return;
    }
    auto wait = [&](const uint64_t ns) {
        const uint64_t t0 = GetLinkTimeNs(rc_node);
        while (GetLinkTimeNs(rc_node) < t0 + ns)
        {
            LinkIdle(100, rc_node);
        }
    };
    const uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    FaultMark("txn pend: an MSI waiting for posted credits, then Bus Master Enable 0: it goes once the bit is back, "
              "or never with its marker");
    bd.Clear();
    const unsigned n0 = ChkMsiSeen(), k0 = ChkMsiMarks(), e0 = ChkMsiBme0();

    // 1. Doorbells until an MSI waits
    SetFcFreeze(1u << FC_POST, rc_node);
    unsigned rings = 0;
    bool     held  = false;
    while (!held && rings < EP_MSI_SLOTS)
    {
        MsiRing(pcie, bar0, rings, MSI_MARK(0x700 + rings));   // unlike MsiOff()'s: a slot rings on a new value
        rings++;
        const uint64_t t0 = GetLinkTimeNs(rc_node);
        while (ChkMsiSeen() < n0 + rings && !ChkFcOut(FC_POST) && GetLinkTimeNs(rc_node) < t0 + MSI_WAIT_NS)
        {
            LinkIdle(100, rc_node);
        }
        wait(TXN_QUEUE_NS);
        held = ChkMsiSeen() < n0 + rings && ChkFcOut(FC_POST);
        // Out at the marker: an even count of credits, 2 a ring. One credit
        // more lets the marker go, and its MSI waits. If both went, the next
        // ring tries again
        for (int g = 0; held && ChkMsiMarks() - k0 < rings && g < TXN_MSI_GIVES; g++)
        {
            FcGiveOne(FC_POST);
            const uint64_t t1 = GetLinkTimeNs(rc_node);
            while (ChkMsiMarks() - k0 < rings && GetLinkTimeNs(rc_node) < t1 + TXN_MSI_LATE_NS)
            {
                LinkIdle(100, rc_node);
            }
            wait(TXN_QUEUE_NS);
            held = ChkMsiSeen() < n0 + rings && ChkFcOut(FC_POST);
        }
        if (!held && ChkMsiSeen() < n0 + rings)
        {
            break;                              // its MSI missing, credits left: judged below
        }
    }
    const bool at_msi = held && ChkMsiMarks() - k0 == rings;   // the marker went, its MSI waits

    // 2. Bus Master Enable 0
    const unsigned n_bme = ChkMsiSeen() - n0, k_bme = ChkMsiMarks() - k0;
    const int      tag   = NewTag();
    cpl_tag_seen &= ~(1u << tag);
    const uint32_t v      = (cmd | 0x2) & ~0x4u;
    PktData_t      buf[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff),
                             (PktData_t)(v >> 24)};
    LogRcTlp("CfgWr0", FW_EP | CFG_COMMAND, 1, buf, 4);
    pcie->cfgWrite(FW_EP | CFG_COMMAND, buf, 4, tag, FW_REQUESTER_ID, SEND);
    const uint64_t t_bme = GetLinkTimeNs(rc_node);
    wait(TXN_BME_NS);
    SetFcFreeze(0, rc_node);
    while (!((cpl_tag_seen >> tag) & 1) && GetLinkTimeNs(rc_node) < t_bme + cfg_dma_limit_ns)
    {
        LinkIdle(10, rc_node);
    }
    const bool cpl = (cpl_tag_seen >> tag) & 1;
    char       msg[256];
    snprintf(msg, sizeof msg, "txn pend (MSI): the Command Bus Master Enable 0 write's Completion %s, over %llu us, an MSI "
             "waiting for posted credits%s", cpl ? "late" : "missing", (unsigned long long)cfg_dma_limit_ns / 1000,
             held ? "" : " (none: not out)");
    ChkCplWait(cpl, msg);

    // 3. A doorbell at Bus Master Enable 0
    MsiRing(pcie, bar0, rings, MSI_MARK(0x7f0));
    wait(TXN_MSI_LATE_NS);

    // 4. Bus Master Enable back: the MSIs owed
    Request(pcie, TL_CFGWR0, FW_EP | CFG_COMMAND, cmd | 0x6, NULL, 0, "txn pend: Bus Master Enable back after the MSI");
    const unsigned n_back = ChkMsiSeen() - n0;
    const uint64_t t0     = GetLinkTimeNs(rc_node);
    while (ChkMsiSeen() - n0 < ChkMsiMarks() - k0 && GetLinkTimeNs(rc_node) < t0 + MSI_WAIT_NS)
    {
        LinkIdle(100, rc_node);
    }
    wait(TXN_MSI_LATE_NS);
    const unsigned n = ChkMsiSeen() - n0, k = ChkMsiMarks() - k0, early = ChkMsiBme0() - e0;
    snprintf(msg, sizeof msg, "txn pend (MSI): %u MSI(s) while Bus Master Enable was 0", early);
    ChkMsiBme(early == 0, msg);
    snprintf(msg, sizeof msg, "txn pend (MSI): %u doorbells and 1 at Bus Master Enable 0, %u markers, %u MSIs (%u after Bus "
             "Master Enable back): %s", rings, k, n, n - n_back, n > k ? "an MSI without its marker" : "an MSI lost");
    ChkMsiBme(n == k, msg);
    VPrint("===> RC model: txn pend (MSI): %u doorbells and 1 at Bus Master Enable 0; at Bus Master Enable 0 %u markers, %u MSIs, "
           "%s; in the end %u markers, %u MSIs, %u of them after Bus Master Enable back, %u while it was 0\n", rings, k_bme, n_bme,
           !held ? "NOTHING waiting" : at_msi ? "its marker sent, an MSI waiting" : "a marker and its MSI waiting", k, n, n - n_back,
           early);
    const bool dropped = held && k < rings;     // the waiting marker
    bd.Judge("txn pend (MSI)", dropped, false);
    bd.Cleared("txn pend (MSI)");
    if (!held && n_bme == rings)
    {
        GoalSkip("msi-bme", "the endpoint never out of posted credits: every doorbell's MSI went");
    }
    else
    {
        Goal("msi-bme", held, "an MSI waiting for posted credits at Bus Master Enable 0, %u doorbells, %s: %s", rings,
             at_msi ? "its marker sent" : "its marker waiting too",
             !held ? "NONE, a doorbell's MSI missing with posted credits left" : dropped ? "its marker dropped, no MSI" :
             n > n_back ? "it came after Bus Master Enable was back" : "NOT sent");
    }
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
#endif
}

//-------------------------------------------------------------
// TxnMsiDrop()
//
// TxnPend() step 6: data dropped before its MSI was asked for. The
// endpoint's DMA Writer writes buffer A, then its IRQ asks an MSI; the
// doorbell is another source of MSIs. The Writer: LitePCIe's, or ep_msi.h's
// (EP_MSI_WRITER).
//   1. The host's posted queue full (FcFreezeOut()): a write of A waits at
//      the endpoint's TX head.
//   2. Bus Master Enable 0: that write is dropped. The credits back
//      TXN_BME_NS later; its Completion within cfg_dma_limit_ns (TL.CPL-WAIT).
//   3. The queue full again, Bus Master Enable back: A goes on until it is
//      out once more, its IRQ not yet asked.
//   4. A doorbell: one credit at a time (FcGiveOne()) until its marker
//      came, then until its MSI came. A's drop must not cost it that MSI.
//   5. The credits back: A ends, and its IRQ asks for an MSI that would
//      report data the host never got. None may come. LitePCIe: a read of
//      its Reader's may have been dropped too, and the Reader stopped; the
//      driver starts it again, to feed the rest of A.
//   6. Buffer B, nothing held: its MSI comes.
// Pass (TL.MSI-BME): in 4 the doorbell's MSI, while A's last data is still
// out; no MSI while Bus Master Enable is 0; in the end one MSI per buffer the
// host got whole and one per marker. A Writer's write dropped is counted
// (BmeDrops). The RC reads no register while the queue is full: its
// Completion would wait behind the posted writes (D2a).
// The goal: A ended, not whole in the host's memory. Skipped without a Writer
// (A7RC_NO_DMA without LitePCIe), without the doorbell (A7RC_NO_MSI), with
// infinite posted credits, or if the endpoint never ran out.
//-------------------------------------------------------------

#define TXN_DROP_OUT_NS       100000          // 3: the Writer out again within this, at most
#define TXN_DROP_END_NS       200000          // 5: A's end within this per 12800 bytes, else LitePCIe's Reader started again
#define TXN_DROP_GIVES        64              // 4: credits given for the marker, at most; for its MSI 8
#define LP_WR_WORD            0x4d57a55au     // LitePCIe: every word the Reader feeds the Writer

// The Writer's buffers in the host's memory: n 1 (A), 2 (B)
struct DropWriter
{
    pcieModelClass *pcie;
    uint64_t        base[3]  = {0, 0, 0};
    unsigned        bytes[3] = {0, 0, 0};
    const char     *what     = "";

    explicit DropWriter(pcieModelClass *p) : pcie(p)
    {
#ifdef EP_LITEPCIE_CSR
        LpOn(pcie);
        const unsigned mps = LpRd(pcie, LP_PHY_MAX_PAYLOAD);
        bytes[1] = EP_WR_TLPS * mps;
        bytes[2] = 4096;
        base[1]  = lp_rx_base;
        base[2]  = lp_rx_base + ((bytes[1] + 4095) & ~4095u);
        for (unsigned w = 0; w < bytes[1] / 4; w++)
        {
            pcie->writeRamWord(lp_tx_base + 4 * w, LP_WR_WORD, 1);
        }
        LpWr(pcie, LP_MSI_ENABLE, 1u << LP_WRITER_IRQ);
        LpWr(pcie, LP_MSI_CLEAR, 0xffffffffu);
        what = "LitePCIe's Writer, an IRQ a buffer";
#else
        for (int n = 1; n < 3; n++)
        {
            base[n]  = EP_WR_BASE + n * EP_WR_STRIDE;
            bytes[n] = EP_WR_TLPS * EP_WR_BYTES;
        }
        what = "ep_msi.h's Writer (EP_MSI_WRITER)";
#endif
        for (int n = 1; n < 3; n++)             // poisoned: never what the Writer writes
        {
            for (unsigned w = 0; w < bytes[n] / 4; w++)
            {
                pcie->writeRamWord(base[n] + 4 * w, 0, 1);
            }
        }
    }

    // Buffer n started. Posted writes only: no Completion to wait for
    void Start(const int n)
    {
#ifdef EP_LITEPCIE_CSR
        if (n > 1)
        {
            LpStop(pcie, LP_DMA_WRITER);
            LpStop(pcie, LP_DMA_READER);
        }
        LpProg(pcie, LP_DMA_WRITER, [&]() {
            LpWr(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_TABLE_VALUE_HI, LP_DMA_LAST_DISABLE | bytes[n]);   // its IRQ
            LpWr(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_TABLE_VALUE_LO, (uint32_t)base[n]);
            LpWr(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_TABLE_WE, (uint32_t)(base[n] >> 32));
        });
        Feed(n);
#else
        const uint32_t  bar0   = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
        const uint32_t  go     = EP_WR_GO + n;
        PktData_t       buf[4] = {(PktData_t)(go >> 24), (PktData_t)((go >> 16) & 0xff), 0, (PktData_t)n};   // big-endian
        pcie->memWrite(bar0 + EP_MSI_WRITER, buf, 4, tx_tag++ & 0x1f, FW_REQUESTER_ID, SEND);
#endif
    }

    // LitePCIe: the Reader (re)started with buffer n's bytes, the driver's
    // restart after a failed read
    void Feed(const int n)
    {
#ifdef EP_LITEPCIE_CSR
        LpProg(pcie, LP_DMA_READER, [&]() { LpPush(pcie, LP_DMA_READER, lp_tx_base, bytes[n]); });
#else
        (void)n;
#endif
    }

    // How long buffer n may take: LitePCIe's grows with Max_Payload_Size
    uint64_t EndNs(const int n)
    {
        const unsigned per = EP_WR_TLPS * EP_WR_BYTES;   // 12800 bytes
        return (uint64_t)TXN_DROP_END_NS * ((bytes[n] + per - 1) / per);
    }

    // Its last word in the host's memory: the Writer ended it
    bool Ended(const int n)
    {
        return pcie->readRamWord(base[n] + bytes[n] - 4, 1) != 0;
    }

    // Every byte as written
    bool Whole(const int n)
    {
        for (unsigned i = 0; i < bytes[n]; i += 4)
        {
#ifdef EP_LITEPCIE_CSR
            if (pcie->readRamWord(base[n] + i, 1) != LP_WR_WORD)
#else
            if (pcie->readRamByte(base[n] + i) != EpWrByte(n, i) || pcie->readRamByte(base[n] + i + 3) != EpWrByte(n, i + 3))
#endif
            {
                return false;
            }
        }
        return true;
    }

    void End()
    {
#ifdef EP_LITEPCIE_CSR
        LpStop(pcie, LP_DMA_WRITER);
        LpStop(pcie, LP_DMA_READER);
        LpWr(pcie, LP_MSI_ENABLE, 0);
        LpWr(pcie, LP_MSI_CLEAR, 0xffffffffu);
        LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
#endif
    }
};

static void TxnMsiDrop(pcieModelClass *pcie, BmeDrops &bd)
{
#if defined(A7RC_NO_MSI) || (defined(A7RC_NO_DMA) && !defined(EP_LITEPCIE_CSR))
    (void)pcie;
    (void)bd;
    GoalSkip("msi-drop", "no DMA Writer (A7RC_NO_DMA) or no MSI doorbell (A7RC_NO_MSI)");
#else
    if (!ChkFcFinite(FC_POST))
    {
        GoalSkip("msi-drop", "the RC's posted credits are infinite: no write waits");
        return;
    }
    uint32_t       ctl, cmd;
    const uint32_t ptr = MsiOn(pcie, &ctl, &cmd);
    if (!ptr)
    {
        return;
    }
    ChkMsiExpect(0);                            // the Writer's MSIs have no marker: the doorbell's is checked here
    auto wait = [&](const uint64_t ns) {
        const uint64_t t0 = GetLinkTimeNs(rc_node);
        while (GetLinkTimeNs(rc_node) < t0 + ns)
        {
            LinkIdle(100, rc_node);
        }
    };
    auto until = [&](const auto &cond, const uint64_t ns) {
        const uint64_t t0 = GetLinkTimeNs(rc_node);
        while (!cond() && GetLinkTimeNs(rc_node) < t0 + ns)
        {
            LinkIdle(100, rc_node);
        }
        return cond();
    };
    const uint32_t bar0 = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    DropWriter     w(pcie);
    FaultMark("txn pend: the Writer's data dropped at Bus Master Enable 0, its IRQ after: no MSI for it; a doorbell's MSI "
              "still goes");
    bd.Clear();
    pcie->writeRamWord(EP_MSI_MARKER, 0);
    const unsigned n0 = ChkMsiSeen(), e0 = ChkMsiBme0();
    char           msg[256];

    // 1. A's write waiting
    SetFcFreeze(1u << FC_POST, rc_node);
    w.Start(1);
    const bool held = FcFreezeOut(FC_POST);

    // 2. Bus Master Enable 0
    const int tag = NewTag();
    cpl_tag_seen &= ~(1u << tag);
    const uint32_t v      = (cmd | 0x2) & ~0x4u;
    PktData_t      buf[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff),
                             (PktData_t)(v >> 24)};
    LogRcTlp("CfgWr0", FW_EP | CFG_COMMAND, 1, buf, 4);
    pcie->cfgWrite(FW_EP | CFG_COMMAND, buf, 4, tag, FW_REQUESTER_ID, SEND);
    wait(TXN_BME_NS);
    SetFcFreeze(0, rc_node);
    const bool cpl = until([&]() { return (cpl_tag_seen >> tag) & 1; }, cfg_dma_limit_ns);
    snprintf(msg, sizeof msg, "txn pend (Writer): the Command Bus Master Enable 0 write's Completion %s, over %llu us, a "
             "write waiting for posted credits%s", cpl ? "late" : "missing", (unsigned long long)cfg_dma_limit_ns / 1000,
             held ? "" : " (none: not out)");
    ChkCplWait(cpl, msg);
    wait(TXN_MSI_LATE_NS);

    // 3. The queue full again, Bus Master Enable back: A out again
    SetFcFreeze(1u << FC_POST, rc_node);
    Request(pcie, TL_CFGWR0, FW_EP | CFG_COMMAND, cmd | 0x6, NULL, 0, "txn pend: Bus Master Enable back, the Writer's data dropped");
    until([&]() { return ChkFcOut(FC_POST) || w.Ended(1); }, TXN_DROP_OUT_NS);
    wait(TXN_QUEUE_NS);

    // 4. The doorbell, a credit at a time: its marker, then its MSI
    const unsigned n4 = ChkMsiSeen();
    MsiRing(pcie, bar0, 0, MSI_MARK(0x7d0));    // slot 0 last rang 0x700 (TxnMsi())
    auto mark = [&]() { return pcie->readRamWord(EP_MSI_MARKER) != 0; };
    for (int g = 0; g < TXN_DROP_GIVES && !until(mark, TXN_QUEUE_NS); g++)
    {
        FcGiveOne(FC_POST);
    }
    for (int g = 0; g < 8 && mark() && !until([&]() { return ChkMsiSeen() > n4; }, TXN_QUEUE_NS); g++)
    {
        FcGiveOne(FC_POST);
    }
    const bool marked = mark(), db_msi = ChkMsiSeen() > n4, a_open = !w.Ended(1);
    if (marked && a_open)
    {
        snprintf(msg, sizeof msg, "txn pend (Writer): the doorbell's marker came, its MSI not, while the Writer's buffer with "
                 "data dropped is not done (%s): one source's drop held another's MSI", w.what);
        ChkMsiBme(db_msi, msg);
    }

    // 5. The credits back: A ends, its IRQ asked
    SetFcFreeze(0, rc_node);
    if (!until([&]() { return w.Ended(1); }, w.EndNs(1)))
    {
        w.Feed(1);                              // LitePCIe: the Reader stopped at the drop
        until([&]() { return w.Ended(1); }, w.EndNs(1));
    }
    wait(TXN_MSI_LATE_NS);
    const bool     a_end = w.Ended(1), a_whole = w.Whole(1);
    const unsigned n5    = ChkMsiSeen();

    // 6. Buffer B
    w.Start(2);
    until([&]() { return w.Ended(2); }, w.EndNs(2));
    const bool     b_whole = w.Whole(2);
    const unsigned want    = (marked ? 1 : 0) + (a_end && a_whole ? 1 : 0) + (b_whole ? 1 : 0);
    until([&]() { return ChkMsiSeen() - n0 >= want; }, MSI_WAIT_NS);
    wait(TXN_MSI_LATE_NS);

    const unsigned n = ChkMsiSeen() - n0, early = ChkMsiBme0() - e0;
    snprintf(msg, sizeof msg, "txn pend (Writer): %u MSI(s) while Bus Master Enable was 0", early);
    ChkMsiBme(early == 0, msg);
    snprintf(msg, sizeof msg, "txn pend (Writer): %u MSIs for %u: the doorbell's marker %s, buffer A %s, B %s (%s): %s", n, want,
             marked ? "came" : "NOT", a_whole ? "whole" : a_end ? "with data dropped" : "not done", b_whole ? "whole" : "NOT whole",
             w.what, n > want ? "an MSI for data the host never got" : "an MSI lost");
    ChkMsiBme(n == want, msg);
    const bool dropped = held && a_end && !a_whole;
    VPrint("===> RC model: txn pend (Writer): %s at Bus Master Enable 0; the doorbell's marker %s, its MSI %s, A %s then; "
           "A %s, %u MSI(s) after it; B %s; %u MSIs for %u (%s)\n", held ? "out of posted credits, a write waiting" :
           "NOT out of credits", marked ? "came" : "NOT", db_msi ? "came" : "NOT", a_open ? "open" : "ended",
           a_whole ? "whole" : a_end ? "ended with data dropped" : "NOT ended", n5 - n4 - (db_msi ? 1 : 0),
           b_whole ? "whole" : "NOT whole", n, want, w.what);
    bd.Judge("txn pend (Writer)", dropped, false);
    bd.Cleared("txn pend (Writer)");
    if (!held && a_whole)
    {
        GoalSkip("msi-drop", "the endpoint never out of posted credits: no write of the Writer's waited");
    }
    else
    {
        Goal("msi-drop", dropped, "the Writer's buffer ended with data dropped at Bus Master Enable 0, its IRQ asked after "
             "(%s): %s", w.what, !held ? "NONE, not out of posted credits" : !a_end ? "NOT ended" : a_whole ? "NOTHING dropped" :
             "no MSI may report it");
    }
    w.End();
    CfgSweepWr(pcie, ptr, ctl & ~0x00710000u);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
#endif
}

//-------------------------------------------------------------
// BarDma()
//
// The tester: the host writes into BAR0 while the endpoint's DMA reads the
// host's memory (H2C). make BAR_DMA=N (A7RC_BAR_DMA, read at run time): N KB
// of writes in each write phase; default 0, off. CASE=bar-dma takes
// BAR_DMA_DEFAULT unless set.
// The writes, over BAR0's first BAR_DMA_SPAN bytes (below its doorbells and
// counters), random data:
//   - BAR_DMA_TLP bytes each (default 128, at most Max_Payload_Size)
//   - in bursts of BAR_DMA_BURST bytes (default 4096), back to back
//   - BAR_DMA_GAP_NS between bursts (default 0)
// The DMA, by endpoint:
//   - LitePCIe's (EP_LITEPCIE_CSR): Reader and Writer in Loop mode through
//     the loopback, as CfgDma(). Its RX buffers are checked at the end.
//   - ep_dma.h's EP_H2C_KICK: reads only, the data compared by the endpoint.
//     It frees posted credits slowly meanwhile, as firmware does.
// Why: an endpoint that drains BAR0 writes in firmware holds the host's
// posted credits a long time. The host's next write waits for one. D2a
// (2.4.1, Table 2-34) holds the Completions of the DMA's reads behind that
// write, so the host's writes slow the DMA down.
// Three phases, each measured on the RC's CplDs (ChkBarDmaTake()):
//   1. the DMA alone, BAR_DMA_ALONE_US
//   2. the writes, Completions passing a waiting write (SetTxPostOrder()
//      off, pcieVHost's own way): the DMA as if nothing held it
//   3. the writes, D2a kept (the RC model's way): what a real host does
// Each: H2C MB/s, the longest gap between two CplDs, the time the RC was
// short of posted credits for a write, the writes' MB/s.
// Pass: the DMA moves in every phase and its data checks out; in phase 3 no
// Completion went ahead of a waiting write (a self-check of the model). The
// slowdown is reported, not judged. A deadlock ends at the run's time limit.
//-------------------------------------------------------------

#define BAR_DMA_DEFAULT       16              // KB of writes a phase
#define BAR_DMA_ALONE_US      100
#define BAR_DMA_SPAN          2048

static int      bar_dma_kb     = 0;
static uint32_t bar_dma_tlp    = 128;
static uint32_t bar_dma_burst  = 4096;
static uint64_t bar_dma_gap_ns = 0;

static void BarDma(pcieModelClass *pcie)
{
    if (bar_dma_kb <= 0)
    {
        return;
    }
    const uint64_t bar0  = bar_base[0] ? bar_base[0] : FW_WINDOW_BASE;
    uint32_t       span  = (bar_size[0] < EP_SCRATCH_BYTES) ? bar_size[0] : EP_SCRATCH_BYTES;
    span                 = (span < BAR_DMA_SPAN) ? span : BAR_DMA_SPAN;
    uint32_t       tlp   = (bar_dma_tlp < a7rc_mps) ? bar_dma_tlp : a7rc_mps;
    tlp                  = ReqMax((tlp < span) ? tlp : span) & ~3u;
    tlp                  = tlp ? tlp : 4;
    const uint32_t total = 1024u * bar_dma_kb;
    const uint32_t cmd   = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;

    // The DMA started; 'moved' counts its progress
#ifdef EP_LITEPCIE_CSR
    const unsigned bufs0 = lp_bufs;
    lp_bufs              = 8;
    LpOn(pcie);
    LpFill(pcie, 0);
    LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, false);
    LpStart(pcie, LP_DMA_READER, lp_tx_base, true, false);
    auto        moved = [&]() { return LpCount(LpRd(pcie, LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS)); };
    const char *what  = "LitePCIe's Reader and Writer in Loop mode";
    const char *unit  = "buffers";
#else
    const uint32_t il = CfgSweepRd(pcie, 0x3c);
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
    for (unsigned s = 0; s < EP_STREAM_SLOTS; s++)
    {
        for (unsigned i = 0; i < EP_STREAM_BYTES; i += 4)
        {
            uint32_t w = 0;
            for (unsigned b = 0; b < 4; b++)
            {
                w |= (uint32_t)EpStreamByte(s, i + b) << (8 * b);
            }
            pcie->writeRamWord(EP_H2C_BASE + s * EP_STREAM_BYTES + i, w, 1);
        }
    }
    auto moved = [&]() {
        unsigned reqs, left;
        ChkEpDma(&reqs, &left);
        return reqs;
    };
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_H2C_KICK);
    const char *what = "the endpoint's reads (EP_H2C_KICK)";
    const char *unit = "reads";
#endif
    const unsigned moved0 = moved();
    FaultMark("host writes into BAR0 while the endpoint's DMA reads the host's memory");
    LinkIdle(1000, rc_node);

    // The phases
    struct
    {
        const char *name;
        ChkBarDma   s;
        uint64_t    ns;
        uint32_t    ahead;                      // Completions sent ahead of a waiting write
        uint32_t    held;                       // ... held behind it
    } ph[3] = {{"the DMA alone"}, {"writes, Completions passing them"}, {"writes, D2a kept"}};
    ChkBarDmaOpen(tlp);
    for (int p = 0; p < 3; p++)
    {
        uint32_t a0, h0, a1, h1;
        SetTxPostOrder(p != 1, rc_node);
        GetTxPostOrder(&a0, &h0, rc_node);
        ChkBarDmaTake();
        uint64_t t0 = GetLinkTimeNs(rc_node);
        for (uint32_t done = 0, at = 0; p && done < total;)
        {
            for (uint32_t b = 0; b < bar_dma_burst && done < total; b += tlp, done += tlp, at = (at + tlp) % span)
            {
                PktData_t buf[MPS_MAX];
                for (uint32_t i = 0; i < tlp; i++)
                {
                    buf[i] = Rand(256);
                }
                pcie->memWrite(bar0 + at, buf, tlp, 0, FW_REQUESTER_ID, SEND);
                stim[S_BAR_DMA]++;
            }
            if (bar_dma_gap_ns && done < total)
            {
                WaitUntilNs(GetLinkTimeNs(rc_node) + bar_dma_gap_ns);
            }
        }
        if (!p)
        {
            WaitUntilNs(t0 + 1000ull * BAR_DMA_ALONE_US);
        }
        ph[p].ns = GetLinkTimeNs(rc_node) - t0;
        ph[p].s  = ChkBarDmaTake();
        GetTxPostOrder(&a1, &h1, rc_node);
        ph[p].ahead = a1 - a0;
        ph[p].held  = h1 - h0;
        if (!ph[p].s.cpld)
        {
            VPrint("**** ERROR: RC model: bar dma: the DMA stood still, %s (%s)\n", ph[p].name, what);
            errors++;
        }

        // The writes drained: every credit back
        uint64_t t1 = GetLinkTimeNs(rc_node);
        while (!ChkCreditsReturned() && GetLinkTimeNs(rc_node) < t1 + FW_CPL_TIMEOUT_NS)
        {
            LinkIdle(100, rc_node);
        }
    }
    SetTxPostOrder(true, rc_node);
    ChkBarDmaOpen(0);
    if (ph[2].ahead)
    {
        VPrint("**** ERROR: RC model self-check: bar dma: %u Completion(s) went ahead of a waiting posted write (D2a)\n",
               ph[2].ahead);
        errors++;
    }

    // The DMA stopped, its data checked
    const unsigned n = moved() - moved0;
#ifdef EP_LITEPCIE_CSR
    for (unsigned b = 0; b < lp_bufs; b++)
    {
        LpCheck(pcie, b);                       // each loop writes the same data
    }
    LpStop(pcie, LP_DMA_WRITER);
    LpStop(pcie, LP_DMA_READER);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
    lp_bufs = bufs0;
#else
    CfgSweepWr(pcie, 0x3c, il);                 // the reads end; the last ones drain
    unsigned reqs = 0, left = 1, last = ~0u;
    uint64_t t1   = GetLinkTimeNs(rc_node);
    while ((left || reqs != last) && GetLinkTimeNs(rc_node) < t1 + 300000)
    {
        last = reqs;
        LinkIdle(1000, rc_node);
        ChkEpDma(&reqs, &left);
    }
    if (left)
    {
        VPrint("**** ERROR: RC model: bar dma: %u of the endpoint's reads not completed\n", left);
        errors++;
    }
    stim[S_EP_REQ] += n;
#endif
    CfgSweepWr(pcie, CFG_COMMAND, cmd);

    auto mbs = [](const uint64_t bytes, const uint64_t ns) { return ns ? bytes * 1000.0 / ns : 0.0; };
    VPrint("===> RC model: bar dma: %s; %u KB of writes a phase into BAR0, %u bytes each, bursts of %u bytes, %llu ns "
           "apart; the DMA moved %u %s\n", what, bar_dma_kb, tlp, bar_dma_burst, (unsigned long long)bar_dma_gap_ns, n, unit);
    const double alone = mbs(ph[0].s.bytes, ph[0].ns);
    for (int p = 0; p < 3; p++)
    {
        const ChkBarDma &s = ph[p].s;
        const double     h2c = mbs(s.bytes, ph[p].ns);
        char             more[192] = "";
        if (p)
        {
            snprintf(more, sizeof more, ", writes %.1f MB/s, posted credits short %.1f of %.1f us, Completions %u ahead of "
                     "a waiting write, %u held behind it", mbs(total, ph[p].ns), s.starved_ns / 1000.0, ph[p].ns / 1000.0,
                     ph[p].ahead, ph[p].held);
        }
        VPrint("===> RC model: bar dma: %s: H2C %.1f MB/s (%.0f%%), longest CplD gap %.2f us%s\n", ph[p].name, h2c,
               alone > 0 ? 100.0 * h2c / alone : 0.0, s.gap_ns / 1000.0, more);
    }
}

static void BarDmaCase(pcieModelClass *pcie)    // CASE=bar-dma: the default length unless make BAR_DMA=N
{
    bar_dma_kb = bar_dma_kb ? bar_dma_kb : BAR_DMA_DEFAULT;
    BarDma(pcie);
}

//-------------------------------------------------------------
// OrderPc()
//
// The tester: producer and consumer, the ordering rules seen from outside
// (2.4.1, Table 2-34: A2a, D2a; the Producer/Consumer model, PCI 3.0
// Appendix E). make ORDER_PC=N (A7RC_ORDER_PC, read at run time): about N
// reads of the endpoint's count; default 0, off. CASE=order-pc takes
// ORDER_PC_DEFAULT unless set.
// The endpoint writes a block to the RC's memory, then a flag, then counts
// the block in a register. The RC polls the count with reads. Pass:
//   - at each read's Completion, every block it counts is in memory, whole
//     and right, and so is its flag (D2a: no Completion passes a posted write)
//   - at any time, every block the flag counts is in memory (A2a: no posted
//     write passes another)
// Else TL.ORDER-PC. A driver reads a status, then the data it names: this.
// The endpoint, by kind:
//   - ep_dma.h's program (EP_PC_KICK): blocks of 4 to 2048 bytes, gaps by
//     seed. The count: a BAR0 read, or a config read of EP_PC_CFG (one in four).
//   - LitePCIe's (EP_LITEPCIE_CSR): the Writer in Prog mode, descriptors of 8
//     to 4096 bytes; the count is its loop status, no flag. The data comes
//     from the Reader through the loopback, checked word by word. With
//     A7RC_C2H_SRC (make C2H_SRC=) it comes from the endpoint's source, a
//     stream without pause: then each word must have left LP_POISON.
// Random: ORDER_PC_ROUNDS rounds, each with its own Max_Payload_Size (128 or
// 256, as supported) and host credit pace (unless make FC_RATE sets it); the
// reads at random gaps, one in four back to back.
//-------------------------------------------------------------

#define ORDER_PC_DEFAULT      400
#define ORDER_PC_ROUNDS       4
#define ORDER_PC_GAP          500             // symbol times between reads, at most
#define ORDER_PC_ERR_MAX      8               // error lines printed, at most
#define ORDER_PC_ZERO         0x00100000u     // bytes zeroed ahead of a round

static int       order_pc_reads    = 0;
static const int order_pc_paces[4] = {DEFAULT_HFC_CONSUMPTION_RATE, 12, 24, 48};   // FC_RATE, by round

// Max_Payload_Size 'mps' both ways, as SetMps() sets it; nothing in flight
static void MpsTo(pcieModelClass *pcie, const uint32_t mps)
{
    const int dc = DevCtlDw(pcie);
    if (!dc || mps == a7rc_mps)
    {
        return;
    }
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
    uint32_t v = CfgSweepRd(pcie, dc);
    ChkMps(mps);                                // before: CfgSweepWr() reads it back
    CfgSweepWr(pcie, dc, (v & 0x0000ff1f) | (MpsField(mps) << 5));   // Device Status written 0: kept
    a7rc_mps = mps;
    SetMaxPayload(mps, rc_node);
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
}

// The round's host: a credit pace and a Max_Payload_Size, printed
static void OrderPcRound(pcieModelClass *pcie, const int round, const uint32_t sup)
{
    const char *fc_env = getenv("A7RC_FC_RATE");
    const int   pace   = (fc_env && atoi(fc_env) > 0) ? atoi(fc_env) : order_pc_paces[Rand(4)];
    MpsTo(pcie, (sup >= 256 && Rand(2)) ? 256 : 128);
    pcie->configurePcie(CONFIG_FC_HDR_RATE, pace);
    pcie->configurePcie(CONFIG_FC_DATA_RATE, pace);
    VPrint("===> RC model: order pc: round %d, Max_Payload_Size %u, a credit freed every %d symbol times\n", round, a7rc_mps,
           pace);
}

// ... and the host as it was
static void OrderPcEnd(pcieModelClass *pcie, const uint32_t mps0)
{
    const char *fc_env = getenv("A7RC_FC_RATE");
    const int   pace   = (fc_env && atoi(fc_env) > 0) ? atoi(fc_env) : DEFAULT_HFC_CONSUMPTION_RATE;
    pcie->configurePcie(CONFIG_FC_HDR_RATE, pace);
    pcie->configurePcie(CONFIG_FC_DATA_RATE, pace);
    MpsTo(pcie, mps0);
}

// The pair: a read of the count at 'cnt', then pair_ns later a config read
// of DW 00h. By then the endpoint has read its count, so every write the
// count names was queued before the config request came. The config
// Completion must come behind them (D2a, the TL's own Completions; a count
// read alone tries only the user's). 'done' gives the blocks whole in memory,
// in a row, as the config Completion comes; 'decode' the count from its
// Completion's first DW. Returns the count, or -1.
static unsigned order_pc_pair_ns = 4000;      // A7RC_ORDER_PC_PAIR_NS: the endpoint reads its count within this
static unsigned order_pc_pairs   = 0;         // config reads sent that way

template <typename D, typename C>
static int64_t OrderPcPair(pcieModelClass *pcie, const uint32_t cnt, const D &done, const C &decode, unsigned &bad,
                           const char *what)
{
    const int ta = tx_tag++ & 0x1f, tb = tx_tag++ & 0x1f;
    cpl_tag_seen &= ~((1u << ta) | (1u << tb));
    pcie->memRead(cnt, 4, ta, FW_REQUESTER_ID, SEND);
    const uint64_t t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + order_pc_pair_ns && !((cpl_tag_seen >> ta) & 1))
    {
        LinkIdle(1, rc_node);
    }
    const bool sent = !((cpl_tag_seen >> ta) & 1);   // the count's Completion not in yet: the pair is on
    if (sent)
    {
        pcie->cfgRead(FW_EP | 0x00, 4, tb, FW_REQUESTER_ID, SEND);
        order_pc_pairs++;
    }
    unsigned m = 0;
    bool     cfg_in = !sent;
    while (!((cpl_tag_seen >> ta) & 1) || !cfg_in)
    {
        if (GetLinkTimeNs(rc_node) >= t0 + FW_CPL_TIMEOUT_NS)
        {
            VPrint("**** ERROR: RC model: order pc: no Completion for the count read or the config read after it\n");
            errors++;
            CplLost("order pc");
            return -1;
        }
        LinkIdle(1, rc_node);
        if (!cfg_in && ((cpl_tag_seen >> tb) & 1))
        {
            cfg_in = true;
            m      = done();                    // a symbol time late at most: more in memory, never less
        }
    }
    if (cpl_tag_status[ta] != CPL_SUCCESS || (sent && cpl_tag_status[tb] != CPL_SUCCESS))
    {
        VPrint("**** ERROR: RC model: order pc: the pair's Completions: status %d, %d\n", cpl_tag_status[ta],
               sent ? cpl_tag_status[tb] : CPL_SUCCESS);
        errors++;
        return -1;
    }
    const uint32_t c = decode(cpl_tag_data[ta]);
    if (sent)
    {
        char msg[224];
        snprintf(msg, sizeof msg, "a config read %u ns after a count read of %u: its Completion came with %u of them in memory, %s",
                 order_pc_pair_ns, c, m, what);
        if (m < c && bad++ < ORDER_PC_ERR_MAX)
        {
            VPrint("**** ERROR: RC model: order pc: %s\n", msg);
        }
        ChkOrderPc(m >= c, msg);
    }
    return c;
}

#ifdef EP_LITEPCIE_CSR
// A word of the loopback's stream: round r, word w of it
static uint32_t OrderPcWord(const int r, const uint32_t w)
{
    return ((uint32_t)r << 28) ^ (w * 2654435761u) ^ 0x5a5a0000u;
}

static void OrderPc(pcieModelClass *pcie)
{
    if (order_pc_reads <= 0)
    {
        return;
    }
    const char    *src_env = getenv("A7RC_C2H_SRC");
    const bool     src     = src_env && *src_env;
    const uint32_t mps0    = a7rc_mps;
    const int      dc      = DevCtlDw(pcie);
    const uint32_t sup     = dc ? 128u << (CfgSweepRd(pcie, dc - 4) & 7) : 128;
    const unsigned most    = (unsigned)order_pc_reads / ORDER_PC_ROUNDS;
    const uint32_t cmd     = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    LpOn(pcie);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, src ? 0 : 1);
    FaultMark("producer and consumer: the LitePCIe Writer's buffers, its loop status read all along");
    const char *what = src ? "the LitePCIe Writer fed by the endpoint's source (C2H_SRC)"
                           : "the LitePCIe Writer fed by the Reader through the loopback";

    unsigned reads = 0, bufs = 0, bad = 0, c = 0, chk = 0;
    order_pc_pairs = 0;
    uint64_t bytes_all = 0, ns_all = 0;
    for (int r = 0; r < ORDER_PC_ROUNDS; r++)
    {
        OrderPcRound(pcie, r, sup);
        c = 0;
        // The descriptors: 8 to 4096 bytes, a quarter of them 64 or less.
        // Buffer j in page j, as the driver's are; at[j]: the stream before it
        unsigned n = 8 + Rand(most > 8 ? most - 7 : 1);
        n          = (n > LP_BUFS_MAX) ? LP_BUFS_MAX : n;
        std::vector<uint32_t> len(n), at(n + 1, 0);
        for (unsigned j = 0; j < n; j++)
        {
            len[j]    = Rand(4) ? 8 * (8 + Rand(505)) : 8 * (1 + Rand(8));
            at[j + 1] = at[j] + len[j];
            for (uint32_t w = 0; w < len[j] / 4; w++)
            {
                pcie->writeRamWord(lp_rx_base + 0x1000u * j + 4 * w, LP_POISON, 1);
                pcie->writeRamWord(lp_tx_base + 0x1000u * j + 4 * w, OrderPcWord(r, at[j] / 4 + w), 1);
            }
        }
        // Buffer j: its first word not in memory, or len[j] / 4 when whole and right
        auto whole = [&](const unsigned j) {
            uint32_t w = 0;
            for (; w < len[j] / 4; w++)
            {
                uint32_t got = pcie->readRamWord(lp_rx_base + 0x1000u * j + 4 * w, 1);
                if (src ? got == LP_POISON : got != OrderPcWord(r, at[j] / 4 + w))
                {
                    break;
                }
            }
            return w;
        };
        // ... as a read's Completion counts it
        auto check = [&](const unsigned j, const char *by) {
            const uint32_t w = whole(j);
            char           msg[224];
            snprintf(msg, sizeof msg, "%s counts buffer %u of round %d, its word %u not in memory, %s", by, j, r, w, what);
            if (w < len[j] / 4 && bad++ < ORDER_PC_ERR_MAX)
            {
                VPrint("**** ERROR: RC model: order pc: %s\n", msg);
            }
            ChkOrderPc(w == len[j] / 4, msg);
        };
        auto done = [&]() {
            unsigned j = chk;
            for (; j < n && whole(j) == len[j] / 4; j++)
            {
            }
            return j;
        };

        if (src)
        {
            LpSrcWrites(pcie, "A7RC_C2H_SRC");
        }
        chk = 0;
        LpProg(pcie, LP_DMA_WRITER, [&]() {
            for (unsigned j = 0; j < n; j++)
            {
                LpPush(pcie, LP_DMA_WRITER, lp_rx_base + 0x1000u * j, len[j]);
            }
        });
        if (!src)
        {
            LpProg(pcie, LP_DMA_READER, [&]() {
                for (unsigned j = 0; j < n; j++)
                {
                    LpPush(pcie, LP_DMA_READER, lp_tx_base + 0x1000u * j, len[j]);
                }
            });
        }
        const uint64_t t0 = GetLinkTimeNs(rc_node), wait = LP_WAIT_NS + (uint64_t)at[n] * 20;   // at least 50 MB/s
        while (c < n && GetLinkTimeNs(rc_node) < t0 + wait)
        {
            if (Rand(4))
            {
                LinkIdle(1 + Rand(ORDER_PC_GAP), rc_node);
            }
            const uint32_t ls = LP_DMA0 + LP_DMA_WRITER + LP_DMA_LOOP_STATUS;
            if (order_pc_pair_ns && !Rand(4))
            {
                const int64_t p = OrderPcPair(pcie, lp_csr + ls, done, [](const uint32_t v) { return LpProgCount(__builtin_bswap32(v)); },
                                              bad, what);
                if (p < 0)
                {
                    break;
                }
                c = (unsigned)p;
            }
            else
            {
                c = LpProgCount(LpRd(pcie, ls));
            }
            reads++;
            stim[S_ORDER_PC]++;
            for (; chk < c && chk < n; chk++)
            {
                check(chk, "the Writer's loop status");
            }
        }
        const uint64_t ns = GetLinkTimeNs(rc_node) - t0;
        LpStop(pcie, LP_DMA_WRITER);
        if (!src)
        {
            LpStop(pcie, LP_DMA_READER);
        }
        else
        {
            LpSrcWrites(pcie, "A7RC_C2H_SRC_OFF");
        }
        if (c < n)
        {
            VPrint("**** ERROR: RC model: order pc: round %d: the Writer did %u of %u buffers in %.1f us\n", r, c, n, ns / 1000.0);
            errors++;
        }
        bufs += chk;
        bytes_all += at[chk];
        ns_all += ns;
    }
    OrderPcEnd(pcie, mps0);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    VPrint("===> RC model: order pc: %u reads of the count (%u with a config read after), %u buffers (%llu bytes, %.1f MB/s) "
           "checked, %u ahead of their data; %s\n",
           reads, order_pc_pairs, bufs, (unsigned long long)bytes_all, ns_all ? bytes_all * 1000.0 / ns_all : 0.0, bad, what);
}
#else
static void OrderPc(pcieModelClass *pcie)
{
    if (order_pc_reads <= 0)
    {
        return;
    }
    if (EP_SCRATCH_BYTES < EP_PC_COUNT + 4 || !bar_size[0])
    {
        VPrint("===> RC model: order pc: no count in BAR0: not tried\n");
        return;
    }
    const char    *seed_env = getenv("A7RC_SEED");
    const uint32_t seed     = seed_env ? strtoul(seed_env, NULL, 10) : 1;
    const uint32_t il       = CfgSweepRd(pcie, 0x3c);
    const uint32_t cmd      = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    const uint32_t cnt      = (uint32_t)bar_base[0] + EP_PC_COUNT;
    const uint32_t mps0     = a7rc_mps;
    const int      dc       = DevCtlDw(pcie);
    const uint32_t sup      = dc ? 128u << (CfgSweepRd(pcie, dc - 4) & 7) : 128;
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);   // Memory Space and Bus Master Enable
    ChkVolatile(cnt, 4);                        // the endpoint's own count, not memory (TL.ORDER)

    // The count: a BAR0 read, or a config read. -1 if it failed
    auto count = [&](const bool cfg) -> int64_t {
        if (cfg)
        {
            uint32_t v = 0;
            int      st = Request(pcie, TL_CFGRD0, FW_EP | EP_PC_CFG, 0, &v, 0, "order pc: the count, a config read");
            return (st == CPL_SUCCESS) ? (int64_t)v : -1;
        }
        int tag = NewTag();
        pcie->memRead(cnt, 4, tag, FW_REQUESTER_ID, SEND);
        if (WaitForCpl(tag, 4, "order pc: the count, a BAR0 read") != CPL_SUCCESS)
        {
            return -1;
        }
        return ((uint32_t)cpl_data[0] << 24) | ((uint32_t)cpl_data[1] << 16) | ((uint32_t)cpl_data[2] << 8) | cpl_data[3];
    };

    // Blocks before k are checked; 'end' is where block k - 1 ended
    unsigned k   = 0;
    uint32_t end = 0;
    int64_t  c0  = count(false);
    if (c0 < 0)
    {
        return;
    }
    for (; k < (unsigned)c0; k++)               // the blocks of an earlier kick: checked then
    {
        end = EpPcOff(end, EpPcBytes(seed, k)) + EpPcBytes(seed, k);
    }
    const unsigned k0  = k;
    uint32_t       last_c = (uint32_t)c0;
    unsigned       bad = 0, reads = 0, cfg_reads = 0;
    order_pc_pairs = 0;
    uint64_t       bytes_all = 0, ns_all = 0;

    // Block j at 'off': its first byte not in memory, or its length when whole and right
    auto whole = [&](const unsigned j, const uint32_t off) {
        int i = 0;
        for (; i < (int)EpPcBytes(seed, j) && (pcie->readRamByte(EP_PC_BASE + off + i) & 0xff) == EpPcByte(j, i); i++)
        {
        }
        return i;
    };
    // The blocks whole in memory, in a row from k
    auto done = [&]() {
        unsigned j = k;
        for (uint32_t e = end, off = EpPcOff(e, EpPcBytes(seed, j)); whole(j, off) == (int)EpPcBytes(seed, j);
             e = off + EpPcBytes(seed, j), j++, off = EpPcOff(e, EpPcBytes(seed, j)))
        {
        }
        return j;
    };
    // Blocks k.. up to 'to' whole and right, as 'by' counts them
    auto check = [&](const unsigned to, const char *by) {
        for (; k < to; k++)
        {
            const uint32_t bytes = EpPcBytes(seed, k);
            const uint32_t off   = EpPcOff(end, bytes);
            const int      i     = whole(k, off);
            end                  = off + bytes;
            bytes_all += bytes;
            char msg[224];
            snprintf(msg, sizeof msg, "%s counts %u block(s): block %u, byte %d of %u, not in memory yet", by, to, k, i, bytes);
            if (i < (int)bytes && bad++ < ORDER_PC_ERR_MAX)
            {
                VPrint("**** ERROR: RC model: order pc: %s\n", msg);
            }
            ChkOrderPc(i == (int)bytes, msg);
        }
    };
    auto flag = [&]() { return pcie->readRamWord(EP_PC_FLAG, 1); };

    // Memory the round may fill, zeroed while the endpoint waits: a block not
    // there yet reads 0, not the memory model's "uninitialised" error
    auto zero = [&]() {
        pcie->writeRamWord(EP_PC_FLAG, k, 1);
        for (uint32_t i = 0, a = end & ~3u; i < ORDER_PC_ZERO; i += 4, a = (a + 4) % EP_PC_RING)
        {
            pcie->writeRamWord(EP_PC_BASE + a, 0, 1);
        }
    };

    FaultMark("producer and consumer: blocks, a flag after each, the count read all along");
    for (int r = 0; r < ORDER_PC_ROUNDS; r++)
    {
        OrderPcRound(pcie, r, sup);
        zero();
        const int      n  = (r < ORDER_PC_ROUNDS - 1) ? order_pc_reads / ORDER_PC_ROUNDS
                                                      : order_pc_reads - (ORDER_PC_ROUNDS - 1) * (order_pc_reads / ORDER_PC_ROUNDS);
        const uint64_t t0 = GetLinkTimeNs(rc_node);
        const unsigned k1 = k;
        CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_PC_KICK);
        for (int i = 0; i < n; i++)
        {
            if (Rand(4))
            {
                LinkIdle(1 + Rand(ORDER_PC_GAP), rc_node);
            }
            check(flag(), "the flag");          // A2a
            // The count: a BAR0 read, a config read, or the pair (OrderPcPair())
            const unsigned way  = Rand(8);
            const bool     cfg  = way < 2;
            const bool     pair = way >= 2 && way < 4 && order_pc_pair_ns;
            const int64_t  c    = pair ? OrderPcPair(pcie, cnt, done, [](const uint32_t v) { return v; }, bad,
                                                     "ep_dma.h's blocks (EP_PC_KICK)")
                                       : count(cfg);
            if (c < 0)
            {
                break;
            }
            reads++;
            cfg_reads += cfg;
            stim[S_ORDER_PC]++;
            if ((uint32_t)c < last_c)
            {
                char msg[128];
                snprintf(msg, sizeof msg, "the count went back from %u to %u", last_c, (unsigned)c);
                ChkOrderPc(false, msg);
            }
            last_c = (uint32_t)c;
            check((unsigned)c, cfg ? "a config read's Completion" : "a BAR0 read's Completion");   // D2a
            char msg[160];
            snprintf(msg, sizeof msg, "a read's Completion counts %u block(s), their flag reads %u", (unsigned)c, flag());
            ChkOrderPc(flag() >= (uint32_t)c, msg);   // the flag went before the count
            if (k == k1 && GetLinkTimeNs(rc_node) > t0 + 20000)
            {
                break;                          // it writes nothing on the kick
            }
        }
        // The kick taken away: the endpoint ends its block, then the count stays
        CfgSweepWr(pcie, 0x3c, il);
        int64_t c = -1, last = -2;
        for (uint64_t t1 = GetLinkTimeNs(rc_node); c != last && GetLinkTimeNs(rc_node) < t1 + 300000;)
        {
            LinkIdle(1000, rc_node);
            last = c;
            c    = count(false);
        }
        ns_all += GetLinkTimeNs(rc_node) - t0;
        if (c >= 0)
        {
            check((unsigned)c, "the count at the end");
            char msg[128];
            snprintf(msg, sizeof msg, "the count ends at %u, the flag at %u", (unsigned)c, flag());
            ChkOrderPc(flag() == (uint32_t)c, msg);
        }
        if (k == k1)
        {
            VPrint("===> RC model: order pc: the endpoint wrote nothing on EP_PC_KICK: not tried\n");
            break;
        }
    }
    OrderPcEnd(pcie, mps0);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    VPrint("===> RC model: order pc: %u reads of the count (%u config reads, %u with a config read after), %u blocks "
           "(%llu bytes, %.1f MB/s) checked, %u ahead of their data\n",
           reads, cfg_reads, order_pc_pairs, k - k0, (unsigned long long)bytes_all, ns_all ? bytes_all * 1000.0 / ns_all : 0.0, bad);
}
#endif

static void OrderPcCase(pcieModelClass *pcie)   // CASE=order-pc: the default length unless make ORDER_PC=N
{
    order_pc_reads = order_pc_reads ? order_pc_reads : ORDER_PC_DEFAULT;
    OrderPc(pcie);
}
#endif

#ifndef A7RC_NO_DMA
//-------------------------------------------------------------
// Legal()
//
// The checker's self-test (CASE=legal only): legal corners from the
// endpoint (EP_LEGAL_KICK, ep_dma.h), each a past false positive or near
// one. No rule may fail.
//   - its UpdateFCs held EP_LEGAL_HOLD_NS, 2.6.1.2's 30 us (FC.PERIOD
//     allows 45)
//   - a Recovery, then two SKP Ordered Sets back to back at L0 entry,
//     before its first packet if its loop is quick (PL.SKP counts one)
// make regression runs it with the other recorded corners (legal).
//-------------------------------------------------------------

static void Legal(pcieModelClass *pcie)
{
    const uint32_t il = CfgSweepRd(pcie, 0x3c);
    FaultMark("legal corners: the endpoint's UpdateFCs held 30 us");
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_LEGAL_KICK);
    uint64_t t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + EP_LEGAL_HOLD_NS + 10000)
    {
        LinkIdle(100, rc_node);
    }
    FaultMark("legal corners: a Recovery, then SKP Ordered Sets back to back at L0 entry");
    RetrainNow(0, S_RETRAIN);
    t0 = GetLinkTimeNs(rc_node);
    while (GetLinkTimeNs(rc_node) < t0 + 5000)
    {
        LinkIdle(100, rc_node);
    }
    CfgSweepWr(pcie, 0x3c, il);
    uint32_t v;
    Request(pcie, TL_MRD32, bar_base[0] + 0x10, 0, &v, 0, "a read after the legal corners");
}
#endif

// An endpoint project's own cases (its Makefile: -DA7RC_EP_CASES='"file.h"').
// The file defines EP_CASE_LIST, entries for cases[], and EP_CASE_RUN(pcie),
// its stages in the full run.
#ifdef A7RC_EP_CASES
#include A7RC_EP_CASES
#endif

#include "host_dma.h"                           // the DMA as on a board (LitePCIe's)
#include "host_aer.h"                           // Advanced Error Reporting, the RC's side

//-------------------------------------------------------------
// RecBurst()
//
// make REC_BURST=1 (A7RC_REC_BURST; CASE=rec-burst): line errors towards the
// endpoint, as a board saw them (a Raspberry Pi CM5: 13 Recoveries in 5
// bursts in 10 h, each with 8b/10b errors at the endpoint's receiver). Each
// mode REC_COUNT times, REC_PERIOD_US apart, the first REC_START_US in:
//   code   REC_SYMS code errors back to back (SetLineNoiseKind(NOISE_BAD_CODE))
//   idle   the line idle for REC_NS: the endpoint loses symbol lock
//   noise  random symbols for REC_NS
//   ts1    a Recovery the RC directs (its TS1s)
// With LitePCIe's DMA the loopback runs through each mode, every word
// checked; else reads and writes of BAR0 around each burst. Per burst:
// whether the endpoint began a Recovery (its TS1 with the RC in L0) and how
// long after the burst began. Pass (PL.NOISE): LinkUp held, every read and
// word right, a Recovery for each ts1 burst and, with REC_LOCK_NS (the
// endpoint's own limit for a lost lock), for each idle burst longer.
//-------------------------------------------------------------

#define REC_MODES             4
#define REC_TAIL_NS           1000000         // the loopback on after the last burst
#define REC_SETTLE_NS         20000           // then the link quiet
static const char *const rec_mode_name[REC_MODES] = {"code", "idle", "noise", "ts1"};

struct RecRun
{
    int      count, syms, ns, lock_ns;
    uint64_t period_ns, start_ns;
};


// One burst; the ts1 mode retrains at once
static void RecFire(const RecRun &r, const int mode)
{
    stim[S_REC_BURST]++;
    if (mode == 3)
    {
        RetrainLink(rc_node);
        LinkIdle(1, rc_node);
        return;
    }
    const int sym = (GetLinkSpeed(rc_node) == 2) ? 500 : 250;   // symbol times a us
    SetLineNoiseKind(mode == 0 ? NOISE_BAD_CODE : mode == 1 ? NOISE_IDLE : NOISE_RANDOM, rc_node);
    SetLineNoise(mode == 0 ? r.syms : (int)((uint64_t)r.ns * sym / 1000), 0, Rand(0x7fffffff) + 1, rc_node);
#ifndef EP_LINK_COUNTERS
    rec_code_errs = std::max(rec_code_errs, 0) + (mode == 0 ? r.syms : 0);   // the board report: those sent
#endif
}

// After a burst at 't': did the endpoint begin a Recovery, and when
struct RecSeen
{
    unsigned ep_began, recs;
    double   lat_min, lat_max;                  // us from the burst to its first TS1
};

static void RecLook(RecSeen &s, const uint64_t t, const char *mode)
{
    uint64_t   ts1 = ChkEpTs1Ns();
    const bool ep  = ts1 >= t;
    const bool rec = GetLtssmL0Ns(rc_node) > t;   // in L0 again since the burst
    double     us  = ep ? (ts1 - t) / 1000.0 : 0;
    if (ep)
    {
        s.lat_min = s.ep_began ? std::min(s.lat_min, us) : us;
        s.lat_max = s.ep_began ? std::max(s.lat_max, us) : us;
        s.ep_began++;
    }
    s.recs += rec;
    char e[48] = "";
    if (ep)
    {
        snprintf(e, sizeof e, ", its first TS1 %.2f us after it", us);
    }
    VPrint("===> Recovery bursts, %s: burst at %.3f us: %s%s\n", mode, t / 1000.0,
           !rec ? "no Recovery" : ep ? "a Recovery the endpoint began" : "a Recovery", e);
}

#ifdef EP_LINK_COUNTERS
// The endpoint's code errors and Recoveries (its link counters), or 0
static void RecCounts(pcieModelClass *pcie, unsigned c[2])
{
    uint32_t ptr = LinkCountersFind(pcie);
    c[0] = ptr ? CfgSweepRd(pcie, ptr + 4) & 0xffff : 0;
    c[1] = ptr ? CfgSweepRd(pcie, ptr + 8) & 0xffff : 0;
}
#endif

static void RecMode(pcieModelClass *pcie, const RecRun &r, const int mode)
{
    char what[160];
    snprintf(what, sizeof what, "Recovery bursts, %s: %d, %llu us apart, %s", rec_mode_name[mode], r.count,
             (unsigned long long)(r.period_ns / 1000),
             mode == 0 ? (std::to_string(r.syms) + " code errors each").c_str()
             : mode == 3 ? "the RC's TS1" : (std::to_string(r.ns) + " ns each").c_str());
    FaultMark(what);
#ifdef EP_LINK_COUNTERS
    unsigned c0[2], c1[2];
    RecCounts(pcie, c0);
#endif
    RecSeen        seen  = {0, 0, 0, 0};
    const uint32_t downs = GetLinkDowns(rc_node);
    const ChkLinkCnt k0  = ChkLinkCounts();
    const uint64_t t0    = GetLinkTimeNs(rc_node);
    const uint64_t span  = r.start_ns + r.count * r.period_ns;
    bool           data  = true;
    ChkNoise(true, t0 + span + REC_TAIL_NS);
#ifdef EP_LITEPCIE_CSR
    // the loopback through it all, every word checked
    HdSave   hs   = HdBegin(pcie, HD_BUFS / 4, HdPerIrq() / 4 ? HdPerIrq() / 4 : 1);
    int      done = 0;
    uint64_t last = 0, base = 0;                // base: the DMA running (its setup takes a while)
    HdTick   tick = [&]() {
        uint64_t now = GetLinkTimeNs(rc_node);
        base = base ? base : now + r.start_ns;
        if (done < r.count && now >= base + done * r.period_ns && GetLineNoise(rc_node) == 0)
        {
            if (done)
            {
                RecLook(seen, last, rec_mode_name[mode]);
            }
            last = now;
            RecFire(r, mode);
            done++;
        }
    };
    HdRun run = HdDrive(pcie, false, false, span + REC_TAIL_NS, tick);   // on past the last: MSIs, every word checked
    if (done)
    {
        RecLook(seen, last, rec_mode_name[mode]);
    }
    if (done < r.count)
    {
        VPrint("**** ERROR: RC model: Recovery bursts, %s: %d of %d sent, the DMA over first\n", rec_mode_name[mode], done, r.count);
        errors++;
    }
    data = run.bad == 0 && run.w_bufs > 0;
    VPrint("===> Recovery bursts, %s: the loopback, %u buffers checked, %u wrong, Writer %.1f MB/s\n", rec_mode_name[mode],
           run.w_bufs, run.bad, run.c2h_mbs);
    HdEnd(pcie, hs);
#else
    // reads and writes of BAR0 around each burst: the RC's in it replayed
    for (int i = 0; i < r.count && bar_size[0]; i++)
    {
        WaitUntilNs(t0 + r.start_ns + i * r.period_ns);
        int tags[NOISE_READS];
        for (int j = 0; j < NOISE_READS; j++)
        {
            PktData_t w[4] = {0x52, (PktData_t)mode, (PktData_t)i, (PktData_t)j};
            pcie->memWrite(bar_base[0] + 0x10 + 4 * j, w, 4, 0, FW_REQUESTER_ID, SEND);
        }
        uint64_t t = GetLinkTimeNs(rc_node);
        RecFire(r, mode);
        for (int j = 0; j < NOISE_READS; j++)
        {
            tags[j] = FreeTag();
            pcie->memRead(bar_base[0] + 0x10 + 4 * j, 4, tags[j], FW_REQUESTER_ID, SEND);
            LinkIdle(Rand(100) + 1, rc_node);
        }
        uint64_t t1 = GetLinkTimeNs(rc_node);
        auto live = [&]() { int n = 0; for (int j = 0; j < NOISE_READS; j++) { n += ChkTagLive(tags[j]); } return n; };
        while ((GetLineNoise(rc_node) > 0 || live()) && GetLinkTimeNs(rc_node) < t1 + NOISE_WAIT_NS)
        {
            LinkIdle(1, rc_node);
        }
        LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);
        RecLook(seen, t, rec_mode_name[mode]);
        if (live())
        {
            data = false;
            CplLost(what, true);
        }
    }
    WaitUntilNs(t0 + span);
#endif
    LinkIdle(REC_SETTLE_NS * ((GetLinkSpeed(rc_node) == 2) ? 500 : 250) / 1000, rc_node);   // the last Recovery done
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // the last replays and Acks: the link quiet
    ChkNoise(false, 0);
    SetLineNoiseKind(NOISE_RANDOM, rc_node);
    const ChkLinkCnt k1 = ChkLinkCounts();
    const bool up       = GetLinkDowns(rc_node) == downs;
    const bool lock     = mode == 1 && r.lock_ns && r.ns > r.lock_ns;   // a Recovery owed for each
    const bool recs_ok  = (mode == 3 || lock) ? (mode == 3 ? seen.recs : seen.ep_began) >= (unsigned)r.count : true;
    char       res[400];
    snprintf(res, sizeof res, "%s: LinkUp %s, data %s, %u Recoveries (%u begun by the endpoint)%s", what, up ? "held" : "lost",
             data ? "right" : "WRONG", seen.recs, seen.ep_began, recs_ok ? "" : ": a Recovery missing");
    ChkNoiseResult(up && data && recs_ok, res);
    VPrint("===> Recovery bursts, %s: %u Recoveries, %u begun by the endpoint (its first TS1 %.2f-%.2f us after the burst "
           "began), RC Naks %u, EP Naks %u, EP replay timeouts %u, LinkUp %s\n", rec_mode_name[mode], seen.recs, seen.ep_began,
           seen.lat_min, seen.lat_max, k1.rc_naks - k0.rc_naks, k1.ep_naks - k0.ep_naks, k1.ep_timeouts - k0.ep_timeouts,
           up ? "held" : "lost");
#ifdef EP_LINK_COUNTERS
    RecCounts(pcie, c1);
    VPrint("===> Recovery bursts, %s: the endpoint's link counters: code errors +%u, Recoveries +%u\n", rec_mode_name[mode],
           (c1[0] - c0[0]) & 0xffff, (c1[1] - c0[1]) & 0xffff);
    rec_code_errs = std::max(rec_code_errs, 0) + (int)((c1[0] - c0[0]) & 0xffff);   // the board report
#endif
}

static void RecBurstRun(pcieModelClass *pcie)
{
    auto env = [](const char *var, const long dflt) {
        const char *e = getenv(var);
        return (e && *e) ? strtol(e, NULL, 10) : dflt;
    };
    RecRun r;
    r.count     = (int)env("A7RC_REC_COUNT", 3);
    r.syms      = (int)env("A7RC_REC_SYMS", 16);
    r.ns        = (int)env("A7RC_REC_NS", 3000);
    r.lock_ns   = (int)env("A7RC_REC_LOCK_NS", 0);
    r.period_ns = (uint64_t)env("A7RC_REC_PERIOD_US", 50) * 1000;
    r.start_ns  = (uint64_t)env("A7RC_REC_START_US", 10) * 1000;
    const char *m = getenv("A7RC_REC_MODE");
    std::string modes = (m && *m) ? m : "code,idle,ts1";
    for (size_t at = 0; at <= modes.size();)
    {
        size_t      end  = modes.find(',', at);
        std::string name = modes.substr(at, (end == std::string::npos ? modes.size() : end) - at);
        at               = (end == std::string::npos) ? modes.size() + 1 : end + 1;
        int         k    = 0;
        while (k < REC_MODES && name != rec_mode_name[k])
        {
            k++;
        }
        if (k == REC_MODES || r.count < 1 || r.period_ns < 1000)
        {
            VPrint("**** ERROR: RC model: REC_MODE \"%s\" (code, idle, noise, ts1), REC_COUNT %d, REC_PERIOD_US %llu\n",
                   name.c_str(), r.count, (unsigned long long)(r.period_ns / 1000));
            errors++;
            continue;
        }
        RecMode(pcie, r, k);
    }
#ifdef EP_LINK_COUNTERS
    LinkCountersClear(pcie);                    // not the RC's faults: LinkCounters() counts from here
#endif
}

static void RecBurst(pcieModelClass *pcie)
{
    const char *e = getenv("A7RC_REC_BURST");
    if (e && atoi(e))
    {
        RecBurstRun(pcie);
    }
}

//-------------------------------------------------------------
// Cm5Soak()
//
// CASE=cm5-soak: a partner's night soak, squeezed. A CM5 held its UpdateFC-P
// about 65 us once a second; here once every 2 ms, SOAK_STALLS times, behind
// cm5_throttled (a CM5 about 1.5 times slower than cm5_rpi). Without RC_HOST
// the case takes that profile's host times and stalls; the link settings
// (MPS, Ack delay, credits) stay as set. The endpoint streams to the host
// meanwhile: LitePCIe's DMA as on a board (host_dma.h), else ep_dma.h's
// EP_C2H_KICK. The source probe runs at SRC_MBS (default 150 MB/s): every
// window within SRC_FIFO (SRC.OVERFLOW). The board's GEN=1 is the match.
//-------------------------------------------------------------

#define SOAK_STALLS           3
#define SOAK_TAIL_NS          300000          // after the last stall: the queue drains

static void Cm5Soak(pcieModelClass *pcie)
{
    if (!host.fc_stall_ns)
    {
        for (const HostProfile &p : host_profiles)
        {
            if (!strcmp(p.name, "cm5_throttled"))
            {
                host.rd_ns              = p.rd_ns;
                host.wr_ns              = p.wr_ns;
                host.cpl_ns             = p.cpl_ns;
                host.fc_stall_ns        = p.fc_stall_ns;
                host.fc_stall_period_ns = p.fc_stall_period_ns;
            }
        }
        VPrint("===> RC model: cm5 soak: cm5_throttled's host times and credit stalls (RC_HOST=cm5_throttled for its link too)\n");
        SetHostCpl(pcie);
        SetHostFcStall();
    }
    if (!host.fc_stall_ns)
    {
        VPrint("**** ERROR: RC model: cm5 soak: no credit stalls (FC_STALL_NS=0?)\n");
        errors++;
        return;
    }
    const char *mbs = getenv("A7RC_SRC_MBS");
    if (!mbs || !*mbs)
    {
        setenv("A7RC_SRC_MBS", "150", 1);
    }
    src_parsed = false;                         // the source rates read again
    // SOAK_STALLS stalls from the next one on, then the tail
    const uint64_t now  = GetLinkTimeNs(rc_node);
    const uint64_t per  = host.fc_stall_period_ns;
    const uint64_t next = (now <= fc_stall_t0) ? 0 : (now - fc_stall_t0 + per - 1) / per;
    const uint64_t end  = fc_stall_t0 + (next + SOAK_STALLS - 1) * per + host.fc_stall_ns + SOAK_TAIL_NS;
    FaultMark("cm5 soak: the endpoint streams to the host, the host's credit stalls");
#ifdef EP_LITEPCIE_CSR
    HdSave hs = HdBegin(pcie, HD_BUFS, HdPerIrq());
    HdRun  run = HdDrive(pcie, true, false, end > now ? end - now : 0);   // SrcProbe() inside
    HdEnd(pcie, hs);
    VPrint("===> RC model: cm5 soak: EP to host %.1f MB/s, %u buffers, %u wrong\n", run.c2h_mbs, run.w_bufs, run.bad);
#else
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    const uint32_t il  = CfgSweepRd(pcie, 0x3c);
    unsigned       reqs0, reqs, left;
    ChkEpDma(&reqs0, &left);
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);
    SrcProbe(true, nullptr);
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_C2H_KICK);
    const uint64_t t0 = GetLinkTimeNs(rc_node);
    WaitUntilNs(end > t0 ? end : t0);
    SrcProbe(false, "EP to host");
    CfgSweepWr(pcie, 0x3c, il);                 // the stream ends
    LinkIdle(2000, rc_node);
    ChkEpDma(&reqs, &left);
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
    const double us = (GetLinkTimeNs(rc_node) - t0) / 1000.0;
    VPrint("===> RC model: cm5 soak: %u writes of %d bytes in %.1f us: %.1f MB/s EP to host, %u stall(s)\n", reqs - reqs0,
           EP_STREAM_BYTES, us, us > 0 ? (reqs - reqs0) * (double)EP_STREAM_BYTES / us : 0.0, GetFcStalls(rc_node));
#endif
}

//-------------------------------------------------------------
// Cases()
//
// make CASE=<name>[,<name>...] (A7RC_CASE): after the firmware, the
// configuration sweep and Max_Payload_Size, only these stages. The checker
// judges as always. The names below follow the order of the full run.
//-------------------------------------------------------------

typedef void (*CaseFn)(pcieModelClass *);
static void HotReset(pcieModelClass *pcie) { LinkReset(pcie, true); }
static void LinkDisable(pcieModelClass *pcie) { LinkReset(pcie, false); }
static void StressStage(pcieModelClass *pcie) { Stress(pcie, FW_WINDOW_BASE); }
static void CreditsRun(pcieModelClass *pcie)       // the posted and non-posted credits run out (Burst, Stream)
{
    Burst(pcie);
    Stream(pcie);
}

static const struct
{
    const char *name;
    CaseFn      fn;
} cases[] = {
    {"stress", StressStage}, {"mix", Mix}, {"soak", Soak}, {"cfg-race", CfgRaceCase}, {"slow-acks", SlowAcks}, {"burst", Burst}, {"stream", Stream},
    {"credits", CreditsRun}, {"be", ByteEnables}, {"headers", HeadersCase}, {"noise", Noise}, {"rec-burst", RecBurstRun}, {"cm5-soak", Cm5Soak}, {"ur", Unsupported}, {"messages", Messages},
    {"ur-state", UrState}, {"odd", Odd}, {"faults", Faults},
#ifndef A7RC_NO_DMA
    {"dma", Dma},
#endif
    {"cpl-rx", CplRx}, {"cpl-unexp", CplUnexp}, {"cpl-to", CplTimeout},
#ifndef EP_LITEPCIE_CSR
    {"cpl-pass", CplPass},
#endif
    {"mrrs", Mrrs},
#ifndef A7RC_NO_MSI
    {"msi", Msi}, {"msi-be", MsiBe}, {"msi-off", MsiOff},
#endif
#ifdef EP_LITEPCIE_CSR
    {"litepcie", LitePcie}, {"csr-rd", CsrRd}, {"lp-stop", LpStopRun}, {"lp-short", LpShort},
    {"dma-rate", DmaRateCase}, {"dma-noise", DmaNoiseCase}, {"stale-buf", StaleBufCase},
#endif
    {"cam", CamRun}, {"aer", Aer},
#ifdef EP_CASE_LIST
    EP_CASE_LIST                                // the endpoint project's own (A7RC_EP_CASES)
#endif
#if defined(EP_LITEPCIE_CSR) || !defined(A7RC_NO_DMA)
    {"cfg-dma", CfgDmaCase}, {"bar-dma", BarDmaCase}, {"order-pc", OrderPcCase},
    {"np-pass", NpPass}, {"bme-dma", BmeDma}, {"d3-dma", ReqD3}, {"txn-pend", TxnPend},
#endif
    {"idle-to", IdleTimeout}, {"lock-to", LockTimeout}, {"no-skp", NoSkp}, {"speed", Speed}, {"retrain", Retrain},
    {"retrain-burst", RetrainBurst}, {"ext-synch", ExtSynch},
#ifdef EP_LINK_COUNTERS
    {"link-counters", LinkCounters},
#endif
    {"err-inj", ErrInj},
    {"rx-faults", RxFaults}, {"skp-phase", SkpPhase}, {"digest", Digest}, {"rx-rules", RxRules}, {"dllp-rsvd", DllpRsvd}, {"rx-l0s", RxL0s}, {"pm-l1", PmL1},
    {"disable", LinkDisable}, {"hot-reset", HotReset}, {"loopback", LoopbackStage}, {"compliance", Compliance},
    {"perst", Perst}, {"mps-over", MpsOver}, {"malformed", Malformed}, {"overflow", Overflow},
#ifndef A7RC_NO_DMA
    {"legal", Legal},                           // CASE only: the checker's self-test
#endif
};

// FC.LEAK: a quiet point after a stage. The RC's requests done, then up to
// 60 us for the endpoint's UpdateFCs (one at least every 30 us, +50%);
// every credit back, or the checker reports the type, the shortfall and the
// RC's last TLPs. Not outside L0 (L0 time stands still), nor with a request
// still open (its own rules judge it).
#define FC_QUIET_NS           60000
#define RC_LTSSM_L0           7             // GetLtssmState() (ltssm.c)
static void FcQuiet(const char *after)
{
    uint64_t from = GetLinkTimeNs(rc_node);
    for (int i = 0; i < 2000 && GetLtssmState(rc_node) == RC_LTSSM_L0 && (ChkOutstanding() || !ChkCreditsReturned()) &&
                    GetLinkTimeNs(rc_node) < from + FC_QUIET_NS + host.fc_stall_ns; i++)
    {
        LinkIdle(100, rc_node);
    }
    if (GetLtssmState(rc_node) == RC_LTSSM_L0 && !ChkOutstanding())
    {
        ChkFcQuiet(after);
    }
}

static void Cases(pcieModelClass *pcie, const char *list)
{
    std::string s(list);
    for (size_t at = 0; at <= s.size();)
    {
        size_t      end  = s.find(',', at);
        std::string name = s.substr(at, (end == std::string::npos ? s.size() : end) - at);
        at               = (end == std::string::npos) ? s.size() + 1 : end + 1;
        bool        hit  = false;
        for (const auto &c : cases)
        {
            if (name == c.name)
            {
                VPrint("===> RC model: CASE %s\n", c.name);
                c.fn(pcie);
                FcQuiet(c.name);
                hit = true;
            }
        }
        if (!hit)
        {
            VPrint("**** ERROR: RC model: CASE \"%s\": no such testcase in this build (3.sw/a7rc/README.md, Testcases)\n", name.c_str());
            errors++;
        }
    }
}
#endif

//-------------------------------------------------------------
// VUserMain2()
//-------------------------------------------------------------

extern "C" void VUserMain2(int node)
{
    rc_node = node;

    VProc*          vp2  = new VProc(node);
    pcieModelClass* pcie = new pcieModelClass(node);

    pcie->initialisePcie(VUserInput_2, NULL);
    ChkInit(node);    // every TLP and DLLP checked against the spec (a7rc_check.cpp)
    VPrint("===> RC model: %s\n", A7RC_LITERAL ? "literal (A7RC=1): only what the lab RC sends"
                                               : "tester: the lab RC's sequence, then stimulus beyond it");

    const char *seed_env = getenv("A7RC_SEED");
    uint32_t    seed     = seed_env ? strtoul(seed_env, NULL, 10) : 1;
    rng.seed(seed);
    VPrint("===> RC model: seed %u (make SEED=N)\n", seed);

#if !A7RC_LITERAL
    // Mix()'s length, for sustained load as on hardware (make MIX=N; default
    // MIX_COUNT). Printed only when changed.
    const char *mix_env = getenv("A7RC_MIX");
    mix_count           = mix_env ? (int)strtol(mix_env, NULL, 10) : MIX_COUNT;
    if (mix_count < 0)
    {
        mix_count = 0;
    }
    if (mix_count != MIX_COUNT)
    {
        VPrint("===> RC model: %d mix requests (make MIX=N)\n", mix_count);
    }
    const char *soak_env = getenv("A7RC_SOAK");
    soak_count           = soak_env ? (int)strtol(soak_env, NULL, 10) : 0;
    if (soak_count < 0)
    {
        soak_count = 0;
    }
    if (soak_count)
    {
        VPrint("===> RC model: soak of %d reads (make SOAK=N)\n", soak_count);
    }
    const char *hdr_env = getenv("A7RC_HDR");
    hdr_rounds          = (hdr_env && atoi(hdr_env) > 0) ? atoi(hdr_env) : 0;
    if (hdr_rounds)
    {
        VPrint("===> RC model: headers: %d rounds of random Requester IDs, Tags, Byte Enables (make HDR=N)\n", hdr_rounds);
    }
    const char *race_env = getenv("A7RC_CFG_RACE");
    cfg_race_reads       = (race_env && *race_env) ? (int)strtol(race_env, NULL, 10) : 0;
    cfg_race_reads       = (cfg_race_reads < 0) ? 0 : cfg_race_reads;
    const char *gap_env  = getenv("A7RC_CFG_RACE_GAP");
    cfg_race_gap         = (gap_env && *gap_env) ? (int)strtol(gap_env, NULL, 10) : CFG_RACE_GAP;
    cfg_race_gap         = (cfg_race_gap < 0) ? 0 : cfg_race_gap;
    const char *dw_env   = getenv("A7RC_CFG_RACE_DW");
    cfg_race_dw          = (dw_env && *dw_env) ? (int)strtol(dw_env, NULL, 10) : CFG_RACE_DW;
    if (cfg_race_reads || cfg_race_gap != CFG_RACE_GAP)
    {
        VPrint("===> RC model: cfg race of %d memory reads, config reads %s (make CFG_RACE=N, CFG_RACE_GAP=G)\n", cfg_race_reads,
               cfg_race_gap ? "at random gaps, then dense" : "dense");
    }
    const char *dma_env = getenv("A7RC_CFG_DMA");
    cfg_dma_reads       = (dma_env && *dma_env) ? (int)strtol(dma_env, NULL, 10) : 0;
    cfg_dma_reads       = (cfg_dma_reads < 0) ? 0 : cfg_dma_reads;
    const char *c2h_env = getenv("A7RC_CFG_DMA_C2H");
    cfg_dma_c2h         = c2h_env && atoi(c2h_env) > 0;
    const char *lim_env = getenv("A7RC_CFG_DMA_LIMIT_US");
    cfg_dma_limit_ns    = (lim_env && atoi(lim_env) > 0) ? 1000ull * atoi(lim_env) : CFG_DMA_CTO_NS;
    if (cfg_dma_reads)
    {
        VPrint("===> RC model: cfg dma of %d config reads, the DMA running (make CFG_DMA=N)\n", cfg_dma_reads);
    }
    if (cfg_dma_c2h || cfg_dma_limit_ns != CFG_DMA_CTO_NS)
    {
        VPrint("===> RC model: cfg dma %s, Completions within %llu us (make CFG_DMA_C2H=1, CFG_DMA_LIMIT_US=N)\n",
               cfg_dma_c2h ? "with posted writes only, no pause" : "both ways", (unsigned long long)cfg_dma_limit_ns / 1000);
    }

#if defined(EP_LITEPCIE_CSR) || !defined(A7RC_NO_DMA)  // OrderPc lives with the DMA
    const char *opc_env = getenv("A7RC_ORDER_PC");
    order_pc_reads      = (opc_env && *opc_env) ? (int)strtol(opc_env, NULL, 10) : 0;
    order_pc_reads      = (order_pc_reads < 0) ? 0 : order_pc_reads;
    const char *pair_env = getenv("A7RC_ORDER_PC_PAIR_NS");
    order_pc_pair_ns     = (pair_env && *pair_env) ? strtoul(pair_env, NULL, 10) : order_pc_pair_ns;
    if (order_pc_reads)
    {
        VPrint("===> RC model: order pc of %d reads of the producer's count, a config read %u ns after a quarter of them "
               "(make ORDER_PC=N, ORDER_PC_PAIR_NS=T)\n", order_pc_reads, order_pc_pair_ns);
    }
#endif
#if defined(EP_LITEPCIE_CSR) || !defined(A7RC_NO_DMA)  // BarDma too
    const char *bd_env = getenv("A7RC_BAR_DMA");
    bar_dma_kb         = (bd_env && *bd_env) ? (int)strtol(bd_env, NULL, 10) : 0;
    bar_dma_kb         = (bar_dma_kb < 0) ? 0 : bar_dma_kb;
    const char *bd_tlp = getenv("A7RC_BAR_DMA_TLP");
    bar_dma_tlp        = (bd_tlp && atoi(bd_tlp) > 0) ? (uint32_t)atoi(bd_tlp) : bar_dma_tlp;
    const char *bd_bst = getenv("A7RC_BAR_DMA_BURST");
    bar_dma_burst      = (bd_bst && atoi(bd_bst) > 0) ? (uint32_t)atoi(bd_bst) : bar_dma_burst;
    const char *bd_gap = getenv("A7RC_BAR_DMA_GAP_NS");
    bar_dma_gap_ns     = (bd_gap && *bd_gap) ? strtoull(bd_gap, NULL, 10) : 0;
    if (bar_dma_kb)
    {
        VPrint("===> RC model: bar dma of %d KB of writes a phase, %u bytes each, bursts of %u bytes %llu ns apart, the DMA "
               "reading (make BAR_DMA=N, BAR_DMA_TLP=B, BAR_DMA_BURST=B, BAR_DMA_GAP_NS=T)\n", bar_dma_kb, bar_dma_tlp,
               bar_dma_burst, (unsigned long long)bar_dma_gap_ns);
    }
#endif

    const char *stream_env = getenv("A7RC_STREAM");
    stream_us              = (stream_env && *stream_env) ? (int)strtol(stream_env, NULL, 10) : STREAM_US;

    // The host behind the RC: a profile, then each setting on its own.
    // Without one, max_perf's host times and the link by seed.
    const char *host_env = getenv("A7RC_HOST");
    if (host_env && *host_env)
    {
        bool found = false;
        for (const HostProfile &p : host_profiles)
        {
            if (!strcmp(host_env, p.name))
            {
                host  = p;
                found = true;
            }
        }
        if (!found)
        {
            VPrint("**** ERROR: RC model: A7RC_HOST=%s (make RC_HOST): no such host profile\n", host_env);
            errors++;
        }
    }
    auto host_int = [](const char *var, int &val, const int min) {
        const char *env = getenv(var);
        if (env && *env)
        {
            val = (int)strtol(env, NULL, 10);
            val = (val < min) ? min : val;
        }
    };
    host_int("A7RC_HOST_RD_NS", host.rd_ns, 0);
    host_int("A7RC_HOST_RD_INFLIGHT", host.rd_inflight, 1);
    host_int("A7RC_HOST_WR_NS", host.wr_ns, 0);
    host_int("A7RC_HOST_CPL_NS", host.cpl_ns, 0);
    host_int("A7RC_HOST_CPL_BYTES", host.cpl_bytes, 0);
    host_int("A7RC_HOST_IRQ_NS", host.irq_ns, 0);
    host_int("A7RC_HOST_FC_NS", host.fc_ns, 0);
    // A7RC_HOST_FC_EAGER: "p", "np", "cpl", comma-separated, or "none"
    const char *eager_env = getenv("A7RC_HOST_FC_EAGER");
    if (eager_env && *eager_env)
    {
        host.fc_eager = 0;
        for (const char *s = eager_env; *s;)
        {
            size_t n = strcspn(s, ",");
            if (n == 1 && *s == 'p')
            {
                host.fc_eager |= FC_HOLD_P;
            }
            else if (n == 2 && !strncmp(s, "np", 2))
            {
                host.fc_eager |= FC_HOLD_NP;
            }
            else if (n == 3 && !strncmp(s, "cpl", 3))
            {
                host.fc_eager |= FC_HOLD_CPL;
            }
            else if (!(n == 4 && !strncmp(s, "none", 4)))
            {
                VPrint("**** ERROR: RC model: A7RC_HOST_FC_EAGER=%s: p, np, cpl (comma-separated) or none\n", eager_env);
                errors++;
            }
            s += n + (s[n] == ',');
        }
    }
    // The spread: a histogram from the profile or the environment; or
    // A7RC_HOST_CPL_SLOW="ns:per_mille", so many reads slow, the rest at cpl_ns
    lat_rng.seed(seed * 2246822519u + 7);
    const char *hist_env = getenv("A7RC_HOST_CPL_HIST");
    LatParse((hist_env && *hist_env) ? hist_env : host.cpl_hist, cpl_bins, "A7RC_HOST_CPL_HIST");
    hist_env = getenv("A7RC_HOST_IRQ_HIST");
    LatParse((hist_env && *hist_env) ? hist_env : host.irq_hist, irq_bins, "A7RC_HOST_IRQ_HIST");
    const char *slow_env = getenv("A7RC_HOST_CPL_SLOW");
    if (slow_env && *slow_env && cpl_bins.empty())
    {
        std::vector<LatBin> s;
        if (LatParse(slow_env, s, "A7RC_HOST_CPL_SLOW") && s.size() == 1 && s[0].w < 1000)
        {
            cpl_bins = {{host.cpl_ns, 1000 - s[0].w}, s[0]};
        }
        else
        {
            VPrint("**** ERROR: RC model: A7RC_HOST_CPL_SLOW=%s: \"ns:per_mille\", below 1000\n", slow_env);
            errors++;
        }
    }
    if (host.irq_ns || !irq_bins.empty() || host.fc_ns)
    {
        VPrint("===> RC model: host %s: interrupt delay %d ns%s, UpdateFCs %s\n", *host.name ? host.name : "max_perf", host.irq_ns,
               irq_bins.empty() ? "" : " (a histogram)",
               host.fc_ns ? ("together every " + std::to_string(host.fc_ns) + " ns").c_str() : "as they come");
    }
    host.rd_inflight = (host.rd_inflight > MIX_MAX_OUT) ? MIX_MAX_OUT : host.rd_inflight;
    if (host.cpl_bytes && (host.cpl_bytes < 64 || host.cpl_bytes > 512 || (host.cpl_bytes & (host.cpl_bytes - 1))))
    {
        VPrint("**** ERROR: RC model: A7RC_HOST_CPL_BYTES=%d: 64, 128, 256 or 512\n", host.cpl_bytes);
        errors++;
        host.cpl_bytes = 0;
    }
    if (host.rd_ns || host.rd_inflight > 1 || host.wr_ns)
    {
        VPrint("===> RC model: host %s: CPU reads +%d ns, %d in flight; CPU writes at least %d ns apart\n",
               *host.name ? host.name : "max_perf", host.rd_ns, host.rd_inflight, host.wr_ns);
    }

    // Max_Payload_Size: the policy (make MPS_POLICY=default or perf), the
    // root port's at reset (make RP_MPS=N); make MPS=N over both
    auto mps_ok = [](const uint32_t v) { return v == 128 || v == 256 || v == 512; };
    const char *pol_env = getenv("A7RC_MPS_POLICY");
    a7rc_mps_policy     = host.mps_policy;
    if (pol_env && *pol_env)
    {
        a7rc_mps_policy = !strcmp(pol_env, "default") ? MPS_POL_DEFAULT : !strcmp(pol_env, "perf") ? MPS_POL_PERF : -1;
        if (a7rc_mps_policy < 0)
        {
            VPrint("**** ERROR: RC model: make MPS_POLICY=%s: default or perf\n", pol_env);
            errors++;
            a7rc_mps_policy = host.mps_policy;
        }
    }
    const char *rp_env = getenv("A7RC_RP_MPS");
    a7rc_rp_mps        = (rp_env && *rp_env) ? strtoul(rp_env, NULL, 10) : host.mps;
    a7rc_rp_mpss       = host.rp_mpss;
    if (!mps_ok(a7rc_rp_mps) || a7rc_rp_mps > a7rc_rp_mpss)
    {
        VPrint("**** ERROR: RC model: make RP_MPS=%u: 128, 256 or 512, at most the root port's Supported %u\n", a7rc_rp_mps,
               a7rc_rp_mpss);
        errors++;
        a7rc_rp_mps = 128;
    }
    const char *mps_env = getenv("A7RC_MPS");
    if (mps_env && *mps_env)
    {
        a7rc_mps_policy = MPS_POL_FIXED;
        a7rc_mps_want   = strtoul(mps_env, NULL, 10);
    }
    else
    {
        a7rc_mps_want = (a7rc_mps_policy == MPS_POL_DEFAULT) ? a7rc_rp_mps : (a7rc_mps_policy == MPS_POL_PERF) ? a7rc_rp_mpss
                        : (a7rc_mps_policy == MPS_POL_MAX) ? MPS_MAX : (seed % 4 == 1) ? MPS_MAX : (seed & 1) ? 256 : 128;
    }
    if (!mps_ok(a7rc_mps_want))
    {
        VPrint("**** ERROR: RC model: make MPS=%u: 128, 256 or 512\n", a7rc_mps_want);
        errors++;
        a7rc_mps_want = 128;
    }
    const char *mrrs_env = getenv("A7RC_MRRS");
    a7rc_mrrs_given      = mrrs_env && *mrrs_env;
    a7rc_mrrs            = (mrrs_env && *mrrs_env) ? strtoul(mrrs_env, NULL, 10) : 512;
    if (a7rc_mrrs != 128 && a7rc_mrrs != 256 && a7rc_mrrs != 512)
    {
        VPrint("**** ERROR: RC model: make MRRS=%u: 128, 256 or 512\n", a7rc_mrrs);
        errors++;
        a7rc_mrrs = 512;
    }

    // Burst()'s length (make BURST=N; 0 skips it)
    const char *burst_env = getenv("A7RC_BURST");
    burst_count           = burst_env ? (int)strtol(burst_env, NULL, 10) : BURST_COUNT;
    if (burst_count != BURST_COUNT)
    {
        VPrint("===> RC model: %d posted writes in the burst (make BURST=N)\n", burst_count);
    }
    const char *rounds_env = getenv("A7RC_BURST_ROUNDS");
    burst_rounds           = rounds_env ? (int)strtol(rounds_env, NULL, 10) : 1;
    burst_rounds           = (burst_rounds < 1) ? 1 : burst_rounds;
    if (burst_rounds != 1)
    {
        VPrint("===> RC model: %d rounds of the burst (make BURST_ROUNDS=R)\n", burst_rounds);
    }
#endif

    // Electrically idle until Detect is done, as the Artix-7 RC. A PIPE link as
    // the endpoint's (VUserMain1.cpp), or the serial line (make IFACE=serial).
    vp2->write(LINK_STATE, 0xffff);
#ifndef SIM_SERIAL
    pcie->configurePcie(CONFIG_DISABLE_8B10B);
#ifndef A7RC_PIPE_SCRAMBLE
    pcie->configurePcie(CONFIG_DISABLE_SCRAMBLING);
#endif
#endif

    // The Artix-7 RC profile
    SetLinkProfile(LTSSM_PROFILE_ARTIX7_RC, node);
    pcie->configurePcie(CONFIG_LTSSM_POLL_ACTIVE_TX_COUNT, A7RC_POLL_ACTIVE_TS1);
    pcie->configurePcie(CONFIG_LTSSM_N_FTS,                A7RC_N_FTS);
    pcie->configurePcie(CONFIG_LTSSM_TS_CTL,               A7RC_TS_CTL);
    pcie->configurePcie(CONFIG_ENABLE_SKIPS,               A7RC_SKP_INTERVAL);
    pcie->configurePcie(CONFIG_ENABLE_ACK,                 A7RC_ACK_TICKS);
    pcie->configurePcie(CONFIG_POST_HDR_CR,                A7RC_P_HDR_CR);
    pcie->configurePcie(CONFIG_POST_DATA_CR,               A7RC_P_DATA_CR);
    pcie->configurePcie(CONFIG_NONPOST_HDR_CR,             A7RC_NP_HDR_CR);
    pcie->configurePcie(CONFIG_NONPOST_DATA_CR,            A7RC_NP_DATA_CR);
    // D2a on the RC's own side (2.4.1): a Completion waits behind a posted
    // write that waits for credits, as in a root port's queue. pcieVHost
    // alone lets it pass (BarDma() shows both)
    SetTxPostOrder(true, node);

    // A7RC_FC_RATE=N (make FC_RATE=N, run time): a slow host. The RC frees a
    // header and a data credit every N symbol times, not every 4. Below the
    // link's rate it paces the endpoint's writes: at 2.5 GT/s, N = 24 lets
    // through about 167 MB/s. A queue of writes then never empties.
    const char *fc_rate_env = getenv("A7RC_FC_RATE");
    if (fc_rate_env && atoi(fc_rate_env) > 0)
    {
        pcie->configurePcie(CONFIG_FC_HDR_RATE, atoi(fc_rate_env));
        pcie->configurePcie(CONFIG_FC_DATA_RATE, atoi(fc_rate_env));
        VPrint("===> RC model: a credit freed every %d symbol times (make FC_RATE=N)\n", atoi(fc_rate_env));
    }

    // A7RC_CPL_ECRC=1 (run time; default 0): a digest (ECRC, TD 1) on every
    // Completion of the RC's, also for the endpoint's reads without one (2.7.1
    // lets a Completer add it). The endpoint must take them (TL.DIGEST-RX).
    const char *cpl_ecrc_env = getenv("A7RC_CPL_ECRC");
    if (cpl_ecrc_env && atoi(cpl_ecrc_env))
    {
        pcie->configurePcie(CONFIG_ECRC_CMPL_ALL, 1);
        VPrint("===> RC model: its Completions with a digest (TD 1, A7RC_CPL_ECRC=1)\n");
    }

    pcie->pcieSeed(node);
#if !A7RC_LITERAL && !defined(HM_PROBE)
    // The tester: TS counts and idle times varied within the spec, from the seed
    pcie->pcieSeed(seed * 2654435761u + node);
    SetLtssmVary(A7RC_VARY, node);
#endif

    // Lane reversal: the Artix-7 RC does not reverse its lanes. A reversed x4
    // link forms only with an endpoint that does (make SIM_LANE_REVERSE=1).
    // The tester may (make LANE_REV_RC=1; A7RC_LANE_REV=0/1 at run time)
    {
        const char *rev_env = getenv("A7RC_LANE_REV");
        bool        rev     = (rev_env && *rev_env) ? atoi(rev_env) != 0 : LANE_REV_RC;
        SetLaneReversal(rev && !A7RC_LITERAL, node);
        if (rev && !A7RC_LITERAL)
        {
            VPrint("===> RC model: may reverse its lanes (make LANE_REV_RC=1, A7RC_LANE_REV=1)\n");
        }
    }

    // Recovery.RcvrLock's timeout, us (A7RC_RCVRLOCK_US; the spec's 24 ms
    // by default): shorter, so a failed speed change falls back in a short
    // simulation, as the endpoint's scaled timeouts
    {
        const char *lock_env = getenv("A7RC_RCVRLOCK_US");
        if (lock_env && atoi(lock_env) > 0)
        {
            SetLtssmRcvrLockUs(atoi(lock_env), node);
            VPrint("===> RC model: Recovery.RcvrLock times out after %d us (A7RC_RCVRLOCK_US)\n", atoi(lock_env));
        }
    }

    unsigned lanes;
    vp2->read(LANESADDR, &lanes);   // the wrapper's Lanes: make LANES (openPCIE: SIM_LANES)

    // A7RC_LINK_LANES=N: the RC model trains on its first N lanes only, as a
    // port with lanes down. The link forms narrower than the wrapper (4.2.6.3)
    {
        const char *w_env = getenv("A7RC_LINK_LANES");
        unsigned    w     = (w_env && *w_env) ? (unsigned)strtoul(w_env, NULL, 10) : 0;
        if ((w == 1 || w == 2) && w < lanes)
        {
            VPrint("===> RC model: trains x%u of its %u lanes (A7RC_LINK_LANES)\n", w, lanes);
            lanes = w;
        }
    }

    do
    {
        pcie->sendOs(IDL);
    }
    while (InReset(vp2));

    // Start-up offset: the RC stays electrically idle a while before it
    // trains, so the endpoint waits in Detect, as when a host rescans a card
    // already up. By seed (make SEED=N): 0 to START_MAX_US, none for seed 1.
    // It comes from a hash of the seed, so the stimulus after it is unchanged.
    // make START_US=N (A7RC_START_US) sets it.
    {
        const char *start_env = getenv("A7RC_START_US");
        uint32_t    start_us  = (seed == 1) ? 0 : ((seed * 2654435761u) >> 16) % (START_MAX_US + 1);
        if (start_env && *start_env)
        {
            start_us = strtoul(start_env, NULL, 10);
        }
        if (start_us)
        {
            VPrint("===> RC model: electrically idle %u us before it trains (make SEED=N, START_US=N)\n", start_us);
            pcie->sendIdle(start_us * 250);     // symbol times at 2.5 GT/s
        }
    }

    // Train the link, x1 or x4 at Gen1, advertising the rates up to make
    // SIM_RC_GEN (RC_GEN). Then bring up flow control a little later, as the
    // Artix-7 RC does.
    InitLinkGen(lanes, (RC_GEN == 2) ? TS_DATA_RATE_GEN2 : TS_DATA_RATE_GEN1, node);
    l0_ns = GetLinkTimeNs(node);

    // The trained width (GetLinkWidth()): the wrapper's, or narrower with
    // lanes that never answered in Polling (4.2.6.3)
    a7rc_width = GetLinkWidth(node);
    if (a7rc_width == 4 || a7rc_width == 2)
    {
        a7rc_ack_ticks = (a7rc_width == 4) ? A7RC_ACK_TICKS_X4 : A7RC_ACK_TICKS_X2;
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
    }
    VPrint("===> RC model: x%d link, the checker's Ack latency limit %d / %d symbol times at 2.5 / 5.0 GT/s "
           "(Tables 3-6/3-7, Max_Payload_Size 128)\n", a7rc_width, ChkAckLimitSym(1), ChkAckLimitSym(2));

    // The RC's Ack delay in symbol times (make ACK=N, A7RC_ACK_TICKS), for a
    // host slower than the Artix-7 RC, even past the Ack latency limit. The
    // endpoint must cope, by its replay timer where Acks come too late.
    const char *ack_env = getenv("A7RC_ACK_TICKS");
    if (ack_env && strtol(ack_env, NULL, 10) > 0)
    {
        a7rc_ack_ticks = (int)strtol(ack_env, NULL, 10);
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
        VPrint("===> RC model: Acks %d symbol times after a TLP (make ACK=N)\n", a7rc_ack_ticks);
    }
#if !A7RC_LITERAL
    else if (host.ack_ticks > 0)    // a host profile's (the tester only)
    {
        a7rc_ack_ticks = host.ack_ticks;
        pcie->configurePcie(CONFIG_ENABLE_ACK, a7rc_ack_ticks);
        VPrint("===> RC model: host %s: Acks %d symbol times after a TLP\n", host.name, a7rc_ack_ticks);
    }
    if (host.fc_eager)
    {
        SetFcEager(host.fc_eager, node);
        VPrint("===> RC model: host %s: an UpdateFC for each credit freed:%s%s%s\n", *host.name ? host.name : "max_perf",
               (host.fc_eager & FC_HOLD_P) ? " P" : "", (host.fc_eager & FC_HOLD_NP) ? " NP" : "",
               (host.fc_eager & FC_HOLD_CPL) ? " Cpl" : "");
    }
#endif

    LinkIdle(A7RC_CFG_IDLE_TICKS, node);
    pcie->sendOs(SKP);    // in Configuration.Idle, 280 ns after the last TS2 starts, as the Artix-7 RC
    LinkIdle(A7RC_INITFC_TICKS, node);
#if !A7RC_LITERAL
    // The tester's InitFC1/InitFC2 credits (3.3.1, 2.6.1), by seed or make
    // INITFC=N (A7RC_INITFC):
    //   0: the lab RC's (seed 1, and seeds with seed % 4 of 0 or 1)
    //   1: infinite Posted and Non-Posted credits (0, as a Root Port may); seed % 4 == 3
    //   2: the least a Root Port may give: 1 header each, posted data for one
    //      write of its Max_Payload_Size (256 bytes, 512 at make MPS=512), 1
    //      non-posted data credit; seed % 4 == 2
    // The endpoint must take them and keep to them (FC.EP-CREDITS).
    {
        const char *fc_env = getenv("A7RC_INITFC");
        int         fcv    = (fc_env && *fc_env) ? atoi(fc_env) : (host.initfc >= 0) ? host.initfc
                             : (seed % 4 == 2) ? 2 : (seed % 4 == 3) ? 1 : 0;
        if (fcv == 1 || fcv == 2)
        {
            pcie->configurePcie(CONFIG_POST_HDR_CR,     fcv == 1 ? 0 : 1);
            pcie->configurePcie(CONFIG_POST_DATA_CR,    fcv == 1 ? 0 : (a7rc_mps_want > 256) ? a7rc_mps_want / 16 : 16);
            pcie->configurePcie(CONFIG_NONPOST_HDR_CR,  fcv == 1 ? 0 : 1);
            pcie->configurePcie(CONFIG_NONPOST_DATA_CR, fcv == 1 ? 0 : 1);
            VPrint("===> RC model: InitFC credits %s (make SEED=N, INITFC=N)\n",
                   fcv == 1 ? "infinite, Posted and Non-Posted" : (a7rc_mps_want > 256) ? "the least: 1 header each, 32 posted and 1 non-posted data"
                                                                       : "the least: 1 header each, 16 posted and 1 non-posted data");
        }
    }
#endif
    pcie->initFc();

#if RC_GEN == 2
    // When the endpoint advertised Gen2 too, change the link to Gen2 (Recovery
    // with the speed change bit) right after InitFC2, as the Artix-7 RC does:
    // 2.368 us after L0 on the hard macro (README.md, measured table).
    // A Gen1 endpoint stays at Gen1. A7RC_GEN2_FAILS=1: a line that fails at
    // Gen2 (cocotb's gen2-fail), so the change must fall back to Gen1 through
    // Recovery.Speed (4.2.6.4.2)
    if ((pcie->getTS(0).datarate & TS_DATA_RATE_GEN2) == TS_DATA_RATE_GEN2)
    {
        const char *fails_env = getenv("A7RC_GEN2_FAILS");
        bool        fails     = fails_env && atoi(fails_env);
        ChangeLinkSpeed(2, node);
        LinkIdle(1, node);
        Check(fails ? "link speed after a failed change to Gen2 (A7RC_GEN2_FAILS=1)" : "link speed", GetLinkSpeed(node),
              fails ? 1 : 2);
    }
#endif

    // ---- The firmware ----
    uint32_t result;

    try
    {
        result = Firmware(pcie);
    }
    catch (const Halt &h)
    {
        result = h.marker;
    }
    stim[S_FW] = tx_tag;

#if !A7RC_LITERAL
    if (result == RESULT_PASS)
    {
        tester_on = true;
        const char *one = getenv("A7RC_CASE");   // make CASE=<name>: that testcase only
        if (!one || !*one)
        {
            // make CASE=<name> in a project whose make file does not export
            // A7RC_CASE: make puts command-line variables in the environment
            one = getenv("CASE");
            if (one && *one)
            {
                VPrint("===> RC model: CASE=%s from make (A7RC_CASE not set)\n", one);
            }
        }
        // Each stage, then a quiet point: every credit back (FC.LEAK)
#define STAGE(call) do { call; FcQuiet(#call); } while (0)
        try
        {
            CfgSweep(pcie);
            SetMps(pcie);                    // make MPS=N
            SetHostCpl(pcie);                // the host's memory for the endpoint's reads
            SetHostFcStall();                // the host's credit stalls (make FC_STALL_NS=); off by default
            if (host.fc_stall_ns)
            {
                ChkPktHook(SrcHook);         // their self-check
            }
            if (one && *one)
            {
                FillBars(pcie);              // the stages read where Mix() would have written
                Cases(pcie, one);
                throw Done();
            }
            STAGE(Stress(pcie, FW_WINDOW_BASE)); // BAR0, as Firmware() checked
            STAGE(Mix(pcie));
            STAGE(Soak(pcie));               // make SOAK=N; off by default
            STAGE(CfgRace(pcie));            // make CFG_RACE=N; off by default
            STAGE(SlowAcks(pcie));
            STAGE(Burst(pcie));
            STAGE(Stream(pcie));
            STAGE(ByteEnables(pcie));        // zero-length and non-contiguous Byte Enables
            STAGE(Headers(pcie, hdr_rounds)); // make HDR=N; off by default
#ifndef HM_PROBE                         // make HM_PROBE=1 RC=model: the endpoint puts the faults
            STAGE(Noise(pcie));              // make NOISE=US; off by default; before the faults, the error Messages off
#ifndef EP_LITEPCIE_CSR                  // LitePCIe's DMA: after DmaNoise()
            STAGE(RecBurst(pcie));           // make REC_BURST=1; off by default
#endif
            STAGE(Unsupported(pcie));
            STAGE(Messages(pcie));
            STAGE(UrState(pcie));
            STAGE(Odd(pcie));
            STAGE(Faults(pcie));
            STAGE(MpsOver(pcie));            // Max_Payload_Size above Supported (full)
#ifndef A7RC_NO_DMA                      // another project's endpoint without DMA
            STAGE(Dma(pcie));
#endif
            STAGE(CplRx(pcie));              // only with an endpoint that reads on EP_CPL_KICK (ep_dma.h)
            STAGE(CplUnexp(pcie));           // an Unexpected Completion, the endpoint having read nothing
            STAGE(CplTimeout(pcie));         // ... and on EP_CTO_KICK
#ifndef EP_LITEPCIE_CSR                  // LitePCIe's DMA: in LitePcie()
            STAGE(CplPass(pcie));            // ... and writes on EP_PASS_KICK: reads behind its writes (D2a)
#endif
            STAGE(Mrrs(pcie));               // Max_Read_Request_Size 128, 256; Device Control written
#ifndef A7RC_NO_MSI                      // another project's endpoint without the MSI doorbell
            STAGE(Msi(pcie));
#ifndef HM_PROBE                         // the model endpoint's packet monitor is the probe's
            STAGE(MsiBe(pcie));              // doorbells with partial Byte Enables
            STAGE(MsiOff(pcie));             // MSI and Bus Master Enable cleared, an MSI waiting
#endif
#endif
#ifdef EP_LITEPCIE_CSR                   // an endpoint with LitePCIe's DMA (usercode)
            STAGE(LitePcie(pcie));
            STAGE(CsrRd(pcie));              // its registers read > 1 DW and with partial Byte Enables
            STAGE(LpShort(pcie));            // descriptors of 4 bytes
            STAGE(LpStopRun(pcie));          // the Writer stopped mid-transfer
            STAGE(DmaRate(pcie));            // make DMA_RATE=US; off by default (host_dma.h)
            STAGE(DmaNoise(pcie));           // make DMA_NOISE=US; off by default
            STAGE(RecBurst(pcie));           // make REC_BURST=1; off by default
            STAGE(StaleBuf(pcie));           // make STALE_BUF=N; off by default
#endif
            STAGE(Cam(pcie));                // make CAM=1; off by default (host_dma.h)
#ifdef EP_CASE_RUN
            STAGE(EP_CASE_RUN(pcie));        // the endpoint project's own stages (A7RC_EP_CASES)
#endif
#if defined(EP_LITEPCIE_CSR) || !defined(A7RC_NO_DMA)
            STAGE(CfgDma(pcie));             // make CFG_DMA=N; off by default
            STAGE(BarDma(pcie));             // make BAR_DMA=N; off by default
            STAGE(OrderPc(pcie));            // make ORDER_PC=N; off by default
            STAGE(NpPass(pcie));             // non-posted credits held: posted and Completions pass
            STAGE(BmeDma(pcie));             // Bus Master Enable 0, a DMA read waiting for credits
            STAGE(TxnPend(pcie));            // Transactions Pending: 1 with reads out, 0 once none are
#endif
            STAGE(IdleTimeout(pcie));        // make IDLE_TO=1; off by default
            STAGE(LockTimeout(pcie));        // make LOCK_TO=1; off by default
            STAGE(NoSkp(pcie));              // make NO_SKP=1; off by default
            STAGE(Speed(pcie));
            STAGE(Retrain(pcie));
            STAGE(RetrainBurst(pcie));       // with large TLPs in flight; LitePcie() retrains with the DMA running
            STAGE(ExtSynch(pcie));           // Extended Synch: 1024 TS1 (full)
#ifdef EP_LINK_COUNTERS                  // an endpoint with our link counters (a7rc_ep.h)
            STAGE(LinkCounters(pcie));
#endif
            STAGE(ErrInj(pcie));             // an endpoint's own error injection, through its adapter
            STAGE(RxFaults(pcie));           // after the link counters: Receiver Errors of their own
            STAGE(Aer(pcie));                // AER: each error the RC causes, its status bit and Message (host_aer.h)
            STAGE(SkpPhase(pcie));           // SKP Ordered Sets at every byte of the word, between packets
            STAGE(Digest(pcie));             // MWr with a digest (TD 1), every posted credit at once
            STAGE(RxRules(pcie));            // Device Numbers, reserved bits
            STAGE(DllpRsvd(pcie));           // DLLPs of a reserved Type or VC1
            STAGE(RxL0s(pcie));              // the RC's Tx_L0s
#if defined(EP_LITEPCIE_CSR) || !defined(A7RC_NO_DMA)
            STAGE(ReqD3(pcie));              // D3hot with the DMA running: a read waiting, no request (full)
#endif
            STAGE(PmL1(pcie));               // D3hot, L1, D0
            STAGE(LinkReset(pcie, false));   // Link Disable: LinkUp 0, enumerated again
            STAGE(LinkReset(pcie, true));    // Hot Reset (make HOT_RESET=0 leaves it out)
            STAGE(LoopbackStage(pcie));      // the RC as loopback master
            STAGE(Compliance(pcie));         // make COMPLIANCE=1; off by default
            STAGE(Perst(pcie));              // PERST# (make PERST=0 leaves it out)
            STAGE(Malformed(pcie));          // late: the credits are not judged after some
            STAGE(Overflow(pcie));         // last: the credits are not defined after it
#endif
        }
        catch (const Done &)
        {
        }
        catch (const Silent &e)
        {
            VPrint("**** ERROR: RC model: the endpoint answers no more (%s): the tester ends here\n", e.where);
            errors++;
        }
        tester_on = false;
    }
#endif

#ifdef SPEED_TEST
    // make SIM_SPEED_TEST=1: the endpoint took the link to Gen1 and back while
    // the firmware ran (VUserMain1.cpp). A Gen1 RC (SIM_RC_GEN=1) kept it at Gen1.
    Check("link speed after the speed test", (gen1_seen << 4) | GetLinkSpeed(node), (RC_GEN == 2) ? 0x12 : 0x11);
#endif

    // Every credit back (FC.RETURN): an UpdateFC at least every 30 us, plus 50% (2.6.1.2)
    uint64_t end_ns = GetLinkTimeNs(node);
    while (!ChkCreditsReturned() && GetLinkTimeNs(node) < end_ns + 45000)
    {
        LinkIdle(1, node);
    }

    while (ChkErrMsgPending() && GetLinkTimeNs(node) < end_ns + 145000)   // the error Messages owed
    {
        LinkIdle(1, node);
    }

    LinkIdle(a7rc_ack_ticks + 100, node);    // sends the last Ack, takes the endpoint's

    // ---- Result ----
    VPrint("\n===> Stimulus: kind                              count\n");
    for (int k = 0; k < S_NUM; k++)
    {
        VPrint("===>   %-34s %6u\n", stim_name[k], stim[k]);
    }
    int tester_errors = errors;             // the tester's own (Goal() misses among them)
    errors += ChkReport();
#ifdef EP_LINK_COUNTERS
    ChkBoardReport(rec_code_errs, "ep-counter");   // the board's format (README.md, Board reports)
#else
    ChkBoardReport(rec_code_errs, "rc-sent");
#endif
#ifdef HM_PROBE
    // make HM_PROBE=1 RC=model: the endpoint's own 4 faults are the checker's only
    // hits, one each (DL.NAK, DL.LCRC, DL.REPLAY for its duplicate, DL.DLLP-CRC)
    bool probe_ok = tester_errors == 0 && errors == 4 && ChkFails("DL.NAK") == 1 && ChkFails("DL.LCRC") == 1 &&
                    ChkFails("DL.REPLAY") == 1 && ChkFails("DL.DLLP-CRC") == 1;
    VPrint("===> HM PROBE: %d checker hits, %s\n", errors,
           probe_ok ? "the endpoint's 4 faults, as expected" : "expected the endpoint's 4 faults only");
    errors = probe_ok ? 0 : errors;
#endif
    VPrint("===> RC model: firmware result 0x%08x\n", result);
    if (errors || result != RESULT_PASS)
    {
        VPrint("\n===> RC MODEL RESULT: FAIL, %d errors\n\n", errors);
    }
    else
    {
        VPrint("\n===> RC MODEL RESULT: PASS\n\n");
    }
    // The machine-readable result: format in README.md (Results). Version 1:
    // keys never renamed or dropped; new ones only at the end
    ChkSum sum = ChkSummary();
    VPrint("A7RC-RESULT v1 result=%s rules=%d judged=%d violations=%d model_errors=%d tester_errors=%d firmware=%s "
           "goals_met=%u goals_missed=%u goals_skipped=%u profile=%s seed=%u\n\n", (errors || result != RESULT_PASS) ? "FAIL" : "PASS",
           sum.rules, sum.judged, sum.violations, sum.model_errors, tester_errors, result == RESULT_PASS ? "PASS" : "FAIL",
           goals_met, goals_missed, goals_skipped, ChkLite() ? "lite" : "full", seed);
    // Flush the report before the run ends: XSIM may drop what is still
    // buffered (WRAP=x1 lost its last 100 lines, the result among them).
    // Its kernel, xsimk, writes into a pipe. A7RC=1 lost the report's end
    // there in 2 of 3 regressions: printed after the $finish line, then cut.
    // So the pipe gets half a second of wall time to drain before $finish.
    fflush(stdout);

    // A7RC_RESULT_FILE (cocotb's endpoint at the PIPE, test_pipe_rc.py): the
    // result line also into that file, and no $finish. cocotb reads it, judges
    // its own side, then ends the run. Until then the RC keeps the link up
    const char *res_file = getenv("A7RC_RESULT_FILE");
    if (res_file && *res_file)
    {
        if (FILE *f = fopen(res_file, "w"))
        {
            fprintf(f, "A7RC-RESULT v1 result=%s rules=%d judged=%d violations=%d model_errors=%d tester_errors=%d firmware=%s\n",
                    (errors || result != RESULT_PASS) ? "FAIL" : "PASS", sum.rules, sum.judged, sum.violations, sum.model_errors,
                    tester_errors, result == RESULT_PASS ? "PASS" : "FAIL");
            fclose(f);
        }
        while (true)
        {
            LinkIdle(1000, node);
        }
    }
    usleep(500000);

    // PVH_FATAL ends the run through tb.Fatal's $fatal, so make exits non-zero
    vp2->write((errors || result != RESULT_PASS) ? PVH_FATAL : PVH_FINISH, 0, 0);
}
