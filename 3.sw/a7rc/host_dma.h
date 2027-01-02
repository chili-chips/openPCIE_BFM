// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// host_dma.h: the host's DMA driver as on a board, for an endpoint with
// LitePCIe's DMA (EP_LITEPCIE_CSR). VUserMain2.cpp includes it after its
// LitePCIe stages; README.md, "DMA as on a board", has the numbers.
//
// The driver: LitePCIe's Loop mode, 8 KB buffers, an MSI every 32 (as its
// Linux driver), no polling. The handler reads the loop status at each MSI
// only. Rates come from those reads: buffers done between the first and the
// last MSI, over their time. A board measures the same way.
//
// The endpoint's data: from its own source (EP to host) and into its own
// sink (host to EP), started by register writes. Either from an adapter
// (dma_test_adapters[], found by its ID register) or from the environment:
// A7RC_C2H_SRC / A7RC_C2H_SRC_OFF and A7RC_H2C_SINK / A7RC_H2C_SINK_OFF,
// "offset=value,..." in BAR0. Without them: the loopback, Reader into
// Writer, one flow, its data checked word by word.
//
// Stages (make CASE=...; each off in the full run unless its variable is set):
//   dma-rate   DmaRate(): EP to host, host to EP, both (make DMA_RATE=US)
//   dma-noise  DmaNoise(): the loopback clean, then under bursty line errors
//              (make DMA_NOISE=US)
//   stale-buf  StaleBuf(): host buffers rewritten late or early, what a
//              frame checker counts (make STALE_BUF=N)
//==========================================================================

#ifndef HOST_DMA_H
#define HOST_DMA_H

#ifdef EP_LITEPCIE_CSR

#include <algorithm>
#include <math.h>

#define HD_BYTES              8192          // a buffer, as LitePCIe's driver (DMA_BUFFER_SIZE)
#define HD_BUFS               256           // ... a table (DMA_BUFFER_COUNT)
#define HD_PER_IRQ            32            // ... an MSI every (DMA_BUFFER_PER_IRQ)
#define HD_RATE_US            5000          // a run's link time: 4 MSIs at 220 MB/s
#define HD_C2H_SIZE           0x01e00280u   // the source's frames: 640 x 480

// An endpoint's source and sink, from its LitePCIe registers. The ID
// register tells it is there. Control: the generator's and the checker's
// enable bits. The checker's counts: frames, errors (one byte each: sync,
// seq, geom, sum), wrong pixel words.
struct DmaTestAdapter
{
    const char *name;
    uint32_t    id_off, id_mask, id_val;
    uint32_t    ctrl_off, gen, chk, size_off;
    uint32_t    frames_off, errs_off, pix_off;
};
static const DmaTestAdapter dma_test_adapters[] = {
    // openCologne-PCIE's DMA test (top_pkg PLUS_DMA_TEST): BAR0 0xC800, after LitePCIe's 0x8000
    // ID 4654000xh: any version (2 since openCologne-PCIE 4b3020d)
    {"openCologne-PCIE DMA test", 0x4800, ~0x1ffu, 0x46540000u, 0x4804, 1, 2, 0x4808, 0x4820, 0x4824, 0x4828},
};
static const DmaTestAdapter *hd_ad = nullptr;

// The endpoint's source and sink: found once (adapter or environment)
static bool hd_src = false, hd_sink = false;

static void HdFind(pcieModelClass *pcie)
{
    for (const DmaTestAdapter &a : dma_test_adapters)
    {
        if ((LpRd(pcie, a.id_off) & a.id_mask) == a.id_val)
        {
            hd_ad = &a;
        }
    }
    const char *s = getenv("A7RC_C2H_SRC"), *k = getenv("A7RC_H2C_SINK");
    hd_src  = hd_ad || (s && *s);
    hd_sink = hd_ad || (k && *k);
    VPrint("===> DMA as on a board: source %s, sink %s\n",
           (s && *s) ? "A7RC_C2H_SRC" : hd_ad ? hd_ad->name : "none (the loopback)",
           (k && *k) ? "A7RC_H2C_SINK" : hd_ad ? hd_ad->name : "none (the loopback)");
}

static void HdSource(pcieModelClass *pcie, const bool on)
{
    const char *env = on ? "A7RC_C2H_SRC" : "A7RC_C2H_SRC_OFF";
    if (getenv(env) && *getenv(env))
    {
        LpSrcWrites(pcie, env);
    }
    else if (hd_ad && on)
    {
        LpWr(pcie, hd_ad->size_off, HD_C2H_SIZE);
        LpWr(pcie, hd_ad->ctrl_off, LpRd(pcie, hd_ad->ctrl_off) | hd_ad->gen);
    }
    else if (hd_ad)
    {
        LpWr(pcie, hd_ad->ctrl_off, LpRd(pcie, hd_ad->ctrl_off) & ~hd_ad->gen);
    }
}

static void HdSink(pcieModelClass *pcie, const bool on)
{
    const char *env = on ? "A7RC_H2C_SINK" : "A7RC_H2C_SINK_OFF";
    if (getenv(env) && *getenv(env))
    {
        LpSrcWrites(pcie, env);
    }
    else if (hd_ad)
    {
        uint32_t c = LpRd(pcie, hd_ad->ctrl_off);
        LpWr(pcie, hd_ad->ctrl_off, on ? (c | hd_ad->chk) : (c & ~hd_ad->chk));
    }
}

// MSI as LitePcie() programs it, Memory Space and Bus Master on. Returns the
// MSI Capability's offset (0: none) and its Message Control DW.
static uint32_t HdMsiOn(pcieModelClass *pcie, uint32_t *ctl)
{
    uint32_t ptr = CfgSweepRd(pcie, 0x34) & 0xfc;
    *ctl         = 0;
    for (int k = 0; k < 48 && ptr >= 0x40; k++)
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
        return 0;
    }
    bool b64 = (*ctl >> 23) & 1;
    CfgSweepWr(pcie, ptr + 4, (uint32_t)EP_MSI_ADDR);
    if (b64)
    {
        CfgSweepWr(pcie, ptr + 8, 0);
    }
    CfgSweepWr(pcie, ptr + (b64 ? 12 : 8), EP_MSI_DATA);
    CfgSweepWr(pcie, ptr, (*ctl & ~0x00700000u) | 0x00010000);
    ChkMsiExpect(0);
    return ptr;
}

// One run of the driver. c2h: the Writer from the source; h2c: the Reader
// into the sink; neither: the loopback. 'tick' runs on each pass of the
// driver's loop (line noise, stale buffers); 'refill' decides each TX slot
// refill of the loopback (stale buffers): true, refilled as the driver does.
struct HdRun
{
    double   c2h_mbs, h2c_mbs;    // steady state, between MSIs
    unsigned w_bufs, r_bufs;      // buffers done
    unsigned msis, bad;           // MSIs; RX buffers with a wrong word (the loopback)
    unsigned stale, mixed;        // ... of them: all of an older buffer, part of it (StaleBuf())
};

typedef std::function<void(void)>         HdTick;
typedef std::function<bool(const unsigned)> HdRefill;

// Buffer n in its RX slot: 0 its own data, 1 all of another buffer's, 2
// mixed. 'words_bad' counts the words not its own.
static int HdClass(pcieModelClass *pcie, const unsigned n, unsigned *words_bad)
{
    const unsigned words = lp_bytes / 4;
    unsigned       bad = 0, other = 0;
    for (unsigned w = 0; w < words; w++)
    {
        uint32_t got = pcie->readRamWord(lp_rx_base + n % lp_bufs * lp_bytes + 4 * w, 1);
        if (got != LpPattern(n, w))
        {
            bad++;
            other += ((got - lp_seq0) % words) == w;    // the right word of another buffer
        }
    }
    *words_bad += bad;
    return bad == 0 ? 0 : (bad == words && other == words) ? 1 : 2;
}

static HdRun HdDrive(pcieModelClass *pcie, const bool c2h, const bool h2c, const uint64_t ns, const HdTick &tick = nullptr,
                     const HdRefill &refill = nullptr)
{
    HdRun          res  = {};
    const bool     loop = !c2h && !h2c;
    const bool     rd = loop || h2c, wr = loop || c2h;
    const uint32_t irqs = (wr ? 1u << LP_WRITER_IRQ : 0) | (rd ? 1u << LP_READER_IRQ : 0);
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, loop ? 1 : 0);
    LpWr(pcie, LP_MSI_ENABLE, 0);
    LpWr(pcie, LP_MSI_CLEAR, 0xffffffffu);
    if (rd)
    {
        LpFill(pcie, 0);
    }
    if (wr)
    {
        LpStart(pcie, LP_DMA_WRITER, lp_rx_base, true, true);
    }
    LpWr(pcie, LP_MSI_ENABLE, irqs);
    if (c2h)
    {
        HdSource(pcie, true);
        SrcProbe(true, nullptr);                // make SRC_MBS=r,...: the buffering a source at r needs
    }
    if (h2c)
    {
        HdSink(pcie, true);
    }
    if (rd)
    {
        LpStart(pcie, LP_DMA_READER, lp_tx_base, true, true);
    }

    // per engine: buffers at its first and last MSI, and when
    unsigned n0[2] = {0, 0}, n1[2] = {0, 0}, seen[2] = {0, 0};
    uint64_t t0[2] = {0, 0}, t1[2] = {0, 0};
    unsigned r_put = 0, w_chk = 0, msis = 0, base = ChkMsiSeen(), words_bad = 0;
    uint64_t start = GetLinkTimeNs(rc_node), fc_next = start;
    const int sym  = (GetLinkSpeed(rc_node) == 2) ? 500 : 250;    // symbol times a us
    while (GetLinkTimeNs(rc_node) < start + ns)
    {
        LinkIdle(10, rc_node);
        if (tick)
        {
            tick();
        }
        // the host's UpdateFCs, together every fc_ns (host profile)
        if (host.fc_ns && GetLinkTimeNs(rc_node) >= fc_next)
        {
            HoldFc(host.fc_ns * sym / 1000, rc_node);
            fc_next = GetLinkTimeNs(rc_node) + host.fc_ns + 100;
        }
        if (ChkMsiSeen() == base + msis)
        {
            continue;
        }
        msis = ChkMsiSeen() - base;
        WaitUntilNs(GetLinkTimeNs(rc_node) + LatDraw(irq_bins, host.irq_ns));   // the interrupt's delay
        uint32_t v = LpRd(pcie, LP_MSI_VECTOR) & irqs;
        for (int e = 0; e < 2; e++)
        {
            const uint32_t eng = e ? LP_DMA_READER : LP_DMA_WRITER;
            if (!(v & (1u << (e ? LP_READER_IRQ : LP_WRITER_IRQ))))
            {
                continue;
            }
            unsigned c = LpCount(LpRd(pcie, LP_DMA0 + eng + LP_DMA_LOOP_STATUS));
            uint64_t t = GetLinkTimeNs(rc_node);
            if (seen[e]++ == 0)
            {
                n0[e] = c;
                t0[e] = t;
            }
            n1[e] = c;
            t1[e] = t;
        }
        // Reader: its slots refilled behind it, buffer lp_bufs on; Writer
        // (the loopback): each RX buffer checked before the Writer comes round
        for (; rd && r_put < n1[1]; r_put++)
        {
            if (!refill || refill(r_put))
            {
                LpPut(pcie, lp_bufs + r_put);
            }
        }
        for (; loop && w_chk < n1[0]; w_chk++)
        {
            int k = HdClass(pcie, w_chk, &words_bad);
            res.bad += k != 0;
            res.stale += k == 1;
            res.mixed += k == 2;
        }
        LpWr(pcie, LP_MSI_CLEAR, v);
    }
    LpWr(pcie, LP_MSI_ENABLE, 0);
    if (c2h)
    {
        SrcProbe(false, h2c ? "both ways" : "EP to host");
        HdSource(pcie, false);
    }
    if (wr)
    {
        LpStop(pcie, LP_DMA_WRITER);
    }
    if (rd)
    {
        LpStop(pcie, LP_DMA_READER);
    }
    if (h2c)
    {
        HdSink(pcie, false);
    }
    LpWr(pcie, LP_MSI_CLEAR, 0xffffffffu);
    LinkIdle(2000, rc_node);
    auto rate = [&](const int e) {
        return t1[e] > t0[e] ? (double)(n1[e] - n0[e]) * lp_bytes * 1000.0 / (double)(t1[e] - t0[e]) : 0.0;
    };
    res.c2h_mbs = wr ? rate(0) : 0;
    res.h2c_mbs = rd ? rate(1) : 0;
    res.w_bufs  = n1[0];
    res.r_bufs  = n1[1];
    res.msis    = msis;
    if (words_bad)
    {
        VPrint("===> DMA as on a board: %u RX buffers wrong (%u all of an older one, %u mixed), %u words\n", res.bad, res.stale,
               res.mixed, words_bad);
    }
    return res;
}

// The driver's buffers for a run: bytes, a table, an MSI every N. Kept and
// given back, so LitePcie()'s own stay as they were.
struct HdSave
{
    unsigned bytes, bufs, per_irq;
    uint32_t seq0, cmd, msi_ptr, msi_ctl;
};

static HdSave HdBegin(pcieModelClass *pcie, const unsigned bufs, const unsigned per_irq)
{
    HdSave s = {lp_bytes, lp_bufs, lp_per_irq, lp_seq0, 0, 0, 0};
    lp_csr   = (bar_base[0] ? bar_base[0] : FW_WINDOW_BASE) + EP_LITEPCIE_CSR;
    s.cmd    = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    CfgSweepWr(pcie, CFG_COMMAND, s.cmd | 0x6);
    s.msi_ptr = HdMsiOn(pcie, &s.msi_ctl);
    const char *b = getenv("A7RC_DMA_BYTES");
    lp_bytes      = (b && *b) ? (unsigned)strtoul(b, NULL, 10) : HD_BYTES;
    lp_bytes      = (lp_bytes < 512 || lp_bytes > 65536 || lp_bytes % 512) ? HD_BYTES : lp_bytes;
    lp_bufs       = bufs;
    lp_per_irq    = per_irq;
    lp_seq0       = 0x10000000u;
    HdFind(pcie);
    return s;
}

static void HdEnd(pcieModelClass *pcie, const HdSave &s)
{
    LpWr(pcie, LP_DMA0 + LP_DMA_LOOPBACK, 0);
    if (s.msi_ptr)
    {
        CfgSweepWr(pcie, s.msi_ptr, s.msi_ctl & ~0x00710000u);
    }
    CfgSweepWr(pcie, CFG_COMMAND, s.cmd);
    lp_bytes   = s.bytes;
    lp_bufs    = s.bufs;
    lp_per_irq = s.per_irq;
    lp_seq0    = s.seq0;
}

static uint64_t HdUs(const char *env, const uint64_t dflt)
{
    const char *e = getenv(env);
    return (e && *e) ? strtoull(e, NULL, 10) : dflt;
}

// The MSI rate: make MSI_EVERY=N, else the driver's 32
static unsigned HdPerIrq(void)
{
    const char *e = getenv("A7RC_MSI_EVERY");
    unsigned    n = (e && *e) ? (unsigned)strtoul(e, NULL, 10) : HD_PER_IRQ;
    return (n < 1 || n > HD_BUFS / 2) ? HD_PER_IRQ : n;
}

// The host's memory and interrupt, as the runs saw them
static void HdHostLine(void)
{
    VPrint("===> DMA as on a board: host %s, reads answered after %d ns%s (%llu of %llu slower), MSI handled after %d ns%s, "
           "Max_Payload_Size %u, %u-byte buffers, %u a table, an MSI every %u\n",
           *host.name ? host.name : "max_perf", host.cpl_ns, cpl_bins.empty() ? "" : " (a histogram)",
           (unsigned long long)lat_slow, (unsigned long long)lat_drawn, host.irq_ns, irq_bins.empty() ? "" : " (a histogram)",
           a7rc_mps, lp_bytes, lp_bufs, lp_per_irq);
}

//-------------------------------------------------------------
// DmaRate()
//
// make DMA_RATE=US (A7RC_DMA_RATE_US; CASE=dma-rate: HD_RATE_US): the
// endpoint's DMA rates as a board measures them (see the header). Runs, each
// US of link time: EP to host (the source), host to EP (the sink), both at
// once. Without a source or sink: the loopback. The handler's reads are the
// only polls: one per MSI, so the rate is the line's and the endpoint's,
// not the poll's. Skipped without LitePCIe's DMA.
//-------------------------------------------------------------

static void DmaRateRun(pcieModelClass *pcie, const uint64_t us)
{
    HdSave s = HdBegin(pcie, HD_BUFS, HdPerIrq());
    FaultMark("DMA as on a board: Loop mode, the handler's reads at each MSI only, the rates");
    if (hd_src)
    {
        HdRun r = HdDrive(pcie, true, false, us * 1000);
        Check("DMA rate, EP to host: buffers and MSIs seen", r.w_bufs > 0 && r.msis > 0, 1);
        VPrint("===> DMA rate: EP to host %.1f MB/s (%u buffers, %u MSIs)\n", r.c2h_mbs, r.w_bufs, r.msis);
    }
    if (hd_sink)
    {
        HdRun r = HdDrive(pcie, false, true, us * 1000);
        Check("DMA rate, host to EP: buffers and MSIs seen", r.r_bufs > 0 && r.msis > 0, 1);
        VPrint("===> DMA rate: host to EP %.1f MB/s (%u buffers, %u MSIs)\n", r.h2c_mbs, r.r_bufs, r.msis);
        // no loss while the reads in flight cover the slowest Completion: rate x latency, plus a read
        int lat = host.cpl_ns;
        for (const LatBin &b : cpl_bins)
        {
            lat = b.ns > lat ? b.ns : lat;
        }
        VPrint("===> DMA rate: host to EP needs %.0f bytes of reads in flight (%.1f MB/s x %d ns, + 512)\n",
               r.h2c_mbs * lat / 1000.0 + 512, r.h2c_mbs, lat);
    }
    if (hd_src && hd_sink)
    {
        HdRun r = HdDrive(pcie, true, true, us * 1000);
        Check("DMA rate, both at once: buffers seen each way", r.w_bufs > 0 && r.r_bufs > 0, 1);
        VPrint("===> DMA rate: both at once, EP to host %.1f MB/s, host to EP %.1f MB/s\n", r.c2h_mbs, r.h2c_mbs);
    }
    if (!hd_src || !hd_sink)
    {
        HdRun r = HdDrive(pcie, false, false, us * 1000);
        Check("DMA rate, the loopback: RX buffers wrong", r.bad, 0);
        Check("DMA rate, the loopback: buffers checked and MSIs seen", r.w_bufs > 0 && r.msis > 0, 1);
        VPrint("===> DMA rate: the loopback, Writer %.1f MB/s, Reader %.1f MB/s (%u buffers checked)\n", r.c2h_mbs, r.h2c_mbs,
               r.w_bufs);
    }
    HdHostLine();
    HdEnd(pcie, s);
}

static void DmaRate(pcieModelClass *pcie)
{
    uint64_t us = HdUs("A7RC_DMA_RATE_US", 0);
    if (us)
    {
        DmaRateRun(pcie, us);
    }
}

static void DmaRateCase(pcieModelClass *pcie)
{
    DmaRateRun(pcie, HdUs("A7RC_DMA_RATE_US", HD_RATE_US));
}

//-------------------------------------------------------------
// DmaNoise()
//
// make DMA_NOISE=US (A7RC_DMA_NOISE_US; CASE=dma-noise: HD_RATE_US): the
// DMA at full rate on a noisy link. The loopback runs US clean, then US with
// bursts of line errors at random moments (SetLineNoise()), each 1 to
// A7RC_NOISE_SYMS symbols (default 4):
//   A7RC_NOISE_TX_PER_MS: towards the endpoint, a ms (default 4). Its Bad
//     TLPs and DLLPs, Receiver Errors (a board's code errors). The RC replays.
//   A7RC_NOISE_RX_PER_MS: towards the RC (default 4). The RC Naks, the
//     endpoint replays (a board's Naks received).
//   A7RC_NOISE_REC: Recoveries the RC directs over the run (default 1).
// The defaults make enough events in a short run; the board's own rates go
// here once known. Pass: every RX buffer right, LinkUp held, the DMA through
// (PL.NOISE). The link rules wait while it runs (ChkNoise()). Prints the
// Naks, replays and Recoveries the checker saw, and the rate lost: in all,
// and a Nak's worth.
//-------------------------------------------------------------

static double HdEnvD(const char *env, const double dflt)
{
    const char *e = getenv(env);
    return (e && *e) ? strtod(e, NULL) : dflt;
}

static void DmaNoiseRun(pcieModelClass *pcie, const uint64_t us)
{
    HdSave s = HdBegin(pcie, HD_BUFS / 4, HdPerIrq() / 4 ? HdPerIrq() / 4 : 1);
    // the loopback (its data checked), then the source alone (its rate)
    for (int m = 0; m < (hd_src ? 2 : 1); m++)
    {
    const char *flow = m ? "EP to host" : "the loopback";
    char        what[160];
    snprintf(what, sizeof what, "DMA as on a board: %s, clean", flow);
    FaultMark(what);
    HdRun clean = HdDrive(pcie, m == 1, false, us * 1000);
    Check("DMA noise, clean: RX buffers wrong", clean.bad, 0);

    const double tx_ms = HdEnvD("A7RC_NOISE_TX_PER_MS", 4), rx_ms = HdEnvD("A7RC_NOISE_RX_PER_MS", 4);
    const int    syms  = (int)HdEnvD("A7RC_NOISE_SYMS", 4);
    const int    recs  = (int)HdEnvD("A7RC_NOISE_REC", 1);
    std::mt19937 nrng(0x6e015e00u ^ (unsigned)tx_ms ^ ((unsigned)rx_ms << 8));
    auto         gap = [&](const double per_ms) {   // exponential, ns
        return per_ms > 0 ? (uint64_t)(-log(1.0 - (nrng() % 1000000) / 1e6) * 1e6 / per_ms) + 1 : UINT64_MAX / 2;
    };
    uint64_t t0 = GetLinkTimeNs(rc_node), end = t0 + us * 1000;
    uint64_t next_tx = t0 + gap(tx_ms), next_rx = t0 + gap(rx_ms);
    std::vector<uint64_t> rec_at;
    for (int i = 0; i < recs; i++)
    {
        rec_at.push_back(t0 + (i + 1) * us * 1000 / (recs + 1));
    }
    unsigned   bursts_tx = 0, bursts_rx = 0, rec_done = 0;
    uint32_t   downs     = GetLinkDowns(rc_node);
    ChkLinkCnt c0        = ChkLinkCounts();
    snprintf(what, sizeof what, "DMA as on a board: %s, line error bursts of 1-%d symbols, %.1f / %.1f a ms towards "
             "the endpoint / the RC, %d Recoveries", flow, syms, tx_ms, rx_ms, recs);
    FaultMark(what);
    ChkNoise(true, end);
    HdTick tick = [&]() {
        uint64_t now = GetLinkTimeNs(rc_node);
        if (rec_done < rec_at.size() && now >= rec_at[rec_done] && GetLineNoise(rc_node) == 0)
        {
            RetrainNow(0, S_RETRAIN_DMA);
            rec_done++;
        }
        if (now >= end || GetLineNoise(rc_node) > 0)
        {
            return;
        }
        int n = 1 + (int)(nrng() % (unsigned)(syms > 0 ? syms : 1));
        if (now >= next_tx)
        {
            SetLineNoise(n, 0, nrng() | 1, rc_node);
            next_tx = now + gap(tx_ms);
            bursts_tx++;
            stim[S_DMA_NOISE]++;
        }
        else if (now >= next_rx)
        {
            SetLineNoise(0, n, nrng() | 1, rc_node);
            next_rx = now + gap(rx_ms);
            bursts_rx++;
            stim[S_DMA_NOISE]++;
        }
    };
    HdRun noisy = HdDrive(pcie, m == 1, false, us * 1000, tick);
    LinkIdle(4 * RplSym() + a7rc_ack_ticks, rc_node);   // the last replays and Acks: the link quiet
    ChkNoise(false, 0);
    ChkLinkCnt c1 = ChkLinkCounts();
    bool       up = GetLinkDowns(rc_node) == downs;
    unsigned   rc_naks = c1.rc_naks - c0.rc_naks, ep_naks = c1.ep_naks - c0.ep_naks;
    unsigned   rpl_to = c1.ep_timeouts - c0.ep_timeouts, recov = c1.recoveries - c0.recoveries;
    char       res[200];
    snprintf(res, sizeof res, "DMA on a noisy link: %u RX buffers wrong, %u checked, LinkUp %s", noisy.bad, noisy.w_bufs,
             up ? "held" : "lost");
    ChkNoiseResult(noisy.bad == 0 && up && noisy.w_bufs > clean.w_bufs / 2, res);
    Check("DMA noise: RX buffers wrong", noisy.bad, 0);
    double loss  = clean.c2h_mbs > 0 ? 100.0 * (clean.c2h_mbs - noisy.c2h_mbs) / clean.c2h_mbs : 0;
    double per_n = (rc_naks + ep_naks) ? (clean.c2h_mbs - noisy.c2h_mbs) * us / (rc_naks + ep_naks) / clean.c2h_mbs : 0;
    VPrint("===> DMA noise: %u bursts towards the endpoint, %u towards the RC, %u Recoveries directed: RC Naks %u, EP Naks %u, "
           "EP replay timeouts %u, Recoveries %u, LinkUp %s\n", bursts_tx, bursts_rx, rec_done, rc_naks, ep_naks, rpl_to, recov,
           up ? "held" : "lost");
    VPrint("===> DMA noise: %s %.1f MB/s clean, %.1f noisy (%.2f %% lost, %.2f us a Nak), %u + %u buffers\n",
           flow, clean.c2h_mbs, noisy.c2h_mbs, loss, per_n, clean.w_bufs, noisy.w_bufs);
    stim[S_DMA_BOARD] += clean.w_bufs + noisy.w_bufs;
    }
    HdHostLine();
    HdEnd(pcie, s);
}

static void DmaNoise(pcieModelClass *pcie)
{
    uint64_t us = HdUs("A7RC_DMA_NOISE_US", 0);
    if (us)
    {
        DmaNoiseRun(pcie, us);
    }
}

static void DmaNoiseCase(pcieModelClass *pcie)
{
    DmaNoiseRun(pcie, HdUs("A7RC_DMA_NOISE_US", HD_RATE_US));
}

//-------------------------------------------------------------
// StaleBuf()
//
// make STALE_BUF=N (A7RC_STALE_BUF; CASE=stale-buf: 8): the host gets its
// buffers wrong N times, as a driver that falls behind or runs ahead. The
// loopback, a table of 16, an MSI every 4. Planted in turn:
//   late: a TX slot never refilled. The Reader sends the buffer of a pass
//     before, whole.
//   early: refilled while the Reader reads it (its place from the last
//     MSI's count and the rate). Its first part old, the rest new.
// Every planted one must show in the Writer's RX buffers, and nothing else
// (late: all of an older buffer; early: old or mixed). The fingerprint: what
// a frame checker counts over the same words, in frames of
// A7RC_STALE_FRAME_BYTES (default 614464: 640 x 480 x 2 and a 64-byte
// header) laid end to end. A frame whose first word is wrong: a sync error;
// any word wrong: a sum error. A host buffer race keeps every word in its
// place, so it makes sync errors only where a frame starts in it. A lost or
// repeated chunk (a length change) moves every header after it.
//-------------------------------------------------------------

#define STALE_BUFS            16
#define STALE_PER_IRQ         4

static void StaleBufRun(pcieModelClass *pcie, const unsigned n)
{
    HdSave s = HdBegin(pcie, STALE_BUFS, STALE_PER_IRQ);
    const uint64_t frame = (uint64_t)HdEnvD("A7RC_STALE_FRAME_BYTES", 614464) / 4;    // words
    char what[128];
    snprintf(what, sizeof what, "DMA as on a board: the host's buffers wrong %u times, late or early", n);
    FaultMark(what);

    // The plan: from buffer 2 * STALE_BUFS on, every 5th refill wrong, late and early in turn
    std::vector<unsigned> plan;
    for (unsigned i = 0; i < n; i++)
    {
        plan.push_back(2 * STALE_BUFS + 5 * i);
    }
    unsigned late = 0, early = 0;
    struct Due { unsigned b; uint64_t at; };
    std::vector<Due> due;                      // early refills: buffer, when
    // where the Reader is: from the last MSI's count, at the clean rate
    double   mbs = 0;
    unsigned last_n = 0;
    uint64_t last_t = 0;
    HdRefill refill = [&](const unsigned r) {
        auto it = std::find(plan.begin(), plan.end(), r);
        if (it == plan.end())
        {
            return true;
        }
        unsigned k = (unsigned)(it - plan.begin());
        stim[S_STALE]++;
        if (k % 2 == 0)
        {
            late++;                            // never refilled
            return false;
        }
        early++;                               // refilled half way through its next read
        due.push_back({r, 0});
        return false;
    };
    HdTick tick = [&]() {
        uint64_t now = GetLinkTimeNs(rc_node);
        for (auto &d : due)
        {
            if (d.b == ~0u || mbs <= 0)
            {
                continue;
            }
            // the Reader reaches buffer d.b + STALE_BUFS (the same slot) at this time, plus half a buffer
            double at = (double)last_t + ((double)(d.b + STALE_BUFS - last_n) + 0.5) * lp_bytes * 1000.0 / mbs;
            if ((double)now >= at)
            {
                LpPut(pcie, STALE_BUFS + d.b);
                d.b = ~0u;
            }
        }
    };
    // a first run, clean: the rate the plan needs; then the planted run
    HdRun r0 = HdDrive(pcie, false, false, 400000);
    mbs      = r0.h2c_mbs;
    HdRefill refill2 = [&](const unsigned r) {
        last_n = r + 1;                        // the Reader counted r done by now
        last_t = GetLinkTimeNs(rc_node);
        return refill(r);
    };
    uint64_t ns = (uint64_t)(2 * STALE_BUFS + 5 * n + 2 * STALE_BUFS) * lp_bytes * 1000 / (mbs > 50 ? (uint64_t)mbs : 50);
    HdRun r = HdDrive(pcie, false, false, ns, tick, refill2);

    // the fingerprint, from the RX buffers checked (HdDrive() classed them);
    // the frame counts from where each wrong buffer lies in the stream
    uint64_t words = lp_bytes / 4, sync = 0, sum = 0;
    for (unsigned b : plan)
    {
        uint64_t lo = (uint64_t)(STALE_BUFS + b) * words, hi = lo + words;   // its words in the stream
        sum += (hi - 1) / frame - lo / frame + 1;
        sync += (hi - 1) / frame - (lo + frame - 1) / frame + 1;
    }
    char ok[160];
    snprintf(ok, sizeof ok, "stale buffers: %u planted (%u late, %u early), %u RX buffers wrong", n, late, early, r.bad);
    // every planted one reached: a DMA that stalled, or a run too short, plants none
    Check(ok, late + early == n && r.bad >= late && r.bad <= late + early && r.stale >= late, 1);
    VPrint("===> Stale buffers: %u planted, %u late, %u early: RX buffers wrong %u (all of an older one %u, mixed %u) of %u\n",
           n, late, early, r.bad, r.stale, r.mixed, r.w_bufs);
    VPrint("===> Stale buffers: what a frame checker counts, frames of %llu bytes: sync %llu, sum %llu; a lost or repeated "
           "chunk would add a sync error at each\n", (unsigned long long)frame * 4, (unsigned long long)sync,
           (unsigned long long)sum);
    stim[S_DMA_BOARD] += r0.w_bufs + r.w_bufs;
    HdEnd(pcie, s);
}

static void StaleBuf(pcieModelClass *pcie)
{
    unsigned n = (unsigned)HdEnvD("A7RC_STALE_BUF", 0);
    if (n)
    {
        StaleBufRun(pcie, n);
    }
}

static void StaleBufCase(pcieModelClass *pcie)
{
    unsigned n = (unsigned)HdEnvD("A7RC_STALE_BUF", 8);
    StaleBufRun(pcie, n ? n : 8);
}

#endif // EP_LITEPCIE_CSR

//-------------------------------------------------------------
// Cam()
//
// make CAM=1 (A7RC_CAM_RUN; CASE=cam): a camera's load through the
// endpoint's DMA (ep_cam.h, profile A7RC_CAM, default cam_ov5647). The RC
// kicks EP_CAM_KICK, then serves the writes as the host profile does (its
// UpdateFC batching). When the source is done, the RC checks the last
// ring-full: every pixel word in its place, every fill word on its line.
// Prints the FIFO's peak: the depth the endpoint needs for no loss. A FIFO
// set too small (A7RC_CAM_FIFO) must show as loss here.
// An endpoint with LitePCIe's DMA: skipped. Its source needs an adapter
// that paces lines (none yet).
//-------------------------------------------------------------

static void CamRun(pcieModelClass *pcie)
{
#ifdef EP_LITEPCIE_CSR
    VPrint("===> Camera: not tried: the endpoint's own source has no line pacing (needs an adapter, host_dma.h)\n");
#else
    CamProfile p;
    unsigned   start, lines, fifo;
    if (!CamGet(&p, &start, &lines, &fifo))
    {
        VPrint("**** ERROR: RC model: camera: unknown profile A7RC_CAM=%s\n", getenv("A7RC_CAM"));
        errors++;
        return;
    }
    const uint32_t cmd = CfgSweepRd(pcie, CFG_COMMAND) & 0xffff;
    const uint32_t il  = CfgSweepRd(pcie, 0x3c);
    for (int i = 0; i < EP_CAM_REC_DWS; i++)
    {
        pcie->writeRamWord(EP_CAM_DONE + 4 * i, 0, 1);
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd | 0x6);
    char what[160];
    snprintf(what, sizeof what, "camera: %s, %u lines from line %u through the endpoint's DMA%s", p.name, lines, start,
             fifo ? ", its FIFO limited" : "");
    FaultMark(what);
    CfgSweepWr(pcie, 0x3c, (il & ~0xffu) | EP_CAM_KICK);
    const double   line_ns = p.hts * 1e6 / p.pclk_khz;
    const uint64_t t0 = GetLinkTimeNs(rc_node), limit = (uint64_t)(line_ns * (lines + 20)) + 2000000;
    const int      sym = (GetLinkSpeed(rc_node) == 2) ? 500 : 250;
    uint64_t       fc_next = t0;
    while (pcie->readRamWord(EP_CAM_DONE, 1) != EP_CAM_MAGIC && GetLinkTimeNs(rc_node) < t0 + limit)
    {
        LinkIdle(50, rc_node);
        if (host.fc_ns && GetLinkTimeNs(rc_node) >= fc_next)
        {
            HoldFc(host.fc_ns * sym / 1000, rc_node);
            fc_next = GetLinkTimeNs(rc_node) + host.fc_ns + 100;
        }
    }
    uint64_t run_ns = GetLinkTimeNs(rc_node) - t0;
    CfgSweepWr(pcie, 0x3c, il);
    LinkIdle(2000, rc_node);
    stim[S_CAM]++;
    uint32_t rec[EP_CAM_REC_DWS];
    for (int i = 0; i < EP_CAM_REC_DWS; i++)
    {
        rec[i] = pcie->readRamWord(EP_CAM_DONE + 4 * i, 1);
    }
    if (rec[0] != EP_CAM_MAGIC)
    {
        VPrint("**** ERROR: RC model: camera: the source did not finish in %.1f ms\n", limit / 1e6);
        errors++;
        CfgSweepWr(pcie, CFG_COMMAND, cmd);
        return;
    }
    // The stream's last ring-full, word by word: pixel words in order, fill
    // words on the line of the pixel words around them
    const uint64_t bytes = rec[1] | ((uint64_t)rec[2] << 32);
    const uint64_t from  = bytes > EP_CAM_RING ? bytes - EP_CAM_RING : 0;
    const unsigned wpl   = p.w * p.bpp / 8;
    uint64_t       words = 0, bad = 0, fills = 0, fs = 0;
    int            line = -1, w = -1, frame = -1;
    for (uint64_t a = from; a < bytes; a += 8)
    {
        uint32_t lo = pcie->readRamWord(EP_CAM_BASE + (uint32_t)(a % EP_CAM_RING), 1);
        uint32_t hi = pcie->readRamWord(EP_CAM_BASE + (uint32_t)((a + 4) % EP_CAM_RING), 1);
        uint64_t v  = lo | ((uint64_t)hi << 32);
        words++;
        if ((hi >> 16) == EP_CAM_FILL)
        {
            fills++;
            fs += lo & 1;
            int fl = (int)(hi & 0xffff);         // this line or the next
            bad += line >= 0 && fl != line && fl != (line + 1) % (int)p.vts;
            line = fl;
            continue;
        }
        unsigned l = hi >> 16, k = hi & 0xffff, f = lo >> 16;
        bool     ok = v == CamPixWord(f, l, k);
        if (ok && line >= 0)
        {
            bool next_word = (int)l == line && (int)k == w + 1 && (int)f == frame;
            bool next_line = k == 0 && w == (int)wpl - 1;   // the next active line, after any blanking
            ok             = next_word || next_line;
        }
        bad += !ok;
        line  = (int)l;
        w     = (int)k;
        frame = (int)f;
    }
    double mbs = run_ns ? bytes * 1000.0 / run_ns : 0;
    VPrint("===> Camera: %s: %llu bytes in %.2f ms (%.1f MB/s), %u lines; %llu words checked, %llu fill (%llu frame starts), "
           "%llu wrong\n", p.name, (unsigned long long)bytes, run_ns / 1e6, mbs, rec[7], (unsigned long long)words,
           (unsigned long long)fills, (unsigned long long)fs, (unsigned long long)bad);
    VPrint("===> Camera: the endpoint's FIFO peaked at %u bytes; %u bytes lost to a full FIFO%s\n", rec[5], rec[6],
           fifo ? "" : " (no limit set)");
    const uint64_t made = 8ull * ((uint64_t)rec[3] + rec[4]);
    if (bad || rec[6] || bytes != made)
    {
        VPrint("**** ERROR: RC model: camera: %llu words wrong, %u bytes lost, %llu of %llu bytes sent\n", (unsigned long long)bad,
               rec[6], (unsigned long long)bytes, (unsigned long long)made);
        errors++;
    }
    CfgSweepWr(pcie, CFG_COMMAND, cmd);
#endif
}

static void Cam(pcieModelClass *pcie)
{
    const char *e = getenv("A7RC_CAM_RUN");
    if (e && *e && strcmp(e, "0"))
    {
        CamRun(pcie);
    }
}

#endif // HOST_DMA_H

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Dec 21, 2026
// -----------------------------------------------------------------------------
