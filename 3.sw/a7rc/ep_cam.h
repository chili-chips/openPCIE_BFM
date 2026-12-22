// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_cam.h: a camera as the endpoint's DMA source (EP_CAM_KICK, Cam() in
// host_dma.h). ep_dma.h includes it for the endpoint model, VUserMain2.cpp for
// the numbers and the stream's words.
//
// The sensor sends its lines at its own pace: a line's pixels at the pixel
// clock, then the horizontal blanking (HTS - width), and after the last line
// the vertical blanking (VTS - height lines). The source writes them to the
// host through a FIFO: posted writes of Max_Payload_Size, as credits allow.
// Its level shows how deep the endpoint's FIFO must be.
//
// Fill: with a target rate (A7RC_CAM_MBS) over the sensor's own, the source
// sends at that rate always. A slot without a pixel word gets a fill word.
// So the line keeps its timing and the link sees a steady load.
//
// The stream, 8-byte words, little-endian in host memory:
//   pixel word: [63:48] line, [47:32] word in the line, [31:16] frame, [15:0]
//     a check of the three
//   fill word:  [63:48] F11Fh, [47:32] line, [31:16] e: the frame's low bits,
//     [15:0] FS: 1 in the first fill word of a frame's blanking, else 0
// A line number is below 8000h, so a pixel word never starts with F11Fh.
//
// Profiles (A7RC_CAM, default cam_ov5647); each value overridable:
//   A7RC_CAM_W, _H: active pixels and lines; A7RC_CAM_HTS, _VTS: the
//   totals; A7RC_CAM_PCLK_KHZ; A7RC_CAM_MBS: target rate (0: no fill);
//   A7RC_CAM_START: the first line (default: 60 before the frame's end, so a
//   run crosses the vertical blanking); A7RC_CAM_LINES: lines to send;
//   A7RC_CAM_FIFO: the FIFO's bytes (0: as deep as needed, its peak shown).
//==========================================================================

#ifndef EP_CAM_H
#define EP_CAM_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define EP_CAM_KICK     0xe7
#define EP_CAM_BASE     0x30000000u             // the host's ring
#define EP_CAM_RING     0x00100000u             // ... of 1 MB
#define EP_CAM_DONE     (EP_CAM_BASE + EP_CAM_RING)   // the source's record, once stopped (below)
#define EP_CAM_MAGIC    0xca3e0001u
#define EP_CAM_FILL     0xf11fu
#define EP_CAM_Q        (1u << 17)              // the source model's FIFO at most: 1 MB of words

struct CamProfile
{
    const char *name;
    unsigned    w, h, hts, vts, pclk_khz, bpp;  // bpp: bytes a pixel
    double      mbs;                            // target rate, MB/s (0: no fill)
};

// cam_ov5647: 2592 x 1944 YUYV, HTS 2700, VTS 1974, 80 MHz: 15 fps, 151 MB/s
// of pixels, 160 MB/s within a line
static const CamProfile cam_profiles[] = {
    {"cam_ov5647", 2592, 1944, 2700, 1974, 80000, 2, 0},
};

static inline unsigned CamEnv(const char *env, const unsigned dflt)
{
    const char *e = getenv(env);
    return (e && *e) ? (unsigned)strtoul(e, NULL, 0) : dflt;
}

// The profile in use, with the environment's overrides. Null: unknown name.
static inline bool CamGet(CamProfile *p, unsigned *start, unsigned *lines, unsigned *fifo)
{
    const char *n = getenv("A7RC_CAM");
    n             = (n && *n) ? n : "cam_ov5647";
    bool found    = false;
    for (const CamProfile &c : cam_profiles)
    {
        if (!strcmp(c.name, n))
        {
            *p    = c;
            found = true;
        }
    }
    if (!found)
    {
        return false;
    }
    p->w        = CamEnv("A7RC_CAM_W", p->w);
    p->h        = CamEnv("A7RC_CAM_H", p->h);
    p->hts      = CamEnv("A7RC_CAM_HTS", p->hts);
    p->vts      = CamEnv("A7RC_CAM_VTS", p->vts);
    p->pclk_khz = CamEnv("A7RC_CAM_PCLK_KHZ", p->pclk_khz);
    const char *m = getenv("A7RC_CAM_MBS");
    p->mbs        = (m && *m) ? strtod(m, NULL) : p->mbs;
    p->hts        = p->hts < p->w ? p->w : p->hts;
    p->vts        = p->vts < p->h ? p->h : p->vts;
    *start        = CamEnv("A7RC_CAM_START", p->h > 60 ? p->h - 60 : 0) % p->vts;
    *lines        = CamEnv("A7RC_CAM_LINES", 120);
    *fifo         = CamEnv("A7RC_CAM_FIFO", 0);
    return p->pclk_khz && p->w && p->h;
}

static inline uint64_t CamPixWord(const unsigned frame, const unsigned line, const unsigned w)
{
    uint32_t chk = (line * 0x9e37u + w * 0x7f4bu + frame * 0x3c6du + 0x55u) & 0xffffu;
    return ((uint64_t)(line & 0x7fff) << 48) | ((uint64_t)(w & 0xffff) << 32) | ((frame & 0xffffu) << 16) | chk;
}

static inline uint64_t CamFillWord(const unsigned frame, const unsigned line, const bool fs)
{
    return ((uint64_t)EP_CAM_FILL << 48) | ((uint64_t)(line & 0xffff) << 32) | ((frame & 0xffffu) << 16) | (fs ? 1u : 0u);
}

// The source's record at EP_CAM_DONE, 8 DWs: magic, stream bytes (low,
// high), pixel words, fill words, the FIFO's peak bytes, bytes lost to a
// full FIFO, lines sent
#define EP_CAM_REC_DWS  8

#ifndef EP_DMA_CONSTANTS_ONLY

// EP_CAM_KICK: the camera, until EP_CAM_LINES lines are out or the RC takes
// the kick away. Call from the idle loop.
static void EpCam(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    auto kick = [&]() {
        return (pcie->readConfigSpace(0x3c) & 0xff) == EP_CAM_KICK && (pcie->readConfigSpace(0x04) & 4);
    };
    if (!kick())
    {
        return;
    }
    CamProfile p;
    unsigned   start, lines, fifo;
    if (!CamGet(&p, &start, &lines, &fifo))
    {
        VPrint("**** ERROR: EP cam: unknown profile A7RC_CAM\n");
        VWrite(PVH_FATAL, 0, 0, node);
        return;
    }
    const uint32_t rid  = GetCompleterId(node) & 0xfff8;
    const uint32_t mps  = 128u << ((EpDevCtl(pcie) >> 5) & 7);
    const unsigned wpl  = p.w * p.bpp / 8;      // pixel words a line
    const double   pclk = p.pclk_khz / 1e6;     // pixels a ns
    const double   line_ns = p.hts / pclk, act_ns = p.w / pclk;
    const double   fill_bpns = p.mbs / 1000.0;  // bytes a ns at the target rate (0: none)

    // The words made by time t (ns from the start): pixel words as the
    // sensor gives them; with fill, a word every slot of the target rate.
    // made: words into the FIFO so far; pix: pixel words of them.
    static uint64_t q[EP_CAM_Q];                // the FIFO, words: a ring
    uint64_t qh = 0, qt = 0;                    // words taken out, put in
    uint64_t made = 0, pix = 0, fills = 0, lost = 0, sent = 0, peak = 0;
    unsigned line = start, frame = 0, lw = 0;   // the next pixel word: line, word
    bool     fs_due = start >= p.h;
    uint64_t t0 = GetLinkTimeNs(node), base_line = 0;   // lines started since t0
    unsigned done_lines = 0;
    auto push = [&](const uint64_t w) {
        if ((fifo && (qt - qh) * 8 >= fifo) || qt - qh >= EP_CAM_Q)
        {
            lost += 8;
            return;
        }
        q[qt++ % EP_CAM_Q] = w;
    };
    auto make = [&](const double t) {
        // line by line up to t: its pixel words so far, then fill words up
        // to the target rate's slots so far
        while (done_lines < lines)
        {
            double ls = base_line * line_ns, le = ls + line_ns, tt = t < le ? t : le;
            if (tt < ls)
            {
                break;
            }
            unsigned avail = line < p.h ? (unsigned)((tt - ls) >= act_ns ? wpl : (tt - ls) / act_ns * wpl) : 0;
            uint64_t slots = fill_bpns > 0 ? (uint64_t)(tt * fill_bpns / 8) : 0;
            for (; lw < avail; lw++, pix++, made++)
            {
                push(CamPixWord(frame, line, lw));
            }
            for (; made < slots; fills++, made++)
            {
                push(CamFillWord(frame, line, fs_due));
                fs_due = false;
            }
            if (t < le)
            {
                break;
            }
            // the line is over
            base_line++;
            done_lines++;
            lw = 0;
            if (++line == p.vts)
            {
                line = 0;
                frame++;
            }
            fs_due = fs_due || line == p.h;      // the blanking of a frame begins
        }
    };
    VPrint("===> EP cam: %s, %ux%u, HTS %u, VTS %u, %.1f MHz: a line %.2f us, %.1f MB/s within it; %u lines from %u%s\n",
           p.name, p.w, p.h, p.hts, p.vts, p.pclk_khz / 1000.0, line_ns / 1000.0, wpl * 8 / act_ns * 1000.0, lines, start,
           fill_bpns > 0 ? ", filled" : "");
    PktData_t buf[4096];
    while (kick() && (done_lines < lines || qt > qh))
    {
        make((double)(GetLinkTimeNs(node) - t0));
        peak = (qt - qh) * 8 > peak ? (qt - qh) * 8 : peak;
        uint64_t have = qt - qh;
        uint64_t n    = have < mps / 8 ? have : mps / 8;
        bool     tail = done_lines >= lines;
        while (n > 8 && !TxCreditsFree(FC_POST, (int)(n * 8), node) && (n == mps / 8 || tail))
        {
            n = n > 16 ? 16 : 8;                 // credits for less: 128, then 64 bytes
            tail = true;                         // ... sent as it is
        }
        if (n == 0 || (n < mps / 8 && !tail) || !TxCreditsFree(FC_POST, (int)(n * 8), node))
        {
            idle(4, node);
            continue;
        }
        for (uint64_t i = 0; i < n; i++)
        {
            uint64_t w = q[(qh + i) % EP_CAM_Q];
            for (int b = 0; b < 8; b++)
            {
                buf[8 * i + b] = (PktData_t)((w >> (8 * b)) & 0xff);
            }
        }
        qh += n;
        pcie->memWrite(EP_CAM_BASE + (uint32_t)(sent % EP_CAM_RING), buf, (int)(n * 8), 0, rid, SEND);
        sent += n * 8;
    }
    uint32_t rec[EP_CAM_REC_DWS] = {EP_CAM_MAGIC, (uint32_t)sent, (uint32_t)(sent >> 32), (uint32_t)pix, (uint32_t)fills,
                                    (uint32_t)peak, (uint32_t)lost, done_lines};
    for (int i = 0; i < EP_CAM_REC_DWS; i++)
    {
        for (int b = 0; b < 4; b++)
        {
            buf[4 * i + b] = (PktData_t)((rec[i] >> (8 * b)) & 0xff);
        }
    }
    pcie->memWrite(EP_CAM_DONE, buf, 4 * EP_CAM_REC_DWS, 0, rid, SEND);
    VPrint("===> EP cam: %llu bytes (%llu pixel words, %llu fill), FIFO peak %llu bytes, %llu lost, %u lines\n",
           (unsigned long long)sent, (unsigned long long)pix, (unsigned long long)fills, (unsigned long long)peak,
           (unsigned long long)lost, done_lines);
    while (kick())
    {
        idle(10, node);
    }
}

#endif // EP_DMA_CONSTANTS_ONLY

#endif // EP_CAM_H

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Dec 21, 2026
// -----------------------------------------------------------------------------
