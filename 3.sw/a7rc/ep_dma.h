// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_dma.h: the endpoint's own requests, tested by Dma() and its sister
// stages in VUserMain2.cpp. The endpoint program VUserMain1.cpp includes it,
// here and in openCologne-PCIE (same file).
//
// The RC starts each test by writing a kick value to Interrupt Line. Nothing
// runs without Bus Master Enable (7.5.1.1).
//
// EP_DMA_KICK (Dma()): EP_DMA_N writes of EP_DMA_BYTES to the RC's memory,
// then a read of each, the data compared. A mismatch or a lost read stops the
// run. The RC holds its UpdateFCs meanwhile (HoldFc()), so the writes wait for
// credits (2.6.1).
//
// EP_CPL_KICK (CplRx()): EP_CPL_N reads of EP_CPL_BYTES. Read k goes to
// EP_CPL_BASE + k * 4 KB with tag k. The RC answers in 64-byte CplDs, with
// UR, with CA, poisoned, or not at all.
// The endpoint as Requester (2.3.2, 7.5.1.2):
//   - UR sets Received Master Abort; CA sets Received Target Abort.
//   - A poisoned CplD sets Detected Parity Error, and Master Data Parity
//     Error with Parity Error Response.
//   - Poisoned and Unexpected Completions are Non-Fatal. They are logged only
//     without Role-Based Error Reporting (Advisory with it, 6.2.3.2.4).
//   - A Completion Timeout (EP_CPL_TO_NS, 2.8) is always Non-Fatal. The
//     request is not sent again (6.2.3.2.4.4). Completion Timeout Disable
//     (Device Control 2) stops it.
// Good data goes back to EP_CPL_ECHO + k * 4 KB; a failed read's never.
//
// EP_CTO_KICK (CplTimeout()): one read of EP_CPL_BYTES at EP_CTO_BASE, tag
// EP_CTO_TAG. The RC never answers it, to test the Completion Timeout alone.
//
// EP_PASS_KICK (CplPass()): EP_PASS_N writes of EP_PASS_BYTES to
// EP_PASS_BASE, EP_PASS_GAP symbol times apart. Each is counted in BAR0 at
// EP_PASS_COUNT once queued. A read of the count is answered behind the writes
// queued before it (2.4.1, D2a: a Completion must not pass a posted request).
// So the blocks it counts are in the RC's memory when its Completion arrives.
//
// EP_MRRS_KICK (Mrrs()), again on each new kick: EP_MRRS_BYTES read from
// EP_MRRS_BASE in reads of Max_Read_Request_Size (Device Control, 7.8.4).
// They go back to EP_MRRS_ECHO in writes of Max_Payload_Size.
//
// EP_STREAM_KICK (CfgDma()): a stream both ways while the kick stays. Block k
// goes to slot k % EP_STREAM_SLOTS at EP_STREAM_BASE, then is read back and
// compared. Up to EP_STREAM_SLOTS reads are outstanding. The RC sends config
// reads meanwhile. A wrong byte or a lost read stops the run.
//
// EP_C2H_KICK (CfgDma(), CFG_DMA_C2H=1): posted writes only, back to back,
// no pause while the kick stays. Block k goes to slot k % EP_STREAM_SLOTS at
// EP_C2H_BASE. The RC's config reads must not wait for the stream (TL.CPL-WAIT).
//
// EP_H2C_KICK (BarDma()): reads only, back to back, while the kick stays.
// EP_STREAM_SLOTS reads outstanding; slot s at EP_H2C_BASE holds block s,
// which the RC wrote there first, and each read is compared. Meanwhile the
// endpoint frees posted credits slowly, a header every EP_H2C_FC_RATE symbol
// times, as firmware that drains BAR0 writes one by one.
//
// EP_PC_KICK (OrderPc()): producer and consumer, while the kick stays. Block k
// goes to the RC's memory in writes of Max_Payload_Size at most. Its flag
// follows, a posted write of k + 1 to EP_PC_FLAG. Then the block is counted:
// BAR0 + EP_PC_COUNT and config DW EP_PC_CFG read k + 1. Lengths and gaps
// come from the seed (EpPcBytes(), EpPcGap()). The count runs on over kicks.
//
// EP_NP_KICK (NpPass(), BmeDma(), ReqD3()): writes and reads while the kick
// stays. Block k goes to slot k % EP_NP_RING at EP_NP_BASE, then is read back
// and compared. A read goes only once the RC's non-posted credits let it
// (TxCreditsFree()). Until then it is parked, and the writes go on past it
// (2.4.1, Table 2-34 A3, A4). Up to EP_STREAM_SLOTS reads are outstanding.
// Bus Master Enable 0 or D3hot ends it at once: the parked reads are dropped,
// never sent (7.5.1.1, 5.3.1.4.1). A write already waiting for credits still
// goes, ahead of the Configuration Write's Completion (D2a, SetTxPostOrder(),
// on in EpDma() for every kick).
// Drops are counted in BAR0 at EP_BME_DROPS, big-endian: [15:8] these MRd,
// [7:0] MemWr (ep_msi.h's Writer), each stopping at 255. A write of 0 clears
// it, as the RC does (DMA.BME-DROPS).
//
// EP_LEGAL_KICK (Legal()): legal corners, once per kick. The endpoint holds
// its UpdateFCs EP_LEGAL_HOLD_NS. After the next Recovery it sends two SKP
// Ordered Sets back to back at L0 entry. Not in L0 later: one more than the
// schedule there is over the rate (4.2.7.1), with its interval near 1180.
//
// Device Status Transactions Pending (7.8.5) is set while any read is
// outstanding. It clears once all completed or timed out (EpTxn()).
//==========================================================================

#ifndef EP_DMA_H
#define EP_DMA_H

#define EP_DMA_KICK   0xd5
#define EP_DMA_BASE   0x00100000u
#define EP_DMA_N      48
#define EP_DMA_BYTES  64

#define EP_CPL_KICK   0xc5
#define EP_CPL_BASE   0x00200000u
#define EP_CPL_ECHO   0x00300000u
#define EP_CPL_N      5                         // good in 64-byte CplDs, UR, CA, poisoned, none
#define EP_CPL_BYTES  128
#define EP_CPL_TO_NS  100000                    // its Completion Timeout: 100 us (50 us to 50 ms, 2.8)

#define EP_CTO_KICK   0xc7
#define EP_CTO_BASE   0x00400000u
#define EP_CTO_TAG    5

#define EP_PASS_KICK  0xd7
#define EP_PASS_BASE  0x00500000u
#define EP_PASS_N     32
#define EP_PASS_BYTES 64
#define EP_PASS_COUNT 0x0f70u                   // BAR0 offset: the blocks written so far, big-endian
#define EP_PASS_GAP   100

#define EP_MRRS_KICK  0xd9
#define EP_MRRS_BASE  0x00600000u
#define EP_MRRS_ECHO  0x00700000u
#define EP_MRRS_BYTES 1024
#define EP_MRRS_TAG0  8                         // tags 8 to 15

#define EP_STREAM_KICK  0xdb
#define EP_STREAM_BASE  0x00800000u
#define EP_STREAM_BYTES 128                     // Max_Payload_Size and Max_Read_Request_Size at least
#define EP_STREAM_SLOTS 8
#define EP_STREAM_TAG0  16                      // tags 16 to 23

#define EP_C2H_KICK     0xdd
#define EP_C2H_BASE     0x00900000u

#define EP_H2C_KICK     0xe1
#define EP_H2C_BASE     0x00a00000u
#define EP_H2C_FC_RATE  2000                    // Gen1 symbol times: a posted header every 8 us, within FC.RETURN-10US

#define EP_NP_KICK      0xe3
#define EP_NP_BASE      0x00b00000u
#define EP_NP_RING      64                      // slots of EP_STREAM_BYTES
#define EP_BME_DROPS    0x0f78u                 // BAR0 offset: requests dropped at Bus Master Enable 0

#define EP_TXN_PENDING 0x00200000u              // Device Status Transactions Pending (the PCIe Capability + 8)

#define EP_LEGAL_KICK   0xe5                    // Legal(): the checker's self-test, legal corners only
#define EP_LEGAL_HOLD_NS 30000                  // UpdateFCs held: 2.6.1.2's 30 us, before its +50%

#define EP_PC_KICK      0xdf
#define EP_PC_BASE      0x10000000u             // the blocks, a ring of EP_PC_RING bytes
#define EP_PC_RING      0x01000000u
#define EP_PC_FLAG      0x0ff00000u             // the flag: blocks written, little-endian
#define EP_PC_COUNT     0x0f74u                 // BAR0 offset: blocks counted, big-endian
#define EP_PC_CFG       0xfcu                   // config DW: the same count, read-only
#define EP_PC_MAX       2048                    // a block's bytes, at most

// Byte i of stream block k: the tester checks EP_C2H_KICK's last blocks with it
static inline unsigned EpStreamByte(const unsigned k, const unsigned i)
{
    return (k * 41 + (k >> 8) + i * 7 + 3) & 0xff;
}

// EP_PC_KICK's block k: its bytes, its byte i (never 0, so unwritten memory
// shows), the symbol times after it, its offset in the ring after block k - 1
static inline uint32_t EpPcHash(const uint32_t seed, const uint32_t k)
{
    uint32_t h = (k + 1) * 2654435761u ^ (seed + 1) * 40503u;
    return h ^ (h >> 15);
}

static inline uint32_t EpPcBytes(const uint32_t seed, const uint32_t k)
{
    uint32_t h = EpPcHash(seed, k);
    return (h & 3) ? 4 * (16 + (h >> 8) % (EP_PC_MAX / 4 - 15)) : 4 * (1 + (h >> 8) % 16);   // a quarter short
}

static inline unsigned EpPcByte(const uint32_t k, const uint32_t i)
{
    return ((k * 73 + (k >> 8) * 5 + i * 11 + 0x35) & 0xff) | 1;
}

static inline uint32_t EpPcGap(const uint32_t seed, const uint32_t k)
{
    uint32_t h = EpPcHash(seed, k) >> 4;
    return (h % 4) ? 0 : (h >> 4) % 400;        // back to back, or a pause in one of four
}

static inline uint32_t EpPcOff(const uint32_t off, const uint32_t bytes)
{
    return (off + bytes > EP_PC_RING) ? 0 : off;
}

#ifndef EP_DMA_CONSTANTS_ONLY                  // the tester takes the numbers only

#ifndef EP_ERR_USER
#define EP_ERR_USER
static uint32_t ep_err_user[ERR_EV_NUM];       // errors the user code logs, for EpErrMsg() (ep_err_msg.h)
#endif

#ifndef EP_AER_USER
#define EP_AER_USER
static uint32_t ep_aer_user[2][32];            // ... by AER status bit ([1]: Uncorrectable), for EpAer() (ep_aer.h)
#endif

static PktData_t ep_dma_buf[EP_DMA_N][EP_DMA_BYTES];
static int       ep_dma_blk[32], ep_dma_left[32];   // per tag: the block, bytes still to come
static int       ep_dma_errors = 0, ep_dma_lost = 0;
static bool      ep_dma_done   = false;

// EP_CPL_KICK reads. Per read: outstanding, bytes still to come, start time,
// data, and good data to write back. Then the Status bits and Non-Fatal
// errors still to log.
static bool      ep_cpl_on   = false;          // the test runs: its kick on, or its reads out
static bool      ep_cpl_done = false;          // ... it ran once
static bool      ep_cpl_out[EP_CPL_N], ep_cpl_echo[EP_CPL_N];
static int       ep_cpl_left[EP_CPL_N];
static uint64_t  ep_cpl_t0[EP_CPL_N];
static PktData_t ep_cpl_buf[EP_CPL_N][EP_CPL_BYTES];
static uint32_t  ep_cpl_status = 0;
static bool      ep_cpl_mdpe   = false;
static unsigned  ep_cpl_nf     = 0;
static unsigned  ep_cpl_to     = 0;             // Completion Timeouts: Non-Fatal, with or without RBER

// The EP_CTO_KICK read: started, outstanding, and its start time
static bool      ep_cto_on  = false, ep_cto_out = false;
static uint64_t  ep_cto_t0  = 0;

// EP_PASS_KICK runs once.
// EP_MRRS_KICK is armed again once the RC writes another value. Per read
// under way: offset and length. Then bytes still to come, and the data.
static bool      ep_pass_done  = false;
static bool      ep_mrrs_armed = true, ep_mrrs_on = false;
static uint32_t  ep_mrrs_off[8], ep_mrrs_len[8];
static int       ep_mrrs_left  = 0;
static PktData_t ep_mrrs_buf[EP_MRRS_BYTES];

// EP_STREAM_KICK: on, and per slot the block in it and bytes still to come
static bool      ep_stream_on = false;
static unsigned  ep_stream_blk[EP_STREAM_SLOTS];
static int       ep_stream_left[EP_STREAM_SLOTS];
static unsigned  ep_stream_errors = 0;
static bool      ep_c2h_on        = false;   // EP_C2H_KICK

// The last time a kick was on (EpDma()): a Completion long after it is
// Unexpected (EpDmaCpl())
static uint64_t  ep_kick_ns   = 0;
static int       ep_kick_node = -1;
#define EP_UNEXP_NS     200000ull               // past the Completion Timeout (EP_CPL_TO_NS)

// The PCI Express Capability's Device Control (+ 8)
static uint32_t EpDevCtl(pcieModelClass *pcie)
{
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x10)
        {
            return pcie->readConfigSpace(ptr + 8) & 0xffff;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0x2000;
}

// Transactions Pending (7.8.5), set while a read is outstanding. A Completion
// Timeout ends a read (2.8). Called from the idle loop and the waits.
static void EpTxn(pcieModelClass *pcie)
{
    bool pend = ep_cto_out || (ep_mrrs_on && ep_mrrs_left > 0);
    for (int t = 0; t < EP_CPL_N; t++)
    {
        pend |= ep_cpl_on && ep_cpl_out[t];
    }
    for (int t = 0; t < 32; t++)
    {
        pend |= ep_dma_left[t] > 0;
    }
    for (int s = 0; s < EP_STREAM_SLOTS; s++)
    {
        pend |= ep_stream_left[s] > 0;
    }
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x10)
        {
            uint32_t ds = pcie->readConfigSpace(ptr + 8);
            pcie->writeConfigSpace(ptr + 8, (ds & ~0x00200000u) | (pend ? EP_TXN_PENDING : 0));
            return;
        }
        ptr = (cap >> 8) & 0xfc;
    }
}

// A Completion to an EP_MRRS_KICK read: stores its data; true when taken
static bool EpMrrsIn(const pPkt_t pkt)
{
    int tag = GET_CPL_TAG(pkt->data) & 0xff;
    if (!ep_mrrs_on || tag < EP_MRRS_TAG0 || tag >= EP_MRRS_TAG0 + 8)
    {
        return false;
    }
    if ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) != TL_CPLD || GET_CPL_STATUS(pkt->data) != CPL_SUCCESS)
    {
        return true;                            // a failed read: its bytes never come
    }
    uint32_t off = ep_mrrs_off[tag - EP_MRRS_TAG0] + ep_mrrs_len[tag - EP_MRRS_TAG0] - GET_CPL_BYTECOUNT(pkt->data);
    for (int i = 0; i < pkt->ByteCount && off + i < EP_MRRS_BYTES; i++)
    {
        ep_mrrs_buf[off + i] = GET_TLP_PAYLOAD_PTR(pkt->data)[i];
    }
    ep_mrrs_left -= pkt->ByteCount;
    return true;
}

// Completion Timeout Disable (Device Control 2 bit 4, the PCIe Capability + 28h)
static bool EpCtoDisabled(pcieModelClass *pcie)
{
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x10)
        {
            return (pcie->readConfigSpace(ptr + 0x28) >> 4) & 1;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return false;
}

static bool EpCplIn(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (type != TL_CPL && type != TL_CPLD)
    {
        return false;
    }
    int tag = GET_CPL_TAG(pkt->data) & 0xff;
    if (tag >= EP_CPL_N || !ep_cpl_out[tag])
    {
        ep_cpl_nf++;                            // an Unexpected Completion (2.3.2): dropped
        ep_aer_user[1][AER_UNC_UNEXP_CPL]++;
        return true;
    }
    int st = GET_CPL_STATUS(pkt->data);
    if (st == CPL_UNSUPPORTED)
    {
        ep_cpl_status |= 0x20000000u;           // Received Master Abort
    }
    else if (st == CPL_ABORT)
    {
        ep_cpl_status |= 0x10000000u;           // Received Target Abort
    }
    else if (type == TL_CPLD && (pkt->data[TLP_TYPE_BYTE_OFFSET + 2] & 0x40))
    {
        ep_cpl_status |= 0x80000000u;           // Detected Parity Error; the data not used
        ep_cpl_mdpe    = true;
        ep_cpl_nf++;
        ep_aer_user[1][AER_UNC_POISON]++;
    }
    else if (type == TL_CPLD)
    {
        int off = EP_CPL_BYTES - (int)GET_CPL_BYTECOUNT(pkt->data);
        for (int i = 0; i < pkt->ByteCount && off >= 0 && off + i < EP_CPL_BYTES; i++)
        {
            ep_cpl_buf[tag][off + i] = GET_TLP_PAYLOAD_PTR(pkt->data)[i];
        }
        ep_cpl_left[tag] -= pkt->ByteCount;
        if (ep_cpl_left[tag] > 0)
        {
            return true;                        // more CplDs to come
        }
        ep_cpl_echo[tag] = true;
    }
    ep_cpl_out[tag] = false;
    return true;
}

// From the idle loop (EpDma()). Starts the reads on a kick. Then handles
// timeouts, write-backs, the Status bits and Device Status.
static void EpCplPoll(pcieModelClass *pcie, const int node)
{
    uint32_t rid = GetCompleterId(node) & 0xfff8;
    bool     cto = !EpCtoDisabled(pcie);       // the Completion Timeout runs
    if (!ep_cto_on && (pcie->readConfigSpace(0x3c) & 0xff) == EP_CTO_KICK && (pcie->readConfigSpace(0x04) & 4))
    {
        ep_cto_on  = true;                      // EP_CTO_KICK: one read, never answered
        ep_cto_out = true;
        ep_cto_t0  = GetLinkTimeNs(node);
        pcie->memRead(EP_CTO_BASE, EP_CPL_BYTES, EP_CTO_TAG, rid, SEND);
        EpTxn(pcie);
    }
    if (ep_cto_out && cto && GetLinkTimeNs(node) - ep_cto_t0 > EP_CPL_TO_NS)
    {
        ep_cto_out = false;                     // Completion Timeout (2.8)
        ep_cpl_to++;
        ep_aer_user[1][AER_UNC_CTO]++;
    }
    if (!ep_cpl_on)
    {
        if ((pcie->readConfigSpace(0x3c) & 0xff) == EP_CPL_KICK && (pcie->readConfigSpace(0x04) & 4))
        {
            ep_cpl_on = true;
            for (int t = 0; t < EP_CPL_N; t++)
            {
                ep_cpl_out[t]  = true;
                ep_cpl_left[t] = EP_CPL_BYTES;
                ep_cpl_t0[t]   = GetLinkTimeNs(node);
                pcie->memRead(EP_CPL_BASE + t * 0x1000u, EP_CPL_BYTES, t, rid, SEND);
            }
            EpTxn(pcie);
            return;
        }
    }
    for (int t = 0; ep_cpl_on && t < EP_CPL_N; t++)
    {
        if (ep_cpl_out[t] && cto && GetLinkTimeNs(node) - ep_cpl_t0[t] > EP_CPL_TO_NS)
        {
            ep_cpl_out[t] = false;              // Completion Timeout (2.8)
            ep_cpl_to++;
            ep_aer_user[1][AER_UNC_CTO]++;
        }
        if (ep_cpl_echo[t])
        {
            ep_cpl_echo[t] = false;
            pcie->memWrite(EP_CPL_ECHO + t * 0x1000u, ep_cpl_buf[t], EP_CPL_BYTES, 0, rid, SEND);
        }
    }
    if (ep_cpl_status)
    {
        uint32_t cmd = pcie->readConfigSpace(0x04);
        pcie->writeConfigSpace(0x04, cmd | ep_cpl_status | ((ep_cpl_mdpe && (cmd & 0x40)) ? 0x01000000u : 0));
        ep_cpl_status = 0;
        ep_cpl_mdpe   = false;
    }
    if (ep_cpl_nf || ep_cpl_to)
    {
        for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
        {
            uint32_t cap = pcie->readConfigSpace(ptr);
            if ((cap & 0xff) == 0x10)
            {
                // Without Role-Based Error Reporting, all are Non-Fatal. With
                // it, only the Completion Timeouts (not sent again, 6.2.3.2.4.4).
                unsigned nf = ep_cpl_to + (((pcie->readConfigSpace(ptr + 4) >> 15) & 1) ? 0 : ep_cpl_nf);
                if (nf)
                {
                    pcie->writeConfigSpace(ptr + 8, pcie->readConfigSpace(ptr + 8) | 0x00020000);
                    ep_err_user[ERR_EV_NF] += nf;
                }
                break;
            }
            ptr = (cap >> 8) & 0xfc;
        }
        ep_cpl_nf = ep_cpl_to = 0;
    }
    // The test ends once the RC takes the kick away and no read is out. A new
    // kick starts it again
    if (ep_cpl_on && (pcie->readConfigSpace(0x3c) & 0xff) != EP_CPL_KICK)
    {
        bool busy = false;
        for (int t = 0; t < EP_CPL_N; t++)
        {
            busy |= ep_cpl_out[t] || ep_cpl_echo[t];
        }
        ep_cpl_on    = busy;
        ep_cpl_done |= !busy;
    }
}

// A Completion to an EP_STREAM_KICK read: its data compared; true when taken
static bool EpStreamIn(const pPkt_t pkt)
{
    int slot = (GET_CPL_TAG(pkt->data) & 0xff) - EP_STREAM_TAG0;
    if (!ep_stream_on || slot < 0 || slot >= EP_STREAM_SLOTS || ep_stream_left[slot] <= 0)
    {
        return false;
    }
    if ((GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) != TL_CPLD || GET_CPL_STATUS(pkt->data) != CPL_SUCCESS)
    {
        ep_stream_errors++;                     // a failed read: its bytes never come
        ep_stream_left[slot] = 0;
        return true;
    }
    int off = EP_STREAM_BYTES - (int)GET_CPL_BYTECOUNT(pkt->data);
    for (int i = 0; i < pkt->ByteCount; i++)
    {
        if (off < 0 || off + i >= EP_STREAM_BYTES ||
            (GET_TLP_PAYLOAD_PTR(pkt->data)[i] & 0xff) != EpStreamByte(ep_stream_blk[slot], off + i))
        {
            ep_stream_errors++;
        }
    }
    ep_stream_left[slot] -= pkt->ByteCount;
    return true;
}

// A Completion to one of the endpoint's reads, from VUserInput_1. Passes it to
// EpStreamIn(), EpMrrsIn() or EpCplIn(), else compares DMA data. True when taken.
static bool EpDmaCpl(const pPkt_t pkt)
{
    if (pkt->seq != DLLP_SEQ_ID && EpStreamIn(pkt))
    {
        return true;
    }
    if (pkt->seq != DLLP_SEQ_ID && EpMrrsIn(pkt))
    {
        return true;
    }
    if (pkt->seq != DLLP_SEQ_ID && ep_cpl_on)
    {
        return EpCplIn(pkt);
    }
    // No read of ours out for it: Unexpected (2.3.2) once EP_UNEXP_NS passed
    // since the last kick, and at once after the EP_CPL_KICK test
    const bool unexp = ep_cpl_done || (ep_kick_node >= 0 && GetLinkTimeNs(ep_kick_node) > ep_kick_ns + EP_UNEXP_NS);
    int        ctype = pkt->seq == DLLP_SEQ_ID ? -1 : GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (ctype == TL_CPL && unexp && ep_dma_left[GET_CPL_TAG(pkt->data) & 0x1f] <= 0)
    {
        ep_cpl_nf++;                            // Unexpected: no read of ours out (2.3.2), dropped
        ep_aer_user[1][AER_UNC_UNEXP_CPL]++;
        return true;
    }
    if (pkt->seq == DLLP_SEQ_ID || (GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK) != TL_CPLD)
    {
        return false;
    }
    int tag = GET_CPL_TAG(pkt->data) & 0x1f;
    if (ep_dma_left[tag] <= 0)
    {
        if (unexp)
        {
            ep_cpl_nf++;                        // Unexpected, as above
            ep_aer_user[1][AER_UNC_UNEXP_CPL]++;
            return true;
        }
        return false;
    }
    int off = EP_DMA_BYTES - (int)GET_CPL_BYTECOUNT(pkt->data);
    if (off < 0)                        // a Byte Count above the block
    {
        ep_dma_errors++;
        return true;
    }
    for (int i = 0; i < pkt->ByteCount && off + i < EP_DMA_BYTES; i++)
    {
        if ((GET_TLP_PAYLOAD_PTR(pkt->data)[i] & 0xff) != ep_dma_buf[ep_dma_blk[tag]][off + i])
        {
            ep_dma_errors++;
        }
    }
    ep_dma_left[tag] -= pkt->ByteCount;
    return true;
}

// Waits 'ticks' symbol times, following the link (the program's own idle)
typedef void (*ep_idle_t)(const int ticks, const int node);

// EP_PASS_KICK: the writes, each counted once queued. Call from the idle loop.
static void EpPass(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    if (ep_pass_done || (pcie->readConfigSpace(0x3c) & 0xff) != EP_PASS_KICK || !(pcie->readConfigSpace(0x04) & 4))
    {
        return;
    }
    ep_pass_done = true;
    uint32_t  rid  = GetCompleterId(node) & 0xfff8;
    uint32_t  bar0 = pcie->readConfigSpace(0x10) & ~0xfu;
    PktData_t buf[EP_PASS_BYTES];
    for (unsigned b = 0; b < EP_PASS_N; b++)
    {
        for (unsigned i = 0; i < EP_PASS_BYTES; i++)
        {
            buf[i] = (PktData_t)((b * 29 + i * 13 + 7) & 0xff);
        }
        pcie->memWrite(EP_PASS_BASE + b * EP_PASS_BYTES, buf, EP_PASS_BYTES, 0, rid, SEND);
        pcie->writeRamWord(bar0 + EP_PASS_COUNT, b + 1);   // counted once queued: a Completion goes behind it
        idle(EP_PASS_GAP, node);
    }
}

// EP_MRRS_KICK: reads of at most Max_Read_Request_Size each, then the data
// written back in writes of Max_Payload_Size. Call from the idle loop.
static void EpMrrs(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    bool kick = (pcie->readConfigSpace(0x3c) & 0xff) == EP_MRRS_KICK && (pcie->readConfigSpace(0x04) & 4);
    if (!kick)
    {
        ep_mrrs_armed = true;
        return;
    }
    if (!ep_mrrs_armed)
    {
        return;
    }
    ep_mrrs_armed = false;
    uint32_t dc   = EpDevCtl(pcie);
    uint32_t mrrs = 128u << (((dc >> 12) & 7) > 5 ? 5 : ((dc >> 12) & 7));
    uint32_t mps  = 128u << (((dc >> 5) & 7) > 5 ? 5 : ((dc >> 5) & 7));
    uint32_t rid  = GetCompleterId(node) & 0xfff8;
    ep_mrrs_on    = true;
    ep_mrrs_left  = EP_MRRS_BYTES;
    for (uint32_t off = 0, k = 0; off < EP_MRRS_BYTES; off += mrrs, k++)
    {
        uint32_t len = (EP_MRRS_BYTES - off < mrrs) ? EP_MRRS_BYTES - off : mrrs;
        int      tag = EP_MRRS_TAG0 + (k & 7);
        for (int n = 0; k >= 8 && n < 20000 && ep_mrrs_left > (int)(EP_MRRS_BYTES - (k - 8) * mrrs - mrrs); n++)
        {
            EpTxn(pcie);
            idle(10, node);                     // its tag again once the read 8 before it is in
        }
        ep_mrrs_off[k & 7] = off;
        ep_mrrs_len[k & 7] = len;
        pcie->memRead(EP_MRRS_BASE + off, len, tag, rid, SEND);
        EpTxn(pcie);
    }
    for (int n = 0; ep_mrrs_left > 0 && n < 20000; n++)
    {
        EpTxn(pcie);
        idle(10, node);
    }
    ep_mrrs_on = false;
    EpTxn(pcie);
    for (uint32_t off = 0; ep_mrrs_left <= 0 && off < EP_MRRS_BYTES; off += mps)
    {
        uint32_t len = (EP_MRRS_BYTES - off < mps) ? EP_MRRS_BYTES - off : mps;
        pcie->memWrite(EP_MRRS_ECHO + off, ep_mrrs_buf + off, len, 0, rid, SEND);
    }
}

// EP_STREAM_KICK: writes and reads back to back until the RC takes the kick
// away. Then the last reads drained. Call from the idle loop.
static void EpStream(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    auto kick = [&]() {
        return (pcie->readConfigSpace(0x3c) & 0xff) == EP_STREAM_KICK && (pcie->readConfigSpace(0x04) & 4);
    };
    if (!kick())
    {
        return;
    }
    uint32_t  rid  = GetCompleterId(node) & 0xfff8;
    unsigned  k    = 0, lost = 0;
    PktData_t buf[EP_STREAM_BYTES];
    ep_stream_on     = true;
    ep_stream_errors = 0;
    for (; kick(); k++)
    {
        int slot = k % EP_STREAM_SLOTS;
        for (int n = 0; ep_stream_left[slot] > 0 && n < 20000; n++)
        {
            EpTxn(pcie);
            idle(10, node);                     // its slot again once its last read is in
        }
        lost += ep_stream_left[slot] > 0;
        for (unsigned i = 0; i < EP_STREAM_BYTES; i++)
        {
            buf[i] = EpStreamByte(k, i);
        }
        uint32_t a = EP_STREAM_BASE + slot * EP_STREAM_BYTES;
        pcie->memWrite(a, buf, EP_STREAM_BYTES, 0, rid, SEND);
        ep_stream_blk[slot]  = k;
        ep_stream_left[slot] = EP_STREAM_BYTES;
        pcie->memRead(a, EP_STREAM_BYTES, EP_STREAM_TAG0 + slot, rid, SEND);
        EpTxn(pcie);
    }
    for (int s = 0; s < EP_STREAM_SLOTS; s++)
    {
        for (int n = 0; ep_stream_left[s] > 0 && n < 20000; n++)
        {
            EpTxn(pcie);
            idle(10, node);
        }
        lost += ep_stream_left[s] > 0;
        ep_stream_left[s] = 0;
    }
    ep_stream_on = false;
    EpTxn(pcie);
    VPrint("===> EP stream: %u writes and reads of %d bytes: %u byte(s) wrong, %u read(s) lost\n", k, EP_STREAM_BYTES,
           ep_stream_errors, lost);
    if (ep_stream_errors || lost)
    {
        VPrint("**** ERROR: EP stream failed\n");
        VWrite(PVH_FATAL, 0, 0, node);
    }
}

// EP_C2H_KICK: posted writes back to back until the RC takes the kick away.
// Call from the idle loop.
static void EpC2h(pcieModelClass *pcie, const int node)
{
    auto kick = [&]() {
        return (pcie->readConfigSpace(0x3c) & 0xff) == EP_C2H_KICK && (pcie->readConfigSpace(0x04) & 4);
    };
    if (!kick())
    {
        return;
    }
    uint32_t  rid = GetCompleterId(node) & 0xfff8;
    unsigned  k   = 0;
    PktData_t buf[EP_STREAM_BYTES];
    ep_c2h_on = true;
    for (; kick(); k++)
    {
        for (unsigned i = 0; i < EP_STREAM_BYTES; i++)
        {
            buf[i] = EpStreamByte(k, i);
        }
        pcie->memWrite(EP_C2H_BASE + (k % EP_STREAM_SLOTS) * EP_STREAM_BYTES, buf, EP_STREAM_BYTES, 0, rid, SEND);
    }
    ep_c2h_on = false;
    VPrint("===> EP c2h: %u writes of %d bytes, back to back\n", k, EP_STREAM_BYTES);
}

// EP_H2C_KICK: reads back to back until the RC takes the kick away, posted
// credits freed slowly meanwhile: a header in the same time at either rate,
// with a 128-byte write's 8 data credits. Then the last reads drained. Call
// from the idle loop.
static void EpH2c(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    auto kick = [&]() {
        return (pcie->readConfigSpace(0x3c) & 0xff) == EP_H2C_KICK && (pcie->readConfigSpace(0x04) & 4);
    };
    if (!kick())
    {
        return;
    }
    uint32_t  rid  = GetCompleterId(node) & 0xfff8;
    unsigned  k    = 0, lost = 0;
    // A7RC_EP_FC_NS (make EP_FC_NS=): a header that many ns apart, as slower firmware
    const char *fc_ns = getenv("A7RC_EP_FC_NS");
    const int   per   = (fc_ns && atoi(fc_ns) > 0) ? atoi(fc_ns) / 4 : EP_H2C_FC_RATE;   // Gen1 symbol times
    const int   rate  = per * ((GetLinkSpeed(node) == 2) ? 2 : 1);                         // symbol times
    pcie->configurePcie(CONFIG_FC_HDR_RATE, rate);
    pcie->configurePcie(CONFIG_FC_DATA_RATE, rate / 8);
    ep_stream_on     = true;
    ep_stream_errors = 0;
    for (; kick(); k++)
    {
        int slot = k % EP_STREAM_SLOTS;
        for (int n = 0; ep_stream_left[slot] > 0 && n < 20000; n++)
        {
            EpTxn(pcie);
            idle(10, node);
        }
        lost += ep_stream_left[slot] > 0;
        ep_stream_blk[slot]  = slot;            // slot s holds block s
        ep_stream_left[slot] = EP_STREAM_BYTES;
        pcie->memRead(EP_H2C_BASE + slot * EP_STREAM_BYTES, EP_STREAM_BYTES, EP_STREAM_TAG0 + slot, rid, SEND);
        EpTxn(pcie);
    }
    for (int s = 0; s < EP_STREAM_SLOTS; s++)
    {
        for (int n = 0; ep_stream_left[s] > 0 && n < 20000; n++)
        {
            EpTxn(pcie);
            idle(10, node);
        }
        lost += ep_stream_left[s] > 0;
        ep_stream_left[s] = 0;
    }
    ep_stream_on = false;
    pcie->configurePcie(CONFIG_FC_HDR_RATE, DEFAULT_HFC_CONSUMPTION_RATE);
    pcie->configurePcie(CONFIG_FC_DATA_RATE, DEFAULT_DFC_CONSUMPTION_RATE);
    EpTxn(pcie);
    VPrint("===> EP h2c: %u reads of %d bytes: %u byte(s) wrong, %u read(s) lost\n", k, EP_STREAM_BYTES, ep_stream_errors,
           lost);
    if (ep_stream_errors || lost)
    {
        VPrint("**** ERROR: EP h2c failed\n");
        VWrite(PVH_FATAL, 0, 0, node);
    }
}

// EP_PC_KICK: block, flag, count, until the RC takes the kick away. The count
// moves once the flag is queued, so a read of it goes behind both. Its block
// and offset carry on from the last kick. Call from the idle loop.
static unsigned ep_pc_k   = 0;
static uint32_t ep_pc_off = 0;

static void EpPc(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    auto kick = [&]() {
        return (pcie->readConfigSpace(0x3c) & 0xff) == EP_PC_KICK && (pcie->readConfigSpace(0x04) & 4);
    };
    if (!kick())
    {
        return;
    }
    const char    *seed_env = getenv("A7RC_SEED");
    const uint32_t seed     = seed_env ? strtoul(seed_env, NULL, 10) : 1;
    const uint32_t rid      = GetCompleterId(node) & 0xfff8;
    const uint32_t bar0     = pcie->readConfigSpace(0x10) & ~0xfu;
    const unsigned k0       = ep_pc_k;
    PktData_t      buf[EP_PC_MAX];
    pcie->writeConfigSpaceMask(EP_PC_CFG, 0xffffffff);
    for (; kick(); ep_pc_k++)
    {
        uint32_t dc    = EpDevCtl(pcie);
        uint32_t mps   = 128u << (((dc >> 5) & 7) > 5 ? 5 : ((dc >> 5) & 7));
        uint32_t bytes = EpPcBytes(seed, ep_pc_k);
        uint32_t off   = EpPcOff(ep_pc_off, bytes);
        for (uint32_t i = 0; i < bytes; i++)
        {
            buf[i] = (PktData_t)EpPcByte(ep_pc_k, i);
        }
        for (uint32_t o = 0; o < bytes;)
        {
            uint32_t a = EP_PC_BASE + off + o;
            uint32_t n = bytes - o;
            n          = (n > mps) ? mps : n;
            n          = (n > 0x1000 - (a & 0xfff)) ? 0x1000 - (a & 0xfff) : n;   // no 4 KB boundary crossed
            pcie->memWrite(a, buf + o, n, 0, rid, SEND);
            o += n;
        }
        uint32_t  c       = ep_pc_k + 1;
        PktData_t flag[4] = {(PktData_t)(c & 0xff), (PktData_t)((c >> 8) & 0xff), (PktData_t)((c >> 16) & 0xff),
                             (PktData_t)(c >> 24)};
        pcie->memWrite(EP_PC_FLAG, flag, 4, 0, rid, SEND);
        pcie->writeRamWord(bar0 + EP_PC_COUNT, c);   // counted once queued: a Completion goes behind it
        pcie->writeConfigSpace(EP_PC_CFG, c);
        ep_pc_off = off + bytes;
        if (EpPcGap(seed, ep_pc_k))
        {
            idle(EpPcGap(seed, ep_pc_k), node);
        }
    }
    VPrint("===> EP producer: blocks %u to %u, each with its flag and count\n", k0, ep_pc_k - 1);
}

// PowerState D3hot (the PM Capability's PMCSR, + 4)
static bool EpD3(pcieModelClass *pcie)
{
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == 0x01)
        {
            return (pcie->readConfigSpace(ptr + 4) & 3) == 3;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return false;
}

// EP_NP_KICK: writes, and their reads once credits let them, until the RC
// takes the kick away, clears Bus Master Enable or puts us in D3hot. Then
// the last reads go and drain, or are dropped. Call from the idle loop.
static void EpNp(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    auto may  = [&]() { return (pcie->readConfigSpace(0x04) & 4) && !EpD3(pcie); };
    auto kick = [&]() { return (pcie->readConfigSpace(0x3c) & 0xff) == EP_NP_KICK && may(); };
    if (!kick())
    {
        return;
    }
    uint32_t  rid = GetCompleterId(node) & 0xfff8;
    unsigned  k = 0, r = 0, lost = 0, passed = 0, parked = 0;   // written, read, ...
    PktData_t buf[EP_STREAM_BYTES];
    auto      reads = [&]() {                   // the oldest parked reads, as credits and tags let them go
        while (r < k && ep_stream_left[r % EP_STREAM_SLOTS] <= 0 && TxCreditsFree(FC_NONPOST, 0, node))
        {
            int slot             = r % EP_STREAM_SLOTS;
            ep_stream_blk[slot]  = r;
            ep_stream_left[slot] = EP_STREAM_BYTES;
            pcie->memRead(EP_NP_BASE + (r % EP_NP_RING) * EP_STREAM_BYTES, EP_STREAM_BYTES, EP_STREAM_TAG0 + slot, rid, SEND);
            r++;
        }
    };
    ep_stream_on     = true;
    ep_stream_errors = 0;
    while (kick())
    {
        reads();
        if (!may())
        {
            break;                              // Bus Master Enable 0 or D3hot came while a read went
        }
        // A slot is written again only once its read is in: EP_STREAM_SLOTS reads may be out
        if (k - r + EP_STREAM_SLOTS < EP_NP_RING)
        {
            passed += k > r && !TxCreditsFree(FC_NONPOST, 0, node);   // past a parked read
            parked  = (k - r > parked) ? k - r : parked;
            for (unsigned i = 0; i < EP_STREAM_BYTES; i++)
            {
                buf[i] = EpStreamByte(k, i);
            }
            pcie->memWrite(EP_NP_BASE + (k % EP_NP_RING) * EP_STREAM_BYTES, buf, EP_STREAM_BYTES, 0, rid, SEND);
            k++;
        }
        else
        {
            idle(10, node);
        }
        EpTxn(pcie);
    }
    const bool     stop    = !may();
    const unsigned dropped = stop ? k - r : 0;
    if (dropped)
    {
        const uint32_t a = (pcie->readConfigSpace(0x10) & ~0xfu) + EP_BME_DROPS, v = pcie->readRamWord(a);
        const uint32_t n = ((v >> 8) & 0xff) + dropped;
        pcie->writeRamWord(a, (v & ~0xff00u) | ((n > 0xff ? 0xff : n) << 8));
    }
    for (int n = 0; !stop && r < k && n < 20000; n++)
    {
        reads();                                // the kick taken away: the parked reads still go
        EpTxn(pcie);
        idle(10, node);
    }
    for (int s = 0; s < EP_STREAM_SLOTS; s++)
    {
        for (int n = 0; ep_stream_left[s] > 0 && n < 20000; n++)
        {
            EpTxn(pcie);
            idle(10, node);
        }
        lost += ep_stream_left[s] > 0;
        ep_stream_left[s] = 0;
    }
    ep_stream_on = false;
    EpTxn(pcie);
    VPrint("===> EP np: %u writes, %u reads of %d bytes; %u writes past a parked read, %u parked at most; %u read(s) dropped "
           "(%s); %u byte(s) wrong, %u read(s) lost\n", k, r, EP_STREAM_BYTES, passed, parked, dropped,
           stop ? "Bus Master Enable 0 or D3hot" : "none: the kick taken away", ep_stream_errors, lost);
    if (ep_stream_errors || lost || (!stop && r < k))
    {
        VPrint("**** ERROR: EP np failed\n");
        VWrite(PVH_FATAL, 0, 0, node);
    }
}

// EP_LEGAL_KICK: step 1 the hold, step 2 an SKP pair after a Recovery
static int      ep_legal_step = 0;
static uint64_t ep_legal_rec  = 0;

static void EpLegal(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    if ((pcie->readConfigSpace(0x3c) & 0xff) != EP_LEGAL_KICK)
    {
        ep_legal_step = 0;
        return;
    }
    if (ep_legal_step == 0)
    {
        const int tick = (GetLinkSpeed(node) == 2) ? 2 : 4;   // ns a symbol clock
        HoldFc(EP_LEGAL_HOLD_NS / tick, node);
        idle(EP_LEGAL_HOLD_NS / tick, node);
        ep_legal_rec  = GetLinkRecoveryNs(node);
        ep_legal_step = 1;
        VPrint("===> EP legal: UpdateFCs held %d us\n", EP_LEGAL_HOLD_NS / 1000);
    }
    else if (ep_legal_step == 1 && GetLinkRecoveryNs(node) != ep_legal_rec)
    {
        SendSkpOs(2, node);                     // L0 again: before any packet, if the loop is quick
        ep_legal_step = 2;
        VPrint("===> EP legal: two SKP Ordered Sets back to back at L0 entry\n");
    }
}

#include "ep_cam.h"                             // EP_CAM_KICK: the camera

// All the kicks above; EP_DMA_KICK runs once. Call from the idle loop.
static void EpDma(pcieModelClass *pcie, const int node, const ep_idle_t idle)
{
    // D2a (2.4.1): a Completion waits behind a write that waits for credits,
    // always. Else a count's Completion passes the block it counts (OrderPc(),
    // after the kick), or Bus Master Enable 0's passes a write queued before
    // it (TL.REQ-BME). pcieVHost lets it pass by default
    SetTxPostOrder(true, node);
    EpCplPoll(pcie, node);
    EpPass(pcie, node, idle);
    EpMrrs(pcie, node, idle);
    EpStream(pcie, node, idle);
    EpC2h(pcie, node);
    EpCam(pcie, node, idle);
    EpH2c(pcie, node, idle);
    EpPc(pcie, node, idle);
    EpNp(pcie, node, idle);
    EpLegal(pcie, node, idle);
    {
        uint32_t k = pcie->readConfigSpace(0x3c) & 0xff;   // a kick on: reads of ours may be out
        if (ep_kick_node < 0 || k == EP_DMA_KICK || k == EP_CPL_KICK || k == EP_CTO_KICK || k == EP_PASS_KICK || k == EP_MRRS_KICK ||
            k == EP_STREAM_KICK || k == EP_C2H_KICK || k == EP_H2C_KICK || k == EP_NP_KICK || k == EP_LEGAL_KICK || k == EP_PC_KICK ||
            k == EP_CAM_KICK || ep_cto_out || ep_cpl_on)
        {
            ep_kick_ns = GetLinkTimeNs(node);
        }
        ep_kick_node = node;
    }
    EpTxn(pcie);
    if (ep_dma_done || (pcie->readConfigSpace(0x3c) & 0xff) != EP_DMA_KICK || !(pcie->readConfigSpace(0x04) & 4))
    {
        return;
    }
    ep_dma_done = true;

    uint32_t rid = GetCompleterId(node) & 0xfff8;
    for (int b = 0; b < EP_DMA_N; b++)
    {
        for (int i = 0; i < EP_DMA_BYTES; i++)
        {
            ep_dma_buf[b][i] = (PktData_t)((b * 37 + i * 11 + 5) & 0xff);
        }
        pcie->memWrite(EP_DMA_BASE + b * EP_DMA_BYTES, ep_dma_buf[b], EP_DMA_BYTES, 0, rid, SEND);
    }
    for (int b = 0; b < EP_DMA_N; b++)
    {
        int tag = b & 0x1f;
        for (int n = 0; ep_dma_left[tag] > 0 && n < 20000; n++)
        {
            EpTxn(pcie);
            idle(10, node);
        }
        ep_dma_lost += ep_dma_left[tag] > 0;   // its tag needed again: that read is lost
        ep_dma_blk[tag]  = b;
        ep_dma_left[tag] = EP_DMA_BYTES;
        pcie->memRead(EP_DMA_BASE + b * EP_DMA_BYTES, EP_DMA_BYTES, tag, rid, SEND);
        EpTxn(pcie);
    }
    int left = 0;
    for (int n = 0; n < 20000; n++)
    {
        left = 0;
        for (int t = 0; t < 32; t++)
        {
            left += ep_dma_left[t] > 0;
        }
        EpTxn(pcie);
        if (!left)
        {
            break;
        }
        idle(10, node);
    }
    VPrint("===> EP DMA: %d writes, %d reads of %d bytes: %d byte(s) wrong, %d read(s) not completed\n", EP_DMA_N,
           EP_DMA_N, EP_DMA_BYTES, ep_dma_errors, left + ep_dma_lost);
    if (ep_dma_errors || left || ep_dma_lost)
    {
        VPrint("**** ERROR: EP DMA failed\n");
        VWrite(PVH_FATAL, 0, 0, node);
    }
}

#endif
#endif
