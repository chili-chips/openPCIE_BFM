// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// ep_msi.h: the endpoint's MSI, tested by Msi() in VUserMain2.cpp.
// The endpoint program VUserMain1.cpp includes it, here and in
// openCologne-PCIE (same file). An endpoint with firmware does the same in
// its own code (openCologne-PCIE 3.sw/EP/main.c).
//
// Doorbell: EP_MSI_SLOTS DWs from BAR0 offset EP_MSI_DOORBELL, one per ring.
// So rings back to back stay apart. A ring is a whole-DW write (Length 1,
// First DW BE 1111). A partial write rings nothing; that is our choice.
// With MSI Enable and Bus Master Enable set (6.1.4, 7.5.1.1), the endpoint
// writes that DW to the RC's memory at EP_MSI_MARKER, then sends one MSI.
// The RC checks each marker came before its MSI (2.4.1, posted order).
// With MSI Enable off, it does neither.
// The MSI waits while Bus Master Enable is 0 or no posted credit is free,
// as the Pending bit of a masked vector (PCI 3.0, 6.8.3.4). It goes once
// both allow, before newer rings. MSI Enable 0 drops it (TL.MSI-BME).
//
// The Writer: a DMA Writer with its IRQ, as LitePCIe's (TxnMsiDrop(),
// TL.MSI-BME). A whole-DW write of EP_WR_GO + n, n 1 to 7, to BAR0 offset
// EP_MSI_WRITER starts buffer n; other values do nothing. Buffer n is
// EP_WR_TLPS writes of EP_WR_BYTES to EP_WR_BASE + n * EP_WR_STRIDE, byte i
// EpWrByte(n, i).
//   - Each write waits at its TX head for a posted credit (TxCreditsFree()),
//     never in pcieVHost's queue.
//   - Bus Master Enable 0: the write waiting there is dropped and counted in
//     EP_BME_DROPS [7:0] (ep_dma.h). The Writer waits for the bit.
//   - Its IRQ, once the last write went: one MSI, behind the MSIs due. None
//     if any of its data was dropped since its last IRQ: it would report
//     data the host never got (2.4.1). That is the Writer's own: a ring's
//     MSI still goes. MSI Enable 0 forgets the drop.
//   - Then the endpoint writes 0 to EP_MSI_WRITER: the same n starts again.
//==========================================================================

#ifndef EP_MSI_H
#define EP_MSI_H

#define EP_MSI_DOORBELL  0x0f80u         // BAR0 offset: the last 32 DWs of its first 4 KB
#define EP_MSI_SLOTS     32
#define EP_MSI_MARKER    0x00200000u     // the RC's memory
#define EP_MSI_ADDR      0xfee00000u     // Message Address, as an x86 host programs it
#define EP_MSI_DATA      0x4d51u         // Message Data
#define EP_MSI_WRITER    0x0f7cu         // BAR0 offset: the Writer's buffer (above)
#define EP_WR_GO         0x57520000u     // ... its value: this + the buffer, 1 to 7
#define EP_WR_BASE       0x00c00000u     // the RC's memory: the Writer's buffers
#define EP_WR_STRIDE     0x00010000u
#define EP_WR_TLPS       100             // writes a buffer: over 3 times the lab RC's 32 posted header credits
#define EP_WR_BYTES      128             // each: Max_Payload_Size is 128 at least

// Byte i of the Writer's buffer n; never 0, so unwritten memory shows
static inline unsigned EpWrByte(const unsigned n, const unsigned i)
{
    return ((n * 29 + i * 13 + (i >> 8) + 0x41) & 0xff) | 1;
}

#ifndef EP_MSI_CONSTANTS_ONLY                  // the tester takes the numbers only

static bool     ep_msi_bar_seen = false;
static uint32_t ep_msi_bar0     = 0;
static uint32_t ep_msi_last[EP_MSI_SLOTS];
static bool     ep_msi_part[EP_MSI_SLOTS];  // written in part since: rings nothing
static unsigned ep_msi_due = 0;             // MSIs asked for, not sent yet (EpMsiDue())

// The Writer: its buffer (0: none), next write, the value seen last; data
// dropped since its last IRQ; this Bus Master Enable 0's drop done
static uint32_t ep_wr_n = 0, ep_wr_k = 0, ep_wr_last = 0;
static bool     ep_wr_lost = false, ep_wr_off = false;

// Marks a doorbell slot written in part. Runs from the packet monitor
// (SetPktMonitor()): memory writes never reach the input callback.
static void EpMsiIn(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data) & TLP_TYPE_MASK;
    if (pkt->seq == DLLP_SEQ_ID || !ep_msi_bar_seen || (type != TL_MWR32 && type != TL_MWR64))
    {
        return;
    }
    uint64_t a = GET_TLP_ADDRESS(pkt->data);
    if (a >= ep_msi_bar0 + EP_MSI_DOORBELL && a < ep_msi_bar0 + EP_MSI_DOORBELL + 4 * EP_MSI_SLOTS &&
        (GET_TLP_LENGTH(pkt->data) != 1 || (pkt->data[TLP_BE_OFFSET] & 0xf) != 0xf))
    {
        ep_msi_part[(a - ep_msi_bar0 - EP_MSI_DOORBELL) / 4] = true;
    }
}

static void EpMsiMon(const pPkt_t pkt, const int rx, const int edb, void *usrptr)
{
    if (rx && !edb)
    {
        EpMsiIn(pkt);
    }
}

// MSI Enable and Bus Master Enable, now (each send may have waited for credits)
static bool EpMsiOn(pcieModelClass *pcie, const uint32_t ptr)
{
    return (pcie->readConfigSpace(ptr) & 0x00010000) && (pcie->readConfigSpace(0x04) & 4);
}

// Sends the MSIs due while both enables are set and a posted credit is free.
// MSI Enable 0 drops them (PCI 3.0, 6.8.1.3). True once none is due.
static bool EpMsiDue(pcieModelClass *pcie, const uint32_t ptr, const uint64_t addr, const uint32_t data, const uint32_t rid,
                     const int node)
{
    if (!(pcie->readConfigSpace(ptr) & 0x00010000))
    {
        ep_msi_due = 0;
    }
    while (ep_msi_due && EpMsiOn(pcie, ptr) && TxCreditsFree(FC_POST, 4, node))
    {
        // One DW, Message Data in bits 15:0 (6.1.4)
        PktData_t msg[4] = {(PktData_t)(data & 0xff), (PktData_t)(data >> 8), 0, 0};
        pcie->memWrite(addr, msg, 4, 0, rid, SEND);
        ep_msi_due--;
    }
    return !ep_msi_due;
}

// The Writer (above): what the credits let go now; its IRQ at the end
static void EpWriter(pcieModelClass *pcie, const uint32_t bar0, const bool en, const uint32_t rid, const int node)
{
    if (!en)
    {
        ep_wr_lost = false;                     // MSI Enable 0 (PCI 3.0, 6.8.1.3)
    }
    if (!ep_wr_n)
    {
        const uint32_t v = pcie->readRamWord(bar0 + EP_MSI_WRITER);
        if (v == ep_wr_last)
        {
            return;
        }
        ep_wr_last = v;
        ep_wr_n    = ((v & ~0xffffu) == EP_WR_GO && (v & 0xffff) >= 1 && (v & 0xffff) <= 7) ? v & 0xff : 0;
        ep_wr_k    = 0;
        if (!ep_wr_n)
        {
            return;
        }
    }
    PktData_t buf[EP_WR_BYTES];
    while (ep_wr_k < EP_WR_TLPS)
    {
        if (!(pcie->readConfigSpace(0x04) & 4))
        {
            if (!ep_wr_off)                     // Bus Master Enable 0: the write at the head dropped
            {
#ifdef EP_BME_DROPS
                const uint32_t a = bar0 + EP_BME_DROPS, v = pcie->readRamWord(a);
                pcie->writeRamWord(a, (v & ~0xffu) | ((v & 0xff) == 0xff ? 0xffu : (v & 0xff) + 1));
#endif
                ep_wr_k++;
                ep_wr_lost = true;
                ep_wr_off  = true;
                VPrint("===> EP Writer: buffer %u: write %u dropped at Bus Master Enable 0\n", ep_wr_n, ep_wr_k - 1);
            }
            return;
        }
        ep_wr_off = false;
        if (!TxCreditsFree(FC_POST, EP_WR_BYTES / 4, node))   // its Length in DWs: what pcieVHost compares
        {
            return;                             // it waits at its TX head
        }
        for (unsigned i = 0; i < EP_WR_BYTES; i++)
        {
            buf[i] = (PktData_t)EpWrByte(ep_wr_n, ep_wr_k * EP_WR_BYTES + i);
        }
        pcie->memWrite(EP_WR_BASE + ep_wr_n * EP_WR_STRIDE + ep_wr_k * EP_WR_BYTES, buf, EP_WR_BYTES, 0, rid, SEND);
        ep_wr_k++;
    }
    // Its IRQ
    const bool lost = ep_wr_lost;
    if (lost)
    {
        ep_wr_lost = false;                     // no MSI: its data dropped
    }
    else if (en)
    {
        ep_msi_due++;
    }
    VPrint("===> EP Writer: buffer %u done, %s\n", ep_wr_n, lost ? "no MSI, data of it dropped" : en ? "its MSI asked" : "MSI off");
    pcie->writeRamWord(bar0 + EP_MSI_WRITER, 0);
    ep_wr_last = 0;
    ep_wr_n    = 0;
}

// Serves each slot rung since the last call, in slot order. Call it from the
// idle loop: this model sees the RC's writes only in its memory.
static void EpMsi(pcieModelClass *pcie, const int node)
{
    uint32_t bar0 = pcie->readConfigSpace(0x10) & ~0xfu;
    if (!ep_msi_bar_seen || bar0 != ep_msi_bar0)   // BAR0 (re)assigned: the doorbell starts over
    {
        ep_msi_bar_seen = true;
        ep_msi_bar0     = bar0;
        for (int s = 0; s < EP_MSI_SLOTS; s++)
        {
            pcie->writeRamWord(bar0 + EP_MSI_DOORBELL + 4 * s, 0);   // the memory exists before it is read
            ep_msi_last[s] = 0;
            ep_msi_part[s] = false;
        }
        pcie->writeRamWord(bar0 + EP_MSI_WRITER, 0);
        ep_wr_n = ep_wr_k = ep_wr_last = 0;
        ep_wr_lost = ep_wr_off = false;
        return;
    }

    // The MSI Capability (ID 05h)
    uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc;
    for (int n = 0; n < 48 && ptr >= 0x40 && (pcie->readConfigSpace(ptr) & 0xff) != 0x05; n++)
    {
        ptr = (pcie->readConfigSpace(ptr) >> 8) & 0xfc;
    }
    uint32_t ctl  = (ptr >= 0x40) ? pcie->readConfigSpace(ptr) : 0;
    bool     en   = (ctl & 0xff) == 0x05 && (ctl & 0x00010000);    // MSI Enable
    bool     on   = en && (pcie->readConfigSpace(0x04) & 4);       // ... and Bus Master Enable
    bool     b64  = (ctl >> 23) & 1;
    uint64_t addr = en ? pcie->readConfigSpace(ptr + 4) | (b64 ? (uint64_t)pcie->readConfigSpace(ptr + 8) << 32 : 0) : 0;
    uint32_t data = en ? pcie->readConfigSpace(ptr + (b64 ? 12 : 8)) & 0xffff : 0;
    uint32_t rid  = GetCompleterId(node) & 0xfff8;

    // The MSIs due first. The Writer and the rings wait behind them while only
    // a credit is missing
    if ((ctl & 0xff) != 0x05)
    {
        ep_msi_due = 0;
    }
    else if (!EpMsiDue(pcie, ptr, addr, data, rid, node) && on)
    {
        return;
    }
    EpWriter(pcie, bar0, en, rid, node);

    for (int s = 0; s < EP_MSI_SLOTS; s++)
    {
        uint32_t slot = bar0 + EP_MSI_DOORBELL + 4 * s;
        uint32_t ring = pcie->readRamWord(slot);
        if (ring == ep_msi_last[s])
        {
            continue;
        }
        ep_msi_last[s] = ring;
        if (ep_msi_part[s])
        {
            ep_msi_part[s] = false;             // a partial write: no ring
            continue;
        }
        if (!on)
        {
            continue;                           // MSI or Bus Master Enable off
        }

        // The marker: the slot's bytes as written
        PktData_t mark[4];
        for (int i = 0; i < 4; i++)
        {
            mark[i] = (PktData_t)pcie->readRamByte(slot + i);
        }
        // Send each write only while both bits are still on. The write before
        // may have waited for credits while the RC cleared one.
        if (!EpMsiOn(pcie, ptr))
        {
            continue;
        }
        pcie->memWrite(EP_MSI_MARKER, mark, 4, 0, rid, SEND);

        // Its MSI, after it (2.4.1); the marker may have waited for credits
        // while the RC cleared a bit. If it cannot go now, the rings left
        // wait behind it
        ep_msi_due++;
        if (!EpMsiDue(pcie, ptr, addr, data, rid, node))
        {
            return;
        }
    }
}

#endif
#endif
