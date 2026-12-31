// SPDX-FileCopyrightText: 2025 Simon Southwell
// SPDX-FileCopyrightText: 2025 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause

//==========================================================================
// Copyright (c) 2025 Simon Southwell (first version, contributed to openPCIE)
// Copyright (c) 2025 Chili.CHIPS
//--------------------------------------------------------------------------
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
// 1. Redistributions of source code must retain the above copyright
// notice, this list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright
// notice, this list of conditions and the following disclaimer in the
// documentation and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
// contributors may be used to endorse or promote products derived
// from this software without specific prior written permission.
//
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
//
//              https://opensource.org/license/bsd-3-clause
//--------------------------------------------------------------------------
// Description:
//   The pcieVHost endpoint at node 1: config space, link training, flow
//   control, then an idle loop that serves the RC model's tests.
//==========================================================================

//=============================================================
// VUserMain1.cpp
//=============================================================

#include <stdio.h>
#include <stdlib.h>

#include "VProcClass.h"
#include "pcieModelClass.h"
// SIM_SWITCHED and HM_PROBE: openPCIE-only builds; their headers are not in this repo
#ifdef SIM_SWITCHED
#include "pcie_switch.h"
#endif

extern "C" {
#include "ltssm.h"
#include "ep_dma.h"
#include "ep_msi.h"                    // the MSI doorbell
#include "ep_err_msg.h"                // the error Messages (TL.ERR-MSG)
#include "ep_aer.h"                    // Advanced Error Reporting at 100h (CFG.AER)
#include "ep_msg.h"                    // PME_Turn_Off, Set_Slot_Power_Limit (Messages())
#ifdef HM_PROBE
#include "hm_probe.h"
#endif
}


// Rates the endpoint advertises: 1 or 2 (make GEN; in openPCIE: SIM_GEN)
#ifndef EP_GEN
#define EP_GEN 1
#endif

// May reverse its lanes. Here the Makefile sets 1; in openPCIE, make
// SIM_LANE_REV=ep or both.
#ifndef LANE_REV_EP
#define LANE_REV_EP 0
#endif

// openPCIE's make SIM_FAULT=...: the endpoint misbehaves on purpose, to drive
// the RC firmware's error paths.
//   crs      the first FAULT_CRS_COUNT Configuration requests get CRS
//   nocpl    no Completion for the request after the RC's BAR0 write
//   late     the endpoint leaves electrical idle FAULT_LATE_TICKS after reset
//   linkdown the endpoint goes electrically idle for good at the RC's BAR0 write
#define FAULT_CRS_COUNT       3
#define FAULT_LATE_TICKS      50000   // 200 us at Gen1: after the firmware's first request

static pcieModelClass *ep_pcie = NULL;        // set by VUserMain1(): for the input callback

#if defined(SIM_FAULT_CRS) || defined(SIM_FAULT_NOCPL)
static pcieModelClass *fault_pcie = NULL;     // set by VUserMain1()
static int             fault_left = FAULT_CRS_COUNT;
static bool            fault_on   = true;     // until the config space is handed back
#endif

// The reset level, read in a delta cycle with no clock (openPCIE). Upstream
// waited for an interrupt on the release edge, registered after the setup.
// An earlier release was lost, and the model waited for ever (issue 57).
static bool InReset(VProc *vp)
{
    unsigned rst;

    vp->read(RESET_STATE, &rst, 1);
    return rst & 1;
}

#if defined(SIM_FAULT_CRS) || defined(SIM_FAULT_NOCPL)
//-------------------------------------------------------------
// FaultInput()
//
// make SIM_FAULT=crs/nocpl. While the model's own config space is off
// (CONFIG_DISABLE_MEM), Configuration requests come here. It answers CRS,
// or nothing, then hands the config space back. True when it took the packet.
//-------------------------------------------------------------

static bool FaultInput(pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data);
    int tag  = GET_TLP_TAG(pkt->data);

    // After the fault, pcieVHost answers everything itself. It still hands
    // unsupported TLPs here, such as a Cfg to a function it lacks: leave them.
    if (!fault_on || (type != TL_CFGRD0 && type != TL_CFGWR0))
    {
        return false;
    }

#ifdef SIM_FAULT_CRS
    VPrint("===> EP fault: CRS for tag %d\n", tag);
    fault_pcie->partCompletionDelay(0, NULL, CPL_CRS, 0, 0, 0, 0, tag, 0, GET_TLP_RID(pkt->data), false, false, true);
    if (--fault_left == 0)
#else
    VPrint("===> EP fault: no Completion for tag %d\n", tag);
#endif
    {
        fault_pcie->configurePcie(CONFIG_ENABLE_MEM);
        fault_on = false;
    }

    DISCARD_PACKET(pkt);
    return true;
}
#endif

//-------------------------------------------------------------
// VUserInput_1()
//
// Consumes the input packets pcieVHost does not handle itself
//-------------------------------------------------------------

static void VUserInput_1(pPkt_t pkt, int status, void* usrptr)
{
    int idx;

#if defined(SIM_FAULT_CRS) || defined(SIM_FAULT_NOCPL)
    if (pkt->seq != DLLP_SEQ_ID && FaultInput(pkt))
    {
        return;
    }
#endif

    if (pkt->seq == DLLP_SEQ_ID)
    {
        DebugVPrint("---> VUserInput_1 received DLLP\n");
    }
    else
    {
        DebugVPrint("---> VUserInput_1 received TLP sequence %d of %d bytes at %d\n", pkt->seq, GET_TLP_LENGTH(pkt->data), pkt->TimeStamp);
    }

    EpDmaCpl(pkt);                              // the DMA's read data, compared
    if (pkt->seq != DLLP_SEQ_ID && ep_pcie != NULL)
    {
        EpMsgIn(ep_pcie, pkt);                  // PME_Turn_Off, Set_Slot_Power_Limit
    }

    // Free the packet once done: each input packet has its own buffer, so
    // none overwrites another.
    DISCARD_PACKET(pkt);
}

static unsigned ep_lanes = 1;   // the wrapper's lanes (VUserMain1())

// Error injection (EpErrInj()): its capability header and offset, the TLPs
// sent, the count that arms the next fault, and one armed but not fired yet
#define EP_EI_CAP             0xb10c0009u
static uint32_t ep_ei_ptr   = 0;
static unsigned ep_ei_tx    = 0, ep_ei_next = 0;
static bool     ep_ei_armed = false;

//-------------------------------------------------------------
// ConfigureType0PcieCfg()
//
// The endpoint's (type 0) configuration space: the PCI compatible header,
// then the PCIe, MSI, Power Management and error injection capabilities.
//-------------------------------------------------------------

static void ConfigureType0PcieCfg (pcieModelClass *pcie, const int node)
{
    unsigned        next_cap_ptr = 0;

    // -------------------------------------
    // PCI compatible header
    // -------------------------------------

    cfg_spc_type0_t     type0;
    cfg_spc_type0_t     type0_mask;
    cfg_spc_pcie_caps_t pcie_caps;
    cfg_spc_pcie_caps_t pcie_caps_mask;
    cfg_spc_msi_caps_t  msi_caps;
    cfg_spc_msi_caps_t  msi_caps_mask;
    pwr_mgmnt_caps_t    pwr_mgmnt_caps;
    pwr_mgmnt_caps_t    pwr_mgmnt_caps_mask;

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_PCI_HDR_SIZE_BYTES/4); idx++)
    {
        type0.words[idx]      = 0x00000000;
        type0_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_PCI_HDR_SIZE_BYTES;

    // Header values; a mask bit of 0 makes that bit writable
    type0.type0_struct.vendor_id               = 0x14fc;
    type0.type0_struct.device_id               = 0x0002;
    type0.type0_struct.command                 = 0x0000;     type0_mask.type0_struct.command = 0xfab8;   // 0 after reset (7.5.1.1; upstream 6)
    type0.type0_struct.status                  = 0x0010;
    type0.type0_struct.revision_id             = 0x01;
    type0.type0_struct.prog_if                 = 0x00;       // don't care
    type0.type0_struct.subclass                = 0x80;       // other
    type0.type0_struct.class_code              = 0x02;       // network controller
    type0.type0_struct.cache_line_size         = 0x00;       type0_mask.type0_struct.cache_line_size         = 0x00;
    type0.type0_struct.bar[0]                  = 0x00000000; type0_mask.type0_struct.bar[0]                  = 0x00000fff; // 32-bit, 4K: not prefetchable, a prefetchable BAR is 64-bit (7.5.2.1)
    type0.type0_struct.bar[1]                  = 0x00000000; type0_mask.type0_struct.bar[1]                  = 0x000003ff; // 32-bit, 1K: not prefetchable
    type0.type0_struct.bar[2]                  = 0x0000000c; type0_mask.type0_struct.bar[2]                  = 0xffffffff; // 64-bit, prefetchable
    type0.type0_struct.bar[3]                  = 0x00000000; type0_mask.type0_struct.bar[3]                  = 0x00000001; // 8G
    type0.type0_struct.bar[4]                  = 0x00000000; type0_mask.type0_struct.bar[4]                  = 0xffffffff; // Disabled
    type0.type0_struct.bar[5]                  = 0x00000000; type0_mask.type0_struct.bar[5]                  = 0xffffffff; // Disabled
    type0.type0_struct.expansion_rom_base_addr = 0x00000000; type0_mask.type0_struct.expansion_rom_base_addr = 0x000007fe;
    type0.type0_struct.interrupt_line          = 0x00;       type0_mask.type0_struct.interrupt_line          = 0x00;       // RW (7.5.1): the RC model's DMA trigger (ep_dma.h)
    type0.type0_struct.capabilities_ptr        = next_cap_ptr;

    // Update config space and mask with values
    for (int idx = 0; idx < (CFG_PCI_HDR_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_PCI_HDR_SIZE_BYTES + idx*4, type0.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_PCI_HDR_SIZE_BYTES + idx*4, type0_mask.words[idx]);
    }

    // -------------------------------------
    // PCIe capability
    // -------------------------------------

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_PCIE_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie_caps.words[idx]      = 0x00000000;
        pcie_caps_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_PCIE_CAPS_SIZE_BYTES;

    pcie_caps.pcie_caps_struct.cap_id         = 0x10;
    pcie_caps.pcie_caps_struct.next_cap_ptr   = next_cap_ptr;
    pcie_caps.pcie_caps_struct.pcie_cap_reg   = 0x0002;       // version 2, PCI Express Endpoint (openPCIE; was 0)
    pcie_caps.pcie_caps_struct.device_caps    = 0x00008002;   // max payload = 512 bytes; Role-Based Error Reporting (7.8.3)
    pcie_caps.pcie_caps_struct.device_control = 0x2810;       pcie_caps_mask.pcie_caps_struct.device_control = 0x8300;   // no Extended Tag, Phantom Functions, FLR: hardwired 0 (7.8.4)
    pcie_caps.pcie_caps_struct.link_caps      = 0x0003fc00 | (ep_lanes << 4) | EP_GEN;   // Gen EP_GEN, x'lanes' (openPCIE; was Gen2 x1)
    pcie_caps.pcie_caps_struct.link_control   = 0x0000;       pcie_caps_mask.pcie_caps_struct.link_control   = 0xfd34;   // RW: ASPM, RCB, Common Clock, Extended Synch, Autonomous Width Disable (7.8.7)
    pcie_caps.pcie_caps_struct.link_status    = 0x0011;       // Gen1 x1 until trained, then UpdateLinkStatus() (openPCIE; was 0x0091, x9)
    pcie_caps.pcie_caps_struct.link_control2  = EP_GEN;       pcie_caps_mask.pcie_caps_struct.link_control2  = 0xe060;   // Target Link Speed RW, default the highest (7.8.19)
    pcie_caps.pcie_caps_struct.device_caps2   = 0x00000010;   // Completion Timeout Disable Supported: it issues requests (7.8.15, ep_dma.h)
    pcie_caps.pcie_caps_struct.device_control2 = 0x0000;      pcie_caps_mask.pcie_caps_struct.device_control2 = 0xffef;   // ... its Disable bit RW

    for (int idx = 0; idx < (CFG_PCIE_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_PCIE_CAPS_SIZE_BYTES + idx*4, pcie_caps.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_PCIE_CAPS_SIZE_BYTES + idx*4, pcie_caps_mask.words[idx]);
    }

    // RW1C bits (7.4), read-only in the masks above: Status 15:11 and 8,
    // Device Status 3:0. openPCIE added them; upstream had no RW1C.
    WriteConfigSpaceW1c(0x04, 0xf9000000, node);
    WriteConfigSpaceW1c(next_cap_ptr - CFG_PCIE_CAPS_SIZE_BYTES + 8, 0x000f0000, node);

    // The model sets Device Status UR Detected on an Unsupported Request, and
    // its severity bit. It reads Role-Based Error Reporting for that.
    SetUrDetectedReg(next_cap_ptr - CFG_PCIE_CAPS_SIZE_BYTES + 8, 0x00080000, node);

    // -------------------------------------
    // MSI capability
    // -------------------------------------

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_MSI_CAPS_SIZE_BYTES/4); idx++)
    {
        msi_caps.words[idx]      = 0x00000000;
        msi_caps_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_MSI_CAPS_SIZE_BYTES;

    msi_caps.msi_caps_struct.cap_id           = 0x05;
    msi_caps.msi_caps_struct.next_cap_ptr     = next_cap_ptr;
    msi_caps.msi_caps_struct.mess_control     = 0x0080;     msi_caps_mask.msi_caps_struct.mess_control = 0xff8e;
    msi_caps.msi_caps_struct.mess_addr_lo     = 0x00000000; msi_caps_mask.msi_caps_struct.mess_addr_lo = 0x00000003;
    msi_caps.msi_caps_struct.mess_addr_hi     = 0x00000000; msi_caps_mask.msi_caps_struct.mess_addr_hi = 0x00000000;
    msi_caps.msi_caps_struct.mess_data        = 0x0000;     msi_caps_mask.msi_caps_struct.mess_data    = 0x0000;
    msi_caps.msi_caps_struct.mask             = 0x00000000; msi_caps_mask.msi_caps_struct.mask         = 0x00000000;
    msi_caps.msi_caps_struct.pending          = 0x00000000;

    for (int idx = 0; idx < (CFG_MSI_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_MSI_CAPS_SIZE_BYTES + idx*4, msi_caps.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_MSI_CAPS_SIZE_BYTES + idx*4, msi_caps_mask.words[idx]);
    }

    // -------------------------------------
    // Power Management capability
    // -------------------------------------

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_PWR_MGMT_CAPS_SIZE_BYTES/4); idx++)
    {
        pwr_mgmnt_caps.words[idx]      = 0x00000000;
        pwr_mgmnt_caps_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_PWR_MGMT_CAPS_SIZE_BYTES;

    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.cap_id                   = 0x01;
    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.next_cap_ptr             = next_cap_ptr; // the error injection's, last
    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.pwr_mgmnt_caps           = 0x0003;
    // No_Soft_Reset 1, but 0 for even seeds (make SEED=N). With 0, D3hot to D0
    // resets the Function (5.3.1.4, ep_msg.h), and the RC enumerates it again.
    const char *nsr_env = getenv("A7RC_SEED");
    const bool  nsr     = (nsr_env ? strtoul(nsr_env, NULL, 10) : 1) % 2;
    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.pwr_mgmnt_control_status = nsr ? 0x0008 : 0x0000;  pwr_mgmnt_caps_mask.pwr_mgmnt_caps_struct.pwr_mgmnt_control_status = 0xe0fc;

    for (int idx = 0; idx < (CFG_PWR_MGMT_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_PWR_MGMT_CAPS_SIZE_BYTES + idx*4, pwr_mgmnt_caps.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_PWR_MGMT_CAPS_SIZE_BYTES + idx*4, pwr_mgmnt_caps_mask.words[idx]);
    }

    // -------------------------------------
    // Error injection (EpErrInj()): a Vendor-Specific Capability, the last
    // -------------------------------------

    ep_ei_ptr = next_cap_ptr;
    pcie->writeConfigSpace     (ep_ei_ptr,     EP_EI_CAP);    pcie->writeConfigSpaceMask(ep_ei_ptr,     0xffffffff);
    pcie->writeConfigSpace     (ep_ei_ptr + 4, 0);            pcie->writeConfigSpaceMask(ep_ei_ptr + 4, 0x0000fffc);   // control: RW
    pcie->writeConfigSpace     (ep_ei_ptr + 8, 0);            pcie->writeConfigSpaceMask(ep_ei_ptr + 8, 0xffffffff);   // count: RO

    EpAerInit(pcie, node);                      // AER: an Extended Capability at 100h
}

//-------------------------------------------------------------
// EpErrInj()
//
// The endpoint's own error injection, to test its link partner. The RC model
// drives it from ErrInj(), through its adapter for this endpoint.
// Capability: Vendor-Specific (09h), 12 bytes, byte 3 B1h.
//   +4 control: [31:16] corrupts one new TLP in N. [1:0] is the mode:
//      0 off, 1 a bad LCRC, 2 its END as an invalid 8b/10b code (serial line).
//   +8 the count of TLPs corrupted.
// Each uses pcieVHost's one-shot faults (InjectFault()). The next new TLP is
// corrupted; its replay is good. Called from the idle loop.
//-------------------------------------------------------------

static void EpErrInj(pcieModelClass *pcie, const int node)
{
    const int      both  = FAULT_TX_BAD_LCRC | FAULT_TX_BAD_CODE;
    const uint32_t ctl   = pcie->readConfigSpace(ep_ei_ptr + 4);
    const uint32_t every = ctl >> 16;
    const int      fault = ((ctl & 3) == 1) ? FAULT_TX_BAD_LCRC : ((ctl & 3) == 2) ? FAULT_TX_BAD_CODE : 0;

    if (ep_ei_armed && !(GetFaults(node) & both))
    {
        ep_ei_armed = false;                    // fired: counted; the next after N-1 more TLPs
        pcie->writeConfigSpace(ep_ei_ptr + 8, pcie->readConfigSpace(ep_ei_ptr + 8) + 1);
        ep_ei_next = ep_ei_tx + (every ? every - 1 : 0);
    }
    if (!fault || !every)
    {
        if (ep_ei_armed)
        {
            ClearFaults(node);                  // turned off before it fired
            ep_ei_armed = false;
        }
        return;
    }
    if (!ep_ei_armed && ep_ei_tx >= ep_ei_next)
    {
        InjectFault(fault, node);
        ep_ei_armed = true;
    }
}

// The packet monitor: counts the TLPs sent for EpErrInj(), then calls the
// MSI doorbell's (ep_msi.h)
static void EpMon(const pPkt_t pkt, const int rx, const int edb, void *usrptr)
{
    if (!rx && pkt->seq != DLLP_SEQ_ID)
    {
        ep_ei_tx++;
    }
    EpMsiMon(pkt, rx, edb, usrptr);
}

//-------------------------------------------------------------
// UpdateLinkStatus()
//
// Link Status follows the link: the current speed and the negotiated width,
// x'lanes'. Upstream's example kept a fixed value.
//-------------------------------------------------------------

#define CFG_LINK_STATUS_DW    (CFG_PCI_HDR_SIZE_BYTES + 0x10)   // PCIe Capability, right after the header

static void UpdateLinkStatus(pcieModelClass *pcie, const int lanes, const int node)
{
#ifndef SIM_SWITCHED                            // the switch keeps its own config space (pcie_switch.cpp)
    uint32_t dw  = pcie->readConfigSpace(CFG_LINK_STATUS_DW);
    uint32_t sta = (GetLinkSpeed(node) & 0xf) | ((lanes & 0x3f) << 4);

    if ((dw >> 16) != sta)
    {
        pcie->writeConfigSpace(CFG_LINK_STATUS_DW, (dw & 0xffff) | (sta << 16));
    }
#else
    (void)pcie; (void)lanes; (void)node;
#endif
}

//-------------------------------------------------------------
// VUserMain1()
//
// The endpoint program: trains the link, initialises flow control, then
// idles for ever, serving the RC model's tests.
//-------------------------------------------------------------

extern "C" void VUserMain1(int node)
{
    // Create VProc API object for this node
    VProc* vp1 = new VProc(node);
    
    // Create pcievhost API object for this node
    pcieModelClass *pcie = new pcieModelClass(node);

#ifdef SIM_SWITCHED
    // RC-switched (openPCIE's make VARIANT=switched). pcie_switch.cpp answers
    // every request as a switch with endpoints behind it. So the model's own
    // memory and config space are off.
    pcie->initialisePcie(SwitchInput, pcie);
    pcie->configurePcie(CONFIG_DISABLE_MEM);
#else
    // Initialise PCIe VHost, with input callback function and no user pointer.
    pcie->initialisePcie(VUserInput_1, NULL);
#ifdef HM_PROBE
    SetPktMonitor(HmProbeMon, NULL, node);       // the hard macro measured (hm_probe.h)
    SetOsMonitor(HmProbeOs, NULL, node);
#else
    SetPktMonitor(EpMon, NULL, node);            // the doorbell's writes as received (ep_msi.h), the TLPs sent
#endif
#endif
    ep_pcie = pcie;
#if defined(SIM_FAULT_CRS) || defined(SIM_FAULT_NOCPL)
    fault_pcie = pcie;
#endif
#ifdef SIM_FAULT_CRS
    pcie->configurePcie(CONFIG_DISABLE_MEM);     // FaultInput() answers the first requests
#endif

    // Make sure the link is out of electrical idle
    vp1->write(LINK_STATE, 0);
    
    // Configure for a PIPE link. The PIPE interface carries decoded 8-bit
    // symbols with a separate K flag, so the model must not do the line coding
    // itself. On the serial line (make IFACE=serial) it does. Scrambling: on
    // the serial line, and at the PIPE with EP_PIPE_SCRAMBLE (make
    // EP_SCRAMBLE=1: a MAC on a PIPE PHY, cocotb's endpoint bench)
#ifndef SIM_SERIAL
    pcie->configurePcie(CONFIG_DISABLE_8B10B);
#ifndef EP_PIPE_SCRAMBLE
    pcie->configurePcie(CONFIG_DISABLE_SCRAMBLING);
#endif
#endif
    
    // No AER, so no ECRC generation (2.7.1). Not even on Completions to
    // requests with ECRC; upstream's default adds one.
    pcie->configurePcie(CONFIG_DISABLE_ECRC_CMPL);

    // The link partner is node 2, for the display
    pcie->configurePcie(CONFIG_DISP_BCK_NODE_NUM, 2);

    DebugVPrint("VUserMain: in node %d\n", node);

    // Use node number as seed
    pcie->pcieSeed(node);

    // May reverse its lanes in Configuration (make SIM_LANE_REV=ep or both)
    SetLaneReversal(LANE_REV_EP, node);

    vp1->read(LANESADDR, &ep_lanes);

#ifdef SIM_SWITCHED
    SwitchInit();
#else
    // Construct an endpoint PCIe configuration space
    ConfigureType0PcieCfg(pcie, node);

    // CRS after reset (2.3.1). One seed in four (make SEED=N, A7RC_SEED)
    // answers the first one or two Configuration Requests with CRS. The RC
    // retries, and the checker's TL.CRS judges it.
    const char *seed_env = getenv("A7RC_SEED");
    uint32_t    seed     = seed_env ? strtoul(seed_env, NULL, 10) : 1;
    SetCfgCrs((seed % 4) ? 0 : 1 + (seed / 4) % 2, node);
#endif

    // Send out idles until reset is released
    do
    {
        pcie->sendOs(IDL);
    }
    while (InReset(vp1));

#ifdef SIM_FAULT_LATE
    VPrint("===> EP fault: electrically idle for %d ticks\n", FAULT_LATE_TICKS);
    vp1->write(LINK_STATE, 0xffff);
    pcie->sendIdle(FAULT_LATE_TICKS);
    vp1->write(LINK_STATE, 0);
#endif

    // Train the link on all the model's lanes: 1 or 4 (make LANES), its
    // LinkWidth from the PIPE model. It advertises Gen1, or Gen1+Gen2 (make GEN).
    unsigned lanes;
    vp1->read(LANESADDR, &lanes);
    InitLinkGen(lanes, (EP_GEN == 2) ? TS_DATA_RATE_GEN2 : TS_DATA_RATE_GEN1, node);

    // Flow control init, at once. The partner reaches L0 about when
    // InitLinkGen() returns, then waits for InitFC1/InitFC2. Without them, its
    // LTSSM retrains the link.
    pcie->initFc();
    UpdateLinkStatus(pcie, lanes, node);

#ifdef SPEED_TEST
    // openPCIE's make SIM_SPEED_TEST=1. This side drops the link to Gen1 when
    // the RC's BAR sizing writes BAR0, and back up at BAR1. Each change starts
    // with that write's Completion still to go.
    const uint32_t bar0 = pcie->readConfigSpace(CFG_BAR_HDR_OFFSET);
    const uint32_t bar1 = pcie->readConfigSpace(CFG_BAR_HDR_OFFSET + 4);

    while (pcie->readConfigSpace(CFG_BAR_HDR_OFFSET) == bar0)
    {
        LinkIdle(1, node);
        UpdateLinkStatus(pcie, lanes, node);
    }
    ChangeLinkSpeed(1, node);
    while (pcie->readConfigSpace(CFG_BAR_HDR_OFFSET + 4) == bar1)
    {
        LinkIdle(1, node);
        UpdateLinkStatus(pcie, lanes, node);
    }
    ChangeLinkSpeed(2, node);
#endif

#if defined(SIM_FAULT_NOCPL) || defined(SIM_FAULT_LINKDOWN)
    // make SIM_FAULT=nocpl/linkdown: wait for the RC's BAR0 write
    const uint32_t bar0_reset = pcie->readConfigSpace(CFG_BAR_HDR_OFFSET);

    while (pcie->readConfigSpace(CFG_BAR_HDR_OFFSET) == bar0_reset)
    {
        LinkIdle(1, node);
        UpdateLinkStatus(pcie, lanes, node);
    }
#ifdef SIM_FAULT_NOCPL
    pcie->configurePcie(CONFIG_DISABLE_MEM);     // FaultInput() drops the next request
#else
    VPrint("===> EP fault: link down\n");
    vp1->write(LINK_STATE, 0xffff);
    while (true)
    {
        pcie->sendIdle(100);
    }
#endif
#endif

    // Idle for ever, following the RC into Recovery (speed changes). Serve
    // the RC model's tests on request (ep_*.h).
    while (true)
    {
        LinkIdle(100, node);
        UpdateLinkStatus(pcie, lanes, node);
#ifndef SIM_SWITCHED
        EpAer(pcie, node);                       // its status bits before the Message goes
#endif
        EpErrMsg(pcie, node);
        EpMsg(pcie, node);
#ifndef SIM_SWITCHED
        EpDma(pcie, node, LinkIdle);
        EpMsi(pcie, node);
        EpErrInj(pcie, node);
#endif
#ifdef HM_PROBE
        HmProbe(pcie, node);
#endif
    }
}

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        May 24, 2024
// -----------------------------------------------------------------------------
