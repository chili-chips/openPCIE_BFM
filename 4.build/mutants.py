#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause
"""make mutants: the RC model's checker against broken endpoints.

Each mutant breaks the pcieVHost endpoint model (its user code, or the LTSSM
code it shares with the RC model) in one way, in its own copy of the calling
repo under OUT/<name>/, runs the make command there, and must fail the rule
it breaks. Shared by openPCIE_BFM (5.sim-regression), openPCIE and
openCologne-PCIE (5.sim). Run from the simulation folder.

Usage: mutants.py [--jobs N] [--out DIR] [--ep FILE] [--need NAME=ARGS]...
                  [--only NAME[,NAME]...] -- make arguments...

  --jobs   mutants side by side (default 3)
  --out    where the copies go (default obj/mutants)
  --ep     the endpoint model's user code, from the simulation folder
           (default usercode/VUserMain1.cpp)
  --need   a capability the repo has, and the make arguments it takes:
           gen2 (the tester's Gen2 speed changes run), gen1-rc (a Gen1 RC
           and a Gen2 endpoint that changes the speed itself), idle-to (the
           Recovery.Idle timeout test runs: IDLE_TO=1), idle-count (the
           endpoint model's PIPE carries 2 symbols a clock, so a short run
           of Idle data shows: at 8, as in openCologne-PCIE, one pass of the
           model's loop already sends more than 16), hot-reset, loopback,
           compliance (the Hot Reset, Loopback, Polling.Compliance stages run:
           HOT_RESET=1, LOOPBACK=1, COMPLIANCE=1; the first two by default here),
           perst (the PERST# stage runs: PERST=1, by default here), noise
           (the line noise stage runs: NOISE=20 GEN=1 MPS=128), cfg-race, cfg-dma,
           cfg-c2h (CfgRace(), CfgDma() both ways, CfgDma() with posted
           writes only: CFG_DMA_C2H=1), order-pc (OrderPc(): ORDER_PC=N),
           bme-dma (BmeDma(): CASE=bme-dma), txn-pend (TxnPend():
           CASE=txn-pend), goal-dma, goal-msi, goal-cpl-pass (the stage goals
           of Dma(), Msi(), CplPass(): CASE=dma, msi, cpl-pass), mps512
           (an endpoint model of Max_Payload_Size Supported 512: MPS=512),
           bar-dma (BarDma(): CASE=bar-dma), cm5-soak (Cm5Soak(), the
           source probe: CASE=cm5-soak GEN=1), narrow (a link trained
           narrower than the wrapper: LANES=4 A7RC_LINK_LANES=2).
           A mutant whose need is
           not given is not applicable here (n/a)
  --only   these mutants alone, by name, comma-separated (default all);
           make mutants SELFTEST_BUG=NAME[,NAME] passes it

Each mutant has a profile (lite or full, 3.sw/a7rc/README.md): full where its
rule or the stimulus that shows it is full only. With
PROFILE=lite in the make arguments, or A7RC_PROFILE=lite in the environment, a
full-only mutant is n/a.

Prints one line per mutant; exits 1 if a mutant passes, misses its rule, or
gives no result.
"""

import argparse
import os
import re
import shlex
import signal
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

BFM = Path(__file__).resolve().parents[1]
EXCLUDES = ['.git', 'obj', 'work', 'xsim.dir', 'build_artifacts', '*.fst', '*.vcd']
TIMEOUT_S = 3600

# Edits: (role, anchor, insert, where). role: 'ep' (the --ep file), 'ltssm'
# (the BFM's 3.sw/ltssm/ltssm.c), 'msi' (the BFM's 3.sw/a7rc/ep_msi.h, the
# endpoint model's MSI doorbell), 'msg' (3.sw/a7rc/ep_msg.h, its Messages),
# 'dma' (3.sw/a7rc/ep_dma.h, its own requests) or 'aer' (3.sw/a7rc/ep_aer.h, its AER);
# anchor: a regex that must match one line;
# where: 'after' that line, 'before' it, or 'replace' the match.
# The 'ep' anchors are in every endpoint model: link training starts
# (InitLink or InitLinkGen), flow control is set up (initFc), the idle loop.
EP_TRAIN = r'^    InitLink(Gen)?\('
EP_FC = r'^    pcie->initFc\(\);$'
EP_LOOP = r'^        LinkIdle\(100, node\);$'

# tl-wr-recovery: the endpoint's last write of more than 1 DW, seen on its
# receiver (SetPktMonitor()); zeroed at the RC's first TS1 or TS2 after it, if
# that came within 2 us (SetOsMonitor())
MUT_WR_LOST = '''\
    // MUTANT: a write of more than 1 DW taken in the 2 us before a Recovery is lost
    static uint64_t mut_ns = 0, mut_addr = 0;
    static uint32_t mut_dw = 0;
    static int      mut_node = 0;
    mut_node = node;
    SetPktMonitor([](const pPkt_t p, const int rx, const int edb, void *) {
        if (rx && !edb && p->seq != DLLP_SEQ_ID && (GET_TLP_TYPE(p->data) & 0xdf) == TL_MWR32 && GET_TLP_LENGTH(p->data) > 1)
        {
            mut_ns   = GetLinkTimeNs(mut_node);
            mut_addr = GET_TLP_ADDRESS(p->data);
            mut_dw   = GET_TLP_LENGTH(p->data);
        }
    }, NULL, node);
    SetOsMonitor([](int type, int lane, pTS_t, void *) {
        if (lane == 0 && (type == TS1_ID || type == TS2_ID) && mut_dw)
        {
            for (uint32_t i = 0; GetLinkTimeNs(mut_node) <= mut_ns + 2000 && i < mut_dw; i++)
            {
                WriteRamWord(mut_addr + 4 * i, 0, 0, mut_node);
            }
            mut_dw = 0;
        }
    }, NULL, node);'''

# tl-be-rx: a zero-length write (1 DW, Byte Enables 0000b), seen on the
# endpoint's receiver (SetPktMonitor(), before the model takes it), written
# as all ones
MUT_ZERO_LEN = '''\
    // MUTANT: a zero-length write taken as a write of its 4 bytes
    static int mut_node = 0;
    mut_node = node;
    SetPktMonitor([](const pPkt_t p, const int rx, const int edb, void *) {
        if (rx && !edb && p->seq != DLLP_SEQ_ID && (GET_TLP_TYPE(p->data) & 0xdf) == TL_MWR32 && GET_TLP_LENGTH(p->data) == 1 &&
            (p->data[TLP_TYPE_BYTE_OFFSET + 7] & 0xff) == 0)
        {
            WriteRamWord(GET_TLP_ADDRESS(p->data), 0xffffffff, 0, mut_node);
        }
    }, NULL, node);'''

# tl-cpl-drop, tl-cpl-data, cfg-race-lost: the endpoint's memory reads, seen
# on its receiver (SetPktMonitor(), before the model takes them). A read to
# drop: the model's own memory off for it (CONFIG_DISABLE_MEM: the read goes
# to the user callback, unanswered), on again in the idle loop
MUT_CPL_DROP = '''\
    // MUTANT: the Completion of the endpoint's 40th memory read lost
    static pcieModelClass *mut_pcie = nullptr;
    static unsigned mut_n   = 0;
    static bool     mut_off = false;
    mut_pcie = pcie;
    SetPktMonitor([](const pPkt_t p, const int rx, const int edb, void *) {
        if (rx && !edb && p->seq != DLLP_SEQ_ID && (GET_TLP_TYPE(p->data) & 0xdf) == TL_MRD32 && ++mut_n == 40)
        {
            mut_pcie->configurePcie(CONFIG_DISABLE_MEM);
            mut_off = true;
        }
    }, NULL, node);'''
MUT_MEM_BACK = '''\
        if (mut_off)   // MUTANT: the model's memory on again
        {
            pcie->configurePcie(CONFIG_ENABLE_MEM);
            mut_off = false;
        }'''
MUT_CPL_DATA = '''\
    // MUTANT: memory reads 30 to 60 return a bit flipped
    static int      mut_node = 0;
    static unsigned mut_n    = 0;
    mut_node = node;
    SetPktMonitor([](const pPkt_t p, const int rx, const int edb, void *) {
        if (rx && !edb && p->seq != DLLP_SEQ_ID && (GET_TLP_TYPE(p->data) & 0xdf) == TL_MRD32 && ++mut_n >= 30 && mut_n <= 60)
        {
            uint64_t a = GET_TLP_ADDRESS(p->data) & ~3ull;
            WriteRamWord(a, ReadRamWord(a, 0, mut_node) ^ 0x00010000, 0, mut_node);
        }
    }, NULL, node);'''
MUT_CFG_RACE = '''\
    // MUTANT: a memory read within 200 ns after a Configuration Read: its Completion lost
    static pcieModelClass *mut_pcie = nullptr;
    static uint64_t mut_cfg_ns = 0;
    static int      mut_node   = 0;
    static bool     mut_off    = false;
    mut_pcie = pcie;
    mut_node = node;
    SetPktMonitor([](const pPkt_t p, const int rx, const int edb, void *) {
        if (!rx || edb || p->seq == DLLP_SEQ_ID)
        {
            return;
        }
        if (GET_TLP_TYPE(p->data) == TL_CFGRD0)
        {
            mut_cfg_ns = GetLinkTimeNs(mut_node);
        }
        else if ((GET_TLP_TYPE(p->data) & 0xdf) == TL_MRD32 && mut_cfg_ns && GetLinkTimeNs(mut_node) < mut_cfg_ns + 200)
        {
            mut_pcie->configurePcie(CONFIG_DISABLE_MEM);
            mut_off = true;
        }
    }, NULL, node);'''
# cfg-dma-lost: a Configuration Read that comes within 200 ns after the
# endpoint sent a request of its own (CfgDma()'s stream). Its Completion is
# lost: the model's memory and config space off for it, on at the next TLP in
MUT_CFG_DMA = '''\
    // MUTANT: a Configuration Read within 200 ns after the endpoint's own request: its Completion lost
    static pcieModelClass *mut_pcie = nullptr;
    static uint64_t mut_req_ns = 0;
    static int      mut_node   = 0;
    static bool     mut_off    = false;
    mut_pcie = pcie;
    mut_node = node;
    SetPktMonitor([](const pPkt_t p, const int rx, const int edb, void *) {
        if (edb || p->seq == DLLP_SEQ_ID)
        {
            return;
        }
        int type = GET_TLP_TYPE(p->data) & 0xdf;
        if (!rx)
        {
            if (type == TL_MWR32 || type == TL_MRD32)
            {
                mut_req_ns = GetLinkTimeNs(mut_node);
            }
            return;
        }
        if (mut_off)
        {
            mut_pcie->configurePcie(CONFIG_ENABLE_MEM);
            mut_off = false;
        }
        if (type == TL_CFGRD0 && mut_req_ns && GetLinkTimeNs(mut_node) < mut_req_ns + 200)
        {
            mut_pcie->configurePcie(CONFIG_DISABLE_MEM);
            mut_off = true;
        }
    }, NULL, node);'''
# cfg-c2h-wait: openCologne-PCIE's tlp_tx before the fix: no Completion passes
# a posted request at the head of the user's queue, sent after its request or
# not. Config requests that come during EP_C2H_KICK's stream (ep_dma.h) are
# held: the model's config space off for them. A write is applied at once, as
# a real endpoint does. Their Completions go once the stream stops.
MUT_C2H_DECL = '''\
// MUTANT: config Completions held while the C2H stream runs
static pcieModelClass *ep_c2h_pcie = nullptr;
static int      mut_n = 0, mut_tag[64], mut_rid[64];
static uint32_t mut_addr[64];
static bool     mut_rd[64];
static bool MutHold(const pPkt_t pkt)
{
    int type = GET_TLP_TYPE(pkt->data);
    if (!ep_c2h_on || pkt->seq == DLLP_SEQ_ID || (type != TL_CFGRD0 && type != TL_CFGWR0) || mut_n >= 64)
    {
        return false;
    }
    uint32_t addr = ((pkt->data[TLP_ADDR_OFFSET + 2] & 0xfu) << 8) | (pkt->data[TLP_ADDR_OFFSET + 3] & 0xfcu);
    if (type == TL_CFGWR0)
    {
        uint32_t v = ep_c2h_pcie->readConfigSpace(addr);
        for (int i = 0; i < 4; i++)
        {
            if ((pkt->data[TLP_BE_OFFSET] >> i) & 1)   // First DW Byte Enables
            {
                v = (v & ~(0xffu << (8 * i))) | ((uint32_t)(pkt->data[TLP_DATA_OFFSET32 + i] & 0xff) << (8 * i));
            }
        }
        ep_c2h_pcie->writeConfigSpace(addr, v);
    }
    mut_tag[mut_n]  = GET_TLP_TAG(pkt->data);
    mut_rid[mut_n]  = GET_TLP_RID(pkt->data);
    mut_addr[mut_n] = addr;
    mut_rd[mut_n++] = type == TL_CFGRD0;
    return true;
}'''
MUT_C2H_ON = '''\
    ep_c2h_pcie = pcie;   // MUTANT: config requests held
    pcie->configurePcie(CONFIG_DISABLE_MEM);'''
MUT_C2H_OFF = '''\
    pcie->configurePcie(CONFIG_ENABLE_MEM);   // MUTANT: the held Completions, now
    for (int i = 0; i < mut_n; i++)
    {
        uint32_t  v    = pcie->readConfigSpace(mut_addr[i]);
        PktData_t d[4] = {(PktData_t)(v & 0xff), (PktData_t)((v >> 8) & 0xff), (PktData_t)((v >> 16) & 0xff), (PktData_t)(v >> 24)};
        pcie->partCompletionDelay(0, mut_rd[i] ? d : NULL, CPL_SUCCESS, 0xf, 0, mut_rd[i], mut_rd[i], mut_tag[i],
                                  GetCompleterId(node) & 0xfff8, mut_rid[i], false, false, false);
    }
    mut_n = 0;'''
# tl-length-ep, tl-rsvd-ep: the endpoint's MSI (ep_msi.h) queued, its header
# changed, its LCRC computed again, sent
MSI_LINE = r'^        pcie->memWrite\(addr, msg, 4, 0, rid, SEND\);$'
MSI_DECL = (r'^#define EP_MSI_H$', 'extern "C" void CalcLcrc(PktData_t *pkt);   // MUTANT', 'after')
def msi_edit(change, what):
    return ('msi', MSI_LINE,
            '        PktData_t *mp = pcie->memWrite(addr, msg, 4, 0, rid, true);   // MUTANT: ' + what + '\n'
            '        ' + change + '\n        CalcLcrc(mp);\n        pcie->sendPacket();', 'replace')

# fc-ret-erratic: EpH2c()'s credit pace, set at each EpTxn() (every poll of
# its wait loops): a header every 16 us, none in every other 200 us
MUT_ERRATIC = '''\
static int mut_rate = 0, mut_node = 0;   // MUTANT: EpH2c()'s credits slow, stuck in every other 200 us
static void EpTxn(pcieModelClass *pcie)
{
    if (mut_rate)
    {
        const bool stuck = (GetLinkTimeNs(mut_node) / 200000) % 2;
        pcie->configurePcie(CONFIG_FC_HDR_RATE, stuck ? 0x7fffffff : mut_rate * 2);
        pcie->configurePcie(CONFIG_FC_DATA_RATE, stuck ? 0x7fffffff : mut_rate / 4);
    }
'''

# src-overflow: EpC2h() out of posted credits waits for them, then 80 us more
MUT_LATE_RESTART = '''\
        if (!TxCreditsFree(FC_POST, EP_STREAM_BYTES, node))   // MUTANT: after a credit stall, 80 us late
        {
            while (!TxCreditsFree(FC_POST, EP_STREAM_BYTES, node))
            {
                pcie->sendIdle(10);
            }
            pcie->sendIdle((GetLinkSpeed(node) == 2) ? 40000 : 20000);
        }'''

# name, the rule it must fail, needs, profile ('lite' or 'full': full where the
# rule or its stimulus is full only), edits
MUTANTS = [
    # Physical Layer
    ('pl-skp', 'PL.SKP', None, 'lite', [
        ('ep', EP_TRAIN, '    pcie->configurePcie(CONFIG_DISABLE_SKIPS);   // MUTANT: no SKP', 'before')]),
    # no SKP from the endpoint while it is in Recovery (the TX MAC of
    # openCologne-PCIE #7): SKPs off as its LTSSM enters Recovery, on in L0.
    # Only a speed change's Recovery outlasts an SKP interval: a shorter one
    # may hold none
    ('pl-skp-recovery', 'PL.SKP', 'gen2', 'lite', [
        ('ltssm', r'^        ltssm_state = start;$',
         '        if (node == 1) ConfigurePcie(CONFIG_DISABLE_SKIPS, 0, node);   /* MUTANT: no SKP in Recovery */',
         'before'),
        ('ltssm', r'^        ltssm_cur\[node\]   = LTSSM_L0;$',
         '        if (node == 1) ConfigurePcie(CONFIG_ENABLE_SKIPS, DEFAULT_SKIP_INTERVAL, node);   /* MUTANT */',
         'after')]),
    # no SKP from the endpoint while it trains again after a link down (Hot
    # Reset): its EIOS there, taken as electrical idle, must not hide the
    # missing SKPs of the training after it. SKPs off in Polling once LinkUp
    # was lost, on in L0
    ('pl-skp-train', 'PL.SKP', 'hot-reset', 'lite', [
        ('ltssm', r'^    ltssm_cur\[node\] = ltssm_state; ',
         '    if (node == 1 && ltssm_state == LTSSM_POLLING && ltssm_downs[node]) ConfigurePcie(CONFIG_DISABLE_SKIPS, 0, node);'
         '   /* MUTANT: no SKP in training again */', 'after'),
        ('ltssm', r'^        ltssm_cur\[node\]   = LTSSM_L0;$',
         '        if (node == 1) ConfigurePcie(CONFIG_ENABLE_SKIPS, DEFAULT_SKIP_INTERVAL, node);   /* MUTANT */',
         'after')]),
    ('pl-ts-fields', 'PL.TS-FIELDS', None, 'lite', [
        ('ep', EP_TRAIN, '    ConfigurePcieLtssm(CONFIG_LTSSM_TS_CTL, 0x10, node);   // MUTANT: reserved bit',
         'before')]),
    ('pl-eios-count', 'PL.EIOS', 'gen2', 'lite', [
        ('ltssm', r'for \(int i = 0; i < ltssm_cur_gen\[node\]; i\+\+\)',
         'for (int i = 0; i < 1; i++)   /* MUTANT: one EIOS at any rate */', 'replace')]),
    ('pl-eios-idle', 'PL.EIOS', 'gen2', 'lite', [
        ('ltssm', r'SendIdle\(idle_us \* ticks_us, node\);',
         'SendIdle(100, node);   /* MUTANT: idle too short */', 'replace')]),
    ('pl-eios-lock', 'PL.EIOS', 'gen2', 'lite', [
        ('ltssm', re.escape('timeout  = ltssm_rcvrlock_us[node] * SYMCLK_TICKS_PER_US(ltssm_cur_gen[node]) / TS_TICKS;'),
         'timeout  = (ltssm_cur_gen[node] == 2) ? 4 : ltssm_rcvrlock_us[node] * SYMCLK_TICKS_PER_US(1) / TS_TICKS;'
         '   /* MUTANT: RcvrLock at 5.0 GT/s gives up long before 24 ms */', 'replace')]),
    # the endpoint's first Recovery.Idle timeout goes to Detect, not
    # Recovery.RcvrLock (upstream's LTSSM; openCologne-PCIE #34)
    ('pl-idle-to', 'PL.IDLE-TO', 'idle-to', 'lite', [
        ('ltssm', r'^            if \(!ltssm_idle_to_rlock\[node\]\)$',
         '            if (node != 1 && !ltssm_idle_to_rlock[node])   /* MUTANT: the endpoint to Detect at once */',
         'replace')]),
    # the endpoint's own training counts: fewer TS1 in Polling.Active, fewer TS2
    # after one received in Polling.Configuration, Configuration.Complete and
    # Recovery.RcvrCfg, too few Idle data symbols before its first DLLP
    ('pl-ts-count-poll', 'PL.TS-COUNT', None, 'lite', [
        ('ltssm', re.escape('(i < ltssm_poll_tx_count[node])'),
         '(i < (node == 1 ? 1000 : ltssm_poll_tx_count[node]))   /* MUTANT: 1000 TS1 */', 'replace')]),
    ('pl-ts-count-pcfg', 'PL.TS-COUNT', None, 'lite', [
        ('ltssm', re.escape('} while((ts2_count[0] < 8) || (i < 16));'),
         '} while((ts2_count[0] < 8) || (i < (node == 1 ? 4 : 16)));   /* MUTANT: 4 TS2 */', 'replace')]),
    ('pl-ts-count-complete', 'PL.TS-COUNT', None, 'lite', [
        ('ltssm', re.escape('(rc ? A7RC_COMPLETE_TS2 : 16)'), '(rc ? A7RC_COMPLETE_TS2 : 4 /* MUTANT */)', 'replace')]),
    ('pl-ts-count-rcvrcfg', 'PL.TS-COUNT', None, 'lite', [
        ('ltssm', re.escape('rc ? A7RC_CFG_IDLE_TS2 : 16'), 'rc ? A7RC_CFG_IDLE_TS2 : 4 /* MUTANT */', 'replace')]),
    ('pl-ts-count-cfg-idle', 'PL.TS-COUNT', 'idle-count', 'lite', [
        ('ltssm', re.escape('} while(i < idle_n || !rx_8);'),
         '} while(node == 1 ? i < 1 : (i < idle_n || !rx_8));   /* MUTANT: L0 after 1 Idle symbol */',
         'replace')]),
    ('pl-ts-count-rec-idle', 'PL.TS-COUNT', 'idle-count', 'lite', [
        ('ltssm', re.escape('} while(i < more || !rx_8);'),
         '} while(node == 1 ? i < 1 : (i < more || !rx_8));   /* MUTANT: L0 after 1 Idle symbol */',
         'replace')]),
    ('pl-eios-gen1', 'PL.EIOS', 'gen1-rc', 'lite', [
        ('ltssm', re.escape('to_speed = directed && (ltssm_cur_gen[node] > 1 || '
                            '(ltssm_rate[node] & partner & TS_DATA_RATE_5G));'),
         'to_speed = directed;   /* MUTANT: Recovery.Speed at 2.5 GT/s without 5.0 GT/s (issue 47) */',
         'replace')]),
    # Data Link Layer: the hooks of pcievhost-speed.patch, from the endpoint
    ('dl-lcrc', 'DL.LCRC', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_TX_BAD_LCRC, node);   // MUTANT: a TLP with a bad LCRC', 'after')]),
    ('dl-dllp-crc', 'DL.DLLP-CRC', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_TX_BAD_DLLP, node);   // MUTANT: a DLLP with a bad CRC', 'after')]),
    ('dl-nak', 'DL.NAK', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_NAK_NEXT, node);   // MUTANT: Naks a good TLP', 'after')]),
    ('dl-ack-lat', 'DL.ACK-LAT', None, 'lite', [
        ('ep', EP_FC, '    pcie->configurePcie(CONFIG_ENABLE_ACK, 5000);   // MUTANT: Acks 5000 ticks late',
         'after')]),
    ('dl-dup', 'DL.REPLAY', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_TX_DUP, node);   // MUTANT: a TLP sent again, no Nak, no timeout',
         'after'),
        ('ep', EP_LOOP, '        SendDuplicate(node);   // MUTANT', 'after')]),
    # Transaction Layer: an endpoint that sends no error Message (ep_err_msg.h)
    ('tl-err-msg', 'TL.ERR-MSG', None, 'full', [
        ('ep', r'^        EpErrMsg\(pcie, node\);$', '        // MUTANT: no error Messages', 'replace')]),
    # Flow control
    ('fc-update', 'FC.UPDATE-PERIOD', None, 'lite', [
        ('ep', EP_FC, '    HoldFc(50000, node);   // MUTANT: no UpdateFC for 50000 ticks (100 us at Gen2)', 'after')]),
    # A credit leak: a TLP's data credits counted in 5 bits, so a 512-byte
    # write's 32 never come back (MPS 512: make MPS=512); one credit too many
    ('fc-leak', 'FC.LEAK', 'mps512', 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_FC_LEAK, node);   // MUTANT: data credits counted in 5 bits', 'after')]),
    ('fc-over', 'FC.OVER', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_FC_OVER, node);   // MUTANT: a posted header credit more than advertised', 'after')]),
    # A slow consumer that is not steady (CASE=bar-dma): posted credits freed
    # every 16 us, but none in every other 200 us. FC.RETURN-10US takes the
    # slow pace as a note; a wait over 8 times it fails
    ('fc-ret-erratic', 'FC.RETURN-10US', 'bar-dma', 'lite', [
        ('dma', r'^static void EpTxn\(pcieModelClass \*pcie\)\n\{\n', MUT_ERRATIC, 'replace'),
        ('dma', r'^    pcie->configurePcie\(CONFIG_FC_DATA_RATE, rate / 8\);$', '    mut_rate = rate;   // MUTANT\n    mut_node = node;',
         'after'),
        ('dma', r'^    pcie->configurePcie\(CONFIG_FC_HDR_RATE, DEFAULT_HFC_CONSUMPTION_RATE\);$', '    mut_rate = 0;   // MUTANT',
         'before')]),
    # MSI (the endpoint model's doorbell, ep_msi.h)
    ('tl-msi', 'TL.MSI', None, 'lite', [
        ('msi', r'^        pcie->memWrite\(EP_MSI_MARKER, mark, 4, 0, rid, SEND\);$',
         '        // MUTANT: the marker after the MSI', 'replace'),
        ('msi', r'^        if \(!EpMsiDue\(pcie, ptr, addr, data, rid, node\)\)$',
         '        EpMsiDue(pcie, ptr, addr, data, rid, node);   // MUTANT: the MSI first\n'
         '        pcie->memWrite(EP_MSI_MARKER, mark, 4, 0, rid, SEND);', 'before')]),
    # MSI Enable ignored once the host set a Message Address: the MSIs
    # waiting for credits still go after MSI Enable 0 (Msi()). Before an
    # address is set, its MSIs would go nowhere the checker can see
    ('tl-msi-en', 'TL.MSI', None, 'lite', [
        ('msi', re.escape('on   = en && '),
         'on   = (ctl & 0xff) == 0x05 && pcie->readConfigSpace(ptr + 4) && /* MUTANT: MSI Enable ignored */ ', 'replace'),
        ('msi', re.escape('addr = en ? '), 'addr = on ? ', 'replace'),
        ('msi', re.escape('data = en ? '), 'data = on ? ', 'replace'),
        ('msi', re.escape('(pcie->readConfigSpace(ptr) & 0x00010000) && '),
         'pcie->readConfigSpace(ptr + 4) && /* MUTANT: MSI Enable ignored */ ', 'replace'),
        ('msi', r'^    if \(!\(pcie->readConfigSpace\(ptr\) & 0x00010000\)\)$', '    if (false)   /* MUTANT: MSI Enable 0 drops none */',
         'replace')]),
    # Messages (the endpoint model's ep_msg.h): no PME_TO_Ack; Set_Slot_Power_Limit
    # captured with value and scale swapped
    ('tl-pme-ack', 'TL.PME-ACK', None, 'full', [
        ('ep', r'^        EpMsg\(pcie, node\);$', '        // MUTANT: no PME_TO_Ack', 'replace')]),
    ('cfg-slot-pwr', 'CFG.SLOT-PWR', None, 'full', [
        ('msg', re.escape('(value << 18) | (scale << 26)'), '(scale << 18) | (value << 26)   /* MUTANT */',
         'replace')]),
    # Requests the endpoint must not carry out: with the memory space off, and
    # Malformed TLPs, taken as good (pcievhost-speed.patch's broken receivers)
    ('tl-ur-state', 'TL.UR-STATE', None, 'full', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_UR_STATE_OK, node);   // MUTANT: memory requests with Memory Space Enable 0 or in D3hot',
         'after')]),
    ('tl-malformed', 'TL.MALFORMED', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_MALFORMED_OK, node);   // MUTANT: an undefined Type or over MPS taken', 'after')]),
    # ... and a good TLP with a digest (TD 1) dropped as Malformed
    ('tl-digest-rx', 'TL.DIGEST-RX', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_DIGEST_MAL, node);   // MUTANT: a TLP with TD 1 dropped as Malformed', 'after')]),
    # The endpoint as Requester (ep_dma.h): a UR Completion sets no Received Master Abort
    ('tl-cpl-rx', 'TL.CPL-RX', None, 'lite', [
        ('dma', re.escape('ep_cpl_status |= 0x20000000u;'), 'ep_cpl_status |= 0;   /* MUTANT */', 'replace')]),
    # Its transmitter: Idle data between its TS1 in Polling.Active (ltssm.c)
    ('pl-os-only', 'PL.OS-ONLY', None, 'lite', [
        ('ltssm', r'^        SendTs\(TS1_ID, PAD, PAD, ltssm_n_fts\[node\], ltssm_ts_ctl\[node\], gen & 0x4, node\);$',
         '        if (node == 1) SendIdle(2, node);   /* MUTANT: Idle data between TS1 */', 'after')]),
    # Its receiver: SKP Ordered Sets of 3 SKP only; a TS cut short counted; a
    # framing error dropped without a Nak
    ('pl-skp-rx', 'PL.SKP-RX', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_SKP_STRICT, node);   // MUTANT: an SKP Ordered Set but of 3 SKP: a Nak', 'after')]),
    # ... an SKP Ordered Set right behind another one: a Nak (SkpPhase() sends two)
    ('pl-skp-b2b', 'PL.SKP-RX', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_SKP_B2B, node);   // MUTANT: two SKP Ordered Sets back to back: a Nak', 'after')]),
    ('pl-ts-short', 'PL.TS-SHORT', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_TS_SHORT, node);   // MUTANT: a TS cut short counted', 'after')]),
    ('pl-framing-rx', 'PL.FRAMING-RX', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_FRAME_NO_NAK, node);   // MUTANT: no Nak for a framing error', 'after')]),
    # Flow control: TLPs past the RC's credits (the RC's InitFC variants, make INITFC=N)
    ('fc-ep-credits', 'FC.EP-CREDITS', None, 'lite', [
        ('ep', EP_FC, '    SetTxFcIgnore(true, node);   // MUTANT: past the RC\'s credits', 'after')]),
    # A TLP in progress when the link leaves L0 is lost: a write of more than
    # 1 DW the endpoint took in the 2 us before a Recovery never lands (its data
    # 0). Only the tester's RetrainBurst() retrains with such writes in flight;
    # Retrain()'s are 1 DW
    ('tl-wr-recovery', 'TL.ORDER', None, 'lite', [
        ('ep', EP_FC, MUT_WR_LOST, 'after')]),
    # Link down (Hot Reset, Disabled, Loopback, L2/L3 Ready): the retry buffer and
    # sequence numbers kept (pcievhost-speed.patch's broken Data Link Layer); the
    # Function not reset (ep_msg.h)
    ('dl-down', 'DL.DOWN', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_DLL_KEEP, node);   // MUTANT: the retry buffer and sequence numbers kept', 'after')]),
    ('cfg-reset', 'CFG.RESET', None, 'lite', [
        ('msg', re.escape('    EpCfgRestore("LinkUp lost (DL_Down, 2.9.1, 6.6.1)");'), '    // MUTANT: no Function reset on LinkUp lost',
         'replace')]),
    # D3hot to D0 with No_Soft_Reset 0 (the mutant clears it): no Function reset
    ('cfg-d0-reset', 'CFG.RESET', None, 'lite', [
        ('msg', r'^                ep_pm_reg = ptr \+ 4;$',
         '                pcie->writeConfigSpace(ep_pm_reg, pcie->readConfigSpace(ep_pm_reg) & ~8u); ep_cfg_reset[ep_pm_reg / 4] &= ~8u;   // MUTANT: No_Soft_Reset 0',
         'after'),
        ('msg', re.escape('if (ep_ps == 3 && ps == 0 && !(pmcsr & 8))'), 'if (false)   /* MUTANT: D3hot to D0 without the reset */',
         'replace')]),
    # The directed states: the bit in the RC's TS1s ignored in Recovery.Idle (ltssm.c)
    ('pl-hot-reset', 'PL.HOT-RESET', 'hot-reset', 'lite', [
        ('ltssm', re.escape('ctl_run[k] = (ts_status.control & bit[k]) ? ctl_run[k] + ts1_count[0] : 0;'),
         'ctl_run[k] = ((ts_status.control & bit[k]) && !(node == 1 && k == 0)) ? ctl_run[k] + ts1_count[0] : 0;   /* MUTANT */',
         'replace')]),
    ('pl-disabled', 'PL.DISABLED', None, 'full', [
        ('ltssm', re.escape('ctl_run[k] = (ts_status.control & bit[k]) ? ctl_run[k] + ts1_count[0] : 0;'),
         'ctl_run[k] = ((ts_status.control & bit[k]) && !(node == 1 && k == 1)) ? ctl_run[k] + ts1_count[0] : 0;   /* MUTANT */',
         'replace')]),
    ('pl-loopback', 'PL.LOOPBACK', 'loopback', 'full', [
        ('ltssm', re.escape('ctl_run[k] = (ts_status.control & bit[k]) ? ctl_run[k] + ts1_count[0] : 0;'),
         'ctl_run[k] = ((ts_status.control & bit[k]) && !(node == 1 && k == 2)) ? ctl_run[k] + ts1_count[0] : 0;   /* MUTANT */',
         'replace')]),
    # PM (ep_msg.h): no L1 in D3hot; PM_Enter_* with TLPs not Acked; no L2/L3
    # Ready; L1 left through Detect (ltssm.c)
    ('pm-l1-entry', 'PM.L1-ENTRY', None, 'full', [
        ('msg', re.escape('if (ps && tx_idle && GetLinkTimeNs(node) >= ep_l1_after)'), 'if (false)   /* MUTANT: no L1 in D3hot */',
         'replace')]),
    ('pm-l1-seq', 'PM.L1-SEQ', None, 'full', [
        ('msg', re.escape('bool tx_idle = GetTxIdle(node) && !GetTxTlpQueued(node);'),
         'bool tx_idle = true;   /* MUTANT: PM_Enter_* with its TLPs not Acked */', 'replace')]),
    ('pm-l23', 'PM.L23', None, 'full', [
        ('msg', re.escape('if (ep_l23_due && tx_idle)'), 'if (false)   /* MUTANT: no L2/L3 Ready */', 'replace')]),
    ('pl-l1-exit', 'PL.L1-EXIT', None, 'full', [
        ('ltssm', re.escape('start                  = (ltssm_rest[node] == LTSSM_L1) ? LTSSM_RECOVERY : LTSSM_DETECT;'),
         'start                  = (ltssm_rest[node] == LTSSM_L1 && node != 1) ? LTSSM_RECOVERY : LTSSM_DETECT;   /* MUTANT */',
         'replace')]),
    # Receive rules (pcievhost-speed.patch's broken receivers): a Type 0 Cfg to a
    # Device Number but 0 a UR; a reserved header bit Malformed; an Ack with
    # reserved bits dropped; a PM Message on TC 1-7 taken
    ('cfg-dev-num', 'CFG.DEV-NUM', None, 'full', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_CFG_DEV0_ONLY, node);   // MUTANT: Type 0 Cfg to a Device Number but 0: UR', 'after')]),
    ('tl-rsvd-rx', 'TL.RSVD-RX', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_RSVD_STRICT, node);   // MUTANT: a reserved header bit set: Malformed', 'after')]),
    ('dl-rsvd-rx', 'DL.RSVD-RX', None, 'lite', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_DLLP_RSVD_STRICT, node);   // MUTANT: an Ack with reserved bits dropped', 'after')]),
    ('tl-msg-tc', 'TL.MALFORMED', None, 'full', [
        ('ep', EP_FC, '    InjectFault(FAULT_RX_MSG_TC_OK, node);   // MUTANT: a PM Message on TC 1-7 taken', 'after')]),
    # Rx_L0s: an EIOS in L0 taken for a Recovery (ltssm.c)
    ('pl-rx-l0s', 'PL.RX-L0S', None, 'full', [
        ('ltssm', re.escape('            if (!ts1_count[0] && !ts2_count[0])\n            {\n                n = (left'),
         '            if (node == 1) { uint32_t m_idl[MAX_LINK_WIDTH]; ReadEventCount(IDL, m_idl, node); ts1_count[0] |= m_idl[0]; }'
         '   /* MUTANT: an EIOS in L0 taken for a Recovery */\n            if (!ts1_count[0] && !ts2_count[0])\n            {\n'
         '                n = (left', 'replace')]),
    # Polling.Compliance without the compliance pattern (ltssm.c; make COMPLIANCE=1)
    ('pl-compliance', 'PL.COMPLIANCE', 'compliance', 'full', [
        ('ltssm', re.escape('                SendCompliance(1, node);'), '                SendIdle(4, node);   /* MUTANT: no compliance pattern */',
         'replace')]),
    # AER (ep_aer.h, CASE=aer): a Bad TLP not logged; Correctable Status not
    # RW1C; the First Error Pointer one bit off; an Advisory Non-Fatal case
    # (Unexpected Completion, RBER) sets its Uncorrectable bit while masked
    ('cfg-aer-bit', 'CFG.AER', 'aer', 'lite', [
        ('aer', r'^    if \(!set\[0\] && !set\[1\]\)$', '    set[0] &= ~(1u << AER_COR_BAD_TLP);   /* MUTANT: Bad TLP not logged */',
         'before')]),
    ('cfg-aer-rw1c', 'CFG.AER', 'aer', 'lite', [
        ('aer', re.escape('    WriteConfigSpaceW1c(p + 0x10, EP_AER_COR_SUP, node);'), '    /* MUTANT: Correctable Status read-only */',
         'replace')]),
    ('cfg-aer-fep', 'CFG.AER', 'aer', 'lite', [
        ('aer', re.escape('(cap & ~0x1fu) | (uint32_t)first'), '(cap & ~0x1fu) | (uint32_t)(first + 1)   /* MUTANT */', 'replace')]),
    ('cfg-aer-anf', 'CFG.AER', 'aer', 'lite', [
        ('aer', re.escape('            set[1] &= ~(advs & ~EP_AER_UNC_SEV);'),
         '            /* MUTANT: the Uncorrectable bit set while Advisory Non-Fatal is masked */', 'replace')]),
    # The endpoint as Requester (ep_dma.h): its Completion Timeout under 50 us;
    # a tag used again while its read is outstanding; tags 32-63 without
    # Extended Tag Field Enable
    ('tl-cpl-to', 'TL.CPL-TO', None, 'lite', [
        ('dma', re.escape('#define EP_CPL_TO_NS  100000'), '#define EP_CPL_TO_NS  20000   /* MUTANT: under 50 us */', 'replace')]),
    # (the reads of CplRx() and CplTimeout(): they run also where the DMA
    # stage does not, DMA=0)
    ('tl-req-tag', 'TL.REQ-TAG', None, 'lite', [
        ('dma', re.escape('pcie->memRead(EP_CPL_BASE + t * 0x1000u, EP_CPL_BYTES, t, rid, SEND);'),
         'pcie->memRead(EP_CPL_BASE + t * 0x1000u, EP_CPL_BYTES, t & 3, rid, SEND);   /* MUTANT: read 4 on the tag of read 0 */',
         'replace')]),
    ('tl-req-tag-ext', 'TL.REQ-TAG', None, 'lite', [
        ('dma', re.escape('#define EP_CTO_TAG    5'), '#define EP_CTO_TAG    0x25   /* MUTANT: a tag over 31 */', 'replace')]),
    # The endpoint as Completer: a zero-length write taken as a write of its 4 bytes
    ('tl-be-rx', 'TL.BE-RX', None, 'lite', [
        ('ep', EP_FC, MUT_ZERO_LEN, 'after')]),
    # MSI (ep_msi.h): the Message Upper Address ignored
    ('tl-msi-64', 'TL.MSI-64', None, 'lite', [
        ('msi', re.escape('(b64 ? (uint64_t)pcie->readConfigSpace(ptr + 8) << 32 : 0)'), '0 /* MUTANT: Message Upper Address ignored */',
         'replace')]),
    # Its configuration: BAR0 prefetchable and 32-bit
    ('cfg-bar-pf', 'CFG.BAR-PF', None, 'lite', [
        ('ep', r'type0\.type0_struct\.bar\[0\] += 0x00000000;', 'type0.type0_struct.bar[0] = 0x00000008; /* MUTANT: prefetchable, 32-bit */',
         'replace')]),
    # The endpoint's writes (ep_dma.h, EP_PASS_KICK): a block counted before its
    # write is queued, so a read of the count passes it (D2a)
    ('tl-cpl-pass', 'TL.CPL-PASS', None, 'lite', [
        ('dma', re.escape('pcie->writeRamWord(bar0 + EP_PASS_COUNT, b + 1);'),
         'pcie->writeRamWord(bar0 + EP_PASS_COUNT, (b + 2 > EP_PASS_N) ? EP_PASS_N : b + 2);   /* MUTANT: counted before its write */',
         'replace')]),
    # Device Control: Max_Read_Request_Size 1024 bytes at reset; its reads
    # (ep_dma.h, EP_MRRS_KICK) ignore Max_Read_Request_Size
    ('cfg-dev-ctl', 'CFG.DEV-CTL', None, 'lite', [
        ('ep', re.escape('pcie_caps.pcie_caps_struct.device_control = 0x2810;'),
         'pcie_caps.pcie_caps_struct.device_control = 0x3810; /* MUTANT: MRRS 1024 at reset */', 'replace')]),
    ('tl-mrrs', 'TL.LENGTH', None, 'lite', [
        ('dma', re.escape('uint32_t mrrs = 128u << (((dc >> 12) & 7) > 5 ? 5 : ((dc >> 12) & 7));'),
         'uint32_t mrrs = 512;   /* MUTANT: Max_Read_Request_Size ignored */', 'replace')]),
    # The cheap register and attribute rules: No Snoop on an MSI (ep_msi.h); the
    # read of EP_CTO_KICK on TC1 (ep_dma.h); Min_Gnt 1; Extended Tag Field
    # Enable read-write though not supported; Transactions Pending never set;
    # Common Clock Configuration hardwired 0; Data Link Layer Link Active set
    # without its Reporting Capable; Target Link Speed 8 GT/s at reset
    ('tl-req-attr', 'TL.REQ-ATTR', None, 'lite', [
        ('msi', r'^#ifndef EP_MSI_CONSTANTS_ONLY', 'void CalcLcrc(PktData_t *pkt);   /* MUTANT */', 'after'),
        ('msi', r'^        pcie->memWrite\(addr, msg, 4, 0, rid, SEND\);$',
         '        { PktData_t *mp = pcie->memWrite(addr, msg, 4, 0, rid, QUEUE); mp[TLP_TYPE_BYTE_OFFSET + 2] |= 0x10; '
         'CalcLcrc(mp); pcie->sendPacket(); }   // MUTANT: No Snoop on an MSI', 'replace')]),
    ('tl-req-tc', 'TL.REQ-TC', None, 'lite', [
        ('dma', r'^static PktData_t ep_dma_buf\[', 'void CalcLcrc(PktData_t *pkt);   /* MUTANT */', 'before'),
        ('dma', re.escape('pcie->memRead(EP_CTO_BASE, EP_CPL_BYTES, EP_CTO_TAG, rid, SEND);'),
         '{ PktData_t *mp = pcie->memRead(EP_CTO_BASE, EP_CPL_BYTES, EP_CTO_TAG, rid, QUEUE); mp[TLP_TYPE_BYTE_OFFSET + 1] |= 0x10; '
         'CalcLcrc(mp); pcie->sendPacket(); }   /* MUTANT: on TC1 */', 'replace')]),
    ('cfg-pci-compat', 'CFG.PCI-COMPAT', None, 'lite', [
        ('ep', EP_FC, '    pcie->writeConfigSpace(0x3c, pcie->readConfigSpace(0x3c) | 0x00010000);   // MUTANT: Min_Gnt 1', 'after')]),
    ('cfg-dev-cap', 'CFG.DEV-CAP', None, 'lite', [
        ('ep', re.escape('pcie_caps_mask.pcie_caps_struct.device_control = 0x8300;'),
         'pcie_caps_mask.pcie_caps_struct.device_control = 0x8200; /* MUTANT: Extended Tag Field Enable RW, not supported */',
         'replace')]),
    ('cfg-txn-pending', 'CFG.TXN-PENDING', None, 'lite', [
        ('dma', re.escape('#define EP_TXN_PENDING 0x00200000u'), '#define EP_TXN_PENDING 0u   /* MUTANT: never set */', 'replace')]),
    # Transactions Pending set with a read out, never cleared: TxnPend() reads
    # it with none outstanding, Bus Master Enable 0 (no request may follow)
    ('cfg-txn-sticky', 'CFG.TXN-PENDING', 'txn-pend', 'lite', [
        ('dma', re.escape('pcie->writeConfigSpace(ptr + 8, (ds & ~0x00200000u) | (pend ? EP_TXN_PENDING : 0));'),
         'pcie->writeConfigSpace(ptr + 8, ds | (pend ? EP_TXN_PENDING : 0));   /* MUTANT: never cleared */', 'replace')]),
    # Stage goals (GOAL.<stage>, Goal() in VUserMain2.cpp): the endpoint still
    # correct, but the stage's point never reached. No checker rule can fail
    ('goal-dma', 'GOAL.dma', 'goal-dma', 'lite', [
        ('dma', r'^        pcie->memWrite\(EP_DMA_BASE \+ b \* EP_DMA_BYTES, ep_dma_buf\[b\], EP_DMA_BYTES, 0, rid, SEND\);$',
         '        if (b == 0) idle(25000, node);   /* MUTANT: starts after the hold, never out of posted credits */',
         'before')]),
    ('goal-msi', 'GOAL.msi', 'goal-msi', 'lite', [
        ('msi', r'^        pcie->memWrite\(EP_MSI_MARKER, mark, 4, 0, rid, SEND\);$',
         '        { static int m = 0; if (++m == 2) LinkIdle(25000, node); }   '
         '/* MUTANT: the burst starts after the hold, never out of posted credits */', 'before')]),
    ('goal-cpl-pass', 'GOAL.cpl-pass', 'goal-cpl-pass', 'lite', [
        ('dma', re.escape('pcie->writeRamWord(bar0 + EP_PASS_COUNT, b + 1);'),
         'if (b + 1 == EP_PASS_N) pcie->writeRamWord(bar0 + EP_PASS_COUNT, b + 1);   /* MUTANT: counted at the end only */',
         'replace')]),
    ('goal-bme-dma', 'GOAL.bme-dma', 'bme-dma', 'lite', [
        ('dma', r'^        while \(r < k && ep_stream_left\[r % EP_STREAM_SLOTS\] <= 0 && TxCreditsFree\(FC_NONPOST, 0, node\)\)$',
         '        while (false && r < k)   /* MUTANT: no reads, none waits for credits */', 'replace')]),
    # An MSI waiting at Bus Master Enable 0 (ep_msi.h, CASE=txn-pend, TxnMsi()):
    # lost; sent while the bit is 0; or the marker of a ring at Bus Master
    # Enable 0 dropped but its MSI kept
    ('tl-msi-bme-lost', 'TL.MSI-BME', 'txn-pend', 'lite', [
        ('msi', r'^    if \(!\(pcie->readConfigSpace\(ptr\) & 0x00010000\)\)$',
         '    if (!EpMsiOn(pcie, ptr))   /* MUTANT: Bus Master Enable 0 drops them too */', 'replace')]),
    ('tl-msi-bme-early', 'TL.MSI-BME', 'txn-pend', 'lite', [
        ('msi', r'^    while \(ep_msi_due && EpMsiOn\(pcie, ptr\) && TxCreditsFree\(FC_POST, 4, node\)\)$',
         '    while (ep_msi_due && (pcie->readConfigSpace(ptr) & 0x00010000) && TxCreditsFree(FC_POST, 4, node))   '
         '/* MUTANT: sent at Bus Master Enable 0 */', 'replace')]),
    ('tl-msi-bme-nodata', 'TL.MSI-BME', 'txn-pend', 'lite', [
        ('msi', r'^            continue;                           // MSI or Bus Master Enable off$',
         '            ep_msi_due += en;   /* MUTANT: its marker dropped, its MSI kept */\n            continue;', 'replace')]),
    # Data dropped before its MSI was asked for (ep_msi.h's Writer, CASE=txn-pend,
    # TxnMsiDrop()): the Writer's MSI sent all the same; one drop bit for all
    # sources, so the Writer's drop costs a doorbell its MSI
    ('tl-msi-bme-drop', 'TL.MSI-BME', 'txn-pend', 'lite', [
        ('msi', r'^    const bool lost = ep_wr_lost;$',
         '    const bool lost = false;   /* MUTANT: the Writer\'s MSI after its data was dropped */', 'replace')]),
    ('tl-msi-bme-cross', 'TL.MSI-BME', 'txn-pend', 'lite', [
        ('msi', r'^        // wait behind it\n        ep_msi_due\+\+;$',
         '        // wait behind it\n        if (ep_wr_lost) ep_wr_lost = false; else ep_msi_due++;   /* MUTANT: one drop bit for all sources */',
         'replace')]),
    # The endpoint's drop count (ep_dma.h, EP_BME_DROPS) never counts
    ('dma-bme-drops', 'DMA.BME-DROPS', 'txn-pend', 'lite', [
        ('dma', re.escape('const uint32_t n = ((v >> 8) & 0xff) + dropped;'),
         'const uint32_t n = (v >> 8) & 0xff;   /* MUTANT: dropped reads not counted */', 'replace')]),
    ('cfg-link-ctl', 'CFG.LINK-CTL', None, 'lite', [
        ('ep', re.escape('pcie_caps_mask.pcie_caps_struct.link_control   = 0xfd34;'),
         'pcie_caps_mask.pcie_caps_struct.link_control   = 0xfd74; /* MUTANT: Common Clock Configuration hardwired 0 */',
         'replace')]),
    ('cfg-link-sts', 'CFG.LINK-STS', None, 'lite', [
        ('ep', r'^        LinkIdle\(100, node\);$',
         '        pcie->writeConfigSpace(0x50, pcie->readConfigSpace(0x50) | 0x20000000);   // MUTANT: Data Link Layer Link Active',
         'before')]),
    # Link Status with the wrapper's lanes, not the trained width: shows on a
    # link narrower than the wrapper only
    ('cfg-link-width', 'CFG.LINK', 'narrow', 'lite', [
        ('ep', re.escape('((GetLinkWidth(node) & 0x3f) << 4)'),
         '((ep_lanes & 0x3f) << 4) /* MUTANT: the wrapper\'s lanes */', 'replace')]),
    ('cfg-v2-regs', 'CFG.V2-REGS', None, 'lite', [
        # Target Link Speed at reset, whatever the endpoint model sets (EP_GEN, 0x0001)
        ('ep', r'pcie_caps\.pcie_caps_struct\.link_control2 += [^;]+;',
         'pcie_caps.pcie_caps_struct.link_control2  = 0x0003; /* MUTANT: 8 GT/s */', 'replace')]),
    # PERST# ignored: the endpoint model's LTSSM and Data Link Layer go on
    # through it (its PIPE wrapper is reset, the line idle), in L0 after it
    ('pl-perst', 'PL.PERST', 'perst', 'lite', [
        ('ltssm', re.escape('return (rst & 1) || fell;'), 'return node != 1 && ((rst & 1) || fell);   /* MUTANT: PERST# ignored */',
         'replace')]),
    # An endpoint that never goes to Recovery: not on its partner's TS1/TS2
    # in L0, not on its own REPLAY_NUM rollover (make NOISE=20 GEN=1 MPS=128:
    # the tester's line noise; GEN=1, as the change to Gen2 needs a Recovery;
    # MPS=128, so that 20 us holds four replay timers, see Noise())
    ('pl-noise', 'PL.NOISE', 'noise', 'lite', [
        ('ltssm', re.escape('            if (!ts1_count[0] && !ts2_count[0])\n            {\n                n = (left'),
         '            if (node == 1 || (!ts1_count[0] && !ts2_count[0]))   /* MUTANT: no Recovery on TS1 */\n            {\n'
         '                n = (left', 'replace'),
        ('ltssm', re.escape('void RetrainLink(const int node)\n{\n    ltssm_retrain_req[node] = true;'),
         'void RetrainLink(const int node)\n{\n    ltssm_retrain_req[node] = node != 1;   /* MUTANT: no retraining */', 'replace')]),
    # The same endpoint against the Recovery bursts (CASE=rec-burst): it does
    # not follow the RC's TS1s (REC_MODE=ts1 GEN=1)
    ('pl-rec-burst', 'PL.NOISE', 'rec-burst', 'lite', [
        ('ltssm', re.escape('            if (!ts1_count[0] && !ts2_count[0])\n            {\n                n = (left'),
         '            if (node == 1 || (!ts1_count[0] && !ts2_count[0]))   /* MUTANT: no Recovery on TS1 */\n            {\n'
         '                n = (left', 'replace')]),
    # Planted bugs of the self-test (make mutants SELFTEST_BUG=<name>; README)
    ('tl-cpl-drop', 'TL.CPL-ALL', None, 'lite', [
        ('ep', EP_FC, MUT_CPL_DROP, 'after'), ('ep', EP_LOOP, MUT_MEM_BACK, 'after')]),
    ('tl-cpl-data', 'TL.ORDER', None, 'lite', [
        ('ep', EP_FC, MUT_CPL_DATA, 'after')]),
    ('tl-length-ep', 'TL.LENGTH', None, 'lite', [
        ('msi',) + MSI_DECL, msi_edit('mp[TLP_TYPE_BYTE_OFFSET + 3] = 2;', 'its MSI with Length 2, 1 DW sent')]),
    ('tl-rsvd-ep', 'TL.RSVD', None, 'lite', [
        ('msi',) + MSI_DECL, msi_edit('mp[TLP_TYPE_BYTE_OFFSET + 1] |= 0x80;', 'its MSI with a reserved header bit set')]),
    ('cfg-race-lost', 'TL.CPL-ALL', 'cfg-race', 'lite', [
        ('ep', EP_FC, MUT_CFG_RACE, 'after'), ('ep', EP_LOOP, MUT_MEM_BACK, 'after')]),
    ('cfg-dma-lost', 'TL.CPL-ALL', 'cfg-dma', 'lite', [
        ('ep', EP_FC, MUT_CFG_DMA, 'after')]),
    ('cfg-c2h-wait', 'TL.CPL-WAIT', 'cfg-c2h', 'lite', [
        ('dma', r'^static bool EpDmaCpl\(const pPkt_t pkt\)$', MUT_C2H_DECL, 'before'),
        ('dma', r'^    if \(pkt->seq != DLLP_SEQ_ID && EpStreamIn\(pkt\)\)$', '    if (MutHold(pkt))\n    {\n        return true;\n    }',
         'before'),
        ('dma', r'^    ep_c2h_on = true;$', MUT_C2H_ON, 'after'),
        ('dma', r'^    ep_c2h_on = false;$', MUT_C2H_OFF, 'after')]),
    # Producer and consumer (ep_dma.h, EP_PC_KICK): the count moves before the
    # block is queued, so a read's Completion passes the data (D2a); or the
    # flag goes before the data (A2a)
    ('order-pc-cpl', 'TL.ORDER-PC', 'order-pc', 'lite', [
        ('dma', r'^        for \(uint32_t o = 0; o < bytes;\)$',
         '        pcie->writeRamWord(bar0 + EP_PC_COUNT, ep_pc_k + 1);   /* MUTANT: counted before its block */\n'
         '        pcie->writeConfigSpace(EP_PC_CFG, ep_pc_k + 1);', 'before')]),
    ('order-pc-flag', 'TL.ORDER-PC', 'order-pc', 'lite', [
        ('dma', r'^        for \(uint32_t o = 0; o < bytes;\)$',
         '        {   /* MUTANT: the flag before its block */\n'
         '            uint32_t  m    = ep_pc_k + 1;\n'
         '            PktData_t f[4] = {(PktData_t)(m & 0xff), (PktData_t)((m >> 8) & 0xff), (PktData_t)((m >> 16) & 0xff), (PktData_t)(m >> 24)};\n'
         '            pcie->memWrite(EP_PC_FLAG, f, 4, 0, rid, SEND);\n'
         '        }', 'before')]),
    # Bus Master Enable ignored (ep_dma.h, EP_NP_KICK): BmeDma() clears it,
    # the writes go on (7.5.1.1)
    ('tl-req-bme', 'TL.REQ-BME', 'bme-dma', 'lite', [
        ('dma', r'^    auto may  = \[&\]\(\) \{ return \(pcie->readConfigSpace\(0x04\) & 4\) && !EpD3\(pcie\); \};$',
         '    auto may  = [&]() { return !EpD3(pcie); };   /* MUTANT: Bus Master Enable ignored */', 'replace')]),
    ('cfg-header', 'CFG.HEADER', None, 'lite', [
        ('ep', EP_FC, '    pcie->writeConfigSpace(0x0c, pcie->readConfigSpace(0x0c) | 0x00004000);   // MUTANT: Latency Timer 40h',
         'after')]),
    # The CM5 soak (CASE=cm5-soak): after each credit stall the endpoint's
    # stream starts again 80 us late, so its source's FIFO overflows
    ('src-overflow', 'SRC.OVERFLOW', 'cm5-soak', 'lite', [
        ('dma', r'^        pcie->memWrite\(EP_C2H_BASE ', MUT_LATE_RESTART, 'before')]),
    # After Bus Master Enable 0 the endpoint's DMA (EP_NP_KICK) never starts
    # again (CASE=txn-pend)
    ('dma-resume', 'DMA.RESUME', 'txn-pend', 'lite', [
        ('dma', r'EP_NP_KICK && may\(\); \};$',
         '    static bool mut_dead = false;   // MUTANT: after Bus Master Enable 0, never again\n'
         '    if (mut_dead)\n    {\n        return;\n    }', 'after'),
        ('dma', r'^    const bool     stop    = !may\(\);$',
         '    mut_dead = stop && !(pcie->readConfigSpace(0x04) & 4);   // MUTANT', 'after')]),
    # A read dropped at Bus Master Enable 0 (never sent) counted as sent, as
    # openCologne-PCIE's DMA once did: it waits out its Completion Timeout,
    # then logs one (CASE=txn-pend)
    ('tl-cto-sent', 'TL.CTO-SENT', 'txn-pend', 'lite', [
        ('dma', r'^    const unsigned dropped = stop \? k - r : 0;$',
         '    if (dropped)   // MUTANT: the dropped reads time out, as if sent\n'
         '    {\n'
         '        for (uint64_t t0 = GetLinkTimeNs(node); GetLinkTimeNs(node) < t0 + EP_CPL_TO_NS;)\n'
         '        {\n'
         '            idle(10, node);\n'
         '        }\n'
         '        ep_cpl_to++;\n'
         '        ep_aer_user[1][AER_UNC_CTO]++;\n'
         '    }', 'after')]),
]


def edit(path, anchor, insert, where):
    s = path.read_text()
    hits = list(re.finditer(anchor, s, re.M))
    if len(hits) != 1:
        return f'"{anchor}" found {len(hits)} times in {path.name}'
    m = hits[0]
    if where == 'replace':
        s = s[:m.start()] + insert + s[m.end():]
    else:
        bol = s.rfind('\n', 0, m.start()) + 1
        eol = s.find('\n', m.end())
        eol = len(s) if eol < 0 else eol + 1
        s = s[:bol] + insert + '\n' + s[bol:] if where == 'before' else s[:eol] + insert + '\n' + s[eol:]
    path.write_text(s)
    return None


def run(mutant, cfg):
    name, rule, need, profile, edits = mutant
    if need and need not in cfg.need:
        return f'mutant {name}: n/a here (needs {need})'
    if profile == 'full' and cfg.lite:
        return f'mutant {name}: n/a here (full only, PROFILE=lite)'
    d = cfg.out / name
    d.mkdir(parents=True, exist_ok=True)
    subprocess.run(['rsync', '-a', '--delete', '--delete-excluded'] + [f'--exclude={e}' for e in EXCLUDES] +
                   [f'{cfg.root}/', f'{d}/repo/'], check=True)
    sim = d / 'repo' / cfg.sim
    files = {'ep': sim / cfg.ep, 'ltssm': d / 'repo' / cfg.bfm / '3.sw' / 'ltssm' / 'ltssm.c',
             'msi': d / 'repo' / cfg.bfm / '3.sw' / 'a7rc' / 'ep_msi.h',
             'msg': d / 'repo' / cfg.bfm / '3.sw' / 'a7rc' / 'ep_msg.h',
             'dma': d / 'repo' / cfg.bfm / '3.sw' / 'a7rc' / 'ep_dma.h',
             'aer': d / 'repo' / cfg.bfm / '3.sw' / 'a7rc' / 'ep_aer.h'}
    for role, anchor, insert, where in edits:
        err = edit(files[role], anchor, insert, where)
        if err:
            return f'mutant {name}: cannot apply, {err}'
    log = d / 'mutant.log'
    # a make of its own: none of the calling make's flags or jobserver
    env = {k: v for k, v in os.environ.items() if k not in ('MAKEFLAGS', 'MFLAGS', 'MAKELEVEL')}
    # without the tester's long transfers (Stream()): no mutant needs them, and
    # pl-skp-recovery hangs on when an SKP falls due. In the environment too, for
    # a Makefile without STREAM
    env['A7RC_STREAM'] = '0'
    args = cfg.make + ['STREAM=0'] + (shlex.split(cfg.need[need]) if need else [])
    with open(log, 'w') as fh:
        p = subprocess.Popen(['make'] + args, cwd=sim, stdout=fh, stderr=subprocess.STDOUT, env=env,
                             start_new_session=True)
        try:
            p.wait(timeout=TIMEOUT_S)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)   # the simulator too
            p.wait()
    s = log.read_text(errors='replace')
    fails = sorted(set(re.findall(r'^\*\*\*\* CHECK (\S+) ', s, re.M)))
    if 'RC MODEL RESULT: FAIL' in s and rule in fails:
        return f'mutant {name}: fails {rule}, as it must ({", ".join(fails)}) ({log})'
    if 'RC MODEL RESULT: PASS' in s:
        return f'mutant {name}: MISSED, the run passes ({log})'
    # the rule failed, then the broken model stopped the run (a fatal of its own, the time limit)
    if rule in fails:
        return f'mutant {name}: fails {rule}, as it must, then the run stopped ({", ".join(fails)}) ({log})'
    if 'RC MODEL RESULT' in s:
        return f'mutant {name}: MISSED, fails {", ".join(fails) or "the tester"}, not {rule} ({log})'
    return f'mutant {name}: no result ({log})'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--jobs', type=int, default=3)
    ap.add_argument('--out', default='obj/mutants')
    ap.add_argument('--ep', default='usercode/VUserMain1.cpp')
    ap.add_argument('--need', action='append', default=[], metavar='NAME=ARGS')
    ap.add_argument('--only', default='', help='comma-separated mutant names (default all)')
    ap.add_argument('make', nargs='*')
    cfg = ap.parse_args()
    cfg.need = dict(n.split('=', 1) if '=' in n else (n, '') for n in cfg.need)
    here = Path.cwd().resolve()
    cfg.root = Path(subprocess.run(['git', 'rev-parse', '--show-toplevel'], capture_output=True, text=True,
                                   check=True).stdout.strip()).resolve()
    cfg.sim = here.relative_to(cfg.root)
    cfg.bfm = BFM.relative_to(cfg.root)
    cfg.out = (here / cfg.out).resolve()
    cfg.make = cfg.make or ['run']
    cfg.lite = 'PROFILE=lite' in cfg.make or os.environ.get('A7RC_PROFILE') == 'lite'
    todo = [m for m in MUTANTS if not cfg.only or m[0] in cfg.only.split(',')]
    with ThreadPoolExecutor(max_workers=cfg.jobs) as ex:
        lines = list(ex.map(lambda m: run(m, cfg), todo))
    bad = na = 0
    for line in lines:
        print(line)
        na += 'n/a here' in line
        bad += 'as it must' not in line and 'n/a here' not in line
    print(f'{bad} of {len(todo) - na} mutants missed ({na} n/a here)')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
