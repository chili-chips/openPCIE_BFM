# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""Our endpoints at the PIPE, step 4c (issue #9): a faulty line, resets, and
random traffic, from cocotbext-openpcie's RC (test_pipe_ep.py's EpLink).

  line faults   the line in cocotb (pipe_line.py) flips bits, puts symbols
                without a code, drops symbols, and adds or removes SKP
                symbols (4.2.7). The endpoint must Nak, replay, count and
                log what was done, and lose no TLP
  resets        Hot Reset (Secondary Bus Reset), Link Disable and Retrain
                Link from the Root Port's registers: back in L0, the
                configuration space reset as 7.4 says (or kept)
  traffic       MemWr and MemRd of random sizes and alignments, MPS and
                MRRS changed between rounds, the RC's UpdateFCs held back
                for stretches; a scoreboard checks each Completion and byte

openCologne-EP also reports what it counted: AER (7.10) and its link
counters at A4h-ACh (its link_counters.sv). Rules and sections: README.md,
Endpoints at the PIPE, Faults, resets and random traffic. Seeds are fixed
(SEED).
"""

import os
import random

import cocotb
from cocotb.triggers import RisingEdge, Timer
from cocotb.utils import get_sim_time
from cocotbext.openpcie.core.dllp import Dllp, DllpType
from cocotbext.openpcie.core.tlp import CplStatus, Tlp, TlpType
from cocotbext.openpcie.core.utils import PcieId
from pipe_line import Fault
from test_dll_rc import CE_BAD_DLLP, CE_BAD_TLP, CE_REPLAY_TIMEOUT
from test_pipe_ep import BASE_RULES, BUGS, EP, EP_NAME, RC_NAME, SIZES, EpLink, _rw

SEED = int(os.environ.get("SEED", "1"))
CE_RX_ERR = 1 << 0             # AER Correctable: Receiver Error (7.10.5)
CE_ROLLOVER = 1 << 8           # ... REPLAY_NUM Rollover
CE_ALL = CE_RX_ERR | CE_BAD_TLP | CE_BAD_DLLP | CE_ROLLOVER | CE_REPLAY_TIMEOUT
OCP = EP == "ocp"
CPLD = (0x4A, 0x6A)            # CplD, 3 and 4 DW headers
MWR = (0x40, 0x60)             # MemWr, 3 and 4 DW headers
MEM_RD = (TlpType.MEM_READ, TlpType.MEM_READ_64)
MEM_WR = (TlpType.MEM_WRITE, TlpType.MEM_WRITE_64)


def _is_cpld(info):
    return info.get("fmt_type") in CPLD


def _rng(n):
    """Each test its own fixed stream."""
    return random.Random(SEED * 1000 + n)


# ---- The endpoint's registers --------------------------------------------------

async def _cap(f, cap_id):
    """A PCI capability's offset, or None."""
    off = (await f.config_read_dword(0x34)) & 0xFC
    while off:
        v = await f.config_read_dword(off)
        if v & 0xFF == cap_id:
            return off
        off = (v >> 8) & 0xFC
    return None


async def _counters(link):
    """openCologne-PCIE's link counters, A4h-ACh (link_counters.sv)."""
    a4, a8, ac = [await link.ep.config_read_dword(o) for o in (0xA4, 0xA8, 0xAC)]
    return {"code_err": a4 & 0xFFFF, "nak_rcvd": a4 >> 16, "recovery": a8 & 0xFFFF,
            "replay_timeout": a8 >> 16, "link_down": ac & 0xFFFF}


async def _clear_counters(link):
    for o in (0xA4, 0xA8, 0xAC):
        await link.ep.config_write_dword(o, 0xFFFFFFFF)


async def _ce(link):
    return await link.ep.config_read_dword(link.ce) if link.ce is not None else 0


def _lnkctl(link):
    """The Root Port's Link Control and Status (7.8.7, 7.8.8); cap offsets count DWs."""
    return link.bridge.pcie_cap.offset * 4 + 0x10


def _recoveries(link):
    """L0 to Recovery in the RC's LTSSM."""
    h = [s for _, s in link.rc_lt.history]
    return sum(1 for a, b in zip(h, h[1:]) if a == "L0" and b == "Recovery.RcvrLock")


# ---- openCologne-EP's user logic: BAR0 memory behind TRN -----------------------

def _be_span(tlp):
    """First byte offset and byte count of a memory request (2.2.9)."""
    return tlp.get_first_be_offset(), tlp.get_be_byte_count()


async def trn_mem_responder(dut, mem, dev_id, cfg):
    """BAR0 as memory, behind openCologne-PCIE's TRN. Writes under their byte
    enables. Reads: CplDs split on the 64-byte RCB and at MPS, Byte Count
    and Lower Address from the byte enables (2.2.9, 2.3.1.1). cfg: mps,
    taken (the requests as they came, for PL.LOSSLESS). Planted bugs:
    cpl-bc.ep, cpl-data.ep, cpl-tag.ep, cpl-order.ep, once, on the first read
    from the 5th on that takes more than one Completion."""
    buf = bytearray()
    reads = 0
    while True:
        await RisingEdge(dut.clk)
        if not (int(dut.trn_rsrc_rdy_o.value) and int(dut.trn_rdst_rdy_i.value)):
            continue
        if int(dut.trn_rsof_o.value):
            buf = bytearray()
        val = int(dut.trn_rd_o.value)
        buf.extend(((val >> 32) & 0xFFFFFFFF).to_bytes(4, "big"))
        eof = int(dut.trn_reof_o.value)
        if not eof or int(dut.trn_rrem_o.value):
            buf.extend((val & 0xFFFFFFFF).to_bytes(4, "big"))
        if not eof:
            continue
        tlp = Tlp.unpack(bytes(buf))
        cfg["taken"].append(_key(tlp))
        base = tlp.address & 0xFFFF
        if tlp.fmt_type in MEM_WR:
            data = tlp.get_data()
            n = len(data)
            for i in range(n):
                be = tlp.first_be if i < 4 else tlp.last_be if i >= n - 4 else 0xF
                if (be >> (i % 4)) & 1:
                    mem[(base + i) & 0xFFFF] = data[i]
            continue
        if tlp.fmt_type not in MEM_RD:
            continue
        reads += 1
        cpls = _split_read(tlp, mem, dev_id, cfg["mps"])
        bug = reads >= 5 and len(cpls) > 1 and not cfg.get("bug_done")
        cfg["bug_done"] = cfg.get("bug_done") or bug
        if bug and "cpl-bc.ep" in BUGS:
            cpls[0].byte_count -= 4
        if bug and "cpl-data.ep" in BUGS:
            cpls[0].data[-1] ^= 0x01
        if bug and "cpl-tag.ep" in BUGS:
            cpls[0].tag ^= 0x80
        if bug and "cpl-order.ep" in BUGS:
            cpls[0], cpls[1] = cpls[1], cpls[0]
        # No TLP taken while the Completions go out (trn_rdst_rdy low)
        dut.trn_rdst_rdy_i.value = 0
        for cpl in cpls:
            raw = cpl.pack()
            dws = [int.from_bytes(raw[4 * k:4 * k + 4], "big") for k in range(len(raw) // 4)]
            beats = (len(dws) + 1) // 2
            for i in range(beats):
                hi = dws[2 * i]
                lo = dws[2 * i + 1] if 2 * i + 1 < len(dws) else 0
                dut.trn_td_i.value = (hi << 32) | lo
                dut.trn_tsof_i.value = int(i == 0)
                dut.trn_teof_i.value = int(i == beats - 1)
                dut.trn_tsrc_rdy_i.value = 1
                await RisingEdge(dut.clk)
                while not int(dut.trn_tdst_rdy_o.value):
                    await RisingEdge(dut.clk)
            dut.trn_tsrc_rdy_i.value = 0
            dut.trn_tsof_i.value = 0
            dut.trn_teof_i.value = 0
        dut.trn_rdst_rdy_i.value = 1


def _split_read(tlp, mem, dev_id, mps):
    """The CplDs of one MRd: whole DWs, each but the last ending on a 64-byte
    boundary, none over MPS."""
    first, bc = _be_span(tlp)
    addr = tlp.address
    end = tlp.address + 4 * tlp.length
    out = []
    left = bc
    while addr < end:
        stop = min(end, (addr + mps) & ~63 if (addr + mps) & ~63 > addr else addr + mps)
        cpl = Tlp.create_completion_data_for_tlp(tlp, dev_id)
        cpl.set_data(bytes(mem[(addr + i) & 0xFFFF] for i in range(stop - addr)))
        skip = first if addr == tlp.address else 0
        cpl.byte_count = left
        cpl.lower_address = (addr + skip) & 0x7F
        left -= (stop - addr) - skip
        out.append(cpl)
        addr = stop
    return out


def _key(tlp):
    """A request as it must arrive: type, address, size, byte enables, data."""
    data = bytes(tlp.get_data()) if tlp.fmt_type in MEM_WR else b""
    return (tlp.fmt_type, tlp.address, tlp.length, tlp.first_be, tlp.last_be, data)


# ---- The scoreboard --------------------------------------------------------------

class Scoreboard:
    """Every MemRd the RC sends against the Completions that come back.

    The model: BAR0's bytes as the RC's MemWr left them (a read sees every
    write sent before it; the issuer sends no write over a read in flight).
    Rules: TL.CPL-TAG (a Completion for a read in flight, 2.3.2), TL.CPL-ORDER
    (a read's Completions in address order, 2.3.1.1), TL.CPL-FIELDS (IDs,
    TC, Attr, status, Byte Count and Lower Address 2.2.9, RCB and MPS
    2.3.1.1, 2.2.2), TL.CPL-DATA (each byte), FC.OVERFLOW (no TLP past the
    credits advertised, 2.6.1.2)."""

    def __init__(self, link):
        self.link = link
        self.mem = {}
        self.req = {}
        self.other = set()      # tags of Config requests: not judged here
        self.mps = 128
        self.cpls = 0
        self.reads = 0
        self.violations = []
        port = link.port
        tx, rx = port.handle_tx, port.rx_handler

        async def tap_tx(pkt):
            if not isinstance(pkt, Dllp) and not port.tx_is_replay:
                self.on_tx(pkt)
            await tx(pkt)

        async def tap_rx(tlp):
            self.on_rx(tlp)
            await rx(tlp)

        port.handle_tx = tap_tx
        port.rx_handler = tap_rx

    def fail(self, rule, msg):
        text = f"[{EP_NAME}] {rule}: {msg}"
        cocotb.log.error(text)
        self.violations.append(text)

    def on_tx(self, tlp):
        if tlp.fmt_type in MEM_WR:
            data = tlp.get_data()
            n = len(data)
            for i in range(n):
                be = tlp.first_be if i < 4 else tlp.last_be if i >= n - 4 else 0xF
                if (be >> (i % 4)) & 1:
                    self.mem[tlp.address + i] = data[i]
        elif not tlp.is_posted() and tlp.fmt_type not in MEM_RD:
            self.other.add(tlp.tag)
        elif tlp.fmt_type in MEM_RD:
            first, bc = _be_span(tlp)
            start = tlp.address + first
            self.reads += 1
            self.req[tlp.tag] = {"tlp": tlp, "start": start, "bc": bc, "next": start, "left": bc,
                                 "data": bytes(self.mem.get(start + i, 0) for i in range(bc))}

    def on_rx(self, cpl):
        if cpl.fmt_type not in (TlpType.CPL, TlpType.CPL_DATA):
            return
        if cpl.tag in self.other and cpl.tag not in self.req:
            self.other.discard(cpl.tag)
            return
        self.cpls += 1
        r = self.req.get(cpl.tag)
        if r is None:
            self.fail("TL.CPL-TAG", f"a Completion with tag {cpl.tag}, no read in flight has it (2.3.2); "
                                    f"in flight: {sorted(self.req)}")
            return
        req = r["tlp"]
        ok = (cpl.requester_id == req.requester_id and cpl.completer_id == self.link.ep.pcie_id
              and cpl.tc == req.tc and cpl.attr == req.attr and cpl.status == CplStatus.SC)
        if not ok:
            self.fail("TL.CPL-FIELDS", f"tag {cpl.tag}: Requester ID {cpl.requester_id}, Completer ID "
                                       f"{cpl.completer_id}, TC {cpl.tc}, Attr {cpl.attr}, status {cpl.status}")
        start = r["next"]
        by_bc = r["start"] + (r["bc"] - cpl.byte_count)    # its first byte, by Byte Count
        if by_bc != start and by_bc & 0x7F == cpl.lower_address and r["start"] < by_bc < r["start"] + r["bc"]:
            self.fail("TL.CPL-ORDER", f"tag {cpl.tag}: a Completion from {by_bc:#x}, the next byte is "
                                      f"{start:#x}: not in address order (2.3.1.1)")
            del self.req[cpl.tag]
            return
        skip = cpl.lower_address & 3
        n = min(len(cpl.get_data()) - skip, cpl.byte_count)
        last = n == r["left"]
        end = start + n
        bad = []
        if cpl.byte_count != r["left"]:
            bad.append(f"Byte Count {cpl.byte_count}, {r['left']} bytes left (2.2.9)")
        if cpl.lower_address != start & 0x7F:
            bad.append(f"Lower Address {cpl.lower_address:#x}, not {start & 0x7F:#x} (2.2.9)")
        if 4 * cpl.length > self.mps:
            bad.append(f"{4 * cpl.length} bytes, over Max_Payload_Size {self.mps} (2.2.2)")
        if not last and (end & 63):
            bad.append(f"ends at {end:#x}, not on the 64-byte RCB (2.3.1.1)")
        if bad:
            self.fail("TL.CPL-FIELDS", f"tag {cpl.tag}, a read of {r['bc']} bytes from {r['start']:#x}: "
                      + "; ".join(bad))
        got = bytes(cpl.get_data()[skip:skip + n])
        want = r["data"][start - r["start"]:end - r["start"]]
        if got != want:
            i = next(i for i in range(min(len(got), len(want))) if got[i] != want[i]) \
                if len(got) == len(want) else 0
            self.fail("TL.CPL-DATA", f"tag {cpl.tag}: byte {start + i:#x} is {got[i:i + 1].hex()}, "
                                     f"the model has {want[i:i + 1].hex()}")
        r["next"] = end
        r["left"] -= n
        if r["left"] <= 0:
            del self.req[cpl.tag]

    def end(self):
        port = self.link.port
        if port.fc_overflow_count:
            self.fail("FC.OVERFLOW", f"{port.fc_overflow_count} TLPs past the credits {RC_NAME} advertised "
                                     "(2.6.1.2)")
        if self.req:
            self.fail("TL.CPL-TAG", f"{len(self.req)} reads never completed: tags {sorted(self.req)}")
        cocotb.log.info("scoreboard: %d reads, %d Completions", self.reads, self.cpls)
        assert not self.violations, "\n".join(self.violations)


# ---- Setup -----------------------------------------------------------------------

async def _setup(dut, line=True, cpl_credits=None, scoreboard=False):
    """L0, enumerated, BAR0 on; openCologne-EP: on the checking responder,
    AER and its counters cleared. cpl_credits: the RC's CplH, CplD.
    scoreboard: link.sb, on the port before its transmitter starts."""
    link = EpLink(dut, line=line, responder=False)
    link.sb = Scoreboard(link) if scoreboard else None
    if cpl_credits:
        fc = link.port.fc_state[0]
        for st, n in zip((fc.cplh, fc.cpld), cpl_credits):
            st.rx_initial_allocation = st.rx_credits_allocated = st.rx_credits_advertised = n
    link.cfg = {"mps": 128, "taken": []}
    link.mem = bytearray(65536)
    if OCP:
        cocotb.start_soon(trn_mem_responder(dut, link.mem, PcieId(1, 0, 0), link.cfg))
    await link.trained()
    bar = await link.enumerate()
    if OCP:
        await _clear_counters(link)
    link.pcie = await _cap(link.ep, 0x10)
    return link, bar


async def _drain(link, d, us=200):
    await link.until(lambda: not d.pending(), us, f"test: the faults on {d.name} were never applied")


def _mem_sent(link):
    return [_key(Tlp.unpack(b)) for b in link.sent if Tlp.unpack(b).fmt_type in MEM_WR + MEM_RD]


async def _lossless(link):
    """PL.LOSSLESS with faults: each TLP the RC sent taken once, in order.
    bfm: at its DLL tap; ocp: its memory requests at TRN."""
    await Timer(20, "us")
    if EP == "bfm":
        n = min(len(link.sent), len(link.taken))
        bad = next((i for i in range(n) if link.sent[i] != link.taken[i]), None)
        link.expect(bad is None and len(link.sent) == len(link.taken),
                    f"PL.LOSSLESS: {EP_NAME} took {len(link.taken)} TLPs of {len(link.sent)} sent"
                    + (f"; TLP {bad} differs" if bad is not None else ""))
    else:
        sent, taken = _mem_sent(link), link.cfg["taken"]
        bad = next((i for i in range(min(len(sent), len(taken))) if sent[i] != taken[i]), None)
        link.expect(bad is None and len(sent) == len(taken),
                    f"PL.LOSSLESS: {EP_NAME} passed on {len(taken)} memory requests of {len(sent)} sent"
                    + (f"; request {bad} differs" if bad is not None else ""))


async def _check_counts(link, c, want):
    """LINK.CNT: openCologne-PCIE's counters as the test counted."""
    wrong = {k: (c[k], v) for k, v in want.items() if c[k] != v}
    link.expect(not wrong, f"LINK.CNT: {EP_NAME} counted " + ", ".join(
        f"{k} {got} where {v} happened" for k, (got, v) in wrong.items()) + " (A4h-ACh)")


# ---- Line faults -------------------------------------------------------------------

@cocotb.test(timeout_time=4, timeout_unit="ms")
async def test_line_bit_flips(dut):
    """Bits flipped in TLPs and DLLPs, both ways: Naks, replays, Bad TLP and
    Bad DLLP logged, the counters; nothing lost."""
    link, bar = await _setup(dut)
    ln, rng = link.line, _rng(1)
    if "flip.rc2ep" in BUGS:
        ln.rc2ep.skip = {"tlp"}
    if "flip-dllp.ep2rc" in BUGS:
        ln.ep2rc.skip = {"dllp"}
    port = link.port
    # RC -> EP: TLPs
    naks, n = port.nak_rcvd_count, 4
    for i in range(n):
        ln.rc2ep.add(Fault("tlp", "flip", rng.randint(1, 17), 1 << rng.randrange(8), name=f"flip TLP {i}"))
        await _rw(link, bar, (rng.choice(SIZES),), rng.randrange(256))
        await _drain(link, ln.rc2ep)
    await Timer(10, "us")
    got = port.nak_rcvd_count - naks
    link.expect(got == n, f"DL.BAD-TLP: {EP_NAME} sent {got} Naks for {n} TLPs with a bad LCRC (3.5.3.1)")
    # EP -> RC: CplDs
    bad, sent, m = port.bad_tlp_count, port.nak_sent_count, 3
    for i in range(m):
        ln.ep2rc.add(Fault("tlp", "flip", rng.randint(7, 17), 1 << rng.randrange(8), match=_is_cpld,
                           name=f"flip CplD {i}"))
        await _rw(link, bar, (rng.choice(SIZES),), rng.randrange(256))
        await _drain(link, ln.ep2rc)
    await Timer(10, "us")
    link.expect(port.bad_tlp_count - bad == m and port.nak_sent_count - sent == m,
                f"DL.BAD-TLP: {RC_NAME} found {port.bad_tlp_count - bad} bad TLPs and sent "
                f"{port.nak_sent_count - sent} Naks for {m} (3.5.3.1)")
    # DLLPs, both ways
    bad_dllp = port.bad_dllp_count
    for d in (ln.rc2ep, ln.ep2rc):
        d.add(Fault("dllp", "flip", rng.randint(1, 6), 1 << rng.randrange(8), name="flip DLLP"))
        await _rw(link, bar, (64,), 9)
        await _drain(link, d)
    await _rw(link, bar, SIZES, 10)
    link.expect(port.bad_dllp_count - bad_dllp == 1, f"DL.BAD-DLLP: {RC_NAME} found "
                                                     f"{port.bad_dllp_count - bad_dllp} bad DLLPs of 1")
    await _lossless(link)
    if OCP:
        ce = await _ce(link)
        link.expect(ce & CE_BAD_TLP, f"DL.BAD-TLP: {EP_NAME} logged no Bad TLP (AER {ce:#010x}, 7.10.5)")
        link.expect(ce & CE_BAD_DLLP, f"DL.BAD-DLLP: {EP_NAME} logged no Bad DLLP (AER {ce:#010x}, 7.10.5)")
        c = await _counters(link)
        await _check_counts(link, c, {"code_err": 0, "nak_rcvd": port.nak_sent_count,
                                      "recovery": _recoveries(link), "link_down": 0})
        link.expect(bool(c["replay_timeout"]) == bool(ce & CE_REPLAY_TIMEOUT),
                    f"LINK.CNT: {EP_NAME} counted {c['replay_timeout']} Replay Timer Timeouts, AER {ce:#010x}")
    cocotb.log.info("line: %s; %s", ln.rc2ep.hits, ln.ep2rc.hits)
    link.end(BASE_RULES + ("PL.L0-ONLY",))


def _is_mrd(info):
    return info.get("fmt_type") in (0x00, 0x20)


@cocotb.test(timeout_time=4, timeout_unit="ms")
async def test_line_code_errors(dut):
    """Symbols without an 8b/10b code in TLPs, DLLPs and Idle data: Receiver
    Error logged and counted, a TLP with one Nak'd (3.5.3.1) and replayed;
    toward the RC the same for its Completions."""
    link, bar = await _setup(dut)
    ln, rng, port = link.line, _rng(2), link.port
    if "code.rc2ep" in BUGS:
        ln.rc2ep.bad_as_flip = True
    if "code-tlp.rc2ep" in BUGS:
        ln.rc2ep.skip = {"tlp"}
    # RC -> EP: in the MemRd, the last TLP of each pair, so that only a Nak
    # (not a TLP out of sequence after it) brings it again quickly
    faults = [Fault("tlp", "bad", rng.randint(7, 17), match=_is_mrd, name="code MemRd 0"),
              Fault("tlp", "bad", rng.randint(7, 17), match=_is_mrd, name="code MemRd 1"),
              Fault("dllp", "bad", rng.randint(2, 5), match=lambda i: i["type"] & 0xF0 in (0x80, 0x90, 0xA0),
                    name="code UpdateFC"),
              Fault("idle", "bad", rng.randint(0, 40), name="code Idle 0"),
              Fault("idle", "bad", rng.randint(0, 40), name="code Idle 1")]
    rx_naks = []
    for f in faults:
        naks = port.nak_rcvd_count
        ln.rc2ep.add(f)
        await _rw(link, bar, (rng.choice(SIZES),), rng.randrange(256))
        await _drain(link, ln.rc2ep)
        await Timer(2, "us")
        rx_naks.append(port.nak_rcvd_count - naks)
    cocotb.log.info("%s's Naks per fault: %s", EP_NAME, dict(zip((f.name for f in faults), rx_naks)))
    if "code-extra.rc2ep" in BUGS:
        ln.rc2ep.add(Fault("idle", "bad", 3, name="not counted"))
        await _drain(link, ln.rc2ep)
    await _rw(link, bar, SIZES, 3)
    # EP -> RC: CplDs with a code error; the RC Naks them
    m, errs, sent = 2, port.rx_error_tlp_count, port.nak_sent_count
    if "code-cpl.ep2rc" in BUGS:
        ln.ep2rc.skip = {"tlp"}
    for i in range(m):
        ln.ep2rc.add(Fault("tlp", "bad", rng.randint(7, 17), match=_is_cpld, name=f"code CplD {i}"))
        await _rw(link, bar, (rng.choice(SIZES),), 60 + i)
        await _drain(link, ln.ep2rc)
    link.expect(port.rx_error_tlp_count - errs == m and port.nak_sent_count - sent == m,
                f"DL.RX-ERR-NAK: {RC_NAME} lost {port.rx_error_tlp_count - errs} TLPs to receive errors, sent "
                f"{port.nak_sent_count - sent} Naks, for {m} (3.5.3.1)")
    link.expect(rx_naks[:2] == [1, 1], f"DL.RX-ERR-NAK: {EP_NAME} sent {rx_naks[:2]} Naks for 2 TLPs lost to a "
                                       "receive error, one each; the Data Link Layer Naks them (3.5.3.1)")
    await _lossless(link)
    if OCP:
        ce = await _ce(link)
        link.expect(ce & CE_RX_ERR, f"PL.RX-ERR: {EP_NAME} logged no Receiver Error for {len(faults)} symbols "
                                    f"without a code (AER {ce:#010x}; 4.2.1.3, 7.10.5)")
        c = await _counters(link)
        await _check_counts(link, c, {"code_err": len(faults), "nak_rcvd": port.nak_sent_count,
                                      "recovery": _recoveries(link), "link_down": 0})
    cocotb.log.info("line: %s; %s", ln.rc2ep.hits, ln.ep2rc.hits)
    link.end(BASE_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=4, timeout_unit="ms")
async def test_line_dropped_symbols(dut):
    """A symbol lost in a TLP, each way: the rest until the next SKP Ordered
    Set descrambles wrong (4.2.3); Naks and replays until it is through, a
    SKP added there makes up the symbol."""
    link, bar = await _setup(dut)
    ln, rng = link.line, _rng(3)
    port = link.port
    ln.rc2ep.add(Fault("tlp", "drop", rng.randint(20, 60), match=lambda i: i.get("fmt_type") in (0x40, 0x60),
                       name="drop in MemWr"))
    await _rw(link, bar, (128,), 11)
    await _drain(link, ln.rc2ep)
    await _rw(link, bar, SIZES, 12)
    bad = port.bad_tlp_count
    ln.ep2rc.add(Fault("tlp", "drop", rng.randint(20, 60), match=_is_cpld, name="drop in CplD"))
    await _rw(link, bar, (128,), 13)
    await _drain(link, ln.ep2rc)
    await _rw(link, bar, SIZES, 14)
    link.expect(port.bad_tlp_count > bad, f"DL.BAD-TLP: {RC_NAME} found no bad TLP after a lost symbol")
    for d in (ln.rc2ep, ln.ep2rc):
        link.expect(d.skp_sizes[4] >= 1 and d.depth == 0, f"test: {d.name} made up no symbol at a SKP "
                                                           f"Ordered Set ({dict(d.skp_sizes)}, depth {d.depth})")
    await _lossless(link)
    if OCP:
        ce = await _ce(link)
        link.expect(ce & CE_BAD_TLP, f"DL.BAD-TLP: {EP_NAME} logged no Bad TLP (AER {ce:#010x})")
        c = await _counters(link)
        await _check_counts(link, c, {"code_err": 0, "nak_rcvd": port.nak_sent_count,
                                      "recovery": _recoveries(link), "link_down": 0})
    link.expect(link.link_downs == 0, "PL.LINK-UP: LinkUp lost")
    cocotb.log.info("line: %s; %s; Recoveries %d", ln.rc2ep.hits, ln.ep2rc.hits, _recoveries(link))
    link.end(BASE_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=4, timeout_unit="ms")
async def test_line_skp(dut):
    """SKP Ordered Sets of 5, 1, 4 and 2 SKP symbols each way, under traffic,
    as an elastic buffer makes them (4.2.7): no error anywhere."""
    link, bar = await _setup(dut)
    ln = link.line
    if "skp-bad.rc2ep" in BUGS:
        ln.rc2ep.skp_bad = True
    stop = []

    async def traffic():
        i = 0
        while not stop:
            await _rw(link, bar, (SIZES[i % len(SIZES)],), 20 + i)
            i += 1
    t = cocotb.start_soon(traffic())
    for target in (2, 0, 1, 0):
        for d in (ln.rc2ep, ln.ep2rc):
            d.skp_target = target
        await link.until(lambda: ln.rc2ep.depth == target and ln.ep2rc.depth == target, 50,
                         f"test: the line's SKP Ordered Sets did not reach {target}")
        await Timer(1, "us")
    stop.append(1)
    await t
    for d in (ln.rc2ep, ln.ep2rc):
        link.expect(all(d.skp_sizes[n] for n in (1, 2, 4, 5)), f"test: {d.name} SKP sizes {dict(d.skp_sizes)}")
    port = link.port
    link.expect(port.bad_tlp_count == 0 and port.bad_dllp_count == 0 and port.nak_sent_count == 0,
                f"PL.SKP-RX: {RC_NAME} got {port.bad_tlp_count} bad TLPs, {port.bad_dllp_count} bad DLLPs "
                "with SKP Ordered Sets of 1 to 5 SKP (4.2.7)")
    if OCP:
        ce = await _ce(link)
        c = await _counters(link)
        link.expect(not ce & CE_ALL and not any(c.values()),
                    f"PL.SKP-RX: {EP_NAME} logged errors with SKP Ordered Sets of 1 to 5 SKP (4.2.7): AER "
                    f"{ce:#010x}, counters {c}")
    link.expect(port.nak_rcvd_count == 0 and link.replays == 0,
                f"PL.SKP-RX: {EP_NAME} sent {port.nak_rcvd_count} Naks with SKP Ordered Sets of 1 to 5 SKP (4.2.7)")
    await _lossless(link)
    cocotb.log.info("SKP sizes: %s; %s", dict(ln.rc2ep.skp_sizes), dict(ln.ep2rc.skp_sizes))
    link.end(BASE_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=4, timeout_unit="ms", skip=not OCP)
async def test_line_rollover(dut):
    """One CplD bad four times: the RC Naks it once (NAK_SCHEDULED stays set),
    the endpoint's REPLAY_TIMER brings it again; the fourth replay rolls
    REPLAY_NUM over: retrain, logged, then the replay (3.5.2.1)."""
    link, bar = await _setup(dut)
    ln, port = link.line, link.port
    n = 3 if "rollover.ep2rc" in BUGS else 4
    ln.ep2rc.add(Fault("tlp", "flip", 12, 0x04, match=_is_cpld, count=n, name="flip CplD"))
    link.mem[0x100:0x104] = b"\x12\x34\x56\x78"
    rd = await link.rc.mem_read(bar + 0x100, 4, timeout=300, timeout_unit="us")
    await Timer(10, "us")
    ce = await _ce(link)
    c = await _counters(link)
    link.expect(ce & CE_ROLLOVER and c["recovery"] == 1,
                f"DL.ROLLOVER: {EP_NAME} after {n} Naks of one TLP: AER {ce:#010x}, {c['recovery']} Recoveries; "
                "the fourth rolls REPLAY_NUM over: retrain, REPLAY_NUM Rollover (3.5.2.1)")
    link.expect(rd == b"\x12\x34\x56\x78", f"PL.LOSSLESS: {EP_NAME} read back {rd.hex()}")
    link.expect(_recoveries(link) == 1 and link.link_downs == 0,
                f"PL.LINK-UP: {_recoveries(link)} Recoveries, LinkUp lost {link.link_downs} times")
    link.expect(c["nak_rcvd"] + c["replay_timeout"] == n and ce & CE_REPLAY_TIMEOUT,
                f"DL.ROLLOVER: {EP_NAME} replayed {c['nak_rcvd']} times on a Nak, {c['replay_timeout']} on its "
                f"REPLAY_TIMER, for {n} bad copies (AER {ce:#010x}; 3.5.2.1)")
    await _check_counts(link, c, {"nak_rcvd": port.nak_sent_count, "recovery": 1, "code_err": 0,
                                  "link_down": 0})
    await _rw(link, bar, SIZES, 30)
    await _lossless(link)
    link.end(BASE_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=4, timeout_unit="ms")
async def test_line_rollover_rc(dut):
    """One MemWr bad four times toward the endpoint: it Naks once, the RC's
    REPLAY_TIMER brings the rest; the RC's fourth replay rolls its REPLAY_NUM
    over: it retrains, then replays (3.5.2.1)."""
    link, bar = await _setup(dut)
    ln, port = link.line, link.port
    n = 4
    r0, rec0 = getattr(port, "replay_rollover_count", 0), _recoveries(link)
    ln.rc2ep.add(Fault("tlp", "flip", 12, 0x04, match=lambda i: i.get("fmt_type") in MWR, count=n,
                       name="flip MemWr"))
    await _rw(link, bar, (8,), 70)
    await _drain(link, ln.rc2ep)
    await Timer(20, "us")
    rolls, recs = getattr(port, "replay_rollover_count", 0) - r0, _recoveries(link) - rec0
    link.expect(rolls == 1 and recs == 1, f"DL.ROLLOVER: {RC_NAME} after {n} bad copies of one TLP: {rolls} "
                                          f"REPLAY_NUM rollovers, {recs} Recoveries; the fourth replay retrains (3.5.2.1)")
    link.expect(link.link_downs == 0, f"PL.LINK-UP: LinkUp lost {link.link_downs} times")
    await _rw(link, bar, SIZES, 71)
    await _lossless(link)
    link.end(BASE_RULES + ("PL.L0-ONLY",))


# ---- Resets ------------------------------------------------------------------------

async def _regs(link):
    """The registers a reset must clear, or keep (7.4): Command, BAR0, Device
    Control and Status, MSI Control, AER's Correctable Error Status."""
    f, p = link.ep, link.pcie
    dcs = await f.config_read_dword(p + 8)
    msi = await _cap(f, 0x05)
    return {"command": (await f.config_read_dword(0x04)) & 0xFFFF,
            "bar0": (await f.config_read_dword(0x10)) & ~0xF,
            "devctl": dcs & 0xFFFF, "devsts": dcs >> 16,
            "msi": ((await f.config_read_dword(msi)) >> 16) & 1 if msi else 0,
            "aer_ce": await _ce(link)}


async def _dirty(link, bar):
    """Registers away from their defaults, and a Bad TLP in AER (sticky)."""
    f, p = link.ep, link.pcie
    await f.config_write_dword(0x04, 0x0146)    # Memory, Bus Master, Parity Error Response, SERR#
    dc = await f.config_read_dword(p + 8)
    link.devctl0 = dc & 0xFFFF
    await f.config_write_dword(p + 8, (dc & ~0x70EF) | 0x1 | 1 << 5 | 1 << 12)   # CE reporting, MPS 256, MRRS 256
    msi = await _cap(f, 0x05)
    if msi:
        v = await f.config_read_dword(msi)
        await f.config_write_dword(msi, v | 1 << 16)
    link.line.rc2ep.add(Fault("tlp", "flip", 9, 0x10, name="flip before the reset"))
    await _rw(link, bar, (8,), 40)
    await _drain(link, link.line.rc2ep)
    await Timer(5, "us")
    r = await _regs(link)
    link.expect(r["aer_ce"] & CE_BAD_TLP and r["devsts"] & 1,
                f"DL.BAD-TLP: {EP_NAME} logged no Bad TLP before the reset: {r}")
    cocotb.log.info("Messages to the RC: %s (ERR_COR is 30h)", [hex(m) for m in link.msgs])
    return r


async def _reset_checks(link, what, before, c0, bar):
    """CFG.RESET after a Hot Reset or Disabled (7.4; 7.5.1.1, 7.5.2.1, 7.8.4,
    7.8.5, 7.7; sticky 7.10.5), then the counters, then BAR0 again."""
    r = await _regs(link)
    wrong = []
    if r["command"] & 0x0547:
        wrong.append(f"Command {r['command']:04x}h, not 0")
    if r["bar0"]:
        wrong.append(f"BAR0 {r['bar0']:08x}h, not 0")
    if (r["devctl"] >> 5) & 7 or (r["devctl"] >> 12) & 7 != 2 or r["devctl"] & 0xF:
        wrong.append(f"Device Control {r['devctl']:04x}h: MPS 128, MRRS 512, no reporting")
    if r["devsts"] & 0xF:
        wrong.append(f"Device Status {r['devsts']:04x}h: its error bits are not sticky")
    if r["msi"]:
        wrong.append("MSI Enable still set")
    if OCP and not r["aer_ce"] & CE_BAD_TLP:
        wrong.append(f"AER Correctable Error Status {r['aer_ce']:08x}h lost its Bad TLP: RW1CS is sticky")
    link.expect(not wrong, f"CFG.RESET: {EP_NAME} after {what}: " + "; ".join(wrong) + f" (before: {before})")
    c = await _counters(link)
    want = dict(c0, link_down=c0["link_down"] + 1)
    await _check_counts(link, c, {k: v for k, v in want.items() if k != "recovery"})
    f = link.ep
    await f.config_write_dword(0x10, bar)
    await f.config_write_dword(0x04, 0x0006)
    await f.config_write_dword(link.pcie + 8, link.devctl0)
    if link.ce is not None:
        await f.config_write_dword(link.ce, 0xFFFFFFFF)


@cocotb.test(timeout_time=8, timeout_unit="ms", skip=not OCP)
async def test_hot_reset(dut):
    """Secondary Bus Reset: TS1 with Hot Reset, answered; both to Detect and
    back to L0; the registers reset, sticky ones kept; BAR0 works again."""
    link, bar = await _setup(dut)
    before = await _dirty(link, bar)
    c0 = await _counters(link)
    rp, rc = link.bridge.pcie_id, link.rc
    bc = await rc.config_read_dword(rp, 0x3C)
    if "no-reset.rc" in BUGS:
        # Planted bug: the RC retrains instead; nothing resets the endpoint
        link.rc_lt.retrain()
    else:
        await rc.config_write_dword(rp, 0x3C, bc | 1 << 22)
    if "no-reset.rc" in BUGS:
        await Timer(200, "us")      # no Hot Reset to wait for: CFG.RESET finds it
    else:
        await link.until(lambda: link.rc_lt.state == "Hot Reset" and not link.rc_lt.link_up, 200,
                         f"PL.HOT-RESET: {RC_NAME} not in Hot Reset with LinkUp 0 after Secondary Bus Reset (7.5.3.6)")
    await Timer(20, "us")
    await rc.config_write_dword(rp, 0x3C, bc)
    # openCologne-EP leaves Hot Reset 2 ms (unscaled) after the last TS1 with it
    await link.until(lambda: link.rc_in("L0"), 4000, f"PL.LINK-UP: {RC_NAME} and {EP_NAME} not in L0 after "
                                                     "the Hot Reset")
    await link.until(lambda: link.port.fc_initialized, 50, "PL.LINK-UP: no DL_Active after the Hot Reset")
    await _reset_checks(link, "a Hot Reset", before, c0, bar)
    link.expect("Hot Reset" in [s for _, s in link.rc_lt.history] and link.link_downs == 1,
                f"PL.HOT-RESET: {RC_NAME} went through Hot Reset, LinkUp 0 once ({link.link_downs}) (4.2.6.11)")
    await _rw(link, bar, SIZES, 41)
    link.end(BASE_RULES + ("PL.L0-ONLY", "PL.HOT-RESET"))


@cocotb.test(timeout_time=4, timeout_unit="ms", skip=not OCP)
async def test_link_disable(dut):
    """Link Disable: TS1 with Disable Link, EIOS, both sides electrically
    idle; cleared, Detect and L0 again; the registers reset."""
    link, bar = await _setup(dut)
    if "disable-ts1.rc" in BUGS:
        link.rc_lt.DISABLE_TS1 = 8
    before = await _dirty(link, bar)
    c0 = await _counters(link)
    rp, rc = link.bridge.pcie_id, link.rc
    lc = _lnkctl(link)
    v = await rc.config_read_dword(rp, lc)
    await rc.config_write_dword(rp, lc, v | 1 << 4)
    d = link.dut
    await link.until(lambda: link.rc_lt.state == "Disabled" and not link.rc_lt.link_up
                     and int(d.up_tx_elec_idle.value) and int(d.dn_tx_elec_idle.value), 200,
                     f"PL.DISABLE: {RC_NAME} and {EP_NAME} not both electrically idle in Disabled (4.2.6.9)")
    for _ in range(100):
        await Timer(100, "ns")
        link.expect(int(d.up_tx_elec_idle.value), f"PL.DISABLE: {EP_NAME} left electrical idle in Disabled")
    await rc.config_write_dword(rp, lc, v)
    await link.until(lambda: link.rc_in("L0"), 1000, "PL.LINK-UP: not in L0 after Link Disable cleared")
    await link.until(lambda: link.port.fc_initialized, 50, "PL.LINK-UP: no DL_Active after Disabled")
    await _reset_checks(link, "Disabled", before, c0, bar)
    await _rw(link, bar, SIZES, 42)
    link.end(BASE_RULES + ("PL.L0-ONLY", "PL.DISABLE"))


@cocotb.test(timeout_time=3, timeout_unit="ms", skip=not OCP)
async def test_retrain_link(dut):
    """Retrain Link: Recovery and L0 again, LinkUp held, Link Training 0 after;
    the registers kept, one Recovery counted."""
    link, bar = await _setup(dut, line=False)
    before = await _regs(link)
    c0 = await _counters(link)
    await _rw(link, bar, SIZES, 50)
    rp, rc = link.bridge.pcie_id, link.rc
    lc = _lnkctl(link)
    v = await rc.config_read_dword(rp, lc)
    n0 = _recoveries(link)
    await rc.config_write_dword(rp, lc, v | 1 << 5)
    await link.until(lambda: _recoveries(link) > n0 and link.rc_in("L0"), 100, "PL.LINK-UP: no Recovery "
                                                                               "after Retrain Link (7.8.7)")
    await Timer(2, "us")
    sts = (await rc.config_read_dword(rp, lc)) >> 16
    link.expect(not sts & 1 << 11 and sts & 1 << 13, f"PL.LINK-UP: Link Status {sts:04x}h: Link Training 0, "
                                                     "Data Link Layer Link Active 1 (7.8.8)")
    after = await _regs(link)
    link.expect(after == before and link.link_downs == 0,
                f"CFG.RESET: {EP_NAME} changed its registers in a Recovery: {before} -> {after}")
    c = await _counters(link)
    await _check_counts(link, c, dict(c0, recovery=c0["recovery"] + 1))
    await _rw(link, bar, SIZES, 51)
    await link.lossless()
    link.end(BASE_RULES + ("PL.L0-ONLY",))


# ---- Random traffic ------------------------------------------------------------------

ROUNDS = ((0, 0), (1, 2), (0, 2), (1, 1))     # MPS, MRRS codes: 128/128, 256/512, 128/512, 256/256


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def test_random_traffic(dut):
    """MemWr and MemRd of 1 to 1024 bytes at any alignment, reads in flight
    together, four rounds of MPS and MRRS, the RC's Cpl credits small and
    its UpdateFCs held back for stretches; the scoreboard checks it all."""
    # The RC's Cpl credits: 4 headers, 32 data (512 bytes); a Root Complex
    # that routes peer-to-peer may advertise finite ones (2.6.1)
    link, bar = await _setup(dut, cpl_credits=(4, 32), scoreboard=True)
    rng = _rng(4)
    port, rc, f, sb = link.port, link.rc, link.ep, link.sb
    if "fc-forge.rc2ep" in BUGS:
        link.line.rc2ep.add(Fault("dllp", "forge", 1, match=lambda i: i["type"] == DllpType.UPDATE_FC_CPL,
                                  count=10**6, name="CplD limit +64", fn=lambda raw: _fc_plus(raw, 64)))
    window = 0x4000
    held = [0.0]
    stop = []

    async def starve():
        while not stop:
            await Timer(rng.randint(5000, 15000), "ns")
            port.hold_fc(True)
            t = rng.randint(5000, 20000)
            held[0] += t / 1000
            await Timer(t, "ns")
            port.hold_fc(False)
    st = cocotb.start_soon(starve())
    shadow = bytearray(window)
    for mps, mrrs in ROUNDS:
        dc = await f.config_read_dword(link.pcie + 8)
        await f.config_write_dword(link.pcie + 8, (dc & ~0x70E0) | mps << 5 | mrrs << 12)
        rc.max_payload_size = mps
        rc.max_read_request_size = mrrs
        sb.mps = link.cfg["mps"] = 128 << mps
        reads = []

        async def read(a, n, want):
            got = await rc.mem_read(bar + a, n, timeout=2000, timeout_unit="us")
            if got != want:
                sb.fail("TL.CPL-DATA", f"a read of {n} bytes at {a:#x}: {got[:8].hex()}..., the model "
                                       f"{want[:8].hex()}...")
        for _ in range(40):
            n = rng.choice((rng.randint(1, 8), rng.randint(1, 64), rng.randint(64, 1024)))
            a = rng.randrange(0, window - n)
            if rng.random() < 0.5:
                for r in [r for r in reads if r[1] < a + n and a < r[1] + r[2]]:
                    await r[0]
                data = bytes(rng.randrange(256) for _ in range(n))
                await rc.mem_write(bar + a, data)
                shadow[a:a + n] = data
            else:
                while sum(1 for r in reads if not r[0].done()) >= 4:
                    await Timer(500, "ns")
                reads.append((cocotb.start_soon(read(a, n, bytes(shadow[a:a + n]))), a, n))
        for r in reads:
            await r[0]
        cocotb.log.info("round MPS %d MRRS %d: done at %.1f us", 128 << mps, 128 << mrrs, get_sim_time("us"))
    stop.append(1)
    await st
    port.hold_fc(False)
    await Timer(20, "us")
    cocotb.log.info("UpdateFCs held %.0f us in all", held[0])
    sb.end()
    await _lossless(link)
    link.end(BASE_RULES + ("PL.L0-ONLY",))


def _fc_plus(raw, n):
    """An UpdateFC with its DataFC n higher (the planted bug fc-forge)."""
    d = Dllp.unpack(raw)
    d.data_fc = (d.data_fc + n) & 0xFFF
    return d.pack()

