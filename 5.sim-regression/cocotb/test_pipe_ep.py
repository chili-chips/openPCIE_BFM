# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""Our endpoints at the PIPE (issue #9, step 3c): cocotbext-openpcie's RC.

The RC is an Ltssm on a PipeMac with a RootComplex, as in test_pipe_ltssm.
The endpoint is RTL with its own MAC, on its own pipe_phy_core:
  PIPE_EP=bfm  our BFM's endpoint model (cocotb_pipe_bfm_ep.sv), x1 or x4,
               Gen1 and Gen2
  PIPE_EP=ocp  openCologne-PCIE's endpoint (cocotb_pipe_ocp_ep.sv), x1 Gen1
One PipeChecker on each MAC judges the PL.* rules (README.md, LTSSM). On a
clean line every TLP must cross once: no Nak, no replay (PL.LOSSLESS).
test_pipe_ep_link.py adds a faulty line, resets and random traffic (step 4c).
"""

import os

import cocotb
from cocotb.triggers import Timer
from cocotb.utils import get_sim_time
from cocotbext.openpcie.core import RootComplex
from cocotbext.openpcie.core.dllp import Dllp
from cocotbext.openpcie.core.ltssm import Ltssm, LtssmTiming
from cocotbext.openpcie.core.pipe import PipeMac, attach_port, attach_root_port
from cocotbext.openpcie.core.tlp import Tlp, TlpType
from cocotbext.openpcie.core.utils import PcieId
from pipe_line import Line
from pl_checker import PipeChecker
from test_dll_rc import CE_BAD_DLLP, CE_BAD_TLP, CE_REPLAY_TIMEOUT, _aer_ce_reg, trn_bar0_responder
from test_trn_rc import _format_tlp_record, _run_pcievhost_rc

EP = os.environ.get("PIPE_EP", "bfm")
RC_NAME = "cocotbext-openpcie-RC"
EP_NAME = {"bfm": "pcieVHost-EP", "ocp": "openCologne-EP"}[EP]

# The RC's timeouts as in test_pipe_ltssm. The endpoints keep their own
TIMING = LtssmTiming().scaled(0.01, detect_quiet=2e3, rcvrlock=20e3, cfg_linkwidth_start=20e3)

BASE_RULES = ("PL.DETECT", "PL.TS-FIELDS", "PL.TS-COUNT", "PL.TS-RX8", "PL.OS-ONLY", "PL.SKP")
SPEED_RULES = ("PL.EIOS", "PL.EIEOS", "PL.SPEED")

# Planted bugs for run-mutants.sh, comma-separated: lane-num.ep and rate.ep
# in the wrapper (cocotb_pipe_fault.sv), drop.rc here: the RC's 5th TLP
# lost at its PIPE
BUGS = set(filter(None, os.environ.get("COCOTB_BUG", "").split(",")))
DROP_AT = 5

# What an endpoint is known to break, by the checker's text: logged, not
# failed (README.md, Endpoints at the PIPE). An entry not seen is logged as
# gone, so a fixed endpoint passes too
KNOWN = {
    # TxElecIdle low one PCLK before its first TS1: 8 data symbols. Fixed by
    # openCologne-PCIE #84; remove once that is merged
    "ocp": ("PL.OS-ONLY: a data word as the transmitter leaves electrical idle",),
}


def _tlp_len(b):
    """A TLP's bytes from its header: header, data, digest."""
    fmt = b[0] >> 5
    n = 4 if fmt & 1 else 3
    if fmt & 2:
        n += ((b[2] & 3) << 8 | b[3]) or 1024
    if b[2] & 0x80:
        n += 1
    return 4 * n


class EpLink:
    """The RC's MAC in cocotb, the endpoint's in RTL, a checker on each."""

    def __init__(self, dut, rc_gens=(1, 2), line=False, responder=True):
        self.dut = dut
        self.lanes = len(dut.dn_tx_elec_idle)
        self.symbols = len(dut.dn_tx_datak) // self.lanes
        self.half_ns = 16 if EP == "ocp" else None   # oCP: 8 symbols a PCLK, 31.25 MHz
        self.rc_lt = Ltssm(RC_NAME, True, self.lanes, self.symbols, rc_gens, timing=TIMING)
        self.mac = PipeMac(self.rc_lt, dut, "dn_")
        self.chks = [PipeChecker(RC_NAME, "DSP", dut, "dn_", self.lanes, self.symbols),
                     PipeChecker(EP_NAME, "USP", dut, "up_", self.lanes, self.symbols)]
        self.link_downs = 0
        self.rc_lt.on_link_up = self._on_link_up

        # TLPs: sent by the RC, once each; taken by the endpoint (bfm: its tap)
        self.sent = []
        self.taken = []
        self.replays = 0
        self._part = None
        self.rc = RootComplex()
        self.msgs = []      # Messages to the RC (ERR_COR, ...): their codes
        for t in (TlpType.MSG_TO_RC, TlpType.MSG_DATA_TO_RC):
            self.rc.register_rx_tlp_handler(t, self._on_msg)
        self.bridge = self.rc.make_port()     # the Root Port
        self.port = self.bridge.downstream_port
        self.port.set_replay_timer(7500, "ns")
        self.port.on_replay = self._on_replay
        attach_port(self.rc_lt, self.port)
        attach_root_port(self.rc_lt, self.bridge)
        self._tap_tx()
        # line: the line in cocotb (pipe_line.py), else straight through
        dut.line_py.value = 0
        self.line = Line(dut, self.symbols) if line else None

        dut.cut.value = 0
        dut.gen2_bad.value = 0
        dut.rcvr_present.value = 1
        dut.fault_lane.value = int("lane-num.ep" in BUGS)
        if EP == "bfm":
            dut.fault_rate.value = int("rate.ep" in BUGS)
            dut.fault_eieos.value = int("no-eieos.ep" in BUGS)
        else:
            dut.fault_hr.value = int("hot-reset-echo.ep" in BUGS)
            for n in ("trn_td_i", "trn_tsof_i", "trn_teof_i", "trn_tsrc_rdy_i"):
                getattr(dut, n).value = 0
            dut.trn_rdst_rdy_i.value = 1
        dut.rst_n.value = 0
        dut.ep_rst_n.value = 0
        dut.pclk.value = 0
        cocotb.start_soon(self._run())
        if EP == "ocp" and responder:
            cocotb.start_soon(trn_bar0_responder(dut, bytearray(65536), PcieId(1, 0, 0),
                                                 {"mwr_count": 0, "mrd_count": 0}))

    def _on_link_up(self, lt, up):
        if not up:
            self.link_downs += 1

    async def _on_msg(self, tlp):
        self.msgs.append(tlp.message_code)

    def _on_replay(self, reason):
        self.replays += 1

    def _tap_tx(self):
        """Each new TLP the RC sends, before its PIPE; drop.rc loses one there."""
        handle_tx = self.port.handle_tx
        port = self.port

        async def tap(pkt):
            if not isinstance(pkt, Dllp) and not port.tx_is_replay:
                self.sent.append(pkt.pack())
                if "drop.rc" in BUGS and len(self.sent) == DROP_AT:
                    return
            await handle_tx(pkt)
        self.port.handle_tx = tap

    def _tap_rx(self):
        """bfm: the model's dll_rx tap, one 8-byte beat a PCLK."""
        d = self.dut
        if not int(d.ep_dn_valid.value):
            return
        if int(d.ep_dn_first.value):
            self._part = bytearray()
        if self._part is None:
            return
        self._part += int(d.ep_dn_data.value).to_bytes(8, "little")
        if int(d.ep_dn_last.value):
            self.taken.append(bytes(self._part[:_tlp_len(self._part)]))
            self._part = None

    async def _run(self):
        dut = self.dut
        n = 0
        while True:
            half = self.half_ns or (2 if int(dut.gen2.value) else 4)
            dut.pclk.value = 1
            await Timer(half, "ns")
            now = get_sim_time("ns")
            if n == 2:
                dut.rst_n.value = 1
            if n == 60:
                dut.ep_rst_n.value = 1   # the endpoint a little later, as tb.sv
            rx = self.mac.sample()
            for c in self.chks:
                c.sample(now)
            if self.line:
                self.line.step()
            if EP == "bfm":
                self._tap_rx()
            self.mac.step(now, rx)
            dut.pclk.value = 0
            await Timer(half, "ns")
            n += 1

    # ---- Helpers -------------------------------------------------------------

    def _waive(self):
        """Take the endpoint's known violations out of its checker's list."""
        c = self.chks[1]
        known = [v for v in c.violations if any(k in v for k in KNOWN.get(EP, ()))]
        for v in known:
            cocotb.log.warning("known: %s", v)
        for k in KNOWN.get(EP, ()):
            if not any(k in v for v in known):
                cocotb.log.info("known finding not seen, fixed: %s", k)
        c.violations = [v for v in c.violations if v not in known]

    def fail(self, msg):
        self._waive()
        raise AssertionError("\n".join([msg] + [v for c in self.chks for v in c.violations]))

    def expect(self, cond, msg):
        if not cond:
            self.fail(msg)

    async def until(self, cond, us, msg):
        t_end = get_sim_time("ns") + us * 1000
        while not cond():
            if get_sim_time("ns") >= t_end:
                self.fail(f"{msg} (after {us} us; RC {self.rc_lt.state} Gen{self.rc_lt.gen})")
            await Timer(100, "ns")

    def rc_in(self, state, gen=None):
        return self.rc_lt.state == state and (gen is None or self.rc_lt.gen == gen)

    async def trained(self, us=400):
        await self.until(lambda: self.rc_in("L0"), us, f"PL.LINK-UP: {RC_NAME} and {EP_NAME} not in L0")
        self.expect(self.rc_lt.link == self.rc_lt.link_number and self.rc_lt.lane_nums == list(range(self.lanes)),
                    f"PL.LINK-UP: Link {self.rc_lt.link}, lanes {self.rc_lt.lane_nums}")

    def rates(self):
        """The Rate each MAC asks of its PHY."""
        return {RC_NAME: int(self.dut.dn_rate.value), EP_NAME: int(self.dut.up_rate.value)}

    async def speed(self, gen, us=100):
        """The RC directs gen; both MACs must ask their PHY for it."""
        self.expect(self.rc_lt.change_speed(gen), f"PL.SPEED: {RC_NAME} refused Gen{gen}")
        want = int(gen == 2)
        t_end = get_sim_time("ns") + us * 1000
        while not (self.rc_in("L0", gen) and all(r == want for r in self.rates().values())):
            if get_sim_time("ns") >= t_end:
                wrong = [n for n, r in self.rates().items() if r != want] or [RC_NAME]
                self.fail(f"PL.SPEED: {wrong[0]} not at {2.5 * gen} GT/s {us} us after the speed change "
                          f"(Rate {self.rates()}; RC {self.rc_lt.state} Gen{self.rc_lt.gen})")
            await Timer(100, "ns")

    async def enumerate(self):
        rc = self.rc
        await rc.enumerate(timeout=50, timeout_unit="us")
        f = rc.find_device((1, 0, 0))
        self.expect(f is not None, f"PL.L0-ONLY: {EP_NAME} was not enumerated")
        await rc.config_write(f.pcie_id, 0x04, b"\x06\x00\x00\x00")
        bar = f.bar[0] & ~0xF
        self.expect(bar != 0, f"PL.L0-ONLY: {EP_NAME} BAR0 not assigned")
        self.ce = await _aer_ce_reg(f) if EP == "ocp" else None
        if self.ce is not None:
            await f.config_write_dword(self.ce, 0xFFFFFFFF)
        self.ep = f
        return bar

    async def lossless(self):
        """PL.LOSSLESS: on a clean line every TLP crossed once, each way."""
        await Timer(10, "us")   # the last Acks
        p = self.port
        self.expect(self.replays == 0, f"PL.LOSSLESS: {RC_NAME} replayed {self.replays} times on a clean line")
        lost = p.rx_error_tlp_count + p.rx_error_dllp_count
        self.expect(p.bad_tlp_count == 0 and p.bad_dllp_count == 0 and lost == 0,
                    f"PL.LOSSLESS: {RC_NAME} got {p.bad_tlp_count} bad TLPs, {p.bad_dllp_count} bad DLLPs, "
                    f"{lost} packets lost to receive or framing errors")
        if EP == "bfm":
            n = min(len(self.sent), len(self.taken))
            bad = next((i for i in range(n) if self.sent[i] != self.taken[i]), None)
            self.expect(bad is None and len(self.sent) == len(self.taken),
                        f"PL.LOSSLESS: {EP_NAME} took {len(self.taken)} TLPs of {len(self.sent)} sent"
                        + (f"; TLP {bad} differs" if bad is not None else ""))
        if self.ce is not None:
            v = await self.ep.config_read_dword(self.ce)
            bits = v & (CE_BAD_TLP | CE_BAD_DLLP | CE_REPLAY_TIMEOUT)
            self.expect(bits == 0, f"PL.LOSSLESS: {EP_NAME} logged errors on a clean line "
                                   f"(AER Correctable Error Status {v:#010x})")

    def end(self, rules=BASE_RULES):
        self._waive()
        lines = []
        for c in self.chks:
            try:
                c.end(rules)
            except AssertionError as e:
                lines.append(str(e))
            cocotb.log.info("%s: %s", c.name, ", ".join(f"{r} {n}" for r, n in sorted(c.hits.items())))
        assert not lines, "\n".join(lines)


async def _rw(link, bar, sizes, seed):
    """A write and a read back of each size, bytes, through BAR0."""
    for i, size in enumerate(sizes):
        data = bytes(((seed + i * 7 + j) & 0xFF) for j in range(size))
        addr = bar + 0x200 * (i % 8)
        await link.rc.mem_write(addr, data)
        rd = await link.rc.mem_read(addr, size, timeout=200, timeout_unit="us")
        link.expect(rd == data, f"PL.LOSSLESS: {EP_NAME} BAR0 data mismatch at {addr:#x}, {size} bytes")


SIZES = (4, 8, 12, 64, 128, 256)


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_train_rw(dut):
    """Train to L0 at 2.5 GT/s, enumerate, BAR0 writes and reads of 4 to 256 bytes."""
    link = EpLink(dut)
    await link.trained()
    bar = await link.enumerate()
    await _rw(link, bar, SIZES, 1)
    await link.lossless()
    link.end(BASE_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=3, timeout_unit="ms", skip=(EP != "bfm"))
async def test_speed_change(dut):
    """Gen2 from L0, directed by the RC, under traffic; then back to Gen1."""
    link = EpLink(dut)
    await link.trained()
    bar = await link.enumerate()
    await _rw(link, bar, SIZES, 2)
    traffic = cocotb.start_soon(_rw(link, bar, SIZES * 2, 3))
    await Timer(2, "us")
    await link.speed(2)
    await traffic
    await _rw(link, bar, SIZES, 4)
    await link.speed(1)
    await _rw(link, bar, SIZES, 5)
    link.expect(link.link_downs == 0, "PL.SPEED: LinkUp lost in a speed change")
    await link.lossless()
    link.end(BASE_RULES + SPEED_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=3, timeout_unit="ms", skip=(EP != "ocp"))
async def test_gen1_endpoint(dut):
    """An endpoint of 2.5 GT/s only: the RC asks for no more; a retrain stays Gen1."""
    link = EpLink(dut)
    await link.trained()
    rc = link.rc_lt
    link.expect(rc.partner_gens == {1}, f"PL.TS-FIELDS: {EP_NAME} advertises {sorted(rc.partner_gens)}")
    link.expect(not rc.change_speed(2), f"PL.SPEED: {RC_NAME} directed 5.0 GT/s to a 2.5 GT/s endpoint")
    bar = await link.enumerate()
    traffic = cocotb.start_soon(_rw(link, bar, SIZES, 6))
    await Timer(2, "us")
    rc.retrain()
    await traffic
    await link.until(lambda: link.rc_in("L0", 1), 100, "PL.SPEED: no retrain at 2.5 GT/s")
    link.expect(all(c.eios_tx == 0 for c in link.chks), "PL.EIOS: EIOS sent without a speed change")
    link.expect(link.link_downs == 0, "PL.LINK-UP: LinkUp lost in a Recovery")
    await link.lossless()
    link.end(BASE_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_compare_with_rc_model(dut):
    """The 1b compare at the PIPE: Command, BAR0 MWr32 and MRd32 of 1 DW, as
    pcieVHost's RC sends them (test_trn_rc.py). bfm: as the model took them.
    x1 only (the Makefile's filter): pcieVHost's run is x1."""
    vh = [t for t in _run_pcievhost_rc()
          if (t["type"] == "CfgWr0" and t["addr"] == 0x01000004 and t["data"] == "06000000")
          or (t["type"] in ("MWr32", "MRd32") and t["addr"] == 0x80000000)][:3]
    link = EpLink(dut)
    await link.trained()
    await link.rc.enumerate(timeout=50, timeout_unit="us")
    f = link.rc.find_device((1, 0, 0))
    link.expect(f is not None, f"PL.L0-ONLY: {EP_NAME} was not enumerated")
    bar = f.bar[0] & ~0xF
    i0 = len(link.sent)
    await link.rc.config_write(f.pcie_id, 0x04, b"\x06\x00\x00\x00")
    await link.rc.mem_write(bar, b"\x00\x00\x00\x06")
    rd = await link.rc.mem_read(bar, 4)
    link.expect(rd == b"\x00\x00\x00\x06", f"PL.LOSSLESS: {EP_NAME} BAR0 read back {rd.hex()}")
    await Timer(2, "us")
    seq = link.taken if EP == "bfm" else link.sent
    cc = [_format_tlp_record(Tlp.unpack(t)) for t in seq[i0:i0 + 3]]
    link.expect(len(vh) == 3 and len(cc) == 3, f"TLP count: pcieVHost {len(vh)}, cocotbext-openpcie {len(cc)}")
    for i, (a, b) in enumerate(zip(vh, cc)):
        ka = (a["type"], a["addr"] - 0x80000000 if a["type"] != "CfgWr0" else a["addr"], a["len"], a["data"])
        kb = (b["type"], b["addr"] - bar if b["type"] != "CfgWr0" else b["addr"], b["len"], b["data"])
        cocotb.log.info("[%d] pcieVHost RC: %s; cocotbext-openpcie RC at the PIPE: %s", i, ka, kb)
        link.expect(ka == kb, f"TLP {i} differs: pcieVHost {ka}, cocotbext-openpcie {kb}")
