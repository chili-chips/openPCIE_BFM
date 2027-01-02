# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""LTSSM at the PIPE (issue #9, step 3b): cocotbext-openpcie's RC and EP.

Each port is an Ltssm on a PipeMac, over its own pipe_phy_core
(cocotb_pipe_link.sv). One PipeChecker per MAC judges the PL.* rules from
its PIPE signals alone (README.md, LTSSM). A test fails on a broken rule,
and on a link that does not reach the state it should, naming the rule.
"""

import os

import cocotb
from cocotb.triggers import Timer
from cocotb.utils import get_sim_time
from cocotbext.openpcie.core import Device, MemoryEndpoint, RootComplex
from cocotbext.openpcie.core.dllp import Dllp, DllpType
from cocotbext.openpcie.core.framing import K_END, K_IDL, K_SDP, K_STP, Ts, dllp_frame, rate_id
from cocotbext.openpcie.core.port import Port
from cocotbext.openpcie.core.tlp import Tlp, TlpType
from cocotbext.openpcie.core.ltssm import P0, Ltssm, LtssmTiming
from cocotbext.openpcie.core.pipe import PipeMac, attach_port
from pl_checker import PipeChecker

RC_NAME = "cocotbext-openpcie-RC"
EP_NAME = "cocotbext-openpcie-EP"

# The spec's ms timeouts / 100, but Detect.Quiet (2 us) and the ones a
# lost link waits out (20 us). Polling.Active stays 240 us: 1024 TS1 take 65.5.
TIMING = LtssmTiming().scaled(0.01, detect_quiet=2e3, rcvrlock=20e3, cfg_linkwidth_start=20e3)

BASE_RULES = ("PL.DETECT", "PL.TS-FIELDS", "PL.TS-COUNT", "PL.TS-RX8", "PL.OS-ONLY", "PL.SKP")
SPEED_RULES = ("PL.EIOS", "PL.EIEOS", "PL.SPEED")

# Planted bugs for run-mutants.sh: <bug>.<rc|ep>, comma-separated
BUGS = set(filter(None, os.environ.get("COCOTB_BUG", "").split(",")))


def _plant(lt, side):
    """The bugs for side ("rc", "ep") on its Ltssm (run-mutants.sh)."""
    def bug(name):
        return f"{name}.{side}" in BUGS

    if bug("poll-ts1"):
        lt.POLL_TS1_MIN = 64
    if bug("rx8"):
        lt.RX_CONSEC = 2
    if bug("ts2-count"):
        lt.TS2_AFTER_RX = 4
    if bug("idle-count"):
        lt.IDLE_AFTER_RX = 4
    if bug("speed32"):
        lt.SPEED_TS2_AFTER_RX = 8
    if bug("eios-gen2"):
        lt.EIOS_COUNT = {1: 1, 2: 1}
    if bug("speed-idle"):
        lt.timing = LtssmTiming(**{**vars(lt.timing), "speed_idle_ok": 100.0})
    if bug("no-eieos"):
        lt.EIEOS_EVERY = 0
    if bug("no-skp"):
        lt.SKP_INTERVAL = 0
    if bug("link-num"):
        fields = lt._ts_fields
        lt._ts_fields = lambda lane: (lambda ts: ts._replace(link=None if ts.link is None else ts.link + 1))(fields(lane))
    if bug("sc-polling"):
        fields = lt._ts_fields
        lt._ts_fields = lambda lane: (lambda ts: ts._replace(rate_id=ts.rate_id | 0x80)
                                      if lt.state.startswith("Polling") else ts)(fields(lane))
    if bug("pkt-recovery"):
        lt._can_send_packets = lambda: lt.state in ("L0", "Recovery.RcvrLock", "Recovery.RcvrCfg")
    if bug("ts-cut"):
        syms = lt._ts_symbols
        n = [0]

        def cut(lane):
            s = syms(lane)
            if lane == 0:
                n[0] += 1
            return s[:14] if n[0] % 8 == 0 and lt.state == "Recovery.RcvrLock" else s
        lt._ts_symbols = cut
    if bug("skip-detect"):
        def skip():
            if lt._phy_set(P0, 0):
                lt._enter("Polling.Active")
        lt._detect_active = skip
    if bug("speed-nobit"):
        enter = lt._enter

        def to_speed(state):
            if state == "Recovery.Idle" and lt.gen == 1:
                lt._to_speed(2, True)
                return
            enter(state)
        lt._enter = to_speed
    if bug("no-fallback"):
        to_speed = lt._to_speed
        lt._to_speed = lambda gen, ok: to_speed(gen, ok) if ok else None
    if bug("no-timeout"):
        lt.timing = LtssmTiming(**{**vars(lt.timing), "rcvrlock": 1e12})
    if bug("lock-cfg"):
        # A Recovery.RcvrLock timeout always to Configuration
        timeout = lt._rcvrlock_timeout

        def to_cfg():
            lt.rx_lock_seen = True
            timeout()
        lt._rcvrlock_timeout = to_cfg


class Link:
    """The RC and the EP, each a PIPE MAC on its PHY, and their checkers."""

    def __init__(self, dut, rc_gens=(1, 2), ep_gens=(1, 2)):
        self.dut = dut
        self.lanes = len(dut.dn_tx_elec_idle)
        self.rc = Ltssm(RC_NAME, True, self.lanes, 2, rc_gens, timing=TIMING)
        self.ep = Ltssm(EP_NAME, False, self.lanes, 2, ep_gens, timing=TIMING)
        _plant(self.rc, "rc")
        _plant(self.ep, "ep")
        self.macs = [PipeMac(self.rc, dut, "dn_"), PipeMac(self.ep, dut, "up_")]
        self.chks = [PipeChecker(RC_NAME, "DSP", dut, "dn_", self.lanes),
                     PipeChecker(EP_NAME, "USP", dut, "up_", self.lanes)]
        self.link_downs = 0
        for lt in (self.rc, self.ep):
            lt.on_link_up = self._on_link_up
        dut.cut.value = 0
        dut.gen2_bad.value = 0
        dut.rcvr_present.value = 1
        dut.rst_n.value = 0
        dut.pclk.value = 0
        cocotb.start_soon(self._run())

    def _on_link_up(self, lt, up):
        if not up:
            self.link_downs += 1

    async def _run(self):
        dut = self.dut
        n = 0
        while True:
            half = 2 if (dut.dn_rate.value == 1 and dut.up_rate.value == 1) else 4
            dut.pclk.value = 1
            await Timer(half, "ns")
            now = get_sim_time("ns")
            if n == 2:
                dut.rst_n.value = 1
            rx = [m.sample() for m in self.macs]
            for c in self.chks:
                c.sample(now)
            for m, r in zip(self.macs, rx):
                m.step(now, r)
            dut.pclk.value = 0
            await Timer(half, "ns")
            n += 1

    # ---- Helpers -----------------------------------------------------------

    def fail(self, msg):
        lines = [msg] + [v for c in self.chks for v in c.violations]
        raise AssertionError("\n".join(lines))

    def expect(self, cond, msg):
        if not cond:
            self.fail(msg)

    async def until(self, cond, us, msg):
        t_end = get_sim_time("ns") + us * 1000
        while not cond():
            if get_sim_time("ns") >= t_end:
                self.fail(f"{msg} (after {us} us; RC {self.rc.state}, EP {self.ep.state})")
            await Timer(100, "ns")

    def both(self, state, gen=None):
        return all(lt.state == state and (gen is None or lt.gen == gen) for lt in (self.rc, self.ep))

    async def trained(self, us=300):
        await self.until(lambda: self.both("L0"), us, f"PL.LINK-UP: {RC_NAME} and {EP_NAME} not in L0")

    def end(self, rules=BASE_RULES):
        lines = []
        for c in self.chks:
            try:
                c.end(rules)
            except AssertionError as e:
                lines.append(str(e))
            cocotb.log.info("%s: %s", c.name, ", ".join(f"{r} {n}" for r, n in sorted(c.hits.items())))
        assert not lines, "\n".join(lines)


def _visited(lt, states, since=0.0):
    seen = [s for t, s in lt.history if t >= since]
    it = iter(seen)
    return all(s in it for s in states)


TRAINING = ("Detect.Quiet", "Detect.Active", "Polling.Active", "Polling.Configuration",
            "Configuration.Linkwidth.Start", "Configuration.Complete", "Configuration.Idle", "L0")


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_train(dut):
    """Detect without a partner, then the whole training to L0 at 2.5 GT/s."""
    link = Link(dut)
    dut.rcvr_present.value = 0
    await Timer(20, "us")
    for lt in (link.rc, link.ep):
        link.expect(lt.state.startswith("Detect"), f"PL.DETECT: {lt.name} left Detect without a receiver ({lt.state})")
    dut.rcvr_present.value = 1
    await link.trained()
    await Timer(10, "us")
    rc, ep = link.rc, link.ep
    for lt in (rc, ep):
        link.expect(_visited(lt, TRAINING), f"PL.LINK-UP: {lt.name} trained through {[s for _, s in lt.history]}")
        link.expect(lt.link == rc.link_number and lt.lane_nums == list(range(link.lanes)) and lt.gen == 1,
                    f"PL.LINK-UP: {lt.name} Link {lt.link}, lanes {lt.lane_nums}, Gen{lt.gen}")
        link.expect(lt.link_up, f"PL.LINK-UP: {lt.name} LinkUp 0 in L0")
    link.end()


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_speed_change(dut):
    """The RC directs 5.0 GT/s, then the EP directs 2.5 GT/s."""
    link = Link(dut)
    await link.trained()
    t0 = get_sim_time("ns")
    link.expect(link.rc.change_speed(2), f"PL.SPEED: {RC_NAME} refused 5.0 GT/s")
    await link.until(lambda: link.both("L0", 2), 100, "PL.SPEED: not in L0 at 5.0 GT/s")
    for lt in (link.rc, link.ep):
        link.expect(_visited(lt, ("Recovery.RcvrLock", "Recovery.RcvrCfg", "Recovery.Speed", "Recovery.RcvrLock",
                                  "Recovery.RcvrCfg", "Recovery.Idle", "L0"), t0),
                    f"PL.SPEED: {lt.name} went {[s for t, s in lt.history if t >= t0]}")
    await Timer(10, "us")
    t0 = get_sim_time("ns")
    link.expect(link.ep.change_speed(1), f"PL.SPEED: {EP_NAME} refused 2.5 GT/s")
    await link.until(lambda: link.both("L0", 1), 100, "PL.SPEED: not back in L0 at 2.5 GT/s")
    await Timer(10, "us")
    link.expect(link.link_downs == 0, "PL.SPEED: LinkUp lost in a speed change")
    link.end(BASE_RULES + SPEED_RULES)


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_gen1_partner(dut):
    """An EP of 2.5 GT/s only: the RC asks for no more, a retrain stays at 2.5."""
    link = Link(dut, ep_gens=(1,))
    await link.trained()
    rc, ep = link.rc, link.ep
    link.expect(rc.partner_gens == {1} and ep.partner_gens == {1, 2},
                f"PL.TS-FIELDS: rates seen: RC {rc.partner_gens}, EP {ep.partner_gens}")
    link.expect(not rc.change_speed(2), f"PL.SPEED: {RC_NAME} directed 5.0 GT/s to a 2.5 GT/s partner")
    t0 = get_sim_time("ns")
    rc.retrain()
    await link.until(lambda: _visited(rc, ("Recovery.RcvrLock", "L0"), t0) and link.both("L0", 1), 100,
                     "PL.SPEED: no retrain at 2.5 GT/s")
    await Timer(10, "us")
    link.expect(all(c.eios_tx == 0 for c in link.chks), "PL.EIOS: EIOS sent without a speed change")
    link.end()


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_retrain(dut):
    """Recovery directed by the RC, then by the EP: back in L0, LinkUp held."""
    link = Link(dut)
    await link.trained()
    for lt, other in ((link.rc, link.ep), (link.ep, link.rc)):
        t0 = get_sim_time("ns")
        lt.retrain()
        await link.until(lambda: all(_visited(x, ("Recovery.RcvrLock", "Recovery.RcvrCfg", "Recovery.Idle", "L0"), t0)
                                     for x in (lt, other)) and link.both("L0", 1), 100,
                         f"PL.TS-RX8: no Recovery directed by {lt.name}")
        await Timer(10, "us")
    link.expect(link.link_downs == 0, "PL.LINK-UP: LinkUp lost in a Recovery")
    link.expect(all(c.eios_tx == 0 for c in link.chks), "PL.EIOS: EIOS sent without a speed change")
    link.end()


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_gen2_fallback(dut):
    """A channel that fails at 5.0 GT/s: both time out and fall back to 2.5."""
    link = Link(dut)
    await link.trained()
    dut.gen2_bad.value = 1
    t0 = get_sim_time("ns")
    link.rc.change_speed(2)
    for lt in (link.rc, link.ep):
        await link.until(lambda: sum(1 for t, s in lt.history if t >= t0 and s == "Recovery.Speed") >= 2
                         and lt.state == "L0" and lt.gen == 1, 200,
                         f"PL.SPEED: {lt.name} did not fall back to 2.5 GT/s")
    for lt in (link.rc, link.ep):
        link.expect(not any(s.startswith(("Detect", "Configuration")) for t, s in lt.history if t >= t0),
                    f"PL.SPEED: {lt.name} did not fall back to 2.5 GT/s through Recovery.Speed "
                    f"({[s for t, s in lt.history if t >= t0]})")
    await Timer(10, "us")
    link.expect(link.link_downs == 0, "PL.SPEED: LinkUp lost in the fallback")
    link.end(BASE_RULES + SPEED_RULES)


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_link_down(dut):
    """The line cut in L0: Recovery, then Detect, as no TS comes; back once
    joined."""
    link = Link(dut)
    await link.trained()
    t0 = get_sim_time("ns")
    dut.cut.value = 1
    for lt in (link.rc, link.ep):
        await link.until(lambda: lt.state.startswith("Detect") and not lt.link_up, 100,
                         f"PL.TIMEOUT: {lt.name} not back in Detect after the line was cut")
        went = [s for t, s in lt.history if t >= t0]
        link.expect(_visited(lt, ("Recovery.RcvrLock", "Detect.Quiet"), t0)
                    and not any(s.startswith("Configuration") for s in went),
                    f"PL.TIMEOUT: {lt.name} went {went}; Recovery.RcvrLock without a TS of the link's "
                    "numbers times out to Detect (4.2.6.4.1)")
    await Timer(20, "us")
    for lt in (link.rc, link.ep):
        link.expect(lt.state.startswith("Detect"), f"PL.DETECT: {lt.name} left Detect without a receiver")
    dut.cut.value = 0
    await link.trained()
    await Timer(10, "us")
    link.expect(link.link_downs == 2, f"PL.TIMEOUT: {link.link_downs} LinkUp losses, 2 expected")
    link.end()


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_rcvrlock_timeout(dut):
    """TS with the link's numbers in Recovery.RcvrLock, never 8 in a row
    counted: both time out to Configuration, not Detect; LinkUp held."""
    link = Link(dut)
    await link.trained()
    t0 = get_sim_time("ns")
    both = (link.rc, link.ep)
    for lt in both:
        lt.RX_CONSEC = 10**9
    link.rc.retrain()
    # Each counts again once out of Recovery.RcvrLock
    t_end = t0 + 100e3
    left = set(both)
    while left and get_sim_time("ns") < t_end:
        for lt in list(left):
            if lt.state != "Recovery.RcvrLock" and _visited(lt, ("Recovery.RcvrLock",), t0):
                lt.RX_CONSEC = Ltssm.RX_CONSEC
                left.discard(lt)
        await Timer(100, "ns")
    await link.until(lambda: link.both("L0"), 200, "PL.LINK-UP: not back in L0 after Configuration")
    for lt in both:
        went = [s for t, s in lt.history if t >= t0]
        link.expect(_visited(lt, ("Recovery.RcvrLock", "Configuration.Linkwidth.Start", "L0"), t0)
                    and not any(s.startswith("Detect") for s in went),
                    f"PL.TIMEOUT: {lt.name} went {went}; Recovery.RcvrLock with TS of the link's numbers "
                    "times out to Configuration (4.2.6.4.1)")
    await Timer(10, "us")
    link.expect(link.link_downs == 0, "PL.LINK-UP: LinkUp lost")
    link.end()


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_link_down_traffic(dut):
    """The line cut under traffic, to an endpoint of 4 PH credits: a TLP
    queued before DL_Down is dropped, not sent after it outside the new
    credits or before the RC's InitFC1s (3.2.1, 3.3.1, 2.6.1.2)."""
    link = Link(dut)
    rc, port = await _rc_and_ep(link)
    fc = port.fc_state[0]
    fc.ph.rx_initial_allocation = fc.ph.rx_credits_allocated = fc.ph.rx_credits_advertised = 4
    early = []
    recv = port.ext_recv

    async def check(pkt):
        if not isinstance(pkt, Dllp) and not port.fc_state[0].fi1:
            early.append(pkt)
        await recv(pkt)
    port.ext_recv = check
    bar = await _enumerate(link, rc)
    writes = [cocotb.start_soon(rc.mem_write(bar + 128 * (i % 32), bytes([i]) * 128)) for i in range(32)]
    await Timer(2, "us")
    dut.cut.value = 1
    await link.until(lambda: not link.rc.link_up and not link.ep.link_up, 100, "PL.TIMEOUT: LinkUp held on a cut line")
    # The endpoint's UpdateFCs held: after DL_Down the RC has its 4 PH only
    port.hold_fc(True)
    dut.cut.value = 0
    await link.trained()
    await link.until(lambda: link.rc_port.fc_initialized and port.fc_initialized, 50,
                     "PL.LINK-UP: no DL_Active after the line was joined")
    await Timer(30, "us")
    link.expect(not early, f"FC.INIT-ORDER: {RC_NAME} sent {len(early)} TLPs before its InitFC1s after DL_Down "
                           f"(3.3.1), the first seq {early[0].seq if early else None}")
    link.expect(port.fc_overflow_count == 0, f"FC.OVERFLOW: {port.fc_overflow_count} TLPs past the 4 PH credits "
                                             f"{EP_NAME} gave after DL_Down (2.6.1.2)")
    port.hold_fc(False)
    for w in writes:
        await w
    rd = await rc.mem_read(bar, 4, timeout=200, timeout_unit="us")
    link.expect(len(rd) == 4, "PL.L0-ONLY: no read after the line was joined")
    link.end()


@cocotb.test(timeout_time=2, timeout_unit="ms")
async def test_odd_packets(dut):
    """The EP's MAC sends what the RC must take without failing: PM and
    vendor DLLPs and one of a reserved type (dropped, counted), then framing
    errors, each a Receiver Error, a TLP Nak'd (4.2.2.1, 3.5.3.1)."""
    link = Link(dut)
    rc, port = await _rc_and_ep(link)
    bar = await _enumerate(link, rc)
    rp, lt = link.rc_port, link.rc
    naks = rp.nak_sent_count
    for t, payload in ((DllpType.PM_ENTER_L1, 0), (DllpType.PM_REQ_ACK, 0), (DllpType.VEND, 0x123456),
                       (0x0F, 0xABCDEF)):
        d = Dllp()
        d.type, d.payload = t, payload
        await link.ep.send_frame(*dllp_frame(d.pack_crc())).wait()
    # A DLLP of 4 bytes; a TLP of 3; an IDL symbol inside a TLP
    for frame, k_mask in ((bytes([K_SDP, 0, 0, 0, 0, K_END]), 0x21),
                          (bytes([K_STP, 0, 1, 2, K_END]), 0x11),
                          (bytes([K_STP, 0, 0, 1, 2, 3, K_IDL, 4, 5, 6, 7, K_END]), 0x841)):
        await link.ep.send_frame(frame, k_mask).wait()
    await Timer(5, "us")
    got = (rp.pm_dllp_count, rp.ignored_dllp_count, lt.framing_error_count, rp.rx_error_dllp_count,
           rp.rx_error_tlp_count)
    link.expect(got == (2, 2, 3, 1, 2), f"PL.L0-ONLY: {RC_NAME} counted PM, dropped, framing errors, DLLPs and TLPs "
                                        f"lost {got}, not (2, 2, 3, 1, 2)")
    link.expect(rp.nak_sent_count > naks, f"DL.RX-ERR-NAK: {RC_NAME} sent no Nak for a TLP with a framing error")
    await _rw(rc, bar, 4, 5)
    link.expect(link.both("L0") and link.link_downs == 0, "PL.LINK-UP: not in L0 after the odd packets")
    link.end()


@cocotb.test(timeout_time=100, timeout_unit="us")
async def test_replay_timer_hold(dut):
    """REPLAY_TIMER held while the link trains, then on from where it was
    (3.5.2.1): a Port alone, a TLP unacknowledged, a 1 us timer held 3 us."""
    p = Port()

    async def sink(pkt):
        await Timer(10, "ns")

    p.handle_tx = sink
    p.set_replay_timer(1000, "ns")
    seen = []
    p.on_replay = lambda reason: seen.append((reason, get_sim_time("ns")))
    p.retry_buffer.append(Tlp())
    t0 = get_sim_time("ns")
    p.start_replay_timer()
    await Timer(500, "ns")
    p.hold_replay_timer(True)
    await Timer(3000, "ns")
    held = list(seen)
    p.hold_replay_timer(False)
    await Timer(1000, "ns")
    want = [("timeout", t0 + 4000)]
    assert not held and seen == want, (f"DL.REPLAY: REPLAY_TIMER held 3 us from 0.5 us: replays {held} while held, "
                                       f"{seen} in all, not {want} (3.5.2.1)")


@cocotb.test(timeout_time=100, timeout_unit="us")
async def test_port_rules(dut):
    """A Port alone: a TLP 2048 behind NEXT_RCV_SEQ is a duplicate, Ack'd
    (3.5.3.1); an UpdateFC names its own VC (3.5.2.1); Tlp.check() finds a
    Length out of range and a Configuration Request of two DW (2.2.7)."""
    p = Port()
    sent = []

    async def sink(pkt):
        sent.append(pkt)
        await Timer(10, "ns")

    p.handle_tx = sink
    p.next_recv_seq = 2048
    t = Tlp()
    t.seq = 0
    await p.ext_recv(t)
    fails = [] if not p.nak_scheduled else ["a TLP 2048 behind NEXT_RCV_SEQ Nak'd, not taken as a duplicate"]
    p.fc_state[1].active = p.fc_state[1].fi2 = True
    p.send_fc.set()
    p.tx_queue_sync.set()
    await Timer(1, "us")
    upd = {DllpType.UPDATE_FC_P, DllpType.UPDATE_FC_NP, DllpType.UPDATE_FC_CPL}
    vcs = {d.vc for d in sent if isinstance(d, Dllp) and d.type in upd}
    if vcs != {1}:
        fails.append(f"UpdateFCs of VC1 went out as VC {sorted(vcs)}")
    mwr = Tlp()
    mwr.fmt_type, mwr.length = TlpType.MEM_WRITE, 0
    cfg = Tlp()
    cfg.fmt_type, cfg.length = TlpType.CFG_READ_0, 2
    bad = [n for n, x in (("a MemWr of Length 0", mwr), ("a CfgRd0 of 2 DW", cfg)) if x.check()]
    if bad:
        fails.append("Tlp.check() passed " + " and ".join(bad))
    assert not fails, "DL.PORT: " + "; ".join(fails)


@cocotb.test()
async def test_recovery_idle_lanes(dut):
    """Recovery.Idle back to Recovery.RcvrLock on a TS1 received there on a
    lane of the link (4.2.6.4.4), not on an old one of a lane outside it.
    The Ltssm alone, x4 trained x2: no link needed."""
    lt = Ltssm(EP_NAME, False, 4, 2, (1,), timing=TIMING)
    lt.link, lt.cfg, lt.lane_nums = 1, [0, 1], [0, 1, None, None]
    ts1 = Ts(False, 1, 0, 255, rate_id({1}), 0)
    lt.rx_last_ts[3] = ts1._replace(lane=3)     # from the training, lane 3 since cut off
    lt._enter("Recovery.Idle")
    lt._on_ts(0, ts1._replace(ts2=True))        # the partner's last TS2
    lt._fsm()
    assert lt.state == "Recovery.Idle", (f"PL.LINK-UP: {EP_NAME} left Recovery.Idle for {lt.state} on an old "
                                         "TS1 of a lane outside the link")
    lt._on_ts(1, ts1._replace(lane=1))
    lt._fsm()
    assert lt.state == "Recovery.RcvrLock", f"PL.LINK-UP: {EP_NAME} stayed in {lt.state} after a TS1 on lane 1"


async def _rw(rc, bar, n, seed):
    for i in range(n):
        data = bytes(((seed + i * 7 + j) & 0xFF) for j in range(4 * (1 + (i * 5 + seed) % 32)))
        addr = bar + 0x40 * (i % 16)
        await rc.mem_write(addr, data)
        rd = await rc.mem_read(addr, len(data), timeout=200, timeout_unit="us")
        assert rd == data, f"PL.L0-ONLY: BAR0 data mismatch at {addr:#x}"


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_packets(dut):
    """RootComplex and MemoryEndpoint over the link: enumeration, reads and
    writes, through a speed change and a Recovery under traffic."""
    link = Link(dut)
    rc = RootComplex()
    attach_port(link.rc, rc.make_port().downstream_port)
    ep = MemoryEndpoint()
    ep.vendor_id = 0x1234
    ep.device_id = 0x0003
    ep.add_mem_region(4096)
    dev = Device(ep)
    attach_port(link.ep, dev.upstream_port)
    await link.trained()

    await rc.enumerate(timeout=20, timeout_unit="us")
    f = rc.find_device((1, 0, 0))
    link.expect(f is not None, "PL.L0-ONLY: the endpoint was not enumerated")
    await rc.config_write(f.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar = f.bar[0] & ~0xF
    await _rw(rc, bar, 16, 1)

    traffic = cocotb.start_soon(_rw(rc, bar, 24, 2))
    await Timer(2, "us")
    link.expect(link.rc.change_speed(2), f"PL.SPEED: {RC_NAME} refused 5.0 GT/s")
    await traffic
    await link.until(lambda: link.both("L0", 2), 100, "PL.SPEED: not in L0 at 5.0 GT/s")

    traffic = cocotb.start_soon(_rw(rc, bar, 24, 3))
    await Timer(2, "us")
    link.ep.retrain()
    await traffic
    await link.until(lambda: link.both("L0", 2), 100, "PL.TS-RX8: not back in L0 after the Recovery")
    await Timer(10, "us")
    link.expect(link.link_downs == 0, "PL.LINK-UP: LinkUp lost")
    link.end(BASE_RULES + SPEED_RULES + ("PL.L0-ONLY",))


async def _rc_and_ep(link):
    """RootComplex and MemoryEndpoint on the link.
    Returns the RC and the endpoint's port; link.rc_port is the RC's."""
    rc = RootComplex()
    rc.max_payload_size = 1     # 256 bytes
    link.rc_port = rc.make_port().downstream_port
    attach_port(link.rc, link.rc_port)
    ep = MemoryEndpoint()
    ep.vendor_id = 0x1234
    ep.device_id = 0x0003
    ep.add_mem_region(4096)
    dev = Device(ep)
    attach_port(link.ep, dev.upstream_port)
    return rc, dev.upstream_port


async def _enumerate(link, rc):
    await link.trained()
    await rc.enumerate(timeout=20, timeout_unit="us")
    f = rc.find_device((1, 0, 0))
    link.expect(f is not None, "PL.L0-ONLY: the endpoint was not enumerated")
    await rc.config_write(f.pcie_id, 0x04, b"\x06\x00\x00\x00")
    return f.bar[0] & ~0xF


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_fc_wrap(dut):
    """300 posted writes of 256 bytes to an endpoint of 32 PH and 256 PD
    credits, its UpdateFCs held back at times: the RC stops at the limit and
    goes on at each UpdateFC, past the wrap of the 8-bit header and 12-bit
    data credit fields (2.6.1)."""
    link = Link(dut)
    rc, port = await _rc_and_ep(link)
    fc = port.fc_state[0]
    for st, n in ((fc.ph, 32), (fc.pd, 256)):
        st.rx_initial_allocation = st.rx_credits_allocated = st.rx_credits_advertised = n
    got = [0]
    recv = port.ext_recv

    async def count(pkt):
        if not isinstance(pkt, Dllp) and pkt.fmt_type in (TlpType.MEM_WRITE, TlpType.MEM_WRITE_64):
            got[0] += 1
        await recv(pkt)
    port.ext_recv = count
    bar = await _enumerate(link, rc)

    # Held 30 us in every 40: 256 data credits last 16 writes, about 18 us,
    # so the RC must stop before each hold ends
    stalls = []
    stop = []

    async def starve():
        while not stop:
            await Timer(10, "us")
            port.hold_fc(True)
            await Timer(22, "us")
            n = got[0]
            await Timer(8, "us")
            stalls.append(got[0] == n)
            port.hold_fc(False)
    st = cocotb.start_soon(starve())
    n_wr = 300
    for i in range(n_wr):
        data = bytes(((i + j) & 0xFF) for j in range(256))
        await rc.mem_write(bar + 256 * (i % 16), data)
    await link.until(lambda: got[0] >= n_wr, 2000, f"PL.L0-ONLY: {EP_NAME} took {got[0]} writes of {n_wr}")
    stop.append(1)
    await st
    await Timer(10, "us")
    link.expect(port.fc_overflow_count == 0, f"FC.OVERFLOW: {port.fc_overflow_count} TLPs past the credits "
                                             f"{EP_NAME} advertised (2.6.1.2)")
    link.expect(got[0] == n_wr, f"PL.L0-ONLY: {EP_NAME} took {got[0]} writes of {n_wr}")
    link.expect(sum(stalls) >= 2, f"FC.OVERFLOW: {RC_NAME} never stopped at the credit limit ({stalls})")
    for i in range(n_wr - 16, n_wr):
        rd = await rc.mem_read(bar + 256 * (i % 16), 256, timeout=200, timeout_unit="us")
        link.expect(rd == bytes(((i + j) & 0xFF) for j in range(256)), f"PL.L0-ONLY: write {i} read back wrong")
    link.expect(link.link_downs == 0, "PL.LINK-UP: LinkUp lost")
    link.end(BASE_RULES + ("PL.L0-ONLY",))
