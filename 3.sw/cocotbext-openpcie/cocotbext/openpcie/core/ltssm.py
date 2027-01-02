# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""The LTSSM of a PCIe 2.1 port, symbol by symbol (4.2.6).

States: Detect, Polling, Configuration, L0, Recovery, with the speed change
to 5.0 GT/s and back. Lanes: polarity inversion (4.2.4.4); an Upstream
Port also reverses its lanes and trains a link narrower than the port
(4.2.6.3). A Downstream Port goes to Hot Reset and Disabled when directed
(hot_reset_req, disable_req: Secondary Bus Reset, Link Disable; 4.2.6.11,
4.2.6.9). Not modelled: Polling.Compliance, L0s, L1, L2, Loopback; Hot Reset
and Disabled at an Upstream Port; a Downstream Port's lane reversal and
narrower links.

One Ltssm per port. step() runs once per PCLK: it takes the received word
and the PHY's answers, and gives the word to send. Its PIPE requests are
attributes: mac_reset, powerdown, rate, tx_detect_rx. PipeMac (pipe.py)
ties it to PIPE signals.

A word is a list per lane of `symbols` (k, byte) pairs, or None for a lane
in electrical idle. TX words never mix data and idle: every unit sent
(an ordered set, a packet, Idle data) ends on a word boundary.
"""

import logging
from collections import deque
from dataclasses import dataclass, replace

from cocotb.triggers import Event

from .framing import (EIEOS, EIOS, K_COM, K_EDB, K_EIE, K_END, K_FTS, K_IDL, K_PAD, K_SDP, K_SKP, K_STP,
                      TC_DISABLE_LINK, TC_HOT_RESET, TC_NO_SCRAMBLE, Scrambler, Ts, rate_id, skp_os, ts_os,
                      ts_parse)

# TS1/TS2 identifiers of a lane whose polarity is swapped: D21.5, D26.5 (4.2.4.4)
TS_IDS_INVERTED = ([(0, 0xB5)] * 10, [(0, 0xBA)] * 10)

# Link widths (4.2.4.9)
WIDTHS = (1, 2, 4, 8, 12, 16, 32)

# PIPE PowerDown
P0, P0S, P1, P2 = 0, 1, 2, 3

# RxStatus: a receiver found (PIPE 3.0)
RX_STATUS_FOUND = 0b011
RX_STATUS_DECODE_ERR = 0b100


@dataclass
class LtssmTiming:
    """Timeouts in ns (4.2.6). The defaults are the spec's.

    Tests shorten the ms ones with scaled(). Polling.Active must stay
    above the time of 1024 TS1: 65.5 us at 2.5 GT/s.
    """
    detect_quiet: float = 12e6
    polling_active: float = 24e6
    polling_config: float = 48e6
    cfg_linkwidth_start: float = 24e6
    cfg: float = 2e6               # the other Configuration substates
    rcvrlock: float = 24e6
    rcvrcfg: float = 48e6          # also Recovery.Speed
    rec_idle: float = 2e6
    hot_reset: float = 2e6         # Hot Reset without the partner's answer (4.2.6.11)
    speed_idle_ok: float = 800     # electrical idle in Recovery.Speed (4.2.6.4.2)
    speed_idle_fail: float = 6000

    def scaled(self, f, **kw):
        """The ms timeouts times f; speed_idle_* kept. kw overrides any."""
        ms = ("detect_quiet", "polling_active", "polling_config", "cfg_linkwidth_start", "cfg",
              "rcvrlock", "rcvrcfg", "rec_idle", "hot_reset")
        t = replace(self, **{n: getattr(self, n) * f for n in ms})
        return replace(t, **kw)


class _LaneRx:
    """One lane's receiver: ordered sets, and data descrambled."""

    def __init__(self):
        self.scr = Scrambler()
        self.buf = None
        self.need = 0
        self.kind = None

    def idle(self):
        self.buf = None

    def feed(self, k, b):
        """One symbol. Returns a list of events: ("ts", Ts), ("eios",),
        ("eieos",), ("skp", n), ("fts",), ("cut",), ("inv",): a TS of a
        lane with its polarity swapped, ("data", k, byte)."""
        ev = []
        if self.buf is not None:
            if self.kind == "skp":
                if k and b == K_SKP:
                    self.buf.append((k, b))
                    return ev
                ev.append(("skp", len(self.buf) - 1))
                self.buf = None
            elif k and b == K_COM:
                ev.append(("cut",))
                self.buf = None
            else:
                self.scr.symbol(k, b, scramble=False)
                self.buf.append((k, b))
                if len(self.buf) == 2:
                    if (k, b) == (1, K_SKP):
                        self.kind, self.need = "skp", 0
                    elif (k, b) == (1, K_IDL):
                        self.kind, self.need = "eios", 4
                    elif (k, b) == (1, K_FTS):
                        self.kind, self.need = "fts", 4
                    elif (k, b) == (1, K_EIE):
                        self.kind, self.need = "eieos", 16
                    else:
                        self.kind, self.need = "ts", 16
                if self.kind != "skp" and len(self.buf) == self.need:
                    if self.kind == "ts":
                        ts = ts_parse(self.buf)
                        inv = not ts and self.buf[6:] in TS_IDS_INVERTED
                        ev.append(("ts", ts) if ts else ("inv",) if inv else ("cut",))
                    else:
                        ev.append((self.kind,))
                    self.buf = None
                return ev
        if k and b == K_COM:
            self.scr.reset()
            self.buf = [(k, b)]
            self.kind = None
            return ev
        ev.append(("data", k, self.scr.symbol(k, b)))
        return ev


class Ltssm:
    """A port's LTSSM. downstream=True: a Downstream Port (the RC's)."""

    # Counts, PCIe 2.1 4.2.6. Tests may change them on one object.
    POLL_TS1_MIN = 1024       # TS1 sent in Polling.Active (4.2.6.2.1)
    RX_CONSEC = 8             # TS1/TS2 received in a row to move on
    CFG_RX_CONSEC = 2         # Configuration's TS1 handshakes (4.2.6.3)
    TS2_AFTER_RX = 16         # TS2 sent after one received
    SPEED_TS2_AFTER_RX = 32   # with speed_change, before Recovery.Speed (4.2.6.4.3)
    IDLE_RX_CONSEC = 8        # Idle data received in a row (4.2.6.3.6, 4.2.6.4.4)
    IDLE_AFTER_RX = 16        # Idle data sent after one received
    SKP_INTERVAL = 1200       # Symbol Times, 1180 to 1538 (4.2.7.1)
    EIEOS_EVERY = 32          # TS1/TS2 between two EIEOS at 5.0 GT/s (4.2.4.2)
    EIOS_COUNT = {1: 1, 2: 2}  # EIOS before electrical idle, by rate (4.2.4.2)
    DISABLE_TS1 = 16          # TS1 with Disable Link before EIOS: 16 to 32 (4.2.6.9)
    RESET_CYCLES = 4          # PCLK of PIPE Reset

    def __init__(self, name, downstream, lanes=1, symbols=2, gens=(1, 2), link_number=1, n_fts=255,
                 timing=None, scramble=True):
        self.log = logging.getLogger(f"cocotb.openpcie.Ltssm.{name}")
        self.name = name
        self.downstream = downstream
        self.lanes = lanes
        self.symbols = symbols
        self.gens = set(gens)
        self.link_number = link_number
        self.n_fts = n_fts
        self.timing = timing or LtssmTiming()
        self.scramble = scramble
        # An Upstream Port takes reversed Lane numbers as they come, its
        # lanes reversed (4.2.4.9.1, 4.2.6.3.2.2); False: it answers with its
        # own order, for the Downstream Port to reverse
        self.lane_reversal = True

        self.now = 0.0
        self.state = "Reset"
        self.t_enter = 0.0
        self.sub = 0
        self.history = []
        self.on_state = None
        self.on_rx_frame = None
        # A PHY's decode error (RxStatus 100b) in a packet: on_rx_error("tlp"
        # or "dllp"); rx_error_count counts PCLKs with one in L0 (4.2.1.3)
        self.on_rx_error = None
        self.rx_error_count = 0
        # Framing errors in packets, also on_rx_error(kind) (4.2.2.1)
        self.framing_error_count = 0
        self.rx_dec_err = False
        self.on_link_up = None

        # Link
        self.link_up = False
        self.gen = 1
        self.gen_cap = max(self.gens)   # Target Link Speed
        self.partner_gens = set()
        self.link = None
        self.lane_nums = [None] * lanes
        # Lanes: act, those in training (all, then those that answered, then
        # the link's); cfg, the link's, the physical lane of each logical
        # one; tx_on, those out of electrical idle when sending
        self.act = list(range(lanes))
        self.cfg = list(range(lanes))
        self.tx_on = [True] * lanes
        self.rx_ok8 = [False] * lanes      # 8 TS in a row, this Polling.Active
        self.rx_polarity = [False] * lanes  # PIPE RxPolarity (4.2.4.4)
        self.speed_req = False
        self.retrain_req = False
        # A Downstream Port's directions, held by software as long as the bit:
        # Secondary Bus Reset (Hot Reset), Link Disable (Disabled)
        self.hot_reset_req = False
        self.disable_req = False
        self.directed_speed_change = False
        self.changed_speed_recovery = False
        self.successful_speed = False
        self.speed_new_gen = 1
        self.l0_entry_gen = 1
        self.idle_to_rlock = False
        self.t_idle = None

        # PIPE requests and answers
        self.mac_reset = 1
        self.powerdown = P1
        self.rate = 0
        self.tx_detect_rx = 0
        self.phy_wait = False
        self.phy_status = 0
        self.rx_status = 0
        self.rx_elec_idle = [True] * lanes

        # TX
        self.txq = [deque() for _ in range(lanes)]
        self.scr = [Scrambler() for _ in range(lanes)]
        self.tx_mode = "elec"
        self.tx_ts2 = False
        self.tx_links = [None] * lanes
        self.tx_lanes = [None] * lanes
        self.tx_ts_count = 0
        self.tx_after = 0          # TS2 or Idle data sent after rx_seen
        self.tx_sc_after = 0       # TS2 with speed_change sent after rx_sc_seen
        self.tx_since_eieos = 0
        self.eieos_first = False
        self.skp_count = 0
        self.frames = deque()

        # RX
        self.rx = [_LaneRx() for _ in range(lanes)]
        self.rx_cnt = [0] * lanes
        self.rx_sc_cnt = [0] * lanes
        self.rx_idle = 0
        self.rx_idle_ok = False    # IDLE_RX_CONSEC in a row, once
        self.rx_seen = False       # the first TS2 (or Idle data) of the substate
        self.rx_sc_seen = False    # ... TS2 with speed_change
        self.rx_ts_any = False     # a TS1/TS2 in L0 or Recovery.Idle
        self.rx_lock_seen = False  # a TS with our numbers in Recovery.RcvrLock
        self.rx_idle_ts1 = False   # a TS1 on a lane of the link in Recovery.Idle
        self.rx_eios = False
        self.rx_eios_any = False   # an EIOS in this state
        self.rx_hr_cnt = [0] * lanes   # TS1 with Hot Reset in a row, our numbers
        self.rx_last_ts = [None] * lanes
        self.pkt = None

    # ---- API -----------------------------------------------------------------

    @property
    def width(self):
        """The link's width: its lanes, once trained (Link Status, 7.8.8)."""
        return len(self.cfg)

    @property
    def adv_gens(self):
        """The rates the TS advertise: ours up to Target Link Speed."""
        return {g for g in self.gens if g <= self.gen_cap}

    def change_speed(self, gen):
        """Direct a speed change to gen (1 or 2), as Target Link Speed and
        Retrain Link do. False if either port lacks the rate."""
        if gen not in self.gens or (self.partner_gens and gen not in self.partner_gens):
            return False
        self.gen_cap = gen
        self.speed_req = True
        return True

    def retrain(self):
        """Recovery without a speed change (Retrain Link)."""
        self.retrain_req = True

    def send_frame(self, frame, k_mask):
        """Queue a packet, STP or SDP to END. The Event fires once sent."""
        ev = Event()
        self.frames.append((frame, k_mask, ev))
        return ev

    # ---- One PCLK ------------------------------------------------------------

    def step(self, now, rx_words, rx_elec_idle, phy_status, rx_status):
        self.now = now
        self.phy_status = phy_status
        self.rx_status = rx_status
        self.rx_elec_idle = list(rx_elec_idle)
        self._rx(rx_words)
        self._fsm()
        return self._tx_word()

    # ---- States --------------------------------------------------------------

    def _enter(self, state):
        if state == self.state:
            return
        self.log.info("%s: %s -> %s at %.1f ns (%s GT/s)", self.name, self.state, state, self.now,
                      "5.0" if self.gen == 2 else "2.5")
        self.state = state
        self.t_enter = self.now
        self.sub = 0
        self.history.append((self.now, state))
        if state == "Detect.Quiet":
            self.act = list(range(self.lanes))
            self.cfg = list(range(self.lanes))
            self.tx_on = [True] * self.lanes
            self.rx_polarity = [False] * self.lanes
        elif state == "Polling.Active":
            self.rx_ok8 = [False] * self.lanes
        self.rx_cnt = [0] * self.lanes
        self.rx_sc_cnt = [0] * self.lanes
        self.rx_idle = 0
        self.rx_idle_ok = False
        self.rx_seen = False
        self.rx_sc_seen = False
        self.rx_ts_any = False
        self.rx_lock_seen = False
        self.rx_idle_ts1 = False
        self.rx_eios_any = False
        self.rx_hr_cnt = [0] * self.lanes
        self.tx_ts_count = 0
        self.tx_after = 0
        self.tx_sc_after = 0
        self.tx_since_eieos = 0
        self.eieos_first = False
        if self.on_state:
            self.on_state(self, state)

    def _timeout(self, t):
        return self.now - self.t_enter >= t

    def _phy_set(self, powerdown, rate):
        """Ask the PHY for powerdown and rate. True once granted."""
        if self.phy_wait:
            if self.phy_status:
                self.phy_wait = False
                return True
            return False
        if (powerdown, rate) != (self.powerdown, self.rate):
            self.powerdown, self.rate = powerdown, rate
            self.phy_wait = True
            return False
        return True

    def _set_tx_ts(self, ts2, link, lanes):
        """TS on every lane; link on those in training (act), PAD on the rest."""
        self.tx_mode = "ts"
        self.tx_ts2 = ts2
        self.tx_links = [link if p in self.act else None for p in range(self.lanes)]
        self.tx_lanes = list(lanes)

    def _link_down(self):
        """LinkUp 0: the Data Link Layer goes to DL_Inactive (Table 4-7)."""
        if self.link_up:
            self.link_up = False
            if self.on_link_up:
                self.on_link_up(self, False)

    def _to_detect(self):
        self._link_down()
        self.link = None
        self.lane_nums = [None] * self.lanes
        self.directed_speed_change = False
        self.changed_speed_recovery = False
        self.idle_to_rlock = False
        self.partner_gens = set()
        self._enter("Detect.Quiet")

    def _all(self, cnt, n):
        """n or more on every lane in training."""
        return all(cnt[p] >= n for p in self.act)

    def _ts0(self):
        """The last TS on the link's logical lane 0."""
        return self.rx_last_ts[self.cfg[0]]

    def _common_gen(self, partner):
        common = self.adv_gens & partner
        return max(common) if common else 1

    def _detect_active(self):
        """Detect.Active: receiver detection in P1 (4.2.6.1.2)."""
        if self.sub == 0:
            self.tx_detect_rx = 1
            self.sub = 1
        elif self.sub == 1 and self.phy_status:
            self.tx_detect_rx = 0
            if (self.rx_status & 0x7) == RX_STATUS_FOUND:
                self.sub = 2
            else:
                self._enter("Detect.Quiet")
        elif self.sub == 2 and self._phy_set(P0, 0):
            self._enter("Polling.Active")

    def _fsm(self):
        st = self.state
        tm = self.timing
        if st == "Reset":
            self.sub += 1
            if self.sub > self.RESET_CYCLES:
                self.mac_reset = 0
                if not self.phy_status:
                    self._enter("Detect.Quiet")
            return

        if st == "Detect.Quiet":
            self.tx_mode = "elec"
            if not self._phy_set(P1, 0):
                return
            self.gen = 1
            if self._timeout(tm.detect_quiet) or not all(self.rx_elec_idle):
                self._enter("Detect.Active")

        elif st == "Detect.Active":
            self._detect_active()

        elif st == "Polling.Active":
            self._set_tx_ts(False, None, [None] * self.lanes)
            if self.tx_ts_count >= self.POLL_TS1_MIN and self._all(self.rx_cnt, self.RX_CONSEC):
                self._enter("Polling.Configuration")
            elif self._timeout(tm.polling_active):
                # 24 ms: on with the lanes that got 8 in a row, if any; the
                # predetermined number of lanes is one (4.2.6.2.1)
                ok = [p for p in range(self.lanes) if self.rx_ok8[p]]
                if ok and self.tx_ts_count >= self.POLL_TS1_MIN:
                    self.act = ok
                    self._enter("Polling.Configuration")
                else:
                    self._to_detect()

        elif st == "Polling.Configuration":
            self._set_tx_ts(True, None, [None] * self.lanes)
            if self._all(self.rx_cnt, self.RX_CONSEC) and self.tx_after >= self.TS2_AFTER_RX:
                self._enter("Configuration.Linkwidth.Start")
                self.eieos_first = self.gen == 2
            elif self._timeout(tm.polling_config):
                self._to_detect()

        elif st == "Configuration.Linkwidth.Start":
            if self.downstream and self.disable_req:
                self.link = self.link_number
                self._enter("Disabled")
                return
            if self.downstream:
                self.link = self.link_number
                self._set_tx_ts(False, self.link, [None] * self.lanes)
            else:
                self._set_tx_ts(False, None, [None] * self.lanes)
            if self._all(self.rx_cnt, self.CFG_RX_CONSEC):
                if self.downstream:
                    self.lane_nums = list(range(self.lanes))
                    self._enter("Configuration.Lanenum.Wait")
                else:
                    self.link = self.rx_last_ts[self.act[0]].link
                    self._enter("Configuration.Linkwidth.Accept")
            elif self._timeout(tm.cfg_linkwidth_start):
                self._to_detect()

        elif st == "Configuration.Linkwidth.Accept":    # Upstream Port only
            self._set_tx_ts(False, self.link, [None] * self.lanes)
            if self._all(self.rx_cnt, self.CFG_RX_CONSEC) and self._assign_lanes():
                self._enter("Configuration.Lanenum.Wait")
            elif self._timeout(tm.cfg):
                self._to_detect()

        elif st == "Configuration.Lanenum.Wait":
            self._set_tx_ts(False, self.link, self.lane_nums)
            if self._all(self.rx_cnt, self.CFG_RX_CONSEC):
                self._enter("Configuration.Complete")
            elif self._timeout(tm.cfg):
                self._to_detect()

        elif st == "Configuration.Complete":
            self._set_tx_ts(True, self.link, self.lane_nums)
            if self._all(self.rx_cnt, self.RX_CONSEC) and self.tx_after >= self.TS2_AFTER_RX:
                self.partner_gens = self._ts0().gens
                # Lanes outside the link: electrical idle (4.2.6.3.5)
                self.tx_on = [p in self.cfg for p in range(self.lanes)]
                self._enter("Configuration.Idle")
            elif self._timeout(tm.cfg):
                self._to_detect()

        elif st == "Configuration.Idle":
            self.tx_mode = "idle"
            self._set_link_up()
            if self.rx_idle_ok and self.tx_after >= self.IDLE_AFTER_RX:
                self._enter_l0()
            elif self._timeout(tm.cfg):
                self._idle_timeout()

        elif st == "L0":
            self.tx_mode = "l0"
            if self.downstream and (self.hot_reset_req or self.disable_req):
                # Hot Reset and Disabled are reached through Recovery (4.2.6.4.4)
                self._enter_recovery()
                return
            if self.speed_req:
                self.speed_req = False
                target = self._common_gen(self.partner_gens)
                if target != self.gen:
                    self.directed_speed_change = True
                    self._enter_recovery()
                    return
            if self.retrain_req:
                self.retrain_req = False
                self._enter_recovery()
            elif self.rx_ts_any:
                self._enter_recovery()
            elif all(self.rx_elec_idle[p] for p in self.act) and not self.rx_eios:
                self.log.info("%s: electrical idle without EIOS in L0", self.name)
                self._enter_recovery()

        elif st == "Recovery.RcvrLock":
            self._set_tx_ts(False, self.link, self.lane_nums)
            if not self.directed_speed_change and self._all(self.rx_sc_cnt, self.RX_CONSEC):
                target = self._common_gen(self._ts0().gens)
                if target != self.gen:
                    self.directed_speed_change = True
                    self.rx_cnt = [0] * self.lanes
            if self._all(self.rx_cnt, self.RX_CONSEC):
                self.partner_gens = self._ts0().gens
                self._enter("Recovery.RcvrCfg")
            elif self._timeout(tm.rcvrlock):
                if self.changed_speed_recovery:
                    self._to_speed(self.l0_entry_gen, False)
                elif self.gen > 1:
                    self._to_speed(1, False)
                else:
                    self._rcvrlock_timeout()

        elif st == "Recovery.RcvrCfg":
            self._set_tx_ts(True, self.link, self.lane_nums)
            target = self._common_gen(self._ts0().gens) if self._ts0() else self.gen
            if (self.directed_speed_change and self._all(self.rx_sc_cnt, self.RX_CONSEC)
                    and self.tx_sc_after >= self.SPEED_TS2_AFTER_RX and target != self.gen):
                self._to_speed(target, True)
            elif (self._all(self.rx_cnt, self.RX_CONSEC)
                  or (self._all(self.rx_sc_cnt, self.RX_CONSEC) and target == self.gen)) \
                    and self.tx_after >= self.TS2_AFTER_RX:
                self.directed_speed_change = False
                self._enter("Recovery.Idle")
            elif self._timeout(tm.rcvrcfg):
                self._to_detect()

        elif st == "Recovery.Speed":
            self._speed()

        elif st == "Recovery.Idle":
            self.tx_mode = "idle"
            if self.downstream and self.disable_req:
                self._enter("Disabled")
            elif self.downstream and self.hot_reset_req:
                self._enter("Hot Reset")
            elif self.rx_idle_ts1:
                self._enter_recovery(from_l0=False)
            elif self.rx_idle_ok and self.tx_after >= self.IDLE_AFTER_RX:
                self._enter_l0()
            elif self._timeout(tm.rec_idle):
                self._idle_timeout()

        elif st == "Hot Reset":
            self._hot_reset()

        elif st == "Disabled":
            self._disabled()

    def _hot_reset(self):
        """Hot Reset, directed (4.2.6.11): TS1 with Hot Reset and our numbers.
        The partner's two in a row take LinkUp down; then Detect once no
        longer directed. Without them, Detect after the 2 ms timeout. An EIOS
        before electrical idle (4.2.4.2)."""
        if self.sub == 0:
            self._set_tx_ts(False, self.link, self.lane_nums)
            if any(n >= 2 for n in self.rx_hr_cnt):
                self._link_down()
            # Directed: the 2 ms timeout, and as long as directed (4.2.6.11)
            if self._timeout(self.timing.hot_reset) and not self.hot_reset_req:
                self.sub = 1
        if self.sub == 1:
            self.tx_mode = "eios"
            self.sub = 2
        elif self.sub == 2 and self.tx_mode == "elec" and not any(self.txq[self.cfg[0]]):
            self._to_detect()

    def _disabled(self):
        """Disabled, directed (4.2.6.9): DISABLE_TS1 TS1 with Disable Link,
        an EIOS, electrical idle. An EIOS sent and received: LinkUp 0. A
        Downstream Port goes to Detect once no longer directed."""
        if self.sub == 0:
            self._set_tx_ts(False, self.link, self.lane_nums)
            if self.tx_ts_count >= self.DISABLE_TS1:
                self.tx_mode = "eios"
                self.sub = 1
        elif self.sub == 1 and self.tx_mode == "elec" and not any(self.txq[self.cfg[0]]):
            self.sub = 2
        if self.sub == 2 and self.rx_eios_any:
            self._link_down()
        if self.sub == 2 and not self.disable_req:
            self._to_detect()

    def _assign_lanes(self):
        """Configuration.Linkwidth.Accept, an Upstream Port (4.2.6.3.2.2):
        the link's lanes and their numbers from the Lane numbers received.
        False while they form no link."""
        got = {p: self.rx_last_ts[p].lane for p in self.act}
        if self.lane_reversal:
            by_num = {n: p for p, n in got.items()}   # as received, reversed or not
        else:
            by_num = {p: p for p in got}              # our own order
        m = 0
        while m in by_num:
            m += 1
        m = max((w for w in WIDTHS if w <= m), default=0)
        if not m:
            return False
        self.cfg = [by_num[i] for i in range(m)]
        self.act = sorted(self.cfg)
        self.lane_nums = [None] * self.lanes
        for i, p in enumerate(self.cfg):
            self.lane_nums[p] = i
        return True

    def _on_inv(self, lane):
        """A TS with its polarity swapped: inverted from here, in Polling
        (4.2.4.4, 4.2.6.2.3)."""
        if self.state.startswith("Polling"):
            self.rx_polarity[lane] = not self.rx_polarity[lane]
            self.log.info("%s: lane %d polarity %s", self.name, lane,
                          "inverted" if self.rx_polarity[lane] else "restored")

    def _set_link_up(self):
        if not self.link_up:
            self.link_up = True
            if self.on_link_up:
                self.on_link_up(self, True)

    def _enter_l0(self):
        self.idle_to_rlock = False
        self.changed_speed_recovery = False
        self._enter("L0")

    def _idle_timeout(self):
        """Configuration.Idle, Recovery.Idle: first to Recovery, then Detect."""
        if not self.idle_to_rlock:
            self.idle_to_rlock = True
            self._enter_recovery(from_l0=False)
        else:
            self._to_detect()

    def _enter_recovery(self, from_l0=True):
        if from_l0:
            self.l0_entry_gen = self.gen
            self.changed_speed_recovery = False
        self._enter("Recovery.RcvrLock")
        self.eieos_first = self.gen == 2

    def _rcvrlock_timeout(self):
        """Recovery.RcvrLock timed out at 2.5 GT/s (4.2.6.4.1): Configuration
        if a lane of the link got a TS1 or TS2 with its Link and Lane numbers
        since entry, else Detect."""
        self.directed_speed_change = False
        if self.rx_lock_seen:
            self._enter("Configuration.Linkwidth.Start")
            self.eieos_first = self.gen == 2
        else:
            self._to_detect()

    def _to_speed(self, gen, ok):
        self.speed_new_gen = gen
        self.successful_speed = ok
        self.directed_speed_change = False
        self._enter("Recovery.Speed")

    def _speed(self):
        """Recovery.Speed (4.2.6.4.2): EIOS, electrical idle, the new rate."""
        tm = self.timing
        if self.sub == 0:
            self.tx_mode = "eios"
            self.sub = 1
        elif self.sub == 1:
            if self.tx_mode == "elec" and not any(self.txq[self.cfg[0]]) and all(self.rx_elec_idle):
                self.t_idle = self.now
                self.sub = 2
        elif self.sub == 2:
            if not all(self.rx_elec_idle):
                self.t_idle = self.now
            wait = tm.speed_idle_ok if self.successful_speed else tm.speed_idle_fail
            if self.now - self.t_idle >= wait:
                self.sub = 3
        elif self.sub == 3:
            if self._phy_set(P0, self.speed_new_gen - 1):
                self.gen = self.speed_new_gen
                self.changed_speed_recovery = self.successful_speed
                self._enter_recovery(from_l0=False)
                return
        if self._timeout(tm.rcvrcfg):
            self._to_detect()

    # ---- Receive -------------------------------------------------------------

    def _ts_pred(self, lane, ts):
        """Does a received TS count toward this substate's exit?"""
        st = self.state
        pad = ts.link is None and ts.lane is None
        if st == "Polling.Active":
            return pad
        if st == "Polling.Configuration":
            return pad and ts.ts2
        if st == "Configuration.Linkwidth.Start":
            if self.downstream:
                return not ts.ts2 and ts.link == self.link_number and ts.lane is None
            prev = self.rx_last_ts[lane]
            return (not ts.ts2 and ts.link is not None and ts.lane is None
                    and (self.rx_cnt[lane] == 0 or (prev is not None and prev.link == ts.link)))
        if st == "Configuration.Linkwidth.Accept":
            return not ts.ts2 and ts.link == self.link and ts.lane is not None
        if st == "Configuration.Lanenum.Wait":
            match = ts.link == self.link and ts.lane == self.lane_nums[lane]
            return match and (ts.ts2 != self.downstream)
        match = ts.link == self.link and ts.lane == self.lane_nums[lane]
        if st == "Configuration.Complete":
            return match and ts.ts2
        if st == "Recovery.RcvrLock":
            # A speed change we cannot follow: take the partner's TS as they are
            stuck = ts.speed_change and not self.directed_speed_change and self._common_gen(ts.gens) == self.gen
            return match and (ts.speed_change == self.directed_speed_change or stuck)
        if st == "Recovery.RcvrCfg":
            return match and ts.ts2 and not ts.speed_change
        return False

    def _on_ts(self, lane, ts):
        st = self.state
        ok = self._ts_pred(lane, ts)
        self.rx_cnt[lane] = self.rx_cnt[lane] + 1 if ok else 0
        if st == "Polling.Active" and self.rx_cnt[lane] >= self.RX_CONSEC:
            self.rx_ok8[lane] = True
        match = ts.link == self.link and ts.lane == self.lane_nums[lane]
        if st == "Hot Reset":
            hr = match and not ts.ts2 and ts.ctrl & TC_HOT_RESET
            self.rx_hr_cnt[lane] = self.rx_hr_cnt[lane] + 1 if hr else 0
        if st == "Recovery.RcvrLock":
            sc = match and ts.speed_change
            self.rx_sc_cnt[lane] = self.rx_sc_cnt[lane] + 1 if sc else 0
            self.rx_lock_seen |= match and lane in self.cfg
        elif st == "Recovery.RcvrCfg":
            sc = match and ts.ts2 and ts.speed_change
            self.rx_sc_cnt[lane] = self.rx_sc_cnt[lane] + 1 if sc else 0
            if match and ts.ts2 and not self.rx_seen:
                self.rx_seen = True
                self.tx_since_eieos = 0
            if sc:
                self.rx_sc_seen = True
        elif st in ("Polling.Configuration", "Configuration.Complete") and ok:
            self.rx_seen = True
        if st in ("L0", "Recovery.Idle", "Configuration.Idle"):
            self.rx_ts_any = True
        if st == "Recovery.Idle" and lane in self.cfg and not ts.ts2:
            self.rx_idle_ts1 = True
        self.rx_last_ts[lane] = ts
        self.rx_eios = False
        self.rx_idle = 0

    def _rx(self, words):
        S = self.symbols
        self.rx_dec_err = any(((self.rx_status >> 3 * lane) & 7) == RX_STATUS_DECODE_ERR
                              for lane in range(self.lanes))
        if self.rx_dec_err and self.state == "L0":
            self.rx_error_count += 1
        for lane in range(self.lanes):
            if words[lane] is None:
                self.rx[lane].idle()
                self.rx_cnt[lane] = 0
                self.rx_sc_cnt[lane] = 0
        for b in range(S):
            col = []
            for lane in range(self.lanes):
                w = words[lane]
                if w is None:
                    col.append(None)
                    continue
                k, v = w[b]
                data = None
                for ev in self.rx[lane].feed(k, v):
                    kind = ev[0]
                    if kind == "ts":
                        self._on_ts(lane, ev[1])
                    elif kind == "eios":
                        self.rx_eios = True
                        self.rx_eios_any = True
                    elif kind in ("cut", "inv"):
                        self.rx_cnt[lane] = 0
                        self.rx_sc_cnt[lane] = 0
                        if kind == "inv":
                            self._on_inv(lane)
                    elif kind == "data":
                        data = (ev[1], ev[2])
                col.append(data)
            col = [col[p] for p in self.cfg]   # the link's lanes, lane 0 first
            if all(c is not None for c in col):
                self._rx_column(col)
            elif any(c is not None for c in col):
                self.rx_idle = 0

    def _rx_column(self, col):
        """One data symbol on every lane: Idle data or a packet, lane 0 first."""
        if self.pkt is None and all(c == (0, 0) for c in col):
            self.rx_idle += 1
            if self.rx_idle >= self.IDLE_RX_CONSEC:
                self.rx_idle_ok = True
            if not self.rx_seen and self.state in ("Configuration.Idle", "Recovery.Idle"):
                self.rx_seen = True
            return
        self.rx_idle = 0
        self.rx_cnt = [0] * self.lanes
        for k, v in col:
            if self.pkt is None:
                if k and v in (K_STP, K_SDP):
                    self.pkt = [(k, v)]
                continue
            self.pkt.append((k, v))
            kind = "tlp" if self.pkt[0][1] == K_STP else "dllp"
            if k and v == K_END:
                pkt, self.pkt = self.pkt, None
                # A DLLP is 8 symbols, a TLP at least 8: STP, seq, LCRC, END
                short = len(pkt) != 8 if kind == "dllp" else len(pkt) < 8
                if short:
                    self._framing_error(kind, f"a {kind.upper()} of {len(pkt)} symbols")
                elif self.on_rx_frame:
                    frame = bytes(s[1] for s in pkt)
                    k_mask = sum(1 << i for i, s in enumerate(pkt) if s[0])
                    self.on_rx_frame(frame, k_mask)
            elif k and v != K_PAD:
                if self.rx_dec_err and v == K_EDB:
                    # A receive error, not a nullified TLP: the DLL Naks a TLP (3.5.3.1)
                    self.log.warning("%s: receive error in a %s", self.name, kind.upper())
                    if self.on_rx_error:
                        self.on_rx_error(kind)
                elif v != K_EDB:
                    self._framing_error(kind, f"K {v:02x} inside a {kind.upper()}")
                self.pkt = None
            elif kind == "dllp" and len(self.pkt) > 7:
                self._framing_error(kind, "a DLLP without END")
                self.pkt = None

    def _framing_error(self, kind, what):
        """A framing error: a Receiver Error, the packet lost (4.2.2.1)."""
        self.framing_error_count += 1
        self.log.warning("%s: framing error, %s", self.name, what)
        if self.on_rx_error:
            self.on_rx_error(kind)

    # ---- Transmit ------------------------------------------------------------

    def _can_send_packets(self):
        return self.state == "L0"

    def _ts_fields(self, lane):
        sc = self.directed_speed_change and self.state.startswith("Recovery")
        ctrl = 0 if self.scramble else TC_NO_SCRAMBLE
        if self.state == "Hot Reset":
            ctrl |= TC_HOT_RESET
        elif self.state == "Disabled":
            ctrl |= TC_DISABLE_LINK
        return Ts(self.tx_ts2, self.tx_links[lane], self.tx_lanes[lane], self.n_fts, rate_id(self.adv_gens, sc), ctrl)

    def _ts_symbols(self, lane):
        return ts_os(self._ts_fields(lane))

    def _push_os(self, per_lane):
        n = len(per_lane[0])
        for lane in range(self.lanes):
            if not self.tx_on[lane]:
                self.txq[lane].extend([None] * n)
                continue
            for k, v in per_lane[lane]:
                self.txq[lane].append((k, self.scr[lane].symbol(k, v, scramble=False)))
        self.skp_count += n

    def _push_idle(self, n):
        for lane in range(self.lanes):
            if not self.tx_on[lane]:
                self.txq[lane].extend([None] * n)
                continue
            for _ in range(n):
                self.txq[lane].append((0, self.scr[lane].symbol(0, 0, self.scramble)))
        self.skp_count += n
        if self.rx_seen:
            self.tx_after += n

    def _push_frame(self):
        """Symbol i on logical lane i mod width (4.2.2); other lanes idle."""
        frame, k_mask, ev = self.frames.popleft()
        L = self.width
        cols = (len(frame) + L - 1) // L
        for lane in range(self.lanes):
            if lane not in self.cfg:
                self.txq[lane].extend([None] * cols)
        for c in range(cols):
            for i, lane in enumerate(self.cfg):
                j = c * L + i
                if j < len(frame):
                    k = (k_mask >> j) & 1
                    v = frame[j]
                else:
                    k, v = 1, K_PAD
                self.txq[lane].append((k, self.scr[lane].symbol(k, v, self.scramble)))
        self.skp_count += cols
        ev.set()
        pad = -cols % self.symbols
        if pad:
            rx_seen, self.rx_seen = self.rx_seen, False
            self._push_idle(pad)
            self.rx_seen = rx_seen

    def _eieos_due(self):
        if self.gen != 2 or not self.EIEOS_EVERY:
            return False
        if self.state not in ("Configuration.Linkwidth.Start", "Recovery.RcvrLock", "Recovery.RcvrCfg"):
            return False
        return self.eieos_first or self.tx_since_eieos >= self.EIEOS_EVERY

    def _refill(self):
        mode = self.tx_mode
        S = self.symbols
        if mode == "elec":
            # A word half sent (an ordered set of 4 in a word of 8): a SKP
            # Ordered Set fills it, so no data goes out before idle
            while len(self.txq[self.cfg[0]]) % S and self.txq[self.cfg[0]][-1] is not None:
                self._push_os([skp_os()] * self.lanes)
            for q in self.txq:
                q.extend([None] * S)
            self.skp_count = 0
        elif mode == "eios":
            # Filled to the end of the PIPE word with more EIOS: TxElecIdle
            # takes whole words, idle 20 UI after the last EIOS (4.2.4.2)
            self._push_os([EIOS * self.EIOS_COUNT[self.gen]] * self.lanes)
            while len(self.txq[self.cfg[0]]) % S:
                self._push_os([EIOS] * self.lanes)
            self.tx_mode = "elec"
        elif self.SKP_INTERVAL and self.skp_count >= self.SKP_INTERVAL:
            self._push_os([skp_os()] * self.lanes)
            self.skp_count = len(skp_os())
        elif self.frames and self._can_send_packets():
            self._push_frame()
        elif mode == "ts":
            if self._eieos_due():
                self._push_os([EIEOS] * self.lanes)
                self.eieos_first = False
                self.tx_since_eieos = 0
                return
            self._push_os([self._ts_symbols(lane) for lane in range(self.lanes)])
            self.tx_ts_count += 1
            self.tx_since_eieos += 1
            if self.rx_seen:
                self.tx_after += 1
            if self.rx_sc_seen and self.directed_speed_change:
                self.tx_sc_after += 1
        else:  # idle, l0
            self._push_idle(S)

    def _tx_word(self):
        S = self.symbols
        while len(self.txq[0]) < S:
            self._refill()
        out = []
        for q in self.txq:
            w = [q.popleft() for _ in range(S)]
            # Electrical idle by word (PIPE TxElecIdle): a lane that goes idle
            # in mid-word sends D0.0 for the rest of it
            out.append(None if all(x is None for x in w) else [x or (0, 0) for x in w])
        return out
