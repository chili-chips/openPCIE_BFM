# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""PL.* rules for one PIPE MAC, from its PIPE signals alone (README.md, LTSSM).

PipeChecker samples a MAC's PIPE once per PCLK: what it sends (TxData,
TxDataK, TxElecIdle, PowerDown, Rate, TxDetectRx) and what it gets
(RxData, RxDataK, RxValid, RxElecIdle, PhyStatus, RxStatus). It knows
nothing of the model behind it, so it judges any MAC: ours here, an
endpoint's in step 3c. The transmitter's LTSSM phase is inferred from what
it sends. Section numbers are PCIe 2.1.
"""

from cocotbext.openpcie.core.framing import (K_COM, K_EDB, K_EIE, K_END, K_FTS, K_IDL, K_PAD, K_SDP, K_SKP,
                                             K_STP, Scrambler)

SKP_MAX = 1538            # Symbol Times between SKP Ordered Sets (4.2.7.1)
SKP_MIN = 1180
SKP_PKT = 256 + 28        # ... plus a packet under way: Max_Payload_Size + 28
P0, P1 = 0, 2
TC_HOT_RESET, TC_DISABLE = 0x01, 0x02   # Training Control (4.2.4.1)
ECHO_LAG = 64             # Symbol Times from two TS1 received to the echo: 4 TS

# The transmitter's phase, as inferred, for messages
NAMES = {"RESET": "Reset", "DETECT": "Detect", "POLL1": "Polling.Active", "POLL2": "Polling.Configuration",
         "CFG1": "Configuration (TS1)", "CFG2": "Configuration.Complete", "IDLE": "L0 or an Idle substate",
         "REC1": "Recovery.RcvrLock", "REC2": "Recovery.RcvrCfg", "EIOS": "Recovery.Speed (EIOS)",
         "SPEED": "Recovery.Speed", "SPEEDX": "Recovery.Speed (exit)", "LOST": "electrical idle without EIOS",
         "HOTRST": "Hot Reset", "DISABLE": "Disabled", "DOWN": "electrical idle after Hot Reset or Disabled"}


def _u(sig):
    v = sig.value
    return v.to_unsigned() if hasattr(v, "to_unsigned") else int(v)


class _Lane:
    """One lane's symbols: ordered sets, data descrambled."""

    def __init__(self):
        self.scr = Scrambler()
        self.buf = None
        self.need = 0
        self.col = 0       # the symbol time now, set by the caller
        self.start = 0     # ... of the ordered set's COM

    def idle(self):
        """Electrical idle: an ordered set under way ends here."""
        out = []
        if self.buf is not None:
            out.append(("skp", self.start) if self.need == 1 else ("cut",))
        self.buf = None
        return out

    def feed(self, k, v):
        out = []
        if self.buf is not None:
            if self.need == 1:                 # SKP OS: SKPs until something else
                if (k, v) == (1, K_SKP):
                    self.buf.append((k, v))
                    return out
                out.append(("skp", self.start))
                self.buf = None
            elif (k, v) == (1, K_COM):
                out.append(("cut",))
                self.buf = None
            else:
                self.scr.symbol(k, v, scramble=False)
                self.buf.append((k, v))
                if len(self.buf) == 2:
                    self.need = {(1, K_SKP): 1, (1, K_IDL): 4, (1, K_FTS): 4, (1, K_EIE): 16}.get((k, v), 16)
                if self.need != 1 and len(self.buf) == self.need:
                    out.append(self._os(self.buf))
                    self.buf = None
                return out
        if (k, v) == (1, K_COM):
            self.scr.reset()
            self.buf = [(k, v)]
            self.need = 0
            self.start = self.col
            return out
        out.append(("data", k, self.scr.symbol(k, v)))
        return out

    @staticmethod
    def _os(s):
        if s[1] == (1, K_IDL):
            return ("eios",) if s[2:] == [(1, K_IDL)] * 2 else ("cut",)
        if s[1] == (1, K_FTS):
            return ("fts",)
        if s[1] == (1, K_EIE):
            return ("eieos",) if s[2:15] == [(1, K_EIE)] * 13 and s[15] == (0, 0x4A) else ("cut",)
        ids = {sym for sym in s[6:]}
        if ids == {(0, 0xB5)} or ids == {(0, 0xBA)}:
            return ("inv",)                    # D21.5, D26.5: polarity swapped (4.2.4.4)
        if ids == {(0, 0x4A)} or ids == {(0, 0x45)}:
            f = lambda sym: None if sym == (1, K_PAD) else (sym[1] if not sym[0] else -1)  # noqa: E731
            return ("ts", {"ts2": ids == {(0, 0x45)}, "link": f(s[1]), "lane": f(s[2]), "n_fts": s[3][1],
                           "rate": s[4][1], "ctrl": s[5][1], "k": any(x[0] for x in s[3:6])})
        return ("cut",)


class PipeChecker:
    """PL.* rules for the MAC whose PIPE signals are prefix* on handle.

    role: "DSP" (it numbers the link) or "USP" (it echoes the numbers).
    """

    def __init__(self, name, role, handle, prefix, lanes, symbols=2, poll_ts1=1024, speed_ts2=32):
        self.name = name
        # The least TS1 in Polling.Active and TS2 before Recovery.Speed
        # (4.2.6.2.1, 4.2.6.4.3): lower only for a model's known shortcut
        self.poll_ts1 = poll_ts1
        self.speed_ts2 = speed_ts2
        self.role = role
        self.lanes = lanes
        self.S = symbols
        sig = lambda n: getattr(handle, prefix + n)  # noqa: E731
        self.sig = {n: sig(n) for n in ("powerdown", "rate", "tx_detect_rx", "tx_elec_idle", "tx_data",
                                        "tx_datak", "phy_status", "rx_status", "rx_valid", "rx_elec_idle",
                                        "rx_data", "rx_datak")}
        self.violations = []
        self.hits = {}
        self.now = 0.0
        self.eieos_tx = 0
        self.eios_tx = 0

        self.tx = [_Lane() for _ in range(lanes)]
        self.rx = [_Lane() for _ in range(lanes)]
        # The transmitter
        self.phase = "RESET"
        self.trained = False
        self.detect_ok = False
        self.det_q = 0
        self.rate_q = 0
        self.idle_q = True
        self.col = 0              # symbol times sent
        self.pkt = False
        self.pkt_in_skp = False   # a packet since the last SKP
        self.last_skp = None      # the last SKP's symbol time, or idle exit
        self.skp_in_l0 = False
        self.l0_skp_from = 0      # this L0 period's first SKP, symbol time
        self.l0_skp_n = 0         # ... and those since
        self.speed_changed = False
        self.speed_from = None
        self.speed_sc_both = False
        self.speed_5g_both = False
        self.my_rate = 0
        self.t_eios = 0.0
        self.t_rx_idle = None
        self.eios_run = 0
        self.eios_col = None      # the last EIOS symbol sent
        self.l0_judged = False
        # What it receives
        self.rx_ts_run = [0] * lanes
        self.rx_ts2_run = [0] * lanes
        self.rx_idle_run = 0
        self.rx_rate = 0
        self.rx_link = [None] * lanes
        self.rx_lane = [None] * lanes
        # The lane numbers it sends, by physical lane; its link's lanes in
        # logical order, from them, once trained (else all, in order)
        self.tx_num = [None] * lanes
        self.order = list(range(lanes))
        self._new_training()
        self._new_phase("RESET")

    # ---- Results ---------------------------------------------------------------

    def _hit(self, rule):
        self.hits[rule] = self.hits.get(rule, 0) + 1

    def _expect(self, cond, rule, msg):
        self._hit(rule)
        if not cond:
            text = f"[{self.name}] {rule}: {msg} at {self.now:.1f} ns"
            if text not in self.violations:
                self.violations.append(text)

    def end(self, required=()):
        missing = [r for r in required if not self.hits.get(r)]
        lines = list(self.violations) + [f"[{self.name}] {r}: never judged" for r in missing]
        assert not lines, "\n".join(lines)

    # ---- State ---------------------------------------------------------------

    def _new_training(self):
        self.trained = False
        self.tx_num = [None] * self.lanes
        self.leaving = []
        self.link = None
        self.gens0 = None
        self.n_fts = None
        self.speed_from = None
        self.eieos_since = None
        # Two TS1 in a row received with Hot Reset, Disable Link: from then
        # on an Upstream Port must answer with them (4.2.6.11, 4.2.6.9)
        self.rx_hr_run = [0] * self.lanes
        self.rx_dl_run = [0] * self.lanes
        self.rx_hr2_col = None
        self.rx_dl2_col = None

    def _new_phase(self, phase):
        self.phase = phase
        self.n_ts1 = 0
        self.n_ts2 = 0
        self.n_after = 0          # TS2 or Idle data sent after one received
        self.n_sc_after = 0       # TS2 with speed_change sent after one received
        self.sent_sc = False
        if phase in ("RESET", "DETECT", "POLL1", "CFG1", "REC1"):
            # A new stage: what it receives counts from here. "After one
            # received": from the symbol time of the first one (rx_*_col)
            self.rx_ts_best = [0] * self.lanes
            self.rx_ts2_best = [0] * self.lanes
            self.rx_ts_lane = [False] * self.lanes   # lanes with a TS this stage
            self.rx_idle_max = 0
            self.rx_ts2_col = None
            self.rx_sc_col = None
            self.rx_idle_col = None
        if phase == "IDLE":
            self.speed_changed = False
            num = {n: p for p, n in enumerate(self.tx_num) if n is not None}
            self.order = [num[i] for i in range(len(num))] if set(num) == set(range(len(num))) and num else \
                list(range(self.lanes))

    def _best(self, best):
        """The shortest run over the lanes that got a TS this stage."""
        runs = [best[p] for p in range(self.lanes) if self.rx_ts_lane[p]]
        return min(runs) if runs else 0

    # ---- One PCLK ------------------------------------------------------------

    def sample(self, now):
        """Call once per PCLK, after the edge, before the MAC drives again."""
        self.now = now
        v = {n: _u(s) for n, s in self.sig.items()}
        self._pipe(v)
        self._tx(v)
        self._skp_late()
        self._rx(v)

    def _pipe(self, v):
        idle = v["tx_elec_idle"] == (1 << self.lanes) - 1
        det = v["tx_detect_rx"] & 1
        if det:
            self._expect(v["powerdown"] == P1 and idle, "PL.DETECT",
                         "TxDetectRx outside P1 or with the transmitter on (4.2.6.1.2)")
            if not self.det_q:
                self.detect_ok = False
                self._new_training()
                self._new_phase("DETECT")
            if v["phy_status"] & 1:
                self.detect_ok = (v["rx_status"] & 7) == 0b011
        self.det_q = det
        rate = v["rate"] & 1
        if rate != self.rate_q:
            self._rate_change(rate, idle, v["powerdown"])
        self.rate_q = rate

    def _rate_change(self, rate, idle, powerdown):
        if self.phase == "DETECT" or powerdown == P1:
            self._expect(rate == 0, "PL.SPEED", "a rate change to 5.0 GT/s in Detect")
            return
        self._expect(self.phase == "SPEED" and idle, "PL.SPEED",
                     f"a rate change in {NAMES.get(self.phase, self.phase)}, not in Recovery.Speed after EIOS (4.2.6.4.2)")
        self.speed_changed = True
        if rate:
            ok = (self.speed_from == "REC2" and self.speed_sc_both and self.speed_5g_both)
            self._expect(ok, "PL.SPEED", "up to 5.0 GT/s without TS2 with speed_change both ways and "
                         "5.0 GT/s advertised by both (4.2.6.4.3)")

    # ---- Transmit ------------------------------------------------------------

    def _tx(self, v):
        L, S = self.lanes, self.S
        idle_mask = v["tx_elec_idle"]
        all_idle = idle_mask == (1 << L) - 1
        if all_idle:
            self._tx_idle()
            self.idle_q = True
            return
        first = 0
        if self.idle_q:
            self._expect(self.detect_ok and v["powerdown"] == P0, "PL.DETECT",
                         "the transmitter on without a receiver found, or outside P0 (4.2.6.1)")
            # Out of electrical idle with an ordered set: its COM in the first
            # word (lane 0). Symbols before it there are not judged: a MAC may
            # align its words anywhere. A word without one is judged, once
            first = next((b for b in range(S) if ((v["tx_datak"] >> b) & 1, (v["tx_data"] >> (8 * b)) & 0xFF)
                          == (1, K_COM)), None)
            self._expect(first is not None, "PL.OS-ONLY", f"a data word as the transmitter leaves electrical idle in "
                         f"{NAMES.get(self.phase, self.phase)}, before its first ordered set (4.2.6)")
            if self.phase == "SPEED":
                self._speed_exit()
            self.last_skp = self.col
            self.pkt_in_skp = False
        self.idle_q = False
        if first is None:
            return
        if self.phase == "IDLE":
            # Lanes outside the link: electrical idle from Configuration.Idle
            # on (4.2.6.3.5)
            out = [p for p in range(L) if p not in self.order or p in self.leaving]
            off = [p for p in out if not (idle_mask >> p) & 1]
            self._expect(not off, "PL.WIDTH", f"lanes {off} out of electrical idle in L0, outside the "
                         f"x{len(self.order) - len(self.leaving)} link (4.2.6.3.5)")
        for b in range(first, S):
            col = []
            for lane in range(L):
                if (idle_mask >> lane) & 1:
                    self.tx[lane].idle()
                    col.append(None)
                    continue
                s = S * lane + b
                k = (v["tx_datak"] >> s) & 1
                d = (v["tx_data"] >> (8 * s)) & 0xFF
                self.tx[lane].col = self.col
                data = None
                for ev in self.tx[lane].feed(k, d):
                    if lane == 0:
                        self._tx_os(ev)
                    if ev[0] == "ts":
                        self._ts_fields(lane, ev[1])
                    elif ev[0] == "data":
                        data = (ev[1], ev[2])
                col.append(data)
            self.col += 1
            col = [col[p] for p in self.order]
            if col[0] is not None:
                self._tx_data(col)

    def _tx_idle(self):
        if self.idle_q:
            return
        for ev in self.tx[0].idle():
            self._tx_os(ev)
        for lane in self.tx[1:]:
            lane.idle()
        if self.phase == "EIOS":
            # One at 2.5 GT/s, two at 5.0; more only to fill the PIPE word,
            # as TxElecIdle takes whole words (20 UI after the last, 4.2.4.2)
            need = 2 if self.rate_q else 1
            self._expect(need <= self.eios_run <= max(need, self.S // 4), "PL.EIOS",
                         f"{self.eios_run} EIOS before electrical idle at "
                         f"{'5.0' if self.rate_q else '2.5'} GT/s; 1 at 2.5, 2 at 5.0, or a PIPE word of them (4.2.4.2)")
            self.t_eios = self.now
            self.t_rx_idle = None
            if self.speed_from in ("HOTRST", "DISABLE"):
                self._new_training()      # Detect next (4.2.6.11, 4.2.6.9)
                self._new_phase("DOWN")
            else:
                self.phase = "SPEED"
        elif self.phase not in ("DETECT", "SPEED", "DOWN"):
            self._new_phase("LOST")       # electrical idle without EIOS: to Detect
        self.last_skp = None

    def _speed_exit(self):
        wait = 800.0 if self.speed_from == "REC2" else 6000.0
        start = None if self.t_rx_idle is None else max(self.t_eios, self.t_rx_idle)
        self._expect(start is not None and self.now - start >= wait, "PL.EIOS",
                     f"out of electrical idle {'with the partner on' if start is None else f'{self.now - start:.0f} ns'}"
                     f" after the partner's idle; at least {wait:.0f} ns (4.2.6.4.2)")
        # Both asked for 5.0 GT/s and both have it: the MAC must ask its PHY
        self._expect(self.rate_q or not (self.speed_from == "REC2" and self.speed_sc_both and self.speed_5g_both),
                     "PL.SPEED", "out of Recovery.Speed at 2.5 GT/s: speed_change both ways and 5.0 GT/s "
                     "advertised by both (4.2.6.4.2)")
        self._new_phase("SPEEDX")
        self.eieos_since = None

    def _tx_os(self, ev):
        kind = ev[0]
        ph = self.phase
        if kind == "skp":
            self._skp(ev[1])
            return
        if kind == "cut":
            self._expect(False, "PL.OS-ONLY", f"an ordered set cut short in {NAMES.get(ph, ph)} (4.2.4.1)")
            return
        if kind == "data":
            return
        if kind == "eieos":
            self.eieos_tx += 1
            self.eieos_since = 0
            if ph in ("IDLE", "SPEEDX"):
                self._new_phase("REC1")
            return
        if kind == "eios":
            self.eios_tx += 1
            self.eios_col = self.col
            if ph == "EIOS":
                self.eios_run += 1
                return
            if ph in ("HOTRST", "DISABLE"):
                # Disabled: 16 to 32 TS1 with Disable Link, then EIOS (4.2.6.9).
                # Hot Reset: TS1 with Hot Reset until its EIOS (4.2.6.11)
                if ph == "DISABLE":
                    self._expect(16 <= self.n_ts1 <= 32, "PL.DISABLE",
                                 f"{self.n_ts1} TS1 with Disable Link before EIOS; 16 to 32 (4.2.6.9)")
                else:
                    self._hit("PL.HOT-RESET")
                self._hit("PL.EIOS")
                self.speed_from = ph
                self.phase = "EIOS"
                self.eios_run = 1
                return
            if ph == "REC2":
                self._hit("PL.EIOS")
                self._expect(self.sent_sc and self.n_sc_after >= self.speed_ts2, "PL.EIOS",
                             f"EIOS after {self.n_sc_after} TS2 with speed_change sent since one received; "
                             f"at least {self.speed_ts2} (4.2.6.4.3)")
                self.speed_sc_both = self.sent_sc and self.rx_sc_col is not None
                self.speed_5g_both = bool(self.my_rate & 0x04) and bool(self.rx_rate & 0x04)
            else:
                self._expect(ph == "REC1" and (self.rate_q or self.speed_changed), "PL.EIOS",
                             f"EIOS in {NAMES.get(ph, ph)}: only on the way to Recovery.Speed, Hot Reset's "
                             "Detect or Disabled (4.2.4.2)")
                self.speed_sc_both = self.speed_5g_both = False
            self.speed_from = ph
            self.phase = "EIOS"
            self.eios_run = 1
            return
        if kind == "fts":
            self._expect(False, "PL.OS-ONLY", f"FTS in {NAMES.get(ph, ph)}: L0s is not in use")
            return
        ts = ev[1]
        self._ts(ts)

    def _echo(self, t):
        """An Upstream Port that got two TS1 with Hot Reset or Disable Link
        sends them too, ECHO_LAG Symbol Times later at the latest (4.2.6.11:
        all its lanes send TS1 with Hot Reset; 4.2.6.4.4, 4.2.6.3.1: next
        state Disabled)."""
        if self.role != "USP":
            return
        for attr, want, rule, what, sec in (("rx_hr2_col", "HOTRST", "PL.HOT-RESET", "Hot Reset", "4.2.6.11"),
                                            ("rx_dl2_col", "DISABLE", "PL.DISABLE", "Disable Link", "4.2.6.9")):
            col = getattr(self, attr)
            if col is None or t < col + ECHO_LAG or self.phase in (want, "EIOS", "DOWN"):
                continue
            self._expect(False, rule, f"still in {NAMES.get(self.phase, self.phase)} {t - col} Symbol Times after "
                                      f"two TS1 with {what} received; it must answer with them ({sec})")
            setattr(self, attr, None)

    def _ts(self, ts):
        ph = self.phase
        ts2 = ts["ts2"]
        start = self.tx[0].start
        self._hit("PL.OS-ONLY")
        ctrl = ts["ctrl"] & (TC_HOT_RESET | TC_DISABLE)
        if ctrl and not ts2:
            # Hot Reset or Disabled: only such TS1 until the EIOS
            want, rule = ("HOTRST", "PL.HOT-RESET") if ctrl & TC_HOT_RESET else ("DISABLE", "PL.DISABLE")
            if ph != want:
                self._expect(ph not in ("HOTRST", "DISABLE"), rule,
                             f"TS1 with {NAMES[want]} after TS1 of {NAMES[ph]}, no EIOS between (4.2.6.11, 4.2.6.9)")
                got = self.rx_hr2_col if want == "HOTRST" else self.rx_dl2_col
                self._expect(self.role == "DSP" or got is not None, rule,
                             f"an Upstream Port starts {NAMES[want]} without two such TS1 received "
                             "(4.2.6.11, 4.2.6.9)")
                self._new_phase(want)
            self._hit(rule)
            self.n_ts1 += 1
            return
        if ph in ("HOTRST", "DISABLE"):
            rule = "PL.HOT-RESET" if ph == "HOTRST" else "PL.DISABLE"
            self._expect(False, rule, f"a {'TS2' if ts2 else 'TS1'} without its bit in {NAMES[ph]}: only TS1 "
                                      "with it, then EIOS (4.2.6.11, 4.2.6.9)")
            self._new_phase("REC1")
            ph = "REC1"
        self._echo(start)
        if ph in ("DETECT", "LOST", "RESET", "DOWN") and not self.trained:
            self._new_phase("POLL1")
            ph = "POLL1"
        elif ph in ("IDLE", "SPEEDX", "LOST") and self.trained and not ts2:
            self._new_phase("CFG1" if ts["link"] is None else "REC1")
            ph = self.phase
        if ph == "POLL1" and ts2:
            self._expect(self.n_ts1 >= self.poll_ts1, "PL.TS-COUNT",
                         f"{self.n_ts1} TS1 in Polling.Active before its first TS2; at least {self.poll_ts1} "
                         "(4.2.6.2.1)")
            self._expect(self._best(self.rx_ts_best) >= 8, "PL.TS-RX8",
                         f"Polling.Configuration after {self._best(self.rx_ts_best)} TS1/TS2 received in a row; 8 "
                         "(4.2.6.2.1)")
            self._new_phase("POLL2")
        elif ph == "POLL2" and not ts2:
            self._expect(self.n_after >= 16, "PL.TS-COUNT",
                         f"{self.n_after} TS2 sent after one received in Polling.Configuration; 16 (4.2.6.2.3)")
            self._expect(self._best(self.rx_ts2_best) >= 8, "PL.TS-RX8",
                         f"Configuration after {self._best(self.rx_ts2_best)} TS2 received in a row; 8 (4.2.6.2.3)")
            self._new_phase("CFG1")
        elif ph == "CFG1" and ts2:
            self._new_phase("CFG2")
        elif ph == "REC1" and ts2:
            best = self._best(self.rx_ts_best)
            self._expect(best >= 8, "PL.TS-RX8", f"Recovery.RcvrCfg after {best} TS1/TS2 received in a row; 8 (4.2.6.4.1)")
            self._new_phase("REC2")
        elif ph in ("CFG2", "REC2") and not ts2:
            self._new_phase("CFG1" if ts["link"] is None else "REC1")
        ph = self.phase
        if ts2:
            self.n_ts2 += 1
            if self.rx_ts2_col is not None and start >= self.rx_ts2_col:
                self.n_after += 1
            if ts["rate"] & 0x80:
                self.sent_sc = True
                if self.rx_sc_col is not None and start >= self.rx_sc_col:
                    self.n_sc_after += 1
        else:
            self.n_ts1 += 1
        self.my_rate = ts["rate"]
        if self.rate_q and ph in ("REC1", "CFG1"):
            self._expect(self.eieos_since is not None and self.eieos_since < 32, "PL.EIEOS",
                         "a TS1 at 5.0 GT/s " + ("without an EIEOS first" if self.eieos_since is None else
                                                 "after 32 TS1/TS2 without an EIEOS") + " (4.2.4.2)")
        elif self.rate_q and ph == "REC2" and self.eieos_since is not None:
            # The first TS2 received restarts the count. One TS more allowed:
            # the MAC sees that TS2 a little after its PIPE does
            n = self.eieos_since + 1
            if self.rx_ts2_col is not None:
                n = min(n, self.n_after)
            self._expect(n <= 32 + 1, "PL.EIEOS", f"TS2 number {n} at 5.0 GT/s since the last EIEOS or the "
                                                  "first TS2 received; at most 32 (4.2.4.2)")
        if self.eieos_since is not None:
            self.eieos_since += 1

    def _ts_fields(self, lane, ts):
        ph = self.phase
        rate, ctrl = ts["rate"], ts["ctrl"]
        self._expect(not ts["k"], "PL.TS-FIELDS", "a K symbol in TS symbols 3-5 (4.2.4.1)")
        # Bit 6: Autonomous Change (USP), Selectable De-emphasis (DSP)
        self._expect(rate & 0x02 and not rate & 0x39, "PL.TS-FIELDS",
                     f"Data Rate Identifier {rate:02x}: bit 1 set, bits 0, 3-5 0 (4.2.4.1)")
        self._expect(not (rate & 0x80) or ph in ("REC1", "REC2"), "PL.TS-FIELDS",
                     f"speed_change set in {NAMES.get(ph, ph)}: only in Recovery (4.2.4.1)")
        self._expect(ctrl & ~0x0B == 0 and ctrl & 0x03 != 0x03, "PL.TS-FIELDS",
                     f"Training Control {ctrl:02x}: Loopback, reserved bits, or Hot Reset with Disable Link (4.2.4.1)")
        if ctrl & TC_HOT_RESET:
            self._expect(not ts["ts2"] and ts["link"] is not None and ts["lane"] is not None, "PL.HOT-RESET",
                         "Hot Reset in a TS2 or with PAD numbers: TS1 with the link's numbers (4.2.6.11)")
        if ctrl & TC_DISABLE:
            self._expect(not ts["ts2"], "PL.DISABLE", "Disable Link in a TS2: TS1 only (4.2.6.9)")
        if ph in ("POLL1", "POLL2"):
            self._expect(ts["link"] is None and ts["lane"] is None, "PL.TS-FIELDS",
                         "Link or Lane number not PAD in Polling (4.2.6.2)")
        if ph in ("POLL1", "POLL2", "CFG1", "CFG2"):
            gens = rate & 0x06
            if self.gens0 is None:
                self.gens0 = gens
            self._expect(gens == self.gens0, "PL.TS-FIELDS", "the advertised rates changed in training (4.2.4.1)")
        if self.n_fts is None:
            self.n_fts = ts["n_fts"]
        self._expect(ts["n_fts"] == self.n_fts, "PL.TS-FIELDS", "N_FTS changed within a training")
        if ts["link"] is not None:
            if self.role == "DSP":
                if self.link is None:
                    self.link = ts["link"]
                self._expect(ts["link"] == self.link, "PL.TS-FIELDS",
                             f"Link number {ts['link']}, not {self.link} as before (4.2.6.3.1)")
            else:
                self._expect(ts["link"] == self.rx_link[lane], "PL.TS-FIELDS",
                             f"Link number {ts['link']} on lane {lane}, the partner's is {self.rx_link[lane]} (4.2.6.3.1)")
        self.tx_num[lane] = ts["lane"]
        if ts["lane"] is not None:
            # Downstream Port: 0 to n-1 in order, or reversed (4.2.6.3.2.1,
            # 4.2.4.9.1). Upstream Port: echoed; in TS1 of Configuration also
            # its own order, for the Downstream Port to reverse (4.2.6.3.2.2)
            if self.role == "DSP":
                want = (lane, self.lanes - 1 - lane)
            else:
                want = (self.rx_lane[lane], lane) if ph == "CFG1" else (self.rx_lane[lane],)
            want = tuple(dict.fromkeys(want))
            self._expect(ts["lane"] in want, "PL.TS-FIELDS",
                         f"Lane number {ts['lane']} on lane {lane}, not {' or '.join(map(str, want))} (4.2.6.3.2)")

    def _tx_data(self, col):
        """A data column: Idle data or a packet, lane 0 first."""
        self._echo(self.col - 1)
        ph = self.phase
        k0, d0 = col[0]
        if not self.pkt and ph == "IDLE":
            # STP and SDP on lane 0, as the stream starts there (4.2.2)
            bad = [i for i, c in enumerate(col) if i and c is not None and c[0] and c[1] in (K_STP, K_SDP)]
            self._expect(not bad, "PL.STRIPE", f"STP or SDP on logical lane {bad[:1]} of x{len(col)}, not "
                         "lane 0 (4.2.2)")
        if not self.pkt and k0 and d0 in (K_STP, K_SDP):
            what = "TLP" if d0 == K_STP else "DLLP"
            self._expect(ph == "IDLE", "PL.L0-ONLY", f"a {what} in {NAMES.get(ph, ph)}, not L0 (4.2.6.5)")
            if ph == "IDLE" and not self.l0_judged:
                self.l0_judged = True
                self._expect(self.n_after >= 16, "PL.TS-COUNT",
                             f"{self.n_after} Idle data sent after one received, before the first packet; 16 "
                             "(4.2.6.3.6, 4.2.6.4.4)")
                self._expect(self.rx_idle_max >= 8, "PL.TS-RX8",
                             f"L0 after {self.rx_idle_max} Idle data received in a row; 8 (4.2.6.3.6, 4.2.6.4.4)")
            self.pkt = True
            self.pkt_in_skp = True
        if self.pkt:
            if any(c is not None and c[0] and c[1] in (K_END, K_EDB) for c in col):
                self.pkt = False
            return
        if ph == "CFG2" and col[0] == (0, 0):
            # Lanes outside a narrower link: their last symbol before
            # electrical idle, as Configuration.Idle starts on the others
            # (4.2.6.3.5). Not judged here; idle from the next PCLK (PL.WIDTH)
            self.leaving = [self.order[i] for i, c in enumerate(col) if c not in (None, (0, 0))]
            col = [c for c in col if c in (None, (0, 0))]
        idle = all(c == (0, 0) for c in col if c is not None)
        if idle and ph in ("CFG2", "REC2"):
            self._expect(self._best(self.rx_ts2_best) >= 8, "PL.TS-RX8",
                         f"Idle data after {self._best(self.rx_ts2_best)} TS2 received in a row; 8 (4.2.6.3.5, "
                         "4.2.6.4.3)")
            self._expect(self.n_after >= 16, "PL.TS-COUNT",
                         f"{self.n_after} TS2 sent after one received, then Idle data; 16 (4.2.6.3.5, 4.2.6.4.3)")
            self._new_phase("IDLE")
            self.trained = True
            self.l0_judged = False
            ph = "IDLE"
        if ph == "IDLE":
            if idle and self.rx_idle_col is not None and self.col - 1 >= self.rx_idle_col:
                self.n_after += 1
            return
        # Electrical Idle within 20 UI of an EIOS (TTX-IDLE-SET-TO-IDLE, 4.3.3):
        # 2 symbols sent meanwhile are not judged. A 2-symbol PIPE MAC whose
        # EIOS ends in the first half of a word sends one
        if ph == "EIOS" and self.eios_col is not None and self.col - self.eios_col <= 3:
            return
        if not (k0 and d0 == K_PAD):
            self._expect(False, "PL.OS-ONLY", f"a data symbol outside an ordered set in {NAMES.get(ph, ph)} (4.2.6)")

    def _skp(self, start):
        """A SKP Ordered Set that began at symbol time start."""
        if self.last_skp is not None:
            n = start - self.last_skp
            limit = SKP_MAX + (SKP_PKT if self.pkt_in_skp else 0)
            self._expect(n <= limit, "PL.SKP", f"{n} Symbol Times between SKP Ordered Sets; at most {limit} (4.2.7.1)")
        # At least 1180 apart in L0 on average: one held back by a packet may
        # be followed sooner by the next (4.2.7.1). One more per L0 period
        if self.phase == "IDLE" and self.skp_in_l0:
            self.l0_skp_n += 1
            span = start - self.l0_skp_from
            self._expect(self.l0_skp_n <= span // SKP_MIN + 1, "PL.SKP",
                         f"{self.l0_skp_n} SKP Ordered Sets in {span} Symbol Times of L0; one per 1180 at most (4.2.7.1)")
        elif self.phase == "IDLE":
            self.l0_skp_from = start
            self.l0_skp_n = 0
        self.last_skp = start
        self.pkt_in_skp = self.pkt
        self.skp_in_l0 = self.phase == "IDLE"

    def _skp_late(self):
        """No SKP for too long: judged as it happens, not at the next one."""
        if self.last_skp is not None and not self.idle_q:
            n = self.col - self.last_skp
            limit = SKP_MAX + (SKP_PKT if self.pkt_in_skp else 0)
            if n > limit + 64:
                self._expect(False, "PL.SKP", f"no SKP Ordered Set for {n} Symbol Times; at most {limit} (4.2.7.1)")
                self.last_skp = None

    # ---- Receive -------------------------------------------------------------

    def _rx(self, v):
        L, S = self.lanes, self.S
        valid = v["rx_valid"]
        self.rx_all_idle = (v["rx_elec_idle"] == (1 << L) - 1)
        if self.phase == "SPEED" and self.rx_all_idle and self.t_rx_idle is None:
            self.t_rx_idle = self.now
        for lane in range(L):
            if not (valid >> lane) & 1:
                self.rx[lane].idle()
                self.rx_ts_run[lane] = 0
                self.rx_ts2_run[lane] = 0
        for b in range(S):
            col = []
            for lane in range(L):
                if not (valid >> lane) & 1:
                    col.append(None)
                    continue
                s = S * lane + b
                k = (v["rx_datak"] >> s) & 1
                d = (v["rx_data"] >> (8 * s)) & 0xFF
                data = None
                for ev in self.rx[lane].feed(k, d):
                    if ev[0] == "ts":
                        self._rx_ts(lane, ev[1])
                    elif ev[0] == "inv":
                        # Inverted until RxPolarity is set, by the end of
                        # Polling.Configuration (4.2.4.4, 4.2.6.2.3)
                        self._expect(self.phase in ("RESET", "DETECT", "LOST", "POLL1", "POLL2"), "PL.POLARITY",
                                     f"a TS with its polarity swapped on lane {lane} in "
                                     f"{NAMES.get(self.phase, self.phase)}; RxPolarity not set in Polling")
                        self.rx_ts_run[lane] = 0
                        self.rx_ts2_run[lane] = 0
                    elif ev[0] == "cut":
                        self.rx_ts_run[lane] = 0
                        self.rx_ts2_run[lane] = 0
                    elif ev[0] == "data":
                        data = (ev[1], ev[2])
                col.append(data)
            col = [c for c in col if c is not None]    # lanes in electrical idle: not in the link
            if col and len(col) == sum((valid >> p) & 1 for p in range(L)):
                if all(c == (0, 0) for c in col):
                    self.rx_idle_run += 1
                    self.rx_idle_max = max(self.rx_idle_max, self.rx_idle_run)
                    if self.rx_idle_col is None:
                        self.rx_idle_col = self.col
                else:
                    self.rx_idle_run = 0
                self.rx_ts_run = [0] * L
                self.rx_ts2_run = [0] * L

    def _rx_ts(self, lane, ts):
        """A TS received. Runs: in a row, per lane; best: the longest this stage."""
        if self.phase in ("CFG1", "CFG2"):
            self._hit("PL.POLARITY")   # a TS the right way round, past Polling (4.2.4.4)
        self.rx_ts_lane[lane] = True
        self.rx_ts_run[lane] += 1
        self.rx_ts2_run[lane] = self.rx_ts2_run[lane] + 1 if ts["ts2"] else 0
        self.rx_ts_best[lane] = max(self.rx_ts_best[lane], self.rx_ts_run[lane])
        self.rx_ts2_best[lane] = max(self.rx_ts2_best[lane], self.rx_ts2_run[lane])
        self.rx_idle_run = 0
        if ts["link"] is not None:
            self.rx_link[lane] = ts["link"]
        if ts["lane"] is not None:
            self.rx_lane[lane] = ts["lane"]
        self.rx_rate = ts["rate"]
        numbered = ts["link"] is not None and ts["lane"] is not None
        hr = not ts["ts2"] and ts["ctrl"] & TC_HOT_RESET and numbered
        dl = not ts["ts2"] and ts["ctrl"] & TC_DISABLE
        self.rx_hr_run[lane] = self.rx_hr_run[lane] + 1 if hr else 0
        self.rx_dl_run[lane] = self.rx_dl_run[lane] + 1 if dl else 0
        if self.rx_hr_run[lane] >= 2 and self.rx_hr2_col is None:
            self.rx_hr2_col = self.col
        if self.rx_dl_run[lane] >= 2 and self.rx_dl2_col is None:
            self.rx_dl2_col = self.col
        if ts["ts2"]:
            if self.rx_ts2_col is None:
                self.rx_ts2_col = self.col
            if ts["rate"] & 0x80 and self.rx_sc_col is None:
                self.rx_sc_col = self.col
