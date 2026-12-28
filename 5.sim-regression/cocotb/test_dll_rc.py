# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

import os
import struct
import zlib
from types import SimpleNamespace

import cocotb
from cocotb.clock import Clock
from cocotb.queue import Queue
from cocotb.triggers import Event, First, Lock, RisingEdge, Timer
from cocotb.utils import get_sim_time
from cocotbext.pcie.core import RootComplex
from cocotbext.pcie.core.dllp import Dllp, DllpType, FcType, crc16
from cocotbext.pcie.core.tlp import Tlp, TlpType
from cocotbext.pcie.core.utils import PcieId

K_SDP = 0x5C
K_STP = 0xFB
K_END = 0xFD
K_EDB = 0xFE
LTSSM_L0 = 10

FC_INIT1_TYPES = (DllpType.INIT_FC1_P, DllpType.INIT_FC1_NP, DllpType.INIT_FC1_CPL)
FC_INIT2_TYPES = (DllpType.INIT_FC2_P, DllpType.INIT_FC2_NP, DllpType.INIT_FC2_CPL)
FC_UPDATE_TYPES = (DllpType.UPDATE_FC_P, DllpType.UPDATE_FC_NP, DllpType.UPDATE_FC_CPL)
FC_TYPE_ORDER = (FcType.P, FcType.NP, FcType.CPL)

EP_NORMAL_RULES = (
    "DL.DLLP-CRC",
    "DL.DLLP-TYPE",
    "DL.DLLP-RSVD",
    "DL.LCRC",
    "DL.SEQ",
    "DL.ACK-SEQ",
    "DL.ACK-LAT",
    "FC.INIT-ORDER",
    "FC.INIT-MIN",
    "FC.INIT-SAME",
    "FC.INFINITE",
    "FC.FORWARD",
    "FC.RANGE",
    "FC.UPDATE-PERIOD",
    "FC.TLP-EARLY",
    "FC.CPL-INF",
    "FC.EP-CREDITS",
    "FC.RETURN",
)

RC_NORMAL_RULES = (
    "DL.DLLP-TYPE",
    "DL.DLLP-RSVD",
    "DL.SEQ",
    "DL.ACK-SEQ",
    "DL.ACK-LAT",
    "FC.INIT-ORDER",
    "FC.INIT-MIN",
    "FC.INIT-SAME",
    "FC.FORWARD",
    "FC.RANGE",
    "FC.UPDATE-PERIOD",
    "FC.TLP-EARLY",
    "FC.RETURN",
)

# REPLAY_TIMER, Table 3-4: x1, 2.5 GT/s, Max_Payload_Size 256 is 1248 Symbol
# Times of 4 ns, -0%/+100%. The slack: a replay waits for the TLP under way.
REPLAY_TIMER_NS = 1248 * 4.0
REPLAY_SLACK_NS = 1000.0

# AER Correctable Error Status bits (7.10.5)
CE_BAD_TLP = 1 << 6
CE_BAD_DLLP = 1 << 7
CE_REPLAY_TIMEOUT = 1 << 12

# Planted bugs for run-mutants.sh: <fault>.<wire>, comma-separated.
# Each one leaves the fault out, or for dup sends a new TLP instead;
# replay-timer narrows the EP's replay window.
BUGS = set(filter(None, os.environ.get("COCOTB_BUG", "").split(",")))


def _expect(cond, rule, msg):
    assert cond, f"{rule}: {msg}"


def _calc_lcrc(seq, tlp_bytes):
    frame = struct.pack(">H", seq & 0xFFF) + tlp_bytes
    return zlib.crc32(frame) & 0xFFFFFFFF


def _pack_tlp_wire(seq, tlp_bytes, bad_lcrc=False):
    lcrc = _calc_lcrc(seq, tlp_bytes)
    if bad_lcrc:
        lcrc ^= 0x1
    frame = bytes([K_STP]) + struct.pack(">H", seq & 0xFFF) + tlp_bytes + struct.pack("<I", lcrc) + bytes([K_END])
    k_mask = (1 << 0) | (1 << (len(frame) - 1))
    return frame, k_mask


def _pack_dllp_wire(dllp_bytes_crc):
    frame = bytes([K_SDP]) + dllp_bytes_crc + bytes([K_END])
    k_mask = (1 << 0) | (1 << (len(frame) - 1))
    return frame, k_mask


class SideChecker:
    """Checks 3.sw/a7rc/README.md DL.* and FC.* rules for one transmitter."""

    def __init__(self, name, expect_cpl_inf=False, mps_bytes=256, replay_window_ns=None):
        self.name = name
        self.expect_cpl_inf = expect_cpl_inf
        self.mps_credits = mps_bytes // 16
        self.violations = []
        self.checks = {}

        # DL state
        self.next_seq = 0
        self.sent_tlps = {}
        self.unacked_seqs = []
        self.acked_seqs = set()
        self.replay_idx = 0
        self.in_replay = False
        self.expect_replay_after_nak = False
        self.expect_replay_after_timeout = False
        # Replay timing: (earliest, latest) after the timer starts, or None:
        # then a replay needs expect_replay_after_timeout. The timer starts
        # at the oldest unAcked TLP's end, an Ack that frees TLPs, a replay.
        self.replay_window_ns = replay_window_ns
        self.timer_start_ns = None
        self.last_ack_seq = None
        # PCIe 2.1 Table 3-7 Ack/Nak Latency Timer for x1, MPS=256B:
        # ~377 symbol times * 4 ns/sym (2.5 GT/s) = ~1508 ns, plus margin -> 1700 ns
        self.ack_lat_limit_ns = 1700.0
        self.allow_nak = False
        self.expect_bad_tlp_seq = None
        self.pending_dup_checks = []

        # Partner's TX tracking (for checking our Ack/Nak/FC return)
        self.partner_next_seq = 0
        self.partner_unacked = {}
        self.partner_acked = set()
        self.partner_consumed_hdr = {FcType.P: 0, FcType.NP: 0, FcType.CPL: 0}
        self.partner_consumed_data = {FcType.P: 0, FcType.NP: 0, FcType.CPL: 0}

        # FC state
        self.fc_stage = "INIT1"
        self.init1_seen = {}
        self.init1_order = []
        self.init2_seen = {}
        self.init2_order = []
        self.initial_fc_limit = {}
        self.last_fc_limit = {}
        self.last_fc_time_ns = {}
        self.fc_init_done = False

    def _hit(self, rule):
        self.checks[rule] = self.checks.get(rule, 0) + 1

    def _fail(self, rule, msg):
        self._hit(rule)
        self.violations.append(f"[{self.name}] {rule}: {msg}")

    def mark_delivered(self, seq, now_ns):
        if seq not in self.partner_unacked and seq not in self.partner_acked:
            self.partner_unacked[seq] = now_ns

    def expect_duplicate(self, dup_seq, now_ns):
        self.pending_dup_checks.append((dup_seq, now_ns))

    def ack_rcvd(self, seq, now_ns, nak=False):
        """The partner's Ack or Nak reached this transmitter."""
        freed = False
        while self.unacked_seqs and ((seq - self.unacked_seqs[0]) & 0xFFF) < 2048:
            self.acked_seqs.add(self.unacked_seqs.pop(0))
            if self.replay_idx > 0:
                self.replay_idx -= 1
            freed = True
        if freed:
            self.timer_start_ns = now_ns if self.unacked_seqs else None
        if nak or not self.unacked_seqs:
            self.in_replay = False
        if nak:
            self.expect_replay_after_nak = True
            self.replay_idx = 0

    def _replay_start(self, seq, start_ns):
        self.in_replay = True
        if self.expect_replay_after_nak:
            return
        if self.replay_window_ns is None:
            if not self.expect_replay_after_timeout:
                self._fail("DL.REPLAY", f"unexpected replay of seq={seq}")
            return
        # A timeout replay: from the oldest unAcked TLP
        self.replay_idx = 0
        lo, hi = self.replay_window_ns
        if self.timer_start_ns is None:
            self._fail("DL.REPLAY", f"replay of seq={seq} with nothing unAcked")
            return
        dt = start_ns - self.timer_start_ns
        cocotb.log.info("[%s] timeout replay of seq=%d %.0f ns after the timer started", self.name, seq, dt)
        if not lo <= dt <= hi:
            self._fail("DL.REPLAY", f"timeout replay of seq={seq} {dt:.0f} ns after the timer started, not within {lo:.0f}-{hi:.0f} ns")

    def check_dllp(self, raw_6b, now_ns):
        self._hit("DL.DLLP-CRC")
        if len(raw_6b) != 6 or crc16(raw_6b) != 0x556F:
            self._fail("DL.DLLP-CRC", f"bad DLLP CRC raw={raw_6b.hex()}")
            return None

        dllp = Dllp.unpack(raw_6b[:4])
        self._hit("DL.DLLP-TYPE")
        valid_types = (
            DllpType.ACK,
            DllpType.NAK,
            *FC_INIT1_TYPES,
            *FC_INIT2_TYPES,
            *FC_UPDATE_TYPES,
        )
        if dllp.type not in valid_types or getattr(dllp, "vc", 0) != 0:
            self._fail("DL.DLLP-TYPE", f"invalid type={dllp.type} vc={getattr(dllp, 'vc', 0)}")
            return dllp

        self._hit("DL.DLLP-RSVD")
        if dllp.type in (DllpType.ACK, DllpType.NAK):
            if raw_6b[1] != 0 or (raw_6b[2] & 0xF0) != 0:
                self._fail("DL.DLLP-RSVD", f"non-zero reserved bits in Ack/Nak: {raw_6b[:4].hex()}")
            self._check_ack_nak(dllp, now_ns)
        else:
            # TODO: check FC DLLP reserved bits (byte 1 [7:6], byte 2 [5:4])
            self._check_fc_dllp(dllp, now_ns)
        return dllp

    def _check_ack_nak(self, dllp, now_ns):
        seq = dllp.seq
        self._hit("DL.ACK-SEQ")
        empty_rx = (not self.partner_unacked and not self.partner_acked and seq == ((self.partner_next_seq - 1) & 0xFFF))
        if seq not in self.partner_unacked and seq not in self.partner_acked and not empty_rx:
            self._fail("DL.ACK-SEQ", f"Ack/Nak for unsent seq={seq}")
            return

        if self.last_ack_seq is not None and ((seq - self.last_ack_seq) & 0xFFF) >= 2048:
            self._fail("DL.ACK-SEQ", f"{dllp.type.name} seq={seq} older than last_ack_seq={self.last_ack_seq}")

        if dllp.type == DllpType.NAK:
            self._hit("DL.NAK")
            if not self.allow_nak:
                self._fail("DL.NAK", f"unexpected Nak seq={seq}")
            else:
                self.allow_nak = False
            if self.expect_bad_tlp_seq is not None:
                self._hit("DL.BAD-TLP")
                exp_nak = (self.expect_bad_tlp_seq - 1) & 0xFFF
                if seq != exp_nak:
                    self._fail("DL.BAD-TLP", f"Nak seq={seq} != last good seq={exp_nak} for bad TLP seq={self.expect_bad_tlp_seq}")
                self.expect_bad_tlp_seq = None

        if dllp.type == DllpType.ACK:
            self.last_ack_seq = seq

            remaining_dups = []
            for dup_seq, t_dup_ns in self.pending_dup_checks:
                if ((seq - dup_seq) & 0xFFF) < 2048:
                    self._hit("DL.DUPLICATE")
                    if (now_ns - t_dup_ns) > self.ack_lat_limit_ns:
                        self._fail("DL.DUPLICATE", f"duplicate seq={dup_seq} acked in {now_ns - t_dup_ns:.1f} ns > {self.ack_lat_limit_ns} ns")
                else:
                    remaining_dups.append((dup_seq, t_dup_ns))
            self.pending_dup_checks = remaining_dups

            newly_acked = [s for s in list(self.partner_unacked.keys()) if ((seq - s) & 0xFFF) < 2048]
            for s in newly_acked:
                t_sent = self.partner_unacked.pop(s)
                self.partner_acked.add(s)
                self._hit("DL.ACK-LAT")
                if (now_ns - t_sent) > self.ack_lat_limit_ns:
                    self._fail("DL.ACK-LAT", f"seq={s} acked in {now_ns - t_sent:.1f} ns > {self.ack_lat_limit_ns} ns")

    def _check_fc_dllp(self, dllp, now_ns):
        fc_t = dllp.get_fc_type()
        # TODO: check InitFC1/InitFC2 order beyond the first set
        if dllp.type in FC_INIT1_TYPES:
            if self.fc_stage not in ("INIT1", "INIT2"):
                self._fail("FC.INIT-ORDER", f"InitFC1 {fc_t} seen in stage {self.fc_stage}")
            if fc_t not in self.init1_seen:
                self._hit("FC.INIT-ORDER")
                self.init1_order.append(fc_t)
                expected_t = FC_TYPE_ORDER[len(self.init1_order) - 1]
                if fc_t != expected_t:
                    self._fail("FC.INIT-ORDER", f"InitFC1 order={self.init1_order}, expected {expected_t}")
                self.init1_seen[fc_t] = (dllp.hdr_fc, dllp.data_fc)
                if (dllp.hdr_fc, dllp.data_fc) == (0, 0):
                    self._hit("FC.INFINITE")
                self._hit("FC.INIT-MIN")
                if fc_t in (FcType.P, FcType.CPL) and dllp.data_fc != 0 and dllp.data_fc < self.mps_credits:
                    self._fail("FC.INIT-MIN", f"{fc_t} data_fc={dllp.data_fc} < MPS={self.mps_credits}")
                if fc_t == FcType.NP and dllp.hdr_fc == 0 and dllp.data_fc != 0:
                    self._fail("FC.INIT-MIN", f"NP hdr_fc=0 with non-zero data_fc={dllp.data_fc}")
                if self.expect_cpl_inf and fc_t == FcType.CPL:
                    self._hit("FC.CPL-INF")
                    if dllp.hdr_fc != 0 or dllp.data_fc != 0:
                        self._fail("FC.CPL-INF", f"EP Cpl credits not infinite: hdr={dllp.hdr_fc} data={dllp.data_fc}")

        elif dllp.type in FC_INIT2_TYPES:
            if self.fc_stage == "INIT1":
                self.fc_stage = "INIT2"
            if fc_t not in self.init2_seen:
                self._hit("FC.INIT-ORDER")
                self.init2_order.append(fc_t)
                if self.expect_cpl_inf:
                    expected_t = FC_TYPE_ORDER[len(self.init2_order) - 1]
                elif len(self.init2_order) == 1:
                    expected_t = fc_t
                else:
                    prev_idx = FC_TYPE_ORDER.index(self.init2_order[-2])
                    expected_t = FC_TYPE_ORDER[(prev_idx + 1) % 3]
                if fc_t != expected_t:
                    self._fail("FC.INIT-ORDER", f"InitFC2 order={self.init2_order}, expected {expected_t}")
            if fc_t in self.init1_seen:
                self._hit("FC.INIT-SAME")
                if self.init1_seen[fc_t] != (dllp.hdr_fc, dllp.data_fc):
                    self._fail("FC.INIT-SAME", f"{fc_t} InitFC2 {(dllp.hdr_fc, dllp.data_fc)} != InitFC1 {self.init1_seen[fc_t]}")
            self.init2_seen[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.initial_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.last_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
            self.last_fc_time_ns[fc_t] = now_ns
            if len(self.init2_seen) == 3:
                self.fc_init_done = True

        elif dllp.type in FC_UPDATE_TYPES:
            if not self.fc_init_done:
                self._fail("FC.INIT-ORDER", f"UpdateFC {fc_t} before FC_INIT2 completed")
            self.fc_stage = "ACTIVE"
            init_pair = self.init1_seen.get(fc_t, (0, 0))
            if init_pair == (0, 0):
                self._hit("FC.INFINITE")
                if dllp.hdr_fc != 0 or dllp.data_fc != 0:
                    self._fail("FC.INFINITE", f"UpdateFC {fc_t} infinite type non-zero: {(dllp.hdr_fc, dllp.data_fc)}")
            else:
                prev_h, prev_d = self.last_fc_limit.get(fc_t, init_pair)
                self._hit("FC.FORWARD")
                dh = (dllp.hdr_fc - prev_h) & 0xFF
                dd = (dllp.data_fc - prev_d) & 0xFFF
                if dh > 127 or dd > 2047:
                    self._fail("FC.FORWARD", f"UpdateFC {fc_t} moved backward: {(prev_h, prev_d)} -> {(dllp.hdr_fc, dllp.data_fc)}")
                elif dh > 0 or dd > 0:
                    self._hit("FC.RETURN")
                self._hit("FC.RANGE")
                ah = (dllp.hdr_fc - self.partner_consumed_hdr[fc_t]) & 0xFF
                ad = (dllp.data_fc - self.partner_consumed_data[fc_t]) & 0xFFF
                if ah > 127 or ad > 2047:
                    self._fail("FC.RANGE", f"UpdateFC {fc_t} ahead out of range: ah={ah} ad={ad}")
                self._hit("FC.UPDATE-PERIOD")
                prev_t = self.last_fc_time_ns.get(fc_t, now_ns)
                if (now_ns - prev_t) > 45000.0:
                    self._fail("FC.UPDATE-PERIOD", f"UpdateFC {fc_t} gap {now_ns - prev_t:.1f} ns > 45000 ns")
                self.last_fc_limit[fc_t] = (dllp.hdr_fc, dllp.data_fc)
                self.last_fc_time_ns[fc_t] = now_ns

    def check_tlp(self, seq, tlp_bytes, lcrc_wire, now_ns, partner_checker, delivered=True, start_ns=None):
        self._hit("FC.TLP-EARLY")
        if not (self.fc_init_done or partner_checker.fc_init_done):
            if self.expect_cpl_inf:
                self._fail("FC.TLP-EARLY", f"TLP seq={seq} sent before own or partner FC_INIT2 done (self={self.fc_init_done}, partner={partner_checker.fc_init_done})")

        self._hit("DL.LCRC")
        calc = _calc_lcrc(seq, tlp_bytes)
        if calc != lcrc_wire:
            self._fail("DL.LCRC", f"seq={seq} calc=0x{calc:08x} != wire=0x{lcrc_wire:08x}")

        tlp = Tlp.unpack(tlp_bytes)
        if seq in self.sent_tlps:
            self._hit("DL.REPLAY")
            if not self.in_replay:
                self._replay_start(seq, now_ns if start_ns is None else start_ns)
                self.timer_start_ns = now_ns
            if tlp_bytes != self.sent_tlps[seq]:
                self._fail("DL.REPLAY", f"replayed seq={seq} bytes differ from original")
            self._hit("DL.REPLAY-ORDER")
            if self.unacked_seqs:
                if self.replay_idx >= len(self.unacked_seqs):
                    self.replay_idx = 0
                if seq != self.unacked_seqs[self.replay_idx]:
                    self._fail("DL.REPLAY-ORDER", f"replayed seq={seq}, expected {self.unacked_seqs[self.replay_idx]}")
            self.replay_idx += 1
            if self.replay_idx >= len(self.unacked_seqs):
                self.in_replay = False
                self.expect_replay_after_nak = False
                self.expect_replay_after_timeout = False
        else:
            self._hit("DL.SEQ")
            if seq != self.next_seq:
                self._fail("DL.SEQ", f"got seq={seq}, expected {self.next_seq}")
            self.next_seq = (self.next_seq + 1) & 0xFFF
            if not self.unacked_seqs:
                self.timer_start_ns = now_ns
            self.sent_tlps[seq] = tlp_bytes
            self.unacked_seqs.append(seq)
            fc_t = tlp.get_fc_type()
            dc = tlp.get_data_credits()
            partner_checker.partner_consumed_hdr[fc_t] += 1
            partner_checker.partner_consumed_data[fc_t] += dc
            if self.expect_cpl_inf:
                init_pair = partner_checker.init1_seen.get(fc_t, (0, 0))
                if init_pair != (0, 0) and fc_t in partner_checker.last_fc_limit:
                    self._hit("FC.EP-CREDITS")
                    lim_h, lim_d = partner_checker.last_fc_limit[fc_t]
                    rem_h = (lim_h - partner_checker.partner_consumed_hdr[fc_t]) & 0xFF
                    rem_d = (lim_d - partner_checker.partner_consumed_data[fc_t]) & 0xFFF
                    if rem_h > 127 or rem_d > 2047:
                        self._fail(
                            "FC.EP-CREDITS",
                            f"EP {fc_t} exceeded RC credits: lim=({lim_h},{lim_d}) consumed=({partner_checker.partner_consumed_hdr[fc_t]},{partner_checker.partner_consumed_data[fc_t]})",
                        )

        if delivered:
            partner_checker.mark_delivered(seq, now_ns)

    def end_check(self, now_ns, required_rules):
        for seq, t_sent in self.partner_unacked.items():
            self._fail("DL.ACK-LAT", f"unacked seq={seq} sent at {t_sent:.1f} ns never acked by {now_ns:.1f} ns")

        for dup_seq, t_dup_ns in self.pending_dup_checks:
            self._fail("DL.DUPLICATE", f"duplicate seq={dup_seq} sent at {t_dup_ns:.1f} ns never acked by {now_ns:.1f} ns")

        for fc_t, init_pair in self.init1_seen.items():
            if init_pair != (0, 0) and self.fc_init_done:
                last_t = self.last_fc_time_ns.get(fc_t, now_ns)
                if (now_ns - last_t) > 45000.0:
                    self._fail("FC.UPDATE-PERIOD", f"UpdateFC {fc_t} stopped: idle {now_ns - last_t:.1f} ns > 45000 ns")
                if self.partner_consumed_hdr[fc_t] > 0:
                    init_h, init_d = self.initial_fc_limit.get(fc_t, init_pair)
                    last_h, last_d = self.last_fc_limit.get(fc_t, init_pair)
                    dh = (last_h - init_h) & 0xFF
                    dd = (last_d - init_d) & 0xFFF
                    exp_h = self.partner_consumed_hdr[fc_t] & 0xFF
                    exp_d = self.partner_consumed_data[fc_t] & 0xFFF
                    if dh != exp_h or dd != exp_d:
                        self._fail("FC.RETURN", f"{fc_t} returned hdr={dh} data={dd} != consumed hdr={exp_h} data={exp_d}")

        assert not self.violations, f"[{self.name}] DLL/FC violations:\n" + "\n".join(self.violations)
        for rule in required_rules:
            assert self.checks.get(rule, 0) >= 1, f"[{self.name}] required rule {rule} never fired (checks={self.checks})"


class DllMacBridge:
    """Bridges cocotbext-pcie RootComplex Port to openCologne-PCIE dll_top mac_if.

    Note: cocotbext-pcie lacks Nak replay, REPLAY_TIMER, and wire framing, so
    this bridge keeps a labelled RC-side replay/framing stub until forked.

    Faults sit on a wire, rc2ep or ep2rc: a lost TLP, a bad LCRC, a bad DLLP
    CRC, Acks held. The test_fault_* tests arm them.
    """

    def __init__(self, dut, rp, rc_checker, ep_checker):
        self.dut = dut
        self.rp = rp
        self.rc_checker = rc_checker
        self.ep_checker = ep_checker
        self._rx_lock = Lock()
        self._tx_queue = Queue()
        self.rc_replay_buf = []
        self.rc_replay_timer_task = None
        self.rc_timer_cancel = None
        # Within Table 3-4's -0%/+100%
        self.rc_replay_timeout_ns = 1.5 * REPLAY_TIMER_NS
        self.drop_tlp = {"rc2ep": None, "ep2rc": None}
        self.corrupt_lcrc = {"rc2ep": False, "ep2rc": False}
        self.corrupt_dllp = {"rc2ep": None, "ep2rc": None}
        self.corrupted_dllp = {"rc2ep": None, "ep2rc": None}
        self.hold = {"rc2ep": False, "ep2rc": False}
        self.held_ack = {"rc2ep": None, "ep2rc": None}
        self.last_rc_tlp = None
        self.last_ep_tlp = None

    # ---- Faults --------------------------------------------------------------

    def _planted(self, fault, wire):
        return f"{fault}.{wire}" in BUGS

    def drop_next_tlp(self, wire, nak=False):
        """Lose the next TLP. nak: a TLP follows, so the receiver must Nak."""
        self.drop_tlp[wire] = "nak" if nak else "timer"

    def corrupt_next_lcrc(self, wire):
        self.corrupt_lcrc[wire] = True

    def corrupt_next_dllp(self, wire, match):
        """Flip a CRC bit of the next DLLP match() takes. Returns an Event."""
        ev = Event()
        self.corrupt_dllp[wire] = (match, ev)
        return ev

    def hold_acks(self, wire, hold_ns):
        """Hold the Acks for hold_ns, then send the newest."""
        if self._planted("held-ack", wire):
            return
        self.hold[wire] = True
        cocotb.start_soon(self._release_acks(wire, hold_ns))

    async def _release_acks(self, wire, hold_ns):
        await Timer(hold_ns, "ns")
        self.hold[wire] = False
        dllp, self.held_ack[wire] = self.held_ack[wire], None
        if dllp is None:
            return
        if wire == "rc2ep":
            await self._rc_dllp_to_dut(dllp)
        else:
            self._tx_queue.put_nowait(("DLLP", dllp, get_sim_time("ns")))

    def _take_drop(self, wire):
        drop, self.drop_tlp[wire] = self.drop_tlp[wire], None
        if drop is None or self._planted("drop" if drop == "timer" else "drop-gap", wire):
            return False
        return drop

    def _take_bad_lcrc(self, wire):
        if not self.corrupt_lcrc[wire]:
            return False
        self.corrupt_lcrc[wire] = False
        return not self._planted("bad-lcrc", wire)

    def _dllp_fault(self, wire, dllp, raw):
        """The DLLP's bytes as the receiver gets them."""
        armed = self.corrupt_dllp[wire]
        if armed is None or not armed[0](dllp):
            return raw
        self.corrupt_dllp[wire] = None
        self.corrupted_dllp[wire] = dllp
        armed[1].set()
        if self._planted("bad-dllp-ack" if dllp.type == DllpType.ACK else "bad-dllp-fc", wire):
            return raw
        return raw[:4] + bytes([raw[4] ^ 0x01]) + raw[5:]

    # ---- RC side -------------------------------------------------------------

    def _start_rc_replay_timer(self):
        if self.rc_replay_timer_task is not None and not self.rc_replay_timer_task.done():
            return
        self.rc_timer_cancel = Event()
        self.rc_replay_timer_task = cocotb.start_soon(self._run_rc_replay_timer(self.rc_timer_cancel))

    def _stop_rc_replay_timer(self):
        if self.rc_timer_cancel is not None:
            self.rc_timer_cancel.set()
            self.rc_timer_cancel = None
        self.rc_replay_timer_task = None

    async def _rc_replay(self, seq, tlp_bytes):
        frame, k_mask = _pack_tlp_wire(seq, tlp_bytes)
        self.rc_checker.check_tlp(seq, tlp_bytes, _calc_lcrc(seq, tlp_bytes), get_sim_time("ns"), self.ep_checker, delivered=False)
        end_ns = await self._send_wire_to_dut(frame, k_mask)
        self.ep_checker.mark_delivered(seq, end_ns)

    async def _run_rc_replay_timer(self, cancel_ev):
        # Labelled RC REPLAY_TIMER stub (cocotbext-pcie has no REPLAY_TIMER;
        # does not restart after a timeout replay)
        await First(Timer(self.rc_replay_timeout_ns, "ns"), cancel_ev.wait())
        if cancel_ev.is_set():
            return
        if self.rc_replay_buf:
            self.rc_checker.expect_replay_after_timeout = True
            self.rc_checker.replay_idx = 0
            self.rc_checker.in_replay = False
            for seq, tlp_bytes in list(self.rc_replay_buf):
                if not any(s == seq for s, _ in self.rc_replay_buf):
                    continue
                await self._rc_replay(seq, tlp_bytes)

    async def _rc_dllp_to_dut(self, dllp):
        raw = self._dllp_fault("rc2ep", dllp, dllp.pack_crc())
        if crc16(raw) == 0x556F and dllp.type in (DllpType.ACK, DllpType.NAK):
            self.ep_checker.ack_rcvd(dllp.seq, get_sim_time("ns"), nak=(dllp.type == DllpType.NAK))
        frame, k_mask = _pack_dllp_wire(raw)
        await self._send_wire_to_dut(frame, k_mask)

    async def ext_recv(self, pkt):
        now_ns = get_sim_time("ns")
        if isinstance(pkt, Dllp):
            self.rc_checker.check_dllp(pkt.pack_crc(), now_ns)
            if pkt.type == DllpType.ACK and self.hold["rc2ep"]:
                self.held_ack["rc2ep"] = pkt
                return
            await self._rc_dllp_to_dut(pkt)
            return

        tlp_bytes = pkt.pack()
        seq = pkt.seq
        self.rc_replay_buf.append((seq, tlp_bytes))
        self._start_rc_replay_timer()

        drop = self._take_drop("rc2ep")
        bad_lcrc = not drop and self._take_bad_lcrc("rc2ep")
        if drop == "nak" or bad_lcrc:
            self.ep_checker.allow_nak = True
            self.ep_checker.expect_bad_tlp_seq = seq

        self.rc_checker.check_tlp(
            seq, tlp_bytes, _calc_lcrc(seq, tlp_bytes), now_ns, self.ep_checker,
            delivered=False,
        )
        if drop:
            return

        frame, k_mask = _pack_tlp_wire(seq, tlp_bytes, bad_lcrc=bad_lcrc)
        if not bad_lcrc:
            self.last_rc_tlp = (seq, tlp_bytes, frame, k_mask)
        end_ns = await self._send_wire_to_dut(frame, k_mask)
        if not bad_lcrc:
            self.ep_checker.mark_delivered(seq, end_ns)

    async def _send_wire_to_dut(self, frame, k_mask):
        async with self._rx_lock:
            n_words = (len(frame) + 7) // 8
            end_ns = get_sim_time("ns")
            for w in range(n_words):
                data_val = 0
                k_val = 0
                for b in range(8):
                    idx = 8 * w + b
                    if idx < len(frame):
                        data_val |= frame[idx] << (8 * b)
                        if (k_mask >> idx) & 1:
                            k_val |= 1 << b
                self.dut.mac_rx_data_i.value = data_val
                self.dut.mac_rx_kcode_i.value = k_val
                await RisingEdge(self.dut.clk)
                end_ns = get_sim_time("ns")
            self.dut.mac_rx_data_i.value = 0
            self.dut.mac_rx_kcode_i.value = 0
            return end_ns

    async def _handle_rc_ack_nak(self, dllp, now_ns):
        # Labelled RC Ack/Nak replay stub (cocotbext-pcie raises TODO on Nak)
        seq = dllp.seq
        while self.rc_replay_buf and ((seq - self.rc_replay_buf[0][0]) & 0xFFF) < 2048:
            self.rc_replay_buf.pop(0)
        self.rc_checker.ack_rcvd(seq, now_ns, nak=(dllp.type == DllpType.NAK))
        self._stop_rc_replay_timer()
        if self.rc_replay_buf:
            self._start_rc_replay_timer()

        if dllp.type == DllpType.NAK:
            for rseq, rbytes in list(self.rc_replay_buf):
                await self._rc_replay(rseq, rbytes)

    def _rc_nak_bad_tlp(self):
        # Labelled RC framing stub: a bad LCRC is Naked through cocotbext-pcie's
        # own Nak, as its out-of-sequence path does (it sees no LCRC)
        port = self.rp.downstream_port
        if not port.nak_scheduled:
            port.nak_scheduled = True
            port.stop_ack_latency_timer()
            port.send_ack.set()

    async def run_tx_worker(self):
        while True:
            kind, payload, _ = await self._tx_queue.get()
            if kind == "DLLP":
                dllp = payload
                if dllp.type == DllpType.ACK and self.hold["ep2rc"]:
                    self.held_ack["ep2rc"] = dllp
                    continue
                if dllp.type in (DllpType.ACK, DllpType.NAK):
                    await self._handle_rc_ack_nak(dllp, get_sim_time("ns"))
                if dllp.type != DllpType.NAK:
                    await self.rp.downstream_port.ext_recv(dllp)
            elif kind == "TLP":
                await self.rp.downstream_port.ext_recv(payload)
            elif kind == "BAD-TLP":
                self._rc_nak_bad_tlp()

    # ---- EP side -------------------------------------------------------------

    def _ep_dllp(self, raw, now_ns):
        dllp = self.ep_checker.check_dllp(raw, now_ns)
        if dllp is None:
            return
        raw = self._dllp_fault("ep2rc", dllp, raw)
        if crc16(raw) != 0x556F:
            return  # labelled RC framing stub: a bad CRC, dropped
        self._tx_queue.put_nowait(("DLLP", dllp, now_ns))

    def _ep_tlp(self, buf, now_ns, start_ns):
        seq = struct.unpack(">H", buf[:2])[0] & 0xFFF
        tlp_bytes = buf[2:-4]
        lcrc_wire = struct.unpack("<I", buf[-4:])[0]

        drop = self._take_drop("ep2rc")
        bad_lcrc = not drop and self._take_bad_lcrc("ep2rc")
        if drop == "nak" or bad_lcrc:
            self.rc_checker.allow_nak = True
            self.rc_checker.expect_bad_tlp_seq = seq

        # The EP's transmitter, then the wire
        self.ep_checker.check_tlp(
            seq, tlp_bytes, lcrc_wire, now_ns, self.rc_checker,
            delivered=not (drop or bad_lcrc), start_ns=start_ns,
        )
        if drop:
            return
        if bad_lcrc:
            lcrc_wire ^= 0x1
        if _calc_lcrc(seq, tlp_bytes) != lcrc_wire:
            # In order behind the TLPs before it
            self._tx_queue.put_nowait(("BAD-TLP", None, now_ns))
            return
        tlp = Tlp.unpack(tlp_bytes)
        tlp.seq = seq
        self.last_ep_tlp = tlp
        self._tx_queue.put_nowait(("TLP", tlp, now_ns))

    async def run_dut_mac_tx_monitor(self):
        in_pkt = None
        buf = bytearray()
        start_ns = 0.0
        while True:
            await RisingEdge(self.dut.clk)
            data = int(self.dut.mac_tx_data_o.value)
            kcode = int(self.dut.mac_tx_kcode_o.value)
            now_ns = get_sim_time("ns")
            for b in range(8):
                sym = (data >> (8 * b)) & 0xFF
                is_k = (kcode >> b) & 1
                if in_pkt is None:
                    if is_k and sym == K_SDP:
                        in_pkt = "DLLP"
                        buf = bytearray()
                    elif is_k and sym == K_STP:
                        in_pkt = "TLP"
                        buf = bytearray()
                        start_ns = now_ns
                else:
                    if is_k and sym in (K_END, K_EDB):
                        if in_pkt == "DLLP":
                            self._ep_dllp(bytes(buf), now_ns)
                        elif in_pkt == "TLP" and sym == K_END:
                            self._ep_tlp(bytes(buf), now_ns, start_ns)
                        in_pkt = None
                    else:
                        buf.append(sym)


async def trn_bar0_responder(dut, mem, dev_id, stats):
    buf = bytearray()
    while True:
        await RisingEdge(dut.clk)
        if int(dut.trn_rsrc_rdy_o.value) and int(dut.trn_rdst_rdy_i.value):
            if int(dut.trn_rsof_o.value):
                buf = bytearray()
            val = int(dut.trn_rd_o.value)
            dw_hi = (val >> 32) & 0xFFFFFFFF
            dw_lo = val & 0xFFFFFFFF
            buf.extend(dw_hi.to_bytes(4, "big"))
            eof = int(dut.trn_reof_o.value)
            rem = int(dut.trn_rrem_o.value)
            if not eof or rem:
                buf.extend(dw_lo.to_bytes(4, "big"))
            if eof:
                tlp = Tlp.unpack(bytes(buf))
                offset = tlp.address & 0xFFFF
                if tlp.fmt_type == TlpType.MEM_WRITE:
                    stats["mwr_count"] += 1
                    data = bytes(tlp.data)
                    mem[offset : offset + len(data)] = data
                elif tlp.fmt_type == TlpType.MEM_READ:
                    stats["mrd_count"] += 1
                    nbytes = tlp.length * 4
                    sent = 0
                    while sent < nbytes:
                        chunk = min(64, nbytes - sent)
                        payload = bytes(mem[offset + sent : offset + sent + chunk])
                        cpl = Tlp.create_completion_data_for_tlp(tlp, dev_id)
                        cpl.set_data(payload)
                        cpl.byte_count = nbytes - sent
                        cpl.lower_address = (tlp.address + sent) & 0x7F
                        cpl_raw = cpl.pack()
                        dws = [int.from_bytes(cpl_raw[4 * k : 4 * k + 4], "big") for k in range(len(cpl_raw) // 4)]
                        n_beats = (len(dws) + 1) // 2
                        for i in range(n_beats):
                            hi = dws[2 * i]
                            lo = dws[2 * i + 1] if (2 * i + 1) < len(dws) else 0
                            dut.trn_td_i.value = (hi << 32) | lo
                            dut.trn_tsof_i.value = 1 if i == 0 else 0
                            dut.trn_teof_i.value = 1 if i == n_beats - 1 else 0
                            dut.trn_tsrc_rdy_i.value = 1
                            await RisingEdge(dut.clk)
                            while not int(dut.trn_tdst_rdy_o.value):
                                await RisingEdge(dut.clk)
                        dut.trn_tsrc_rdy_i.value = 0
                        dut.trn_tsof_i.value = 0
                        dut.trn_teof_i.value = 0
                        sent += chunk


async def _init_dll_dut(dut):
    cocotb.start_soon(Clock(dut.clk, 32, unit="ns").start())
    dut.rst_n.value = 0
    dut.link_up_i.value = 0
    dut.ltssm_state_i.value = 0
    dut.skp_due_i.value = 0
    dut.mac_rx_data_i.value = 0
    dut.mac_rx_kcode_i.value = 0
    dut.mac_rx_err_i.value = 0
    dut.trn_td_i.value = 0
    dut.trn_tsof_i.value = 0
    dut.trn_teof_i.value = 0
    dut.trn_tsrc_rdy_i.value = 0
    dut.trn_rdst_rdy_i.value = 1

    for _ in range(4):
        await RisingEdge(dut.clk)

    dut.rst_n.value = 1
    dut.link_up_i.value = 1
    dut.ltssm_state_i.value = LTSSM_L0

    bar_mem = bytearray(65536)
    trn_stats = {"mwr_count": 0, "mrd_count": 0}
    cocotb.start_soon(trn_bar0_responder(dut, bar_mem, PcieId(1, 0, 0), trn_stats))

    rc_checker = SideChecker("cocotbext-pcie-RC", expect_cpl_inf=False)
    replay_window_ns = (REPLAY_TIMER_NS, 2 * REPLAY_TIMER_NS + REPLAY_SLACK_NS)
    if "replay-timer.ep2rc" in BUGS:  # as if the EP's timer ran 50% too long
        replay_window_ns = (REPLAY_TIMER_NS, 1.5 * REPLAY_TIMER_NS)
    ep_checker = SideChecker("openCologne-EP", expect_cpl_inf=True, replay_window_ns=replay_window_ns)

    rc = RootComplex()
    rc.max_payload_size = 1
    rp = rc.make_port()
    bridge = DllMacBridge(dut, rp, rc_checker, ep_checker)
    rp.downstream_port.handle_tx = bridge.ext_recv
    cocotb.start_soon(bridge.run_tx_worker())
    cocotb.start_soon(bridge.run_dut_mac_tx_monitor())

    n_cyc = 0
    while int(dut.trn_lnk_up_o.value) != 1 or not (rc_checker.fc_init_done and ep_checker.fc_init_done):
        await RisingEdge(dut.clk)
        n_cyc += 1
    cocotb.log.info("INIT DONE at cyc=%d t=%.1f trn_lnk_up=%d dl_state=%d",
                    n_cyc, get_sim_time("ns"), int(dut.trn_lnk_up_o.value), int(dut.dl_state_o.value))

    return rc, bridge, rc_checker, ep_checker, trn_stats


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_dll_fc_rules_both_models(dut):
    rc, bridge, rc_chk, ep_chk, _ = await _init_dll_dut(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"

    for dws in (1, 2, 16, 64):
        pat = bytes(((dws + i) & 0xFF) for i in range(dws * 4))
        await rc.mem_write(bar0 + 0x100, pat)
        rd = await rc.mem_read(bar0 + 0x100, dws * 4)
        assert rd == pat, f"BAR0 mismatch at {dws} DW"

    # Wait 60 us (> 45 us UpdateFC limit) to verify periodic UpdateFC continues and all Acks arrive
    await Timer(60, "us")

    now_ns = get_sim_time("ns")
    ep_chk.end_check(now_ns, EP_NORMAL_RULES)
    rc_chk.end_check(now_ns, RC_NORMAL_RULES)
    cocotb.log.info("RC checks: %s", rc_chk.checks)
    cocotb.log.info("EP checks: %s", ep_chk.checks)


# ---- Faults: the same five each way (issue #9, step 2b) ------------------------
# Each test injects one fault on the RC -> EP wire, then on the EP -> RC wire,
# and checks that the receiver and the sender react as PCIe 2.1 says. A
# different reaction fails the test and names the rule. The RC side is
# cocotbext-pcie plus the bridge's labelled stub (README.md, Faults).


def _n(chk, rule):
    return chk.checks.get(rule, 0)


async def _aer_ce_reg(ep):
    """The AER Correctable Error Status register (7.10.5), or None."""
    off = 0x100
    while 0x100 <= off < 0x1000:
        hdr = await ep.config_read_dword(off)
        if hdr in (0, 0xFFFFFFFF):
            return None
        if hdr & 0xFFFF == 0x0001:
            return off + 0x10
        if ((hdr >> 20) & 0xFFC) <= off:
            return None
        off = (hdr >> 20) & 0xFFC
    return None


async def _setup(dut):
    rc, bridge, rc_chk, ep_chk, trn = await _init_dll_dut(dut)
    await rc.enumerate()
    ep = rc.find_device((1, 0, 0))
    assert ep is not None, "Endpoint not discovered"
    await rc.config_write(ep.pcie_id, 0x04, b"\x06\x00\x00\x00")
    bar0 = ep.bar[0] & ~0xF
    assert bar0 != 0, "BAR0 not assigned"
    ce = await _aer_ce_reg(ep)
    if ce is None:
        cocotb.log.info("No AER: the endpoint's error logging is not checked")
    else:
        await ep.config_write_dword(ce, 0xFFFFFFFF)
    return SimpleNamespace(rc=rc, ep=ep, bar0=bar0, bridge=bridge, rc_chk=rc_chk, ep_chk=ep_chk, trn=trn, ce=ce)


async def _expect_ce(t, bit, rule, msg):
    """The endpoint logged it in AER (if it has AER); then it is cleared."""
    if t.ce is None:
        return
    val = await t.ep.config_read_dword(t.ce)
    _expect(val & bit, rule, f"{msg} (AER Correctable Error Status {val:#010x})")
    await t.ep.config_write_dword(t.ce, val)


async def _wait_event(ev, us, rule, msg):
    await First(ev.wait(), Timer(us, "us"))
    _expect(ev.is_set(), rule, msg)


async def _end(t, rules):
    await Timer(5, "us")  # the last Acks and UpdateFCs
    now_ns = get_sim_time("ns")
    t.ep_chk.end_check(now_ns, EP_NORMAL_RULES + rules)
    t.rc_chk.end_check(now_ns, RC_NORMAL_RULES + rules)
    cocotb.log.info("RC checks: %s", t.rc_chk.checks)
    cocotb.log.info("EP checks: %s", t.ep_chk.checks)


def _pat(seed, n):
    return bytes(((seed + i) & 0xFF) for i in range(n))


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_fault_bad_lcrc(dut):
    """A bad LCRC: the receiver drops the TLP and Naks it, the sender replays."""
    t = await _setup(dut)
    pat = _pat(0xA0, 64)

    # RC -> EP
    mwr = t.trn["mwr_count"]
    t.bridge.corrupt_next_lcrc("rc2ep")
    await t.rc.mem_write(t.bar0 + 0x200, pat)
    await Timer(2, "us")
    _expect(_n(t.ep_chk, "DL.BAD-TLP") >= 1, "DL.BAD-TLP", "openCologne-PCIE did not Nak a TLP with a bad LCRC")
    _expect(_n(t.rc_chk, "DL.REPLAY") >= 1, "DL.REPLAY", "cocotbext-pcie (bridge stub) did not replay after the Nak")
    _expect(t.trn["mwr_count"] == mwr + 1, "DL.BAD-TLP", f"openCologne-PCIE passed {t.trn['mwr_count'] - mwr} writes to its TL, not 1")
    await _expect_ce(t, CE_BAD_TLP, "DL.BAD-TLP", "openCologne-PCIE did not log a Bad TLP")

    # EP -> RC
    t.bridge.corrupt_next_lcrc("ep2rc")
    rd = await t.rc.mem_read(t.bar0 + 0x200, 64)
    _expect(_n(t.rc_chk, "DL.BAD-TLP") >= 1, "DL.BAD-TLP", "cocotbext-pcie did not Nak a TLP with a bad LCRC")
    _expect(_n(t.ep_chk, "DL.REPLAY") >= 1, "DL.REPLAY", "openCologne-PCIE did not replay after the Nak")
    _expect(rd == pat, "DL.REPLAY", "openCologne-PCIE: BAR0 data wrong after the replay")
    await _end(t, ("DL.NAK", "DL.BAD-TLP", "DL.REPLAY", "DL.REPLAY-ORDER"))


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_fault_dropped_tlp(dut):
    """A lost TLP. Alone: the sender's replay timer replays it. With a TLP
    after it: the receiver Naks the gap, the sender replays."""
    t = await _setup(dut)
    p1, p2 = _pat(0x50, 64), _pat(0x90, 64)

    # RC -> EP, alone
    n = _n(t.rc_chk, "DL.REPLAY")
    t.bridge.drop_next_tlp("rc2ep")
    await t.rc.mem_write(t.bar0 + 0x300, p1)
    await Timer(3 * REPLAY_TIMER_NS, "ns")
    _expect(_n(t.rc_chk, "DL.REPLAY") > n, "DL.REPLAY", "cocotbext-pcie (bridge stub) did not replay a lost TLP on its replay timer")

    # RC -> EP, a TLP after it
    n = _n(t.ep_chk, "DL.BAD-TLP")
    t.bridge.drop_next_tlp("rc2ep", nak=True)
    await t.rc.mem_write(t.bar0 + 0x340, p2)
    await t.rc.mem_write(t.bar0 + 0x380, p2)
    await Timer(3, "us")
    _expect(_n(t.ep_chk, "DL.BAD-TLP") > n, "DL.BAD-TLP", "openCologne-PCIE did not Nak a TLP after a gap")
    await _expect_ce(t, CE_BAD_TLP, "DL.BAD-TLP", "openCologne-PCIE did not log a Bad TLP")
    rd = await t.rc.mem_read(t.bar0 + 0x300, 192)
    _expect(rd == p1 + p2 + p2, "DL.REPLAY", "openCologne-PCIE: BAR0 data wrong after the RC's replays")

    # EP -> RC, alone
    n = _n(t.ep_chk, "DL.REPLAY")
    t.bridge.drop_next_tlp("ep2rc")
    rd = await t.rc.mem_read(t.bar0 + 0x300, 64)
    _expect(_n(t.ep_chk, "DL.REPLAY") > n, "DL.REPLAY", "openCologne-PCIE did not replay a lost TLP on its replay timer")
    _expect(rd == p1, "DL.REPLAY", "openCologne-PCIE: BAR0 data wrong after its replay")
    await _expect_ce(t, CE_REPLAY_TIMEOUT, "DL.REPLAY", "openCologne-PCIE did not log a Replay Timer Timeout")

    # EP -> RC, a TLP after it
    n = _n(t.rc_chk, "DL.BAD-TLP")
    t.bridge.drop_next_tlp("ep2rc", nak=True)
    rd = await t.rc.mem_read(t.bar0 + 0x300, 128)
    _expect(_n(t.rc_chk, "DL.BAD-TLP") > n, "DL.BAD-TLP", "cocotbext-pcie did not Nak a TLP after a gap")
    _expect(rd == p1 + p2, "DL.REPLAY", "openCologne-PCIE: BAR0 data wrong after its replay")
    await _end(t, ("DL.NAK", "DL.BAD-TLP", "DL.REPLAY", "DL.REPLAY-ORDER"))


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_fault_duplicate(dut):
    """A TLP sent again after its Ack: the receiver Acks it and drops it."""
    t = await _setup(dut)
    pat = _pat(0x20, 64)
    await t.rc.mem_read(t.bar0 + 0x400, 64)  # the EP's last TLP: a CplD
    await t.rc.mem_write(t.bar0 + 0x400, pat)  # the RC's: a MWr
    await Timer(5, "us")

    # RC -> EP. Planted bug: a new sequence number, a TLP to take
    mwr, mrd = t.trn["mwr_count"], t.trn["mrd_count"]
    seq, tlp_bytes, frame, k_mask = t.bridge.last_rc_tlp
    if "dup.rc2ep" in BUGS:
        seq = t.bridge.rp.downstream_port.next_transmit_seq
        frame, k_mask = _pack_tlp_wire(seq, tlp_bytes)
    end_ns = await t.bridge._send_wire_to_dut(frame, k_mask)
    t.ep_chk.expect_duplicate(seq, end_ns)
    await Timer(5, "us")
    _expect((t.trn["mwr_count"], t.trn["mrd_count"]) == (mwr, mrd), "DL.DUPLICATE", "openCologne-PCIE passed a duplicate TLP to its TL")

    # EP -> RC
    port = t.bridge.rp.downstream_port
    next_rcv = port.next_recv_seq
    tlp = t.bridge.last_ep_tlp
    if "dup.ep2rc" in BUGS:
        tlp = Tlp(tlp)
        tlp.seq = next_rcv
    t.rc_chk.expect_duplicate(tlp.seq, get_sim_time("ns"))
    await port.ext_recv(tlp)
    _expect(port.next_recv_seq == next_rcv, "DL.DUPLICATE", "cocotbext-pcie took a duplicate TLP")
    await Timer(5, "us")
    await _end(t, ("DL.DUPLICATE",))


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_fault_held_acks(dut):
    """Acks held past the replay timer: the sender replays, oldest TLP first.
    Then the newest Ack goes through."""
    t = await _setup(dut)
    pat = _pat(0x30, 64)
    hold_ns = 3 * REPLAY_TIMER_NS  # one replay, far from REPLAY_NUM's 4

    # The RC holds its Acks: the EP replays
    n = _n(t.ep_chk, "DL.REPLAY"), _n(t.ep_chk, "DL.REPLAY-ORDER")
    t.bridge.hold_acks("rc2ep", hold_ns)
    await t.rc.mem_read(t.bar0 + 0x500, 64)
    await Timer(hold_ns + 2000, "ns")
    _expect(_n(t.ep_chk, "DL.REPLAY") > n[0], "DL.REPLAY", "openCologne-PCIE did not replay with the RC's Acks held")
    _expect(_n(t.ep_chk, "DL.REPLAY-ORDER") > n[1], "DL.REPLAY-ORDER", "openCologne-PCIE: no replay order checked")
    await _expect_ce(t, CE_REPLAY_TIMEOUT, "DL.REPLAY", "openCologne-PCIE did not log a Replay Timer Timeout")

    # The EP holds its Acks: the RC replays
    n = _n(t.rc_chk, "DL.REPLAY"), _n(t.rc_chk, "DL.REPLAY-ORDER")
    t.bridge.hold_acks("ep2rc", hold_ns)
    await t.rc.mem_write(t.bar0 + 0x500, pat)
    await Timer(hold_ns + 2000, "ns")
    _expect(_n(t.rc_chk, "DL.REPLAY") > n[0], "DL.REPLAY", "cocotbext-pcie (bridge stub) did not replay with the EP's Acks held")
    _expect(_n(t.rc_chk, "DL.REPLAY-ORDER") > n[1], "DL.REPLAY-ORDER", "cocotbext-pcie (bridge stub): no replay order checked")
    rd = await t.rc.mem_read(t.bar0 + 0x500, 64)
    _expect(rd == pat, "DL.REPLAY", "openCologne-PCIE: BAR0 data wrong after the RC's replay")
    await _end(t, ("DL.REPLAY", "DL.REPLAY-ORDER"))


@cocotb.test(timeout_time=500, timeout_unit="us")
async def test_fault_bad_dllp_crc(dut):
    """A DLLP with a bad CRC, an UpdateFC, then an Ack: the receiver drops it
    and takes the next good one. A dropped Ack ends in a replay."""
    t = await _setup(dut)
    pat = _pat(0x70, 64)

    # RC -> EP, an UpdateFC. With the RC's credits it carries no news the EP
    # could show, so its AER log tells
    ev = t.bridge.corrupt_next_dllp("rc2ep", lambda d: d.type in FC_UPDATE_TYPES)
    await t.rc.mem_read(t.bar0 + 0x600, 4)
    await _wait_event(ev, 40, "DL.BAD-DLLP", "cocotbext-pcie sent no UpdateFC")
    await Timer(1, "us")
    await _expect_ce(t, CE_BAD_DLLP, "DL.BAD-DLLP", "openCologne-PCIE did not log a Bad DLLP (UpdateFC)")

    # RC -> EP, an Ack: the EP keeps its TLP and replays it on its timer
    # Armed once the link is quiet: a later Ack would cover the bad one
    await Timer(2, "us")
    n = _n(t.ep_chk, "DL.REPLAY")
    ev = t.bridge.corrupt_next_dllp("rc2ep", lambda d: d.type == DllpType.ACK)
    await t.rc.mem_read(t.bar0 + 0x600, 64)
    await _wait_event(ev, 10, "DL.BAD-DLLP", "cocotbext-pcie sent no Ack")
    await Timer(2 * (REPLAY_TIMER_NS + REPLAY_SLACK_NS), "ns")
    _expect(_n(t.ep_chk, "DL.REPLAY") > n, "DL.BAD-DLLP", "openCologne-PCIE took an Ack with a bad CRC: no replay")
    await _expect_ce(t, CE_BAD_DLLP, "DL.BAD-DLLP", "openCologne-PCIE did not log a Bad DLLP (Ack)")

    # EP -> RC, an UpdateFC-P that frees a credit: cocotbext-pcie keeps its
    # credit limit until the next good one
    fc = t.bridge.rp.downstream_port.fc_state[0]
    ev = t.bridge.corrupt_next_dllp("ep2rc", lambda d: d.type == DllpType.UPDATE_FC_P and d.hdr_fc != fc.ph.tx_credit_limit)
    await t.rc.mem_write(t.bar0 + 0x640, pat)
    await _wait_event(ev, 40, "DL.BAD-DLLP", "openCologne-PCIE sent no new UpdateFC-P")
    await Timer(1, "ns")
    bad = t.bridge.corrupted_dllp["ep2rc"]
    _expect(fc.ph.tx_credit_limit != bad.hdr_fc, "DL.BAD-DLLP", "cocotbext-pcie (bridge stub) took an UpdateFC with a bad CRC")
    for _ in range(50):
        if fc.ph.tx_credit_limit == bad.hdr_fc:
            break
        await Timer(1, "us")
    _expect(fc.ph.tx_credit_limit == bad.hdr_fc, "DL.BAD-DLLP", "cocotbext-pcie took no good UpdateFC-P in 50 us")

    # EP -> RC, an Ack: the RC keeps its TLP and replays it on its timer
    await Timer(2, "us")
    n = _n(t.rc_chk, "DL.REPLAY")
    ev = t.bridge.corrupt_next_dllp("ep2rc", lambda d: d.type == DllpType.ACK)
    await t.rc.mem_write(t.bar0 + 0x680, pat)
    await _wait_event(ev, 10, "DL.BAD-DLLP", "openCologne-PCIE sent no Ack")
    await Timer(t.bridge.rc_replay_timeout_ns + 2000, "ns")
    _expect(_n(t.rc_chk, "DL.REPLAY") > n, "DL.BAD-DLLP", "cocotbext-pcie (bridge stub) took an Ack with a bad CRC: no replay")
    rd = await t.rc.mem_read(t.bar0 + 0x640, 128)
    _expect(rd == pat + pat, "DL.REPLAY", "openCologne-PCIE: BAR0 data wrong after the RC's replay")
    await _end(t, ("DL.REPLAY",))
