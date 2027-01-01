# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""The line between the two PHYs, in cocotb (cocotb_pipe_link line_py).

Line has one LineDir each way: rc2ep (the RC PHY's TX to the endpoint's
PHY) and ep2rc. Each is a symbol FIFO per PCLK, x1 only, that can:
  - flip bits in a data symbol, put a symbol without an 8b/10b code in its
    place (the PHY reports a decode error, pipe_phy_core), or drop it
  - add or remove SKP symbols in SKP Ordered Sets, 1 to 5 SKP each, as the
    receiver's elastic buffer does against a partner on its own clock
    (4.2.7). A dropped symbol is made up at the next SKP Ordered Set, as
    such a buffer would.
Faults are aimed at a packet: the next TLP or DLLP, or one a match
function picks from its header (the line descrambles, 4.2.3), at a symbol
offset from its STP or SDP; or at Idle data between packets. Each fault
applied is logged in hits. The FIFO starts PRE symbols deep, so the line
adds a little latency.
"""

from collections import Counter, deque

from cocotbext.openpcie.core.dllp import Dllp
from cocotbext.openpcie.core.framing import K_COM, K_EDB, K_END, K_FTS, K_IDL, K_SDP, K_SKP, K_STP, Scrambler

NOSIG = 0x1FF       # {K, FFh}: electrical idle on the line
BAD_CODE = 0x100    # {K, 00h}: no 8b/10b code (pipe_phy_core's BAD_CODE_SYM)


def _u(sig):
    v = sig.value
    return v.to_unsigned() if hasattr(v, "to_unsigned") else int(v)


class Fault:
    """One fault. kind: "tlp", "dllp" or "idle"; op: "flip" (mask), "bad"
    or "drop"; off: the symbol from STP/SDP (0), or the Idle data symbols
    to let by; match(info): which packets, info has seq, fmt_type, tag
    (TLP, from symbol 6 on) or type (DLLP, symbol 1); count: packets hit."""

    def __init__(self, kind, op, off, mask=0x01, match=None, count=1, name="", fn=None):
        assert kind in ("tlp", "dllp", "idle") and op in ("flip", "bad", "drop", "forge")
        assert op != "forge" or (kind == "dllp" and fn is not None), "forge: a DLLP and its fn"
        assert match is None or op == "forge" or off >= (7 if kind == "tlp" else 2), "a match needs the header first"
        self.kind, self.op, self.off, self.mask, self.match, self.count = kind, op, off, mask, match, count
        self.fn = fn      # forge: the DLLP's 4 bytes in, 4 bytes out; its CRC made good again
        self.name = name or f"{op} {kind}"


class LineDir:
    """One direction of the line, x1."""

    def __init__(self, name, symbols, pre=None):
        self.name = name
        self.S = symbols
        self.pre = pre or max(2 * symbols, 8)
        self.q = deque([NOSIG] * self.pre)
        self.scr = Scrambler()
        self.faults = deque()
        self.hits = []              # (fault name, op, kind, seq or DLLP type)
        self.skp_target = 0         # SKP symbols to add (+) or remove (-), in all
        self.depth = 0              # symbols added minus removed so far
        self.skp_sizes = Counter()  # SKP symbols per SKP Ordered Set, as sent on
        self.bad_words = 0          # PCLK words out with a code error
        self.underflow = 0
        self.skip = set()           # planted bug: faults of these kinds left out, logged all the same
        self.skp_bad = False        # planted bug: an added SKP goes out without a code
        self.bad_as_flip = False    # planted bug: a code error goes out as a flipped bit
        self._os = None             # "com", "skp", "os" (another ordered set) or None
        self._os_left = 0
        self._skp_n = 0
        self._skp_rm = 0
        self._pkt = None
        self._idx = 0
        self._hdr = bytearray()
        self._cur = None
        self._idle = 0

    # ---- Faults ----------------------------------------------------------------

    def add(self, fault):
        self.faults.append(fault)

    def pending(self):
        return len(self.faults)

    def _arm(self, info):
        """The first fault waiting for this kind of packet that takes it."""
        for f in self.faults:
            if f.kind == self._pkt and (f.match is None or (info is not None and f.match(info))):
                return f
        return None

    def _apply(self, f, sym, what):
        self.hits.append((f.name, f.op, f.kind, what))
        f.count -= 1
        if f.count <= 0:
            self.faults.remove(f)
        if f.kind in self.skip:
            return [sym]
        if f.op == "flip":
            return [sym ^ (f.mask & 0xFF)]
        if f.op == "bad":
            return [sym ^ 0x01] if self.bad_as_flip else [BAD_CODE]
        self.depth -= 1
        return []

    # ---- One symbol ------------------------------------------------------------

    def _symbol(self, sym):
        """One symbol in; the symbols to send on."""
        if sym == NOSIG:
            self._end_os()
            self._pkt = None
            return [sym]
        k, v = (sym >> 8) & 1, sym & 0xFF
        d = self.scr.symbol(k, v)
        if k and v == K_COM:
            self._end_os()
            self._os = "com"
            self._pkt = None
            return [sym]
        if self._os == "com":
            if k and v == K_SKP:
                return self._skp(sym)
            # TS1/TS2 and EIEOS 16 symbols, EIOS and FTS 4: passed on
            self._os, self._os_left = "os", (2 if k and v in (K_IDL, K_FTS) else 14)
            return [sym]
        if self._os == "os":
            self._os_left -= 1
            if self._os_left <= 0:
                self._os = None
            return [sym]
        if self._os == "skp":
            if k and v == K_SKP:
                return self._skp(sym)
            self._end_os()
        if k and v in (K_STP, K_SDP):
            self._pkt = "tlp" if v == K_STP else "dllp"
            self._idx = 0
            self._hdr = bytearray()
            self._held = []
            self._cur = self._arm(None)
            return [sym]
        if self._pkt is not None:
            self._idx += 1
            if k and v in (K_END, K_EDB):
                self._pkt = None
                return [sym]
            self._hdr.append(d)
            if self._cur is None and (self._pkt, self._idx) in (("tlp", 6), ("dllp", 1)):
                self._cur = self._arm(self._info())
            if self._cur is not None and self._cur.op == "forge":
                # Held back, then sent on changed: 4 bytes and a good CRC
                self._held.append((sym, d))
                if len(self._held) < 6:
                    return []
                f, self._cur = self._cur, None
                return self._forge(f)
            if self._cur is not None and self._idx == self._cur.off:
                f, self._cur = self._cur, None
                return self._apply(f, sym, self._what())
            return [sym]
        # Idle data
        if not k:
            f = next((f for f in self.faults if f.kind == "idle"), None)
            if f is not None:
                self._idle += 1
                if self._idle > f.off:
                    self._idle = 0
                    return self._apply(f, sym, None)
        return [sym]

    def _forge(self, f):
        """The held DLLP, its 4 bytes through f.fn, a new CRC, scrambled again."""
        raw = bytes(d for _, d in self._held[:4])
        new = Dllp.unpack(f.fn(raw)).pack_crc()
        self.hits.append((f.name, f.op, f.kind, raw.hex() + " -> " + new[:4].hex()))
        f.count -= 1
        if f.count <= 0:
            self.faults.remove(f)
        if "dllp" in self.skip:
            return [s for s, _ in self._held]
        return [(s & 0xFF ^ d ^ n) for (s, d), n in zip(self._held, new)]

    def _info(self):
        h = self._hdr
        if self._pkt == "dllp":
            return {"type": h[0]}
        seq = ((h[0] << 8) | h[1]) & 0xFFF
        info = {"seq": seq, "fmt_type": h[2]}
        return info

    def _what(self):
        h = self._hdr
        if self._pkt == "dllp":
            return h[0] if h else None
        return ((h[0] << 8) | h[1]) & 0xFFF if len(h) >= 2 else None

    def _skp(self, sym):
        """A SKP symbol of a SKP Ordered Set: the first one may bring more,
        the later ones may go (the elastic buffer, 4.2.7)."""
        if self._os != "skp":
            self._os = "skp"
            self._skp_n = 1
            diff = self.skp_target - self.depth
            if diff > 0:
                n = min(diff, 2)
                self.depth += n
                self._skp_n += n
                extra = BAD_CODE if self.skp_bad else sym
                return [sym] + [extra] * n
            self._skp_rm = min(-diff, 2)
            return [sym]
        if self._skp_rm > 0:
            self._skp_rm -= 1
            self.depth -= 1
            return []
        self._skp_n += 1
        return [sym]

    def _end_os(self):
        if self._os == "skp":
            self.skp_sizes[self._skp_n] += 1
        self._os = None

    # ---- One PCLK ----------------------------------------------------------------

    def step(self, word):
        """word: the PHY's TX, S symbols of 9 bits, lane 0 first. Returns the
        word to the other PHY."""
        S = self.S
        for b in range(S):
            self.q.extend(self._symbol((word >> (9 * b)) & 0x1FF))
        if len(self.q) < S:
            self.underflow += 1
            self.q.extend([NOSIG] * (S - len(self.q)))
        out = 0
        bad = False
        for b in range(S):
            s = self.q.popleft()
            bad |= s == BAD_CODE
            out |= s << (9 * b)
        self.bad_words += bad
        return out


class Line:
    """The line of cocotb_pipe_link, both ways, driven once per PCLK."""

    def __init__(self, dut, symbols):
        self.dut = dut
        self.rc2ep = LineDir("RC -> EP", symbols)
        self.ep2rc = LineDir("EP -> RC", symbols)
        dut.py_to_up.value = 0
        dut.py_to_dn.value = 0
        dut.line_py.value = 1

    def step(self):
        d = self.dut
        d.py_to_up.value = self.rc2ep.step(_u(d.line_dn_tx))
        d.py_to_dn.value = self.ep2rc.step(_u(d.line_up_tx))
