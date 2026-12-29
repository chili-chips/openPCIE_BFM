# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""Wire framing for 2.5 and 5 GT/s links.

Packets: STP/SDP/END symbols, LCRC, DLLP CRC. A frame is (bytes, k_mask):
bit i of k_mask marks byte i as a K symbol.

Ordered sets (PCIe 2.1, 4.2.4): TS1, TS2, EIOS, EIEOS, SKP, as lists of
(k, byte) symbols. The scrambler of 4.2.3 and Appendix C.
"""

import struct
import zlib
from typing import NamedTuple, Optional

from .dllp import crc16

# K symbols
K_COM = 0xBC  # K28.5
K_SKP = 0x1C  # K28.0
K_FTS = 0x3C  # K28.1
K_IDL = 0x7C  # K28.3
K_EIE = 0xFC  # K28.7
K_PAD = 0xF7  # K23.7
K_SDP = 0x5C
K_STP = 0xFB
K_END = 0xFD
K_EDB = 0xFE

# TS identifiers, symbols 6 to 15
TS1_ID = 0x4A  # D10.2
TS2_ID = 0x45  # D5.2

# Data Rate Identifier, TS symbol 4 (4.2.4.1)
RATE_2G5 = 0x02
RATE_5G0 = 0x04
RATE_SPEED_CHANGE = 0x80

# Training Control, TS symbol 5
TC_HOT_RESET = 0x01
TC_DISABLE_LINK = 0x02
TC_LOOPBACK = 0x04
TC_NO_SCRAMBLE = 0x08


class Ts(NamedTuple):
    """A TS1 or TS2. link and lane are None for PAD."""
    ts2: bool
    link: Optional[int]
    lane: Optional[int]
    n_fts: int
    rate_id: int
    ctrl: int

    @property
    def speed_change(self):
        return bool(self.rate_id & RATE_SPEED_CHANGE)

    @property
    def gens(self):
        """The rates it advertises: 1 for 2.5 GT/s, 2 for 5.0 GT/s."""
        return {g for g, bit in ((1, RATE_2G5), (2, RATE_5G0)) if self.rate_id & bit}


def rate_id(gens, speed_change=False):
    """Data Rate Identifier for the rates in gens (1, 2)."""
    r = (RATE_2G5 if 1 in gens else 0) | (RATE_5G0 if 2 in gens else 0)
    return r | (RATE_SPEED_CHANGE if speed_change else 0)


def _field(v):
    return (1, K_PAD) if v is None else (0, v & 0xFF)


def ts_os(ts):
    """The 16 symbols of a TS1 or TS2."""
    ident = TS2_ID if ts.ts2 else TS1_ID
    return [(1, K_COM), _field(ts.link), _field(ts.lane), (0, ts.n_fts), (0, ts.rate_id), (0, ts.ctrl)] + [(0, ident)] * 10


def ts_parse(syms):
    """A Ts from 16 symbols, or None if they are no TS1/TS2."""
    if len(syms) != 16 or syms[0] != (1, K_COM):
        return None
    ids = syms[6:]
    if all(s == (0, TS1_ID) for s in ids):
        ts2 = False
    elif all(s == (0, TS2_ID) for s in ids):
        ts2 = True
    else:
        return None
    fields = []
    for k, v in syms[1:3]:
        if k and v != K_PAD:
            return None
        fields.append(None if k else v)
    if any(k for k, _ in syms[3:6]):
        return None
    return Ts(ts2, fields[0], fields[1], syms[3][1], syms[4][1], syms[5][1])


EIOS = [(1, K_COM)] + [(1, K_IDL)] * 3
EIEOS = [(1, K_COM)] + [(1, K_EIE)] * 14 + [(0, TS1_ID)]


def skp_os(n=3):
    """COM and n SKP symbols (1 to 5 on receive, 3 on transmit, 4.2.7)."""
    return [(1, K_COM)] + [(1, K_SKP)] * n


class Scrambler:
    """The LFSR of 4.2.3, G(X) = X^16 + X^5 + X^4 + X^3 + 1, as Appendix C.

    COM resets it to FFFFh. SKP does not advance it. Every other symbol
    does, 8 bits; only data symbols are scrambled. The same object
    descrambles.
    """

    def __init__(self):
        self.lfsr = 0xFFFF

    def reset(self):
        self.lfsr = 0xFFFF

    def _key(self):
        lfsr = self.lfsr
        key = 0
        for i in range(8):
            msb = lfsr >> 15
            key |= msb << i
            lfsr = (lfsr << 1) & 0xFFFF
            if msb:
                lfsr ^= 0x0039
        self.lfsr = lfsr
        return key

    def symbol(self, k, byte, scramble=True):
        """One symbol through the LFSR. scramble=False: advance only (TS symbols)."""
        if k and byte == K_COM:
            self.reset()
            return byte
        if k and byte == K_SKP:
            return byte
        key = self._key()
        return byte if (k or not scramble) else byte ^ key

# crc16() over a good DLLP and its CRC leaves this
DLLP_CRC_RESIDUE = 0x556F


def lcrc(seq, tlp_bytes):
    """The LCRC over the sequence number and the TLP (PCIe 2.1, 3.5.2.1)."""
    return zlib.crc32(struct.pack(">H", seq & 0xFFF) + tlp_bytes) & 0xFFFFFFFF


def dllp_crc_ok(raw):
    """True for a 6-byte DLLP whose CRC checks."""
    return len(raw) == 6 and crc16(raw) == DLLP_CRC_RESIDUE


def tlp_frame(seq, tlp_bytes, bad_lcrc=False):
    """STP, sequence number, TLP, LCRC, END. bad_lcrc flips LCRC bit 0."""
    crc = lcrc(seq, tlp_bytes) ^ (1 if bad_lcrc else 0)
    frame = bytes([K_STP]) + struct.pack(">H", seq & 0xFFF) + tlp_bytes + struct.pack("<I", crc) + bytes([K_END])
    return frame, 1 | (1 << (len(frame) - 1))


def dllp_frame(raw):
    """SDP, the DLLP with its CRC (6 bytes), END."""
    frame = bytes([K_SDP]) + raw + bytes([K_END])
    return frame, 1 | (1 << (len(frame) - 1))


def tlp_unframe(buf):
    """The bytes between STP and END: (seq, tlp_bytes, LCRC on the wire)."""
    seq = struct.unpack(">H", buf[:2])[0] & 0xFFF
    return seq, buf[2:-4], struct.unpack("<I", buf[-4:])[0]
