# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""Wire framing for 2.5 and 5 GT/s links: STP/SDP/END symbols, LCRC, DLLP CRC.

A frame is (bytes, k_mask): bit i of k_mask marks byte i as a K symbol.
"""

import struct
import zlib

from .dllp import crc16

# K symbols
K_SDP = 0x5C
K_STP = 0xFB
K_END = 0xFD
K_EDB = 0xFE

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
