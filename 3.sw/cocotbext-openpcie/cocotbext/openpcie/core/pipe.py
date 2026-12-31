# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""An Ltssm on a PIPE, as its MAC (PIPE 3.0, Base 2.1 4.2.6).

PipeMac drives the MAC side of a PIPE: Reset, PowerDown, Rate, TxDetectRx,
TxElecIdle, TxData/TxDataK, and RxPolarity where the PHY has it. It reads
PhyStatus, RxStatus, RxValid, RxElecIdle, RxData/RxDataK. Signals are found
by prefix + name on a handle, e.g. dut.dn_tx_data; see pipe_phy_core.sv for
the names.

attach_port() runs a Port's link layer over it: TLPs and DLLPs framed in
L0, held otherwise.
"""

import cocotb
from cocotb.triggers import FallingEdge
from cocotb.utils import get_sim_time

from .dllp import Dllp
from .framing import K_SDP, K_STP, dllp_frame, tlp_frame, tlp_unframe


def _u(sig):
    v = sig.value
    return v.to_unsigned() if hasattr(v, "to_unsigned") else int(v)


class PipeMac:
    """One PIPE MAC: an Ltssm, its PIPE signals under prefix on handle."""

    def __init__(self, ltssm, handle, prefix=""):
        self.ltssm = ltssm
        self.lanes = ltssm.lanes
        self.symbols = ltssm.symbols
        sig = lambda n: getattr(handle, prefix + n)  # noqa: E731
        self.mac_reset = sig("mac_reset")
        self.powerdown = sig("powerdown")
        self.rate = sig("rate")
        self.tx_detect_rx = sig("tx_detect_rx")
        self.tx_elec_idle = sig("tx_elec_idle")
        self.tx_data = sig("tx_data")
        self.tx_datak = sig("tx_datak")
        self.phy_status = sig("phy_status")
        self.rx_status = sig("rx_status")
        self.rx_valid = sig("rx_valid")
        self.rx_elec_idle = sig("rx_elec_idle")
        self.rx_data = sig("rx_data")
        self.rx_datak = sig("rx_datak")
        try:
            self.rx_polarity = sig("rx_polarity")
        except AttributeError:
            self.rx_polarity = None
        self.drive()

    def sample(self):
        """The PHY's side, now: (rx words, rx_elec_idle per lane, PhyStatus, RxStatus)."""
        S, L = self.symbols, self.lanes
        valid = _u(self.rx_valid)
        eidle = _u(self.rx_elec_idle)
        data = _u(self.rx_data)
        datak = _u(self.rx_datak)
        words = []
        for lane in range(L):
            if not (valid >> lane) & 1:
                words.append(None)
                continue
            words.append([((datak >> (S * lane + b)) & 1, (data >> (8 * (S * lane + b))) & 0xFF) for b in range(S)])
        idle = [bool((eidle >> lane) & 1) for lane in range(L)]
        return words, idle, _u(self.phy_status), _u(self.rx_status)

    def drive(self, tx_words=None):
        S, L = self.symbols, self.lanes
        lt = self.ltssm
        data = datak = 0
        eidle = 0
        for lane in range(L):
            w = tx_words[lane] if tx_words else None
            if w is None:
                eidle |= 1 << lane
                continue
            for b, (k, v) in enumerate(w):
                s = S * lane + b
                data |= v << (8 * s)
                datak |= k << s
        self.tx_data.value = data
        self.tx_datak.value = datak
        self.tx_elec_idle.value = eidle
        self.mac_reset.value = lt.mac_reset
        self.powerdown.value = lt.powerdown
        self.rate.value = lt.rate
        self.tx_detect_rx.value = lt.tx_detect_rx
        if self.rx_polarity is not None:
            self.rx_polarity.value = sum(1 << lane for lane in range(L) if lt.rx_polarity[lane])

    def step(self, now=None, rx=None):
        """One PCLK: sample (or take rx from sample()), run the Ltssm, drive."""
        if now is None:
            now = get_sim_time("ns")
        words, idle, status, rx_status = rx if rx is not None else self.sample()
        self.drive(self.ltssm.step(now, words, idle, status, rx_status))

    async def run(self, pclk):
        """Alone on a PIPE: one step per PCLK, at its falling edge."""
        while True:
            await FallingEdge(pclk)
            self.step()


def attach_port(ltssm, port):
    """Run port's link layer over ltssm: its TLPs and DLLPs go out in L0."""

    async def handle_tx(pkt):
        if isinstance(pkt, Dllp):
            frame, k_mask = dllp_frame(pkt.pack_crc())
        else:
            frame, k_mask = tlp_frame(pkt.seq, pkt.pack())
        await ltssm.send_frame(frame, k_mask).wait()

    def on_rx_frame(frame, k_mask):
        if frame[0] == K_STP:
            cocotb.start_soon(port.ext_recv_tlp_bytes(*tlp_unframe(frame[1:-1])))
        elif frame[0] == K_SDP and len(frame) == 8:
            port.ext_recv_dllp_bytes(frame[1:7])

    port.handle_tx = handle_tx
    ltssm.on_rx_frame = on_rx_frame
