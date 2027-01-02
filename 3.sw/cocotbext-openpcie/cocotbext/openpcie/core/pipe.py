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
L0, held otherwise; LinkUp 0 resets the link layer (DL_Down).
attach_root_port() ties a Root Port's Link Control and Bridge Control to
its LTSSM: Retrain Link, Link Disable, Secondary Bus Reset.
"""

import cocotb
from cocotb.triggers import FallingEdge
from cocotb.utils import get_sim_time

from .dllp import Dllp
from .framing import K_SDP, K_STP, dllp_frame, tlp_frame, tlp_unframe


def sig_uint(sig):
    """A signal's value as an unsigned int, in cocotb 1.x and 2.x."""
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
        valid = sig_uint(self.rx_valid)
        eidle = sig_uint(self.rx_elec_idle)
        data = sig_uint(self.rx_data)
        datak = sig_uint(self.rx_datak)
        words = []
        for lane in range(L):
            if not (valid >> lane) & 1:
                words.append(None)
                continue
            words.append([((datak >> (S * lane + b)) & 1, (data >> (8 * (S * lane + b))) & 0xFF) for b in range(S)])
        idle = [bool((eidle >> lane) & 1) for lane in range(L)]
        return words, idle, sig_uint(self.phy_status), sig_uint(self.rx_status)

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

    # Frames of the wrong length are framing errors in the Ltssm, not here
    def on_rx_frame(frame, k_mask):
        if frame[0] == K_STP:
            cocotb.start_soon(port.ext_recv_tlp_bytes(*tlp_unframe(frame[1:-1])))
        elif frame[0] == K_SDP:
            port.ext_recv_dllp_bytes(frame[1:7])

    # LinkUp 0: DL_Down. Frames not yet sent are dropped, the link layer
    # starts again (3.2.1). A callback set before is still called
    prev = ltssm.on_link_up

    def on_link_up(lt, up):
        if prev is not None:
            prev(lt, up)
        if not up:
            while lt.frames:
                lt.frames.popleft()[2].set()
            port.link_reset()

    # REPLAY_TIMER held while the link trains; REPLAY_NUM's rollover
    # retrains it (3.5.2.1)
    prev_state = ltssm.on_state

    def on_state(lt, state):
        if prev_state is not None:
            prev_state(lt, state)
        port.hold_replay_timer(not state.startswith("L0"))

    ltssm.on_state = on_state
    port.on_retrain = ltssm.retrain
    port.hold_replay_timer(ltssm.state != "L0")
    port.handle_tx = handle_tx
    # A packet lost to a receive or framing error: a TLP is Nak'd (3.5.3.1)
    def on_rx_error(kind):
        if kind == "tlp":
            port.rx_error_tlp_count += 1
            port._schedule_nak()
        else:
            port.rx_error_dllp_count += 1

    ltssm.on_rx_frame = on_rx_frame
    ltssm.on_rx_error = on_rx_error
    ltssm.on_link_up = on_link_up


def attach_root_port(ltssm, bridge):
    """Tie a Root Port's registers to its Downstream Port's LTSSM.

    Link Control (7.8.7): Retrain Link starts Recovery; Link Disable holds
    the link in Disabled. Bridge Control (7.5.3.6): Secondary Bus Reset
    holds it in Hot Reset. Link Status (7.8.8): Link Training and Data Link
    Layer Link Active follow the LTSSM and its port.
    """
    cap = bridge.pcie_cap
    write = bridge.write_config_register
    read = bridge.read_config_register
    port = bridge.downstream_port

    async def write_hook(reg, data, mask):
        await write(reg, data, mask)
        ltssm.disable_req = bool(cap.link_disable)
        ltssm.hot_reset_req = bool(bridge.secondary_bus_reset)

    async def read_hook(reg):
        st = ltssm.state
        cap.link_training = st.startswith(("Configuration", "Recovery"))
        cap.data_link_layer_link_active = ltssm.link_up and port.fc_initialized
        cap.data_link_layer_link_active_reporting_capable = True
        if ltssm.link_up:
            cap.current_link_speed = ltssm.gen
            cap.negotiated_link_width = ltssm.width
        return await read(reg)

    async def retrain():
        ltssm.retrain()

    bridge.write_config_register = write_hook
    bridge.read_config_register = read_hook
    cap.initiate_retrain_link = retrain
