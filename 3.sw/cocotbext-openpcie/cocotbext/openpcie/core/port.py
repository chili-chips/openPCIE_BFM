# SPDX-FileCopyrightText: 2020-2025 Alex Forencich
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: MIT
#
# cocotbext-openpcie changes: TLP replay on a Nak and on REPLAY_TIMER,
# LCRC and DLLP CRC checks on wire bytes (ext_recv_tlp_bytes,
# ext_recv_dllp_bytes), credit counters as wide as the DLLP fields,
# DL_Down, PM and unknown DLLPs. See README.md.

"""

Copyright (c) 2020-2025 Alex Forencich

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.

"""

from collections import deque
from functools import partial
import logging

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import Event, First, Timer, NullTrigger
from cocotb.utils import get_sim_time, get_sim_steps

from .dllp import Dllp, DllpType, FcType
from .framing import dllp_crc_ok, lcrc
from .tlp import Tlp

PM_DLLP_TYPES = {DllpType.PM_ENTER_L1, DllpType.PM_ENTER_L23, DllpType.PM_ACT_ST_REQ_L1, DllpType.PM_REQ_ACK}

PCIE_GEN_RATE = {
    1: 2.5e9*8/10,
    2: 5e9*8/10,
    3: 8e9*128/130,
    4: 16e9*128/130,
    5: 32e9*128/130,
}

PCIE_GEN_SYMB_TIME = {
    1: 8/PCIE_GEN_RATE[1],
    2: 8/PCIE_GEN_RATE[2],
    3: 8/PCIE_GEN_RATE[3],
    4: 8/PCIE_GEN_RATE[4],
    5: 8/PCIE_GEN_RATE[5],
}


def get_update_factor(max_payload_size, link_width):
    if max_payload_size <= 256:
        if link_width <= 4:
            return 1.4
        elif link_width == 8:
            return 2.5
        else:
            return 3.0
    else:
        if link_width <= 8:
            return 1.0
        else:
            return 2.0


def get_max_update_latency(max_payload_size, link_width, link_speed):
    uf = get_update_factor(max_payload_size, link_width)
    if link_speed == 1:
        delay = 19
    elif link_speed == 2:
        delay = 70
    else:
        delay = 115
    return (((max_payload_size+28)*uf) / link_width) + delay



class FcStateData:
    # Counters as wide as the DLLP fields, modulo 2^n (2.6.1): 12 bits of
    # data credits, 8 of headers. No scaled flow control
    def __init__(self, init=0, *args, **kwargs):
        self.__dict__.setdefault('_base_field_size', 12)

        self.tx_field_size = self._base_field_size
        self.tx_field_range = 2**self.tx_field_size
        self.tx_field_mask = self.tx_field_range-1

        self.rx_field_size = self._base_field_size
        self.rx_field_range = 2**self.rx_field_size
        self.rx_field_mask = self.rx_field_range-1

        init = max(init, 0)

        # Initial allocation of credits from receiver
        self.tx_initial_allocation = 0
        # Count of total number of FC units consumed at transmitter
        self.tx_credits_consumed = 0
        # Most recent number of FC units advertised by receiver
        self.tx_credit_limit = 0
        # Initial allocation of credits at receiver
        self.rx_initial_allocation = init
        # Total number of units granted to transmitter
        self.rx_credits_allocated = init
        # Total number of FC units consumed at receiver
        self.rx_credits_received = 0
        # The credit limit in the last InitFC or UpdateFC sent
        self.rx_credits_advertised = init

        if init >= 2**(self._base_field_size-1):
            raise ValueError("Initial credit allocation out of range")

        super().__init__(*args, **kwargs)

    def reset(self):
        self.tx_initial_allocation = 0
        self.tx_credits_consumed = 0
        self.tx_credit_limit = 0
        self.rx_credits_allocated = self.rx_initial_allocation
        self.rx_credits_received = 0
        self.rx_credits_advertised = self.rx_initial_allocation

    def rx_advertised_left(self, n):
        """n units fit in what was advertised (modulo the field, 2.6.1.2)."""
        if self.rx_is_infinite():
            return True
        left = (self.rx_credits_advertised - self.rx_credits_received) & self.rx_field_mask
        return left < self.rx_field_range // 2 and left >= n

    @property
    def tx_credits_available(self):
        if self.tx_is_infinite():
            return self.tx_field_mask
        else:
            return (self.tx_credit_limit - self.tx_credits_consumed) & self.tx_field_mask

    @property
    def rx_credits_available(self):
        if self.rx_is_infinite():
            return self.rx_field_mask
        else:
            return (self.rx_credits_allocated - self.rx_credits_received) & self.rx_field_mask

    def tx_is_infinite(self):
        return self.tx_initial_allocation == 0

    def rx_is_infinite(self):
        return self.rx_initial_allocation == 0

    def tx_consume_fc(self, fc):
        if not self.tx_is_infinite():
            self.tx_credits_consumed = (self.tx_credits_consumed + fc) & self.tx_field_mask
            # assert self.tx_credits_available < self.tx_field_range // 2

    def rx_consume_fc(self, fc):
        if not self.rx_is_infinite():
            self.rx_credits_received = (self.rx_credits_received + fc) & self.rx_field_mask
            # assert self.rx_credits_available < self.rx_field_range // 2

    def rx_release_fc(self, fc):
        if not self.rx_is_infinite():
            self.rx_credits_allocated = (self.rx_credits_allocated + fc) & self.rx_field_mask


class FcStateHeader(FcStateData):
    def __init__(self, *args, **kwargs):
        self._base_field_size = 8
        super().__init__(*args, **kwargs)


class FcChannelState:
    def __init__(self, init=[0]*6, start_fc_update_timer=None):
        self.ph = FcStateHeader(init[0])
        self.pd = FcStateData(init[1])
        self.nph = FcStateHeader(init[2])
        self.npd = FcStateData(init[3])
        self.cplh = FcStateHeader(init[4])
        self.cpld = FcStateData(init[5])

        self.active = False
        self.fi1 = False
        self.fi1p = False
        self.fi1np = False
        self.fi1cpl = False
        self.fi2 = False
        self.initialized = Event()

        self.fc_p_update = Event()
        self.fc_np_update = Event()
        self.fc_cpl_update = Event()

        self.start_fc_update_timer = start_fc_update_timer

        self.next_fc_p_tx = 0
        self.next_fc_np_tx = 0
        self.next_fc_cpl_tx = 0

        self.rx_release_fc_dict = {}

    def reset(self):
        self.ph.reset()
        self.pd.reset()
        self.nph.reset()
        self.npd.reset()
        self.cplh.reset()
        self.cpld.reset()

        self.active = False
        self.fi1 = False
        self.fi1p = False
        self.fi1np = False
        self.fi1cpl = False
        self.fi2 = False
        self.initialized.clear()

        self.next_fc_p_tx = 0
        self.next_fc_np_tx = 0
        self.next_fc_cpl_tx = 0

        self.rx_release_fc_dict = {}

    def tx_has_credit(self, credit_type, dc=0):
        if credit_type == FcType.P:
            return self.ph.tx_credits_available > 0 and self.pd.tx_credits_available >= dc
        elif credit_type == FcType.NP:
            return self.nph.tx_credits_available > 0 and self.npd.tx_credits_available >= dc
        elif credit_type == FcType.CPL:
            return self.cplh.tx_credits_available > 0 and self.cpld.tx_credits_available >= dc

    def tx_tlp_has_credit(self, tlp):
        return self.tx_has_credit(tlp.get_fc_type(), tlp.get_data_credits())

    def tx_consume_fc(self, credit_type, dc=0):
        if credit_type == FcType.P:
            self.ph.tx_consume_fc(1)
            self.pd.tx_consume_fc(dc)
        elif credit_type == FcType.NP:
            self.nph.tx_consume_fc(1)
            self.npd.tx_consume_fc(dc)
        elif credit_type == FcType.CPL:
            self.cplh.tx_consume_fc(1)
            self.cpld.tx_consume_fc(dc)

    def tx_consume_tlp_fc(self, tlp):
        self.tx_consume_fc(tlp.get_fc_type(), tlp.get_data_credits())

    async def tx_tlp_fc_gate(self, tlp):
        credit_type = tlp.get_fc_type()
        dc = tlp.get_data_credits()
        await self.initialized.wait()
        while not self.tx_has_credit(credit_type, dc):
            if credit_type == FcType.P:
                self.fc_p_update.clear()
                await self.fc_p_update.wait()
            elif credit_type == FcType.NP:
                self.fc_np_update.clear()
                await self.fc_np_update.wait()
            elif credit_type == FcType.CPL:
                self.fc_cpl_update.clear()
                await self.fc_cpl_update.wait()
        self.tx_consume_fc(credit_type, dc)

    def rx_has_credit(self, credit_type, dc=0):
        """The credits advertised cover a TLP of this type and dc data credits."""
        h, d = {FcType.P: (self.ph, self.pd), FcType.NP: (self.nph, self.npd),
                FcType.CPL: (self.cplh, self.cpld)}[credit_type]
        return h.rx_advertised_left(1) and d.rx_advertised_left(dc)

    def rx_tlp_has_credit(self, tlp):
        return self.rx_has_credit(tlp.get_fc_type(), tlp.get_data_credits())

    def rx_consume_fc(self, credit_type, dc=0):
        if credit_type == FcType.P:
            self.ph.rx_consume_fc(1)
            self.pd.rx_consume_fc(dc)
        elif credit_type == FcType.NP:
            self.nph.rx_consume_fc(1)
            self.npd.rx_consume_fc(dc)
        elif credit_type == FcType.CPL:
            self.cplh.rx_consume_fc(1)
            self.cpld.rx_consume_fc(dc)

    def rx_consume_tlp_fc(self, tlp):
        self.rx_consume_fc(tlp.get_fc_type(), tlp.get_data_credits())

    def rx_release_fc(self, credit_type, dc=0):
        if credit_type == FcType.P:
            self.next_fc_p_tx = 0
            self.ph.rx_release_fc(1)
            self.pd.rx_release_fc(dc)
        elif credit_type == FcType.NP:
            self.next_fc_np_tx = 0
            self.nph.rx_release_fc(1)
            self.npd.rx_release_fc(dc)
        elif credit_type == FcType.CPL:
            self.next_fc_cpl_tx = 0
            self.cplh.rx_release_fc(1)
            self.cpld.rx_release_fc(dc)
        self.start_fc_update_timer()

    def rx_release_tlp_fc(self, tlp):
        self.rx_release_fc(tlp.get_fc_type(), tlp.get_data_credits())

    def rx_release_fc_token(self, token):
        if token in self.rx_release_fc_dict:
            credit_type, dc = self.rx_release_fc_dict.pop(token)
            self.rx_release_fc(credit_type, dc)

    def rx_set_tlp_release_fc_cb(self, tlp):
        credit_type = tlp.get_fc_type()
        dc = tlp.get_data_credits()
        token = object()
        self.rx_release_fc_dict[token] = (credit_type, dc)
        tlp.release_fc_cb = partial(self.rx_release_fc_token, token)

    def rx_process_tlp_fc(self, tlp):
        self.rx_consume_tlp_fc(tlp)
        self.rx_set_tlp_release_fc_cb(tlp)

    def handle_fc_dllp(self, dllp):
        # Handle flow control DLLPs for this VC
        if not self.active:
            return

        if not self.fi1:
            # FC_INIT1
            if dllp.type in {DllpType.INIT_FC1_P, DllpType.INIT_FC1_NP, DllpType.INIT_FC1_CPL,
                    DllpType.INIT_FC2_P, DllpType.INIT_FC2_NP, DllpType.INIT_FC2_CPL}:
                # capture initial credit limit values from InitFC1 and InitFC2 DLLPs
                if dllp.type in {DllpType.INIT_FC1_P, DllpType.INIT_FC2_P}:
                    self.ph.tx_initial_allocation = dllp.hdr_fc
                    self.ph.tx_credit_limit = dllp.hdr_fc
                    self.pd.tx_initial_allocation = dllp.data_fc
                    self.pd.tx_credit_limit = dllp.data_fc
                    self.fi1p = True
                elif dllp.type in {DllpType.INIT_FC1_NP, DllpType.INIT_FC2_NP}:
                    self.nph.tx_initial_allocation = dllp.hdr_fc
                    self.nph.tx_credit_limit = dllp.hdr_fc
                    self.npd.tx_initial_allocation = dllp.data_fc
                    self.npd.tx_credit_limit = dllp.data_fc
                    self.fi1np = True
                elif dllp.type in {DllpType.INIT_FC1_CPL, DllpType.INIT_FC2_CPL}:
                    self.cplh.tx_initial_allocation = dllp.hdr_fc
                    self.cplh.tx_credit_limit = dllp.hdr_fc
                    self.cpld.tx_initial_allocation = dllp.data_fc
                    self.cpld.tx_credit_limit = dllp.data_fc
                    self.fi1cpl = True
                # exit FC_INIT1 once all credit types have been initialized
                self.fi1 = self.fi1p and self.fi1np and self.fi1cpl
        elif not self.fi2:
            # FC_INIT2
            if dllp.type in {DllpType.INIT_FC2_P, DllpType.INIT_FC2_NP, DllpType.INIT_FC2_CPL,
                    DllpType.UPDATE_FC_P, DllpType.UPDATE_FC_NP, DllpType.UPDATE_FC_CPL}:
                # exit FC_INIT2 on receipt of any InitFC2 or UpdateFC DLLP; ignore values
                self.fi2 = True
                self.initialized.set()
        else:
            # normal operation
            # capture new credit limits from UpdateFC DLLPs
            if dllp.type == DllpType.UPDATE_FC_P:
                if self.ph.tx_is_infinite():
                    assert dllp.hdr_fc == 0
                if self.pd.tx_is_infinite():
                    assert dllp.data_fc == 0
                self.ph.tx_credit_limit = dllp.hdr_fc
                self.pd.tx_credit_limit = dllp.data_fc
                self.fc_p_update.set()
            elif dllp.type == DllpType.UPDATE_FC_NP:
                if self.nph.tx_is_infinite():
                    assert dllp.hdr_fc == 0
                if self.npd.tx_is_infinite():
                    assert dllp.data_fc == 0
                self.nph.tx_credit_limit = dllp.hdr_fc
                self.npd.tx_credit_limit = dllp.data_fc
                self.fc_np_update.set()
            elif dllp.type == DllpType.UPDATE_FC_CPL:
                if self.cplh.tx_is_infinite():
                    assert dllp.hdr_fc == 0
                if self.cpld.tx_is_infinite():
                    assert dllp.data_fc == 0
                self.cplh.tx_credit_limit = dllp.hdr_fc
                self.cpld.tx_credit_limit = dllp.data_fc
                self.fc_cpl_update.set()


class Port:
    """Base port"""
    def __init__(self, fc_init=[[0]*6]*8, *args, **kwargs):
        self.log = logging.getLogger(f"cocotb.openpcie.{type(self).__name__}.{id(self)}")
        self.log.name = f"cocotb.openpcie.{type(self).__name__}"

        self.parent = None
        self.rx_handler = None

        self.max_link_speed = None
        self.max_link_width = None

        self.tx_queue = Queue(1)
        self.tx_queue_sync = Event()
        # Counts DL_Downs (link_reset())
        self.link_epoch = 0

        self.rx_queue = Queue()

        self.cur_link_speed = None
        self.cur_link_width = None

        self.time_scale = get_sim_steps(1, 'sec')

        # ACK/NAK protocol
        # TX
        self.next_transmit_seq = 0x000
        self.ackd_seq = 0xfff
        self.retry_buffer = deque()

        # Replay (PCIe 2.1, 3.5.2.1). The timer is off at 0 steps: links
        # between SimPorts lose nothing. set_replay_timer() turns it on.
        self.replay_timer_steps = 0
        self._replay_timer_cr = None
        self._replay = deque()
        self.tx_is_replay = False
        # Called with "nak" or "timeout" as a replay starts
        self.on_replay = None
        # Replays since the last Ack that freed TLPs; REPLAY_NUM is it mod 4
        self.replay_count = 0
        # REPLAY_NUM rollovers; on_retrain() asks the LTSSM for Recovery
        self.replay_rollover_count = 0
        self.on_retrain = None
        # REPLAY_TIMER held while the link trains: the steps left
        self._replay_held = False
        self._replay_left = 0
        self._replay_deadline = 0

        # Wire errors seen, as AER would log them
        self.bad_tlp_count = 0
        self.rx_error_tlp_count = 0     # TLPs lost to a PHY receive error
        self.rx_error_dllp_count = 0    # ... DLLPs
        self.bad_dllp_count = 0
        # DLLPs taken but not acted on: power management, others
        self.pm_dllp_count = 0
        self.ignored_dllp_count = 0
        # Naks sent and received; TLPs received past the credits advertised
        # (a Flow Control Protocol Error, 2.6.1.2)
        self.nak_sent_count = 0
        self.nak_rcvd_count = 0
        self.fc_overflow_count = 0
        # True: no UpdateFC goes out; the partner waits for credits
        self.fc_hold = False

        # RX
        self.next_recv_seq = 0x000
        self.nak_scheduled = False
        self.ack_nak_latency_timer_steps = 0

        self.max_payload_size = 128
        self.max_latency_timer_steps = 0

        self.send_ack = Event()

        self._ack_latency_timer_cr = None

        # Flow control
        self.send_fc = Event()

        self.fc_state = [FcChannelState(fc_init[k], self.start_fc_update_timer) for k in range(8)]

        self.fc_initialized = False
        self.fc_init_vc = 0
        self.fc_init_type = FcType.P
        self.fc_init2 = False     # the set going out is InitFC2

        self.fc_idle_timer_steps = get_sim_steps(10, 'us')
        self.fc_update_steps = get_sim_steps(30, 'us')

        self._fc_update_timer_cr = None

        super().__init__(*args, **kwargs)

        # VC0 is always active
        self.fc_state[0].active = True

        cocotb.start_soon(self._run_transmit())
        cocotb.start_soon(self._run_receive())
        cocotb.start_soon(self._run_fc_update_idle_timer())

    def classify_tlp_vc(self, tlp):
        return 0

    async def send(self, pkt):
        pkt.release_fc()
        await self.fc_state[self.classify_tlp_vc(pkt)].tx_tlp_fc_gate(pkt)
        # Its credits are this link's: a DL_Down before it is sent drops it
        pkt.link_epoch = self.link_epoch
        await self.tx_queue.put(pkt)
        self.tx_queue_sync.set()

    async def _run_transmit(self):
        await NullTrigger()
        while True:
            while self.tx_queue.empty() and not self._replay and not self.send_ack.is_set() and not self.send_fc.is_set() and self.fc_initialized:
                self.tx_queue_sync.clear()
                await First(self.tx_queue_sync.wait(), self.send_ack.wait(), self.send_fc.wait())

            pkt = None

            if self.send_ack.is_set():
                # Send ACK or NAK DLLP
                # Runs when
                #  - ACK timer expires
                #  - ACK/NAK transmit requested
                self.send_ack.clear()
                if self.nak_scheduled:
                    pkt = Dllp.create_nak((self.next_recv_seq-1) & 0xfff)
                    self.nak_sent_count += 1
                else:
                    pkt = Dllp.create_ack((self.next_recv_seq-1) & 0xfff)
            elif self.send_fc.is_set() or not self.fc_initialized:
                # Send FC DLLP
                # Runs when
                #  - FC timer expires
                #  - FC update DLLP transmit requested
                #  - FC init is not done: no TLP goes before it (3.3.1)
                if self.send_fc.is_set() and not (self.fc_hold and self.fc_initialized):
                    # Send FC update DLLP
                    for vc, fc_ch in enumerate(self.fc_state):
                        if not fc_ch.active or not fc_ch.fi2:
                            continue

                        sim_time = get_sim_time()
                        if fc_ch.next_fc_p_tx <= sim_time:
                            pkt = Dllp()
                            pkt.vc = vc
                            pkt.type = DllpType.UPDATE_FC_P
                            pkt.hdr_fc = fc_ch.ph.rx_credits_allocated
                            pkt.data_fc = fc_ch.pd.rx_credits_allocated
                            fc_ch.ph.rx_credits_advertised = pkt.hdr_fc
                            fc_ch.pd.rx_credits_advertised = pkt.data_fc
                            fc_ch.next_fc_p_tx = sim_time + self.fc_update_steps
                            break
                        if fc_ch.next_fc_np_tx <= sim_time:
                            pkt = Dllp()
                            pkt.vc = vc
                            pkt.type = DllpType.UPDATE_FC_NP
                            pkt.hdr_fc = fc_ch.nph.rx_credits_allocated
                            pkt.data_fc = fc_ch.npd.rx_credits_allocated
                            fc_ch.nph.rx_credits_advertised = pkt.hdr_fc
                            fc_ch.npd.rx_credits_advertised = pkt.data_fc
                            fc_ch.next_fc_np_tx = sim_time + self.fc_update_steps
                            break
                        if fc_ch.next_fc_cpl_tx <= sim_time:
                            pkt = Dllp()
                            pkt.vc = vc
                            pkt.type = DllpType.UPDATE_FC_CPL
                            pkt.hdr_fc = fc_ch.cplh.rx_credits_allocated
                            pkt.data_fc = fc_ch.cpld.rx_credits_allocated
                            fc_ch.cplh.rx_credits_advertised = pkt.hdr_fc
                            fc_ch.cpld.rx_credits_advertised = pkt.data_fc
                            fc_ch.next_fc_cpl_tx = sim_time + self.fc_update_steps
                            break

                if not self.fc_initialized and not pkt:
                    # Send FC init DLLP. A set is all InitFC1 or all InitFC2,
                    # P, NP, Cpl in order; none once FC_INIT2 is done (3.3.1)
                    fc_ch = self.fc_state[self.fc_init_vc]
                    if self.fc_init_type == FcType.P:
                        self.fc_init2 = fc_ch.fi1
                    if fc_ch.fi2:
                        pass
                    elif self.fc_init_type == FcType.P:
                        pkt = Dllp()
                        pkt.vc = self.fc_init_vc
                        pkt.type = DllpType.INIT_FC2_P if self.fc_init2 else DllpType.INIT_FC1_P
                        pkt.hdr_fc = fc_ch.ph.rx_credits_allocated
                        pkt.data_fc = fc_ch.pd.rx_credits_allocated
                        self.fc_init_type = FcType.NP
                    elif self.fc_init_type == FcType.NP:
                        pkt = Dllp()
                        pkt.vc = self.fc_init_vc
                        pkt.type = DllpType.INIT_FC2_NP if self.fc_init2 else DllpType.INIT_FC1_NP
                        pkt.hdr_fc = fc_ch.nph.rx_credits_allocated
                        pkt.data_fc = fc_ch.npd.rx_credits_allocated
                        self.fc_init_type = FcType.CPL
                    elif self.fc_init_type == FcType.CPL:
                        pkt = Dllp()
                        pkt.vc = self.fc_init_vc
                        pkt.type = DllpType.INIT_FC2_CPL if self.fc_init2 else DllpType.INIT_FC1_CPL
                        pkt.hdr_fc = fc_ch.cplh.rx_credits_allocated
                        pkt.data_fc = fc_ch.cpld.rx_credits_allocated
                        self.fc_init_type = FcType.P
                        # find next active VC that hasn't finished FC init
                        for k in range(8):
                            vc = (self.fc_init_vc+1+k) % 8
                            if self.fc_state[vc].active and not self.fc_state[vc].fi2:
                                self.fc_init_vc = vc
                                break

                    # check all active VC and report FC not initialized if any are not complete
                    self.fc_initialized = True
                    for vc in range(8):
                        if self.fc_state[vc].active and not self.fc_state[vc].fi2:
                            self.fc_initialized = False

                if not pkt:
                    # no more DLLPs to send, clear event
                    self.send_fc.clear()

            # Replays go before new TLPs; skip those Acked meanwhile
            while self._replay and not any(p is self._replay[0] for p in self.retry_buffer):
                self._replay.popleft()

            self.tx_is_replay = False
            if pkt is not None:
                self.log.debug("Send DLLP %s", pkt)
            elif self._replay:
                pkt = self._replay.popleft()
                self.tx_is_replay = True
                self.log.debug("Replay TLP %s", pkt)
            elif self.fc_initialized and not self.tx_queue.empty():
                pkt = self.tx_queue.get_nowait()
                if getattr(pkt, "link_epoch", self.link_epoch) != self.link_epoch:
                    # Queued before a DL_Down (3.2.1): its credits are gone
                    self.log.warning("Drop TLP queued before DL_Down %s", pkt)
                    continue
                pkt.seq = self.next_transmit_seq
                self.log.debug("Send TLP %s", pkt)
                self.next_transmit_seq = (self.next_transmit_seq + 1) & 0xfff
                self.retry_buffer.append(pkt)

            if pkt:
                await self.handle_tx(pkt)
                # The timer starts at the end of a TLP, if not running
                if not isinstance(pkt, Dllp):
                    self.start_replay_timer()

    async def handle_tx(self, pkt):
        raise NotImplementedError()

    async def ext_recv(self, pkt):
        if isinstance(pkt, Dllp):
            # DLLP
            self.log.debug("Receive DLLP %s", pkt)
            self.handle_dllp(pkt)
        else:
            # TLP
            self.log.debug("Receive TLP %s", pkt)
            if pkt.seq == self.next_recv_seq:
                # expected seq
                self.next_recv_seq = (self.next_recv_seq + 1) & 0xfff
                self.nak_scheduled = False
                self.start_ack_latency_timer()
                pkt = Tlp(pkt)
                fc_ch = self.fc_state[self.classify_tlp_vc(pkt)]
                if not fc_ch.rx_tlp_has_credit(pkt):
                    self.fc_overflow_count += 1
                    self.log.warning("Received TLP past the credits advertised (%s)", pkt.get_fc_type())
                fc_ch.rx_process_tlp_fc(pkt)
                self.rx_queue.put_nowait(pkt)
            elif (self.next_recv_seq - pkt.seq) & 0xfff <= 2048:
                # A duplicate: up to 2048 behind NEXT_RCV_SEQ (3.5.3.1)
                self.log.warning("Received duplicate TLP, discarding (seq %d, expecting %d)", pkt.seq, self.next_recv_seq)
                self.stop_ack_latency_timer()
                self.send_ack.set()
            else:
                self.log.warning("Received out-of-sequence TLP, sending NAK (seq %d, expecting %d)", pkt.seq, self.next_recv_seq)
                self._schedule_nak()

    def _schedule_nak(self):
        if not self.nak_scheduled:
            self.nak_scheduled = True
            self.stop_ack_latency_timer()
            self.send_ack.set()

    async def ext_recv_tlp_bytes(self, seq, tlp_bytes, lcrc_wire):
        """A TLP from the wire. A bad LCRC drops it and sends a Nak (3.5.3.1)."""
        if lcrc(seq, tlp_bytes) != lcrc_wire:
            self.bad_tlp_count += 1
            self.log.warning("Received TLP with bad LCRC, sending NAK (seq %d)", seq)
            self._schedule_nak()
            return
        pkt = Tlp.unpack(tlp_bytes)
        pkt.seq = seq
        await self.ext_recv(pkt)

    def ext_recv_dllp_bytes(self, raw):
        """A DLLP from the wire, 6 bytes with CRC. A bad CRC drops it.

        Returns the DLLP, or None when dropped. A Nak's replay starts later,
        in the transmit loop.
        """
        if not dllp_crc_ok(raw):
            self.bad_dllp_count += 1
            self.log.warning("Received DLLP with bad CRC, discarding (%s)", raw.hex())
            return None
        dllp = Dllp.unpack(raw[:4])
        self.log.debug("Receive DLLP %s", dllp)
        self.handle_dllp(dllp)
        return dllp

    async def _run_receive(self):
        while True:
            tlp = await self.rx_queue.get()
            if self.rx_handler is None:
                raise Exception("Receive handler not set")
            await self.rx_handler(tlp)

    def handle_dllp(self, dllp):
        if dllp.type == DllpType.NOP:
            # discard NOP
            pass
        elif dllp.type in {DllpType.ACK, DllpType.NAK}:
            # ACK or NAK
            if (((self.next_transmit_seq-1) & 0xfff) - dllp.seq) & 0xfff > 2048:
                self.log.warning("Received ACK/NAK DLLP for future TLP, discarding (seq %d, next TX %d, ACK %d)",
                    dllp.seq, self.next_transmit_seq, self.ackd_seq)
            elif (dllp.seq - self.ackd_seq) & 0xfff > 2048:
                self.log.warning("Received ACK/NAK DLLP for previously-ACKed TLP, discarding (seq %d, next TX %d, ACK %d)",
                    dllp.seq, self.next_transmit_seq, self.ackd_seq)
            else:
                freed = False
                while dllp.seq != self.ackd_seq:
                    # purge TLPs from retry buffer
                    self.retry_buffer.popleft()
                    self.ackd_seq = (self.ackd_seq + 1) & 0xfff
                    self.log.debug("ACK TLP seq %d", self.ackd_seq)
                    freed = True
                if freed:
                    # An Ack that frees TLPs restarts the timer, or stops it
                    self.replay_count = 0
                    self.stop_replay_timer()
                    if self.retry_buffer:
                        self.start_replay_timer()
                if dllp.type == DllpType.NAK:
                    # retransmit
                    self.nak_rcvd_count += 1
                    self.log.warning("Got NAK DLLP, start TLP replay")
                    self._start_replay("nak")
        elif dllp.type in {DllpType.INIT_FC1_P, DllpType.INIT_FC1_NP, DllpType.INIT_FC1_CPL,
                DllpType.INIT_FC2_P, DllpType.INIT_FC2_NP, DllpType.INIT_FC2_CPL,
                DllpType.UPDATE_FC_P, DllpType.UPDATE_FC_NP, DllpType.UPDATE_FC_CPL}:
            # Flow control
            self.fc_state[dllp.vc].handle_fc_dllp(dllp)
        elif dllp.type in PM_DLLP_TYPES:
            # Power management (5.3.2): L1 and L2 are not modelled, so no answer
            self.pm_dllp_count += 1
            self.log.warning("Received PM DLLP %s, not modelled: ignored", dllp.type)
        else:
            # Vendor-specific, or a type this model does not know: dropped
            self.ignored_dllp_count += 1
            self.log.warning("Received DLLP of type %#04x, not handled: dropped", int(dllp.type))

    def _start_replay(self, reason):
        """Resend the retry buffer, oldest TLP first. The timer restarts.
        The fourth replay without an Ack rolls REPLAY_NUM over: the link
        retrains (on_retrain), then the replay goes (3.5.2.1)."""
        if not self.retry_buffer:
            return
        self.replay_count += 1
        if self.replay_count % 4 == 0:
            self.replay_rollover_count += 1
            self.log.warning("REPLAY_NUM rollover, retrain the link")
            if self.on_retrain is not None:
                self.on_retrain()
        self._replay = deque(self.retry_buffer)
        self.stop_replay_timer()
        self.start_replay_timer()
        if self.on_replay is not None:
            self.on_replay(reason)
        self.tx_queue_sync.set()

    def hold_fc(self, hold):
        """Withhold UpdateFCs (True), or send them again at once (False)."""
        self.fc_hold = hold
        if not hold:
            for fc_ch in self.fc_state:
                fc_ch.next_fc_p_tx = fc_ch.next_fc_np_tx = fc_ch.next_fc_cpl_tx = 0
            self.send_fc.set()
            self.tx_queue_sync.set()

    def link_reset(self):
        """DL_Down (3.2.1, 2.9.1): the link layer back to its reset state.
        Sequence numbers from 0, the retry buffer and queued TLPs discarded,
        flow control initialized again once the link is back."""
        self.link_epoch += 1
        while not self.tx_queue.empty():
            self.tx_queue.get_nowait()
        self.retry_buffer.clear()
        self._replay.clear()
        self.replay_count = 0
        self.stop_replay_timer()
        self.stop_ack_latency_timer()
        self.send_ack.clear()
        self.next_transmit_seq = 0x000
        self.ackd_seq = 0xfff
        self.next_recv_seq = 0x000
        self.nak_scheduled = False
        for fc_ch in self.fc_state:
            fc_ch.reset()
        self.fc_state[0].active = True
        self.fc_initialized = False
        self.fc_init_vc = 0
        self.fc_init_type = FcType.P
        self.fc_init2 = False
        self.tx_queue_sync.set()

    def set_replay_timer(self, time, unit='ns'):
        """REPLAY_TIMER limit (Table 3-4 gives it per link). 0 turns it off."""
        self.replay_timer_steps = get_sim_steps(time, unit) if time else 0

    def start_replay_timer(self, steps=None):
        if self.replay_timer_steps <= 0:
            return
        steps = steps or self.replay_timer_steps
        if self._replay_held:
            self._replay_left = self._replay_left or steps
            return
        if self._replay_timer_cr is not None:
            if not self._replay_timer_cr.done():
                # already running
                return
        self._replay_deadline = get_sim_time('step') + steps
        self._replay_timer_cr = cocotb.start_soon(self._run_replay_timer(steps))

    def stop_replay_timer(self):
        self._replay_left = 0
        if self._replay_timer_cr is not None:
            self._replay_timer_cr.cancel()
            self._replay_timer_cr = None

    def hold_replay_timer(self, hold):
        """Hold REPLAY_TIMER while the link trains, then let it run on
        (3.5.2.1). attach_port() calls it from the LTSSM."""
        if hold and not self._replay_held:
            running = self._replay_timer_cr is not None
            left = max(int(self._replay_deadline - get_sim_time('step')), 1) if running else 0
            self.stop_replay_timer()
            self._replay_left = left
            self._replay_held = True
        elif not hold and self._replay_held:
            self._replay_held = False
            left, self._replay_left = self._replay_left, 0
            if left:
                self.start_replay_timer(left)

    async def _run_replay_timer(self, steps):
        await Timer(steps, 'step')
        self._replay_timer_cr = None
        if self.retry_buffer:
            self.log.warning("Replay timer expired, start TLP replay")
            self._start_replay("timeout")

    def start_ack_latency_timer(self):
        if self._ack_latency_timer_cr is not None:
            if not self._ack_latency_timer_cr.done():
                # already running
                return
        self._ack_latency_timer_cr = cocotb.start_soon(self._run_ack_latency_timer())

    def stop_ack_latency_timer(self):
        if self._ack_latency_timer_cr is not None:
            self._ack_latency_timer_cr.kill()
            self._ack_latency_timer_cr = None

    async def _run_ack_latency_timer(self):
        await Timer(max(self.max_latency_timer_steps, 1), 'step')
        if not self.nak_scheduled:
            self.send_ack.set()

    def start_fc_update_timer(self):
        if self._fc_update_timer_cr is not None:
            if not self._fc_update_timer_cr.done():
                # already running
                return
        self._fc_update_timer_cr = cocotb.start_soon(self._run_fc_update_timer())

    def stop_fc_update_timer(self):
        if self._fc_update_timer_cr is not None:
            self._fc_update_timer_cr.kill()
            self._fc_update_timer_cr = None

    async def _run_fc_update_timer(self):
        await Timer(max(self.max_latency_timer_steps, 1), 'step')
        self.send_fc.set()

    async def _run_fc_update_idle_timer(self):
        while True:
            await Timer(max(self.fc_idle_timer_steps, 1), 'step')
            self.send_fc.set()


class SimPort(Port):
    """Port to interconnect simulated PCIe devices"""
    def __init__(self, fc_init=[[0]*6]*8, *args, **kwargs):
        super().__init__(*args, fc_init, **kwargs)

        self.other = None

        self.port_delay = 5e-9

        self.symbol_period = 0
        self.link_delay_steps = 0

    def connect(self, other):
        if isinstance(other, SimPort):
            self._connect(other)
        else:
            other.connect(self)

    def _connect(self, port):
        if self.other is not None:
            raise Exception("Already connected")
        port._connect_int(self)
        self._connect_int(port)

    def _connect_int(self, port):
        if self.other is not None:
            raise Exception("Already connected")

        self.other = port

        if self.max_link_speed:
            if port.max_link_speed:
                self.cur_link_speed = min(self.max_link_speed, port.max_link_speed)
            else:
                self.cur_link_speed = self.max_link_speed
        else:
            self.cur_link_speed = port.max_link_speed

        if self.max_link_width:
            if port.max_link_width:
                self.cur_link_width = min(self.max_link_width, port.max_link_width)
            else:
                self.cur_link_width = self.max_link_width
        else:
            self.cur_link_width = port.max_link_width

        if self.cur_link_width is not None and self.cur_link_speed is not None:
            self.symbol_period = 8 / (PCIE_GEN_RATE[self.cur_link_speed] * self.cur_link_width)
            self.max_latency_timer_steps = int(get_max_update_latency(self.max_payload_size, self.cur_link_width, self.cur_link_speed) * 8 / PCIE_GEN_RATE[self.cur_link_speed] * self.time_scale)
            self.link_delay_steps = int((self.port_delay + port.port_delay) * self.time_scale)
        else:
            self.symbol_period = 0
            self.max_latency_timer_steps = 0
            self.link_delay_steps = 0

    async def handle_tx(self, pkt):
        await Timer(max(int(pkt.get_wire_size() * self.symbol_period * self.time_scale), 1), 'step')
        cocotb.start_soon(self._transmit(pkt))

    async def _transmit(self, pkt):
        if self.other is None:
            raise Exception("Port not connected")
        await Timer(max(self.link_delay_steps, 1), 'step')
        await self.other.ext_recv(pkt)
