# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""Root Complexes at the PIPE (issue #9, steps 4a to 4c): cocotbext-openpcie's EP.

The EP is an Ltssm on a PipeMac with a Device and RcEp: BAR0 of 4 KB, MSI,
ep_dma.h's DMA kick and ep_msi.h's doorbell. The RC is RTL with its own MAC,
on its own pipe_phy_core:
  PIPE_RC=bfm  our BFM's Artix-7 RC model (cocotb_pipe_bfm_rc.sv)
The RC model runs its program on its own, once per simulation: one test per
run (the Makefile's pipe-rc), its stage from A7RC_CASE. Its verdict comes in
A7RC_RESULT_FILE. One PipeChecker on each MAC judges the PL.* rules; the
endpoint judges what the RC sends it (README.md, Root Complexes at the PIPE).
Step 4b's line and endpoint, from the environment (the Makefile's pipe-rc):
  PIPE_DEAD    the endpoint's lanes cut, both ways, e.g. 2,3
  PIPE_CROSS   1: the lanes reversed on the line
  PIPE_INV     lanes whose polarity is swapped toward the endpoint, e.g. 1
  EP_GENS      the endpoint's rates, 1 or 1,2 (default)
Step 4c's:
  EP_LANE_REV    0: the endpoint does not reverse its lanes (default 1)
  PIPE_GEN2_BAD  1: the line fails at 5.0 GT/s
Section numbers are PCIe 2.1.
"""

import os
import struct

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import Combine, Timer
from cocotb.utils import get_sim_steps, get_sim_time
from cocotbext.openpcie.core import Device, MemoryEndpoint
from cocotbext.openpcie.core.caps import MsiCapability
from cocotbext.openpcie.core.ltssm import WIDTHS, Ltssm, LtssmTiming
from cocotbext.openpcie.core.pipe import PipeMac, attach_port
from cocotbext.openpcie.core.tlp import CplStatus, Tlp, TlpType
from pl_checker import PipeChecker

RC = os.environ.get("PIPE_RC", "bfm")
RC_NAME = {"bfm": "Artix-7-RC-model"}[RC]
EP_NAME = "cocotbext-openpcie-EP"

# cocotb_ep_expect.h has the same
VENDOR_ID = 0x1234
DEVICE_ID = 0x0004
BAR0_SIZE = 4096

# The lab RC's firmware (3.sw/a7rc/VUserMain2.cpp)
FW_WINDOW_BASE = 0x80000000
FW_TEST_DATA = b"\x00\x00\x00\x06"
FW_BUS = 1

# ep_dma.h and ep_msi.h
EP_DMA_KICK = 0xD5
EP_DMA_BASE = 0x00100000
EP_DMA_N = 48
EP_DMA_BYTES = 64
EP_MSI_DOORBELL = 0x0F80
EP_MSI_SLOTS = 32
EP_MSI_MARKER = 0x00200000

# The Root Port's Read Completion Boundary (2.3.1.1): the Artix-7 RC's
RC_RCB = 64
# The endpoint's own read of host memory in the DMA test: one request the RC
# must split (DMA_SPLIT_BYTES over the RC's Completions, A7RC_HOST_CPL_BYTES)
DMA_SPLIT_BYTES = 512

# The endpoint's timeouts as in test_pipe_ltssm; the RC keeps its own
TIMING = LtssmTiming().scaled(0.01, detect_quiet=2e3, rcvrlock=20e3, cfg_linkwidth_start=20e3)

BASE_RULES = ("PL.DETECT", "PL.TS-FIELDS", "PL.TS-COUNT", "PL.TS-RX8", "PL.OS-ONLY", "PL.SKP", "PL.WIDTH",
              "PL.STRIPE", "PL.POLARITY")
SPEED_RULES = ("PL.EIOS", "PL.EIEOS", "PL.SPEED")

# Planted bugs for run-mutants.sh, comma-separated. In what the RC sends:
# no-eieos.rc in the wrapper (cocotb_pipe_fault.sv); the rest here, at the
# endpoint's input, past its LCRC check:
#   cmd-bme.rc   the Command write without Bus Master Enable
#   cpl-la.rc    each CplD's Lower Address 4 too high
#   cpl-data.rc  a byte of the 5th CplD's data flipped
# In the endpoint's LTSSM (step 4b):
#   polarity.ep  it never inverts a lane (4.2.4.4)
#   reverse.ep   it echoes reversed Lane numbers, but sends in its own order
#   narrow.ep    lanes outside a narrower link stay out of electrical idle
#   gen1-ts.ep   at 2.5 GT/s only, its TS advertise 5.0 GT/s too
# In the endpoint's Data Link Layer (step 4c):
#   ack-late.ep  its Acks ACK_LATE_NS late: at 5.0 GT/s over the x2 Ack
#                latency limit with the link (626 ns), under x1's (844 ns,
#                Table 3-7), for the RC model's DL.ACK-LAT (downtrain-x2)
BUGS = set(filter(None, os.environ.get("COCOTB_BUG", "").split(",")))


def _lanes_env(name):
    return {int(x) for x in os.environ.get(name, "").split(",") if x.strip()}


DEAD = _lanes_env("PIPE_DEAD")
CROSS = os.environ.get("PIPE_CROSS", "0") == "1"
INV = _lanes_env("PIPE_INV")
EP_GENS = tuple(sorted(_lanes_env("EP_GENS") or {1, 2}))
EP_LANE_REV = os.environ.get("EP_LANE_REV", "1") == "1"
GEN2_BAD = os.environ.get("PIPE_GEN2_BAD", "0") == "1"
ACK_LATE_NS = 680


class RcEp(MemoryEndpoint):
    """The endpoint function: BAR0 memory, MSI, the DMA kick, the doorbell."""

    def __init__(self, lanes, gen):
        super().__init__()
        self.vendor_id = VENDOR_ID
        self.device_id = DEVICE_ID
        self.pcie_cap.max_link_speed = gen
        self.pcie_cap.max_link_width = lanes
        self.pcie_cap.target_link_speed = gen
        # Required of an endpoint that sends requests of its own (7.8.15)
        self.pcie_cap.completion_timeout_disable_supported = True
        self.msi_cap = MsiCapability()
        self.msi_cap.msi_64bit_address_capable = 1
        self.register_capability(self.msi_cap)
        self.mem = bytearray(BAR0_SIZE)
        self.add_mem_region(BAR0_SIZE, read=self._bar0_read, write=self._bar0_write)

        self.cfg_writes = []      # (reg, data, byte enables), as taken
        self.dma = None           # the DMA program's task, once kicked
        self.dma_bad = []         # its read-back mismatches
        self.dma_split = []       # the Completions of its split read
        self.rings = Queue()
        self.markers = 0
        self.msis = 0
        self.msi_seen = []        # (Message Address, Data) of each MSI sent
        cocotb.start_soon(self._doorbell())

    async def _bar0_read(self, addr, length):
        return bytes(self.mem[addr:addr + length])

    async def _bar0_write(self, addr, data):
        self.mem[addr:addr + len(data)] = data

    async def write_config_register(self, reg, data, mask):
        self.cfg_writes.append((reg, data, mask))
        await super().write_config_register(reg, data, mask)
        # ep_dma.h: a kick in Interrupt Line; Dma()'s runs once
        if reg == 15 and mask & 1 and (data & 0xFF) == EP_DMA_KICK and self.dma is None:
            self.dma = cocotb.start_soon(self._dma())

    async def handle_mem_write_tlp(self, tlp):
        await super().handle_mem_write_tlp(tlp)
        bar = self.match_bar(tlp.address)
        if bar and bar[0] == 0 and EP_MSI_DOORBELL <= bar[1] < EP_MSI_DOORBELL + 4 * EP_MSI_SLOTS:
            # A whole DW rings (ep_msi.h); its MSI goes from the doorbell task,
            # so the receive path never waits for credits
            if tlp.length == 1 and tlp.first_be == 0xF:
                self.rings.put_nowait(bytes(tlp.get_data()[:4]))

    async def _doorbell(self):
        """ep_msi.h: the marker to the RC's memory, then the MSI (2.4.1, 6.1.4)."""
        while True:
            mark = await self.rings.get()
            if not (self.msi_cap.msi_enable and self.bus_master_enable):
                continue
            await self.mem_write(EP_MSI_MARKER, mark)
            self.markers += 1
            if self.msi_cap.msi_enable and self.bus_master_enable:
                self.msi_seen.append((self.msi_cap.msi_message_address, self.msi_cap.msi_message_data))
                await self.msi_cap.issue_msi_interrupt()
                self.msis += 1

    async def _dma(self):
        """ep_dma.h's EP_DMA_KICK: blocks written to the RC's memory, read back.

        Between the writes and the reads, one read of DMA_SPLIT_BYTES of them:
        the RC splits its Completion (2.3.1.1)."""
        blocks = [bytes((b * 37 + i * 11 + 5) & 0xFF for i in range(EP_DMA_BYTES)) for b in range(EP_DMA_N)]
        for b, blk in enumerate(blocks):
            await self.mem_write(EP_DMA_BASE + b * EP_DMA_BYTES, blk)

        req = Tlp()
        req.fmt_type = TlpType.MEM_READ
        req.requester_id = self.pcie_id
        req.set_addr_be(EP_DMA_BASE, DMA_SPLIT_BYTES)
        try:
            self.dma_split = await self.perform_nonposted_operation(req, 200, "us") or []
        except Exception as e:
            self.dma_bad.append(f"the {DMA_SPLIT_BYTES}-byte read: {e!r}")
        got = b"".join(bytes(c.get_data()) for c in self.dma_split)
        if got[:DMA_SPLIT_BYTES] != b"".join(blocks)[:DMA_SPLIT_BYTES]:
            self.dma_bad.append(f"the {DMA_SPLIT_BYTES}-byte read")

        async def rd(b):
            try:
                data = await self.mem_read(EP_DMA_BASE + b * EP_DMA_BYTES, EP_DMA_BYTES, 200, "us")
            except Exception as e:   # the test names it, with the rest
                data = repr(e)
            if data != blocks[b]:
                self.dma_bad.append(f"block {b}" + (f": {data}" if isinstance(data, str) else ""))

        await Combine(*[cocotb.start_soon(rd(b)) for b in range(EP_DMA_N)])


class RcLink:
    """The RC's MAC in RTL, the endpoint's in cocotb, a checker on each."""

    def __init__(self, dut):
        self.dut = dut
        self.lanes = len(dut.dn_tx_elec_idle)
        self.ep_lt = Ltssm(EP_NAME, False, self.lanes, 2, EP_GENS, timing=TIMING)
        self.ep_lt.lane_reversal = EP_LANE_REV
        self._plant_ltssm(self.ep_lt)
        self.mac = PipeMac(self.ep_lt, dut, "up_")
        # The width the link must train to: lanes 0 up that are not cut
        n = next((i for i in range(self.lanes) if i in DEAD), self.lanes)
        self.want_width = max((w for w in WIDTHS if w <= n), default=0)
        # The RC model's known shortcuts: 17 TS1 in Polling.Active (the hard
        # macro's SIM_FAST_TRAIN); Recovery.Speed on the endpoint's EIOS,
        # maybe after 31 TS2 (3.sw/ltssm/ltssm.c, RcvrCfg)
        self.chks = [PipeChecker(RC_NAME, "DSP", dut, "dn_", self.lanes, poll_ts1=17, speed_ts2=31),
                     PipeChecker(EP_NAME, "USP", dut, "up_", self.lanes)]
        self.link_downs = 0
        self.l0_gens = []         # the rate of each L0 the endpoint reached
        self.ep_lt.on_link_up = self._on_link_up
        self.ep_lt.on_state = self._on_state

        self.fn = RcEp(self.lanes, max(EP_GENS))
        self.dev = Device(self.fn)
        self.port = self.dev.upstream_port
        self.replays = 0
        self.port.on_replay = self._on_replay
        if "ack-late.ep" in BUGS:
            self.port.max_latency_timer_steps = get_sim_steps(ACK_LATE_NS, "ns")
        attach_port(self.ep_lt, self.port)

        # What the RC sent, as the endpoint took it; its requests the
        # endpoint sent, by tag, for the Completions (TL.CPL-FIELDS)
        self.rx = []
        self.reqs = {}
        self.cpl_n = 0
        self.violations = []
        self.hits = {}
        self.port.rx_handler = self._rx_tap
        self.fn.upstream_tx_handler = self._tx_tap(self.fn.upstream_tx_handler)

        self.result_file = os.environ.get("A7RC_RESULT_FILE", "")
        if self.result_file and os.path.exists(self.result_file):
            os.remove(self.result_file)

        dut.cut.value = 0
        dut.gen2_bad.value = int(GEN2_BAD)
        dut.rcvr_present.value = 1
        dut.fault_lane.value = 0
        dut.fault_rate.value = 0
        dut.fault_eieos.value = int("no-eieos.rc" in BUGS)
        dut.dead.value = sum(1 << lane for lane in DEAD)
        dut.swap_lanes.value = int(CROSS)
        dut.inv_up.value = sum(1 << lane for lane in INV)
        dut.rst_n.value = 0
        dut.pclk.value = 0
        cocotb.start_soon(self._run())

    def _on_link_up(self, lt, up):
        if not up:
            self.link_downs += 1

    def _on_state(self, lt, state):
        cap = self.fn.pcie_cap
        cap.current_link_speed = lt.gen
        if state == "L0":
            cap.negotiated_link_width = lt.width
            self.l0_gens.append(lt.gen)
            if len(self.l0_gens) == 1:
                self._first_l0()

    def _first_l0(self):
        """At the first L0: the width trained; the rates the endpoint's TS
        advertised, against its Link Capabilities (4.2.4.1, 7.8.6)."""
        lt, cap = self.ep_lt, self.fn.pcie_cap
        self.rule(lt.width == self.want_width, "PL.WIDTH",
                  f"trained to x{lt.width}, not x{self.want_width}, lanes {sorted(DEAD)} cut (4.2.6.3)", "the link")
        gens = self.chks[1].gens0 or 0
        adv = 2 if gens & 0x04 else 1
        self.rule(adv == cap.max_link_speed, "PL.TS-FIELDS",
                  f"TS advertise up to Gen{adv}, its Max Link Speed Gen{cap.max_link_speed} (4.2.4.1, 7.8.6)",
                  "the endpoint's")

    def _plant_ltssm(self, lt):
        """The planted bugs in the endpoint's LTSSM (BUGS)."""
        if "polarity.ep" in BUGS:
            lt._on_inv = lambda lane: None
        if "reverse.ep" in BUGS:
            assign = lt._assign_lanes

            def no_reverse():
                ok = assign()
                lt.cfg = sorted(lt.cfg)
                return ok
            lt._assign_lanes = no_reverse
        if "narrow.ep" in BUGS:
            enter = lt._enter

            def all_on(state):
                enter(state)
                if state == "Configuration.Idle":
                    lt.tx_on = [True] * lt.lanes
            lt._enter = all_on
        if "gen1-ts.ep" in BUGS:
            lt.gens = {1, 2}
            lt.gen_cap = 2

    def _on_replay(self, reason):
        self.replays += 1

    async def _run(self):
        dut = self.dut
        n = 0
        while True:
            half = 2 if int(dut.gen2.value) else 4
            dut.pclk.value = 1
            await Timer(half, "ns")
            now = get_sim_time("ns")
            if n == 2:
                dut.rst_n.value = 1
            rx = self.mac.sample()
            for c in self.chks:
                c.sample(now)
            self.mac.step(now, rx)
            dut.pclk.value = 0
            await Timer(half, "ns")
            n += 1

    # ---- The endpoint's own checks of the RC --------------------------------

    def rule(self, cond, rule, msg, subject=RC_NAME):
        """A check by the endpoint, of the RC, or of the link (subject)."""
        self.hits[rule] = self.hits.get(rule, 0) + 1
        if not cond:
            self.violations.append(f"[{EP_NAME}] {rule}: {subject} {msg}")

    def _tx_tap(self, send):
        async def tap(tlp):
            if tlp.fmt_type in (TlpType.MEM_READ, TlpType.MEM_READ_64):
                addr = tlp.address + tlp.get_first_be_offset()
                self.reqs[tlp.tag] = [addr, tlp.get_be_byte_count()]
            await send(tlp)
        return tap

    async def _rx_tap(self, tlp):
        """Each TLP the RC sent, past the endpoint's Data Link Layer."""
        self._plant(tlp)
        self.rx.append(tlp)
        if tlp.fmt_type in (TlpType.CPL_DATA, TlpType.CPL):
            self._cpl(tlp)
        elif tlp.fmt_type in (TlpType.MEM_WRITE, TlpType.MEM_WRITE_64, TlpType.MEM_READ, TlpType.MEM_READ_64):
            self._mem_req(tlp)
        await self.dev.upstream_recv(tlp)

    def _plant(self, tlp):
        if "cmd-bme.rc" in BUGS and tlp.fmt_type == TlpType.CFG_WRITE_0 and tlp.address >> 2 == 1:
            v, = struct.unpack("<L", tlp.get_data())
            tlp.set_data(struct.pack("<L", v & ~4))
        if tlp.fmt_type == TlpType.CPL_DATA:
            self.cpl_n += 1
            if "cpl-la.rc" in BUGS:
                tlp.lower_address = (tlp.lower_address + 4) & 0x7F
            if "cpl-data.rc" in BUGS and self.cpl_n == 5:
                d = bytearray(tlp.get_data())
                d[0] ^= 0x01
                tlp.set_data(bytes(d))

    def _mem_req(self, tlp):
        """The RC's memory requests (2.2.2, 2.2.5, 2.2.7, 7.5.1.1)."""
        f = self.fn
        self.rule(f.memory_space_enable, "CFG.COMMAND",
                  f"sent a memory request with Memory Space Enable 0 (7.5.1.1): {tlp.fmt_type.name} {tlp.address:#x}")
        n = tlp.length * 4
        if tlp.fmt_type in (TlpType.MEM_WRITE, TlpType.MEM_WRITE_64):
            mps = 128 << f.pcie_cap.max_payload_size
            self.rule(n <= mps, "TL.LENGTH", f"wrote {n} bytes, over Max_Payload_Size {mps} (2.2.2)")
        self.rule((tlp.address & 0xFFF) + n <= 0x1000, "TL.REQ-4KB",
                  f"sent a request across 4 KB at {tlp.address:#x}, {n} bytes (2.2.7)")
        last_ok = tlp.last_be == 0 if tlp.length == 1 else tlp.last_be != 0 and tlp.first_be != 0
        self.rule(last_ok, "TL.REQ-BE", f"sent Byte Enables {tlp.first_be:#x}/{tlp.last_be:#x} at Length {tlp.length} (2.2.5)")

    def _cpl(self, tlp):
        """The RC's Completions to the endpoint's reads (2.2.9, 2.3.1.1)."""
        req = self.reqs.get(tlp.tag)
        self.rule(req is not None, "TL.CPL-MATCH", f"completed tag {tlp.tag}, which the endpoint never sent (2.3.2)")
        if req is None:
            return
        addr, left = req
        self.rule(tlp.requester_id == self.fn.pcie_id, "TL.CPL-FIELDS",
                  f"sent Requester ID {tlp.requester_id}, not the request's {self.fn.pcie_id} (2.2.9)")
        self.rule(tlp.status == CplStatus.SC, "TL.CPL-FIELDS", f"completed tag {tlp.tag} with {tlp.status.name} (2.2.9)")
        self.rule(tlp.byte_count == left, "TL.CPL-FIELDS",
                  f"sent Byte Count {tlp.byte_count}, {left} bytes left of tag {tlp.tag} (2.2.9)")
        self.rule(tlp.lower_address == addr & 0x7F, "TL.CPL-FIELDS",
                  f"sent Lower Address {tlp.lower_address:#x} for {addr:#x}, tag {tlp.tag} (2.2.9)")
        n = tlp.length * 4 - (addr & 3)
        mps = 128 << self.fn.pcie_cap.max_payload_size
        self.rule(tlp.length * 4 <= mps, "TL.CPL-FIELDS", f"sent a {tlp.length * 4}-byte Completion, over Max_Payload_Size {mps}")
        if n < left:
            # Not the last: it ends on the Root Port's RCB (2.3.1.1)
            self.rule((addr + n) % RC_RCB == 0, "TL.CPL-FIELDS",
                      f"split tag {tlp.tag} at {addr + n:#x}, not on its {RC_RCB}-byte RCB (2.3.1.1)")
            req[0], req[1] = addr + n, left - n
        else:
            del self.reqs[tlp.tag]

    # ---- Helpers -------------------------------------------------------------

    def fail(self, msg):
        raise AssertionError("\n".join([msg] + self.violations + [v for c in self.chks for v in c.violations]))

    def expect(self, cond, msg):
        if not cond:
            self.fail(msg)

    async def until(self, cond, us, msg):
        """Wait for cond; fail at once on a PL.* violation (a link may never
        come up after one)."""
        t_end = get_sim_time("ns") + us * 1000
        while not cond():
            if get_sim_time("ns") >= t_end or any(c.violations for c in self.chks):
                self.fail(f"{msg} (after {us} us; EP {self.ep_lt.state} Gen{self.ep_lt.gen} "
                          f"x{self.ep_lt.width})")
            await Timer(1, "us")

    async def rc_result(self, us):
        """The RC model's verdict: A7RC-RESULT's fields, once it wrote them."""
        self.expect(self.result_file, "A7RC_RESULT_FILE not set: run through make pipe-rc")
        await self.until(lambda: os.path.exists(self.result_file), us, f"{RC_NAME} gave no result")
        await Timer(1, "us")
        with open(self.result_file) as f:
            line = f.read().split()
        res = dict(w.split("=", 1) for w in line[2:] if "=" in w)
        cocotb.log.info("%s: %s", RC_NAME, " ".join(line))
        return res

    async def end(self, res, rules=BASE_RULES):
        """The RC's verdict, the link's, the endpoint's checks, both checkers."""
        await Timer(5, "us")   # the last Acks
        lines = []
        if res.get("result") != "PASS" or res.get("violations") != "0":
            lines.append(f"{RC_NAME}: result {res.get('result')}, {res.get('violations')} violations, "
                         f"{res.get('model_errors')} model errors, {res.get('tester_errors')} tester errors, "
                         f"firmware {res.get('firmware')} (its log above)")
        p = self.port
        lost = p.rx_error_tlp_count + p.rx_error_dllp_count
        if self.replays or p.bad_tlp_count or p.bad_dllp_count or lost:
            lines.append(f"[{EP_NAME}] PL.LOSSLESS: {self.replays} replays, {p.bad_tlp_count} bad TLPs, "
                         f"{p.bad_dllp_count} bad DLLPs, {lost} packets lost to receive or framing errors "
                         "on a clean line")
        if self.link_downs:
            lines.append(f"[{EP_NAME}] PL.LINK-UP: LinkUp lost {self.link_downs} times")
        # Link Status: the width and rate trained (7.8.8)
        cap, lt = self.fn.pcie_cap, self.ep_lt
        self.rule(cap.negotiated_link_width == lt.width and cap.current_link_speed == lt.gen, "CFG.LINK-STS",
                  f"Link Status x{cap.negotiated_link_width} Gen{cap.current_link_speed}, "
                  f"the link x{lt.width} Gen{lt.gen} (7.8.8)", "the endpoint's")
        lines += self.violations
        for c in self.chks:
            try:
                c.end(rules)
            except AssertionError as e:
                lines.append(str(e))
            cocotb.log.info("%s: %s", c.name, ", ".join(f"{r} {n}" for r, n in sorted(c.hits.items())))
        cocotb.log.info("%s: %s", EP_NAME, ", ".join(f"{r} {n}" for r, n in sorted(self.hits.items())))
        assert not lines, "\n".join(lines)


def _cfg_wr(fn, reg):
    """The data of each Configuration Write to reg, in order."""
    return [d for r, d, m in fn.cfg_writes if r == reg]


async def _firmware(dut):
    """Literal (A7RC=1): the lab RC's firmware. Training at 2.5 GT/s, the
    change to 5.0 GT/s if both have it, enumeration, a write and a read at
    BAR0. Returns the link and the RC's verdict, its own checks done."""
    link = RcLink(dut)
    res = await link.rc_result(2000)
    fn, lt = link.fn, link.ep_lt

    # The link: L0 at 2.5 GT/s, then at 5.0 through Recovery.Speed (4.2.6.4);
    # an endpoint of 2.5 GT/s only stays there, no Recovery.Speed, no
    # speed_change from the RC (4.2.6.4.1, 4.2.6.4.3)
    gens = link.l0_gens
    states = [s for t, s in lt.history]
    if GEN2_BAD:
        # The change to 5.0 GT/s fails: Recovery.Speed there and back, L0 at
        # 2.5 GT/s again (4.2.6.4.1, 4.2.6.4.2)
        link.rule(gens[:1] == [1] and gens[-1:] == [1] and states.count("Recovery.Speed") >= 2, "PL.SPEED",
                  f"took the link to L0 at Gen{gens} through {states.count('Recovery.Speed')} Recovery.Speed, "
                  "not back to Gen1 after the failed change to Gen2 (4.2.6.4.2)")
    elif 2 in EP_GENS:
        link.rule(gens[:1] == [1] and gens[-1:] == [2] and "Recovery.Speed" in states, "PL.SPEED",
                  f"took the link to L0 at Gen{gens}, not Gen1 then Gen2 through Recovery.Speed (4.2.6.4.2)")
    else:
        rc = link.chks[0]
        link.rule(gens and set(gens) == {1} and "Recovery.Speed" not in states and not rc.eios_tx, "PL.SPEED",
                  f"took a 2.5 GT/s endpoint to L0 at Gen{gens}, sent {rc.eios_tx} EIOS: no speed change "
                  "(4.2.6.4.1)")

    # Enumeration: the IDs read (7.5.1), the bus captured (2.2.6.2), BAR0
    # sized with all ones and placed (7.5.2.1), Command last (7.5.1.1)
    ids = [t for t in link.rx if t.fmt_type == TlpType.CFG_READ_0 and t.address >> 2 == 0]
    link.rule(len(ids) >= 1, "CFG.ID", "never read the Vendor and Device ID (7.5.1)")
    link.rule(fn.bus_num == FW_BUS, "CFG.ID", f"put the endpoint on bus {fn.bus_num}, not {FW_BUS} (2.2.6.2)")
    bar0 = _cfg_wr(fn, 4)
    link.rule(bar0[:1] == [0xFFFFFFFF] and bar0[-1:] == [FW_WINDOW_BASE], "CFG.BAR",
              f"wrote BAR0 {[hex(v) for v in bar0]}: no sizing with all ones, or not placed at {FW_WINDOW_BASE:#x} (7.5.2.1)")
    link.rule(fn.bar[0] & ~0xF == FW_WINDOW_BASE, "CFG.BAR", f"left BAR0 at {fn.bar[0]:#x} (7.5.2.1)")
    cmd = _cfg_wr(fn, 1)
    link.rule(bool(cmd) and cmd[-1] & 6 == 6, "CFG.COMMAND",
              f"wrote Command {[hex(v) for v in cmd]}: Memory Space and Bus Master Enable not both set (7.5.1.1)")
    link.rule(fn.memory_space_enable and fn.bus_master_enable, "CFG.COMMAND",
              "left Memory Space or Bus Master Enable 0 (7.5.1.1)")

    # The self-test: its write in BAR0, its read answered (2.2.7, 2.2.9)
    link.rule(bytes(fn.mem[0:4]) == FW_TEST_DATA, "TL.MEM-WR", f"wrote BAR0 {bytes(fn.mem[0:4]).hex()}, not 00000006")
    rds = [t for t in link.rx if t.fmt_type == TlpType.MEM_READ and t.address == FW_WINDOW_BASE]
    link.rule(len(rds) == 1, "TL.MEM-RD", f"read BAR0 {len(rds)} times, not once")
    return link, res


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_rc_firmware(dut):
    """The lab RC's firmware, at the width of the build (x1, x4)."""
    link, res = await _firmware(dut)
    await link.end(res, BASE_RULES + SPEED_RULES + ("PL.L0-ONLY",))


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_rc_downtrain(dut):
    """The firmware, the endpoint's lanes PIPE_DEAD cut: Polling.Active
    leaves on its 24 ms timeout with the lanes that answered (4.2.6.2.1);
    both ports form a link of lanes 0 up, x2 or x1 (4.2.6.3.2, 4.2.4.9.1);
    the others go electrically idle (4.2.6.3.5); Link Status says so
    (7.8.8)."""
    link, res = await _firmware(dut)
    lt = link.ep_lt
    link.rule(DEAD and lt.cfg == list(range(link.want_width)), "PL.WIDTH",
              f"formed of lanes {lt.cfg}, not 0 to {link.want_width - 1}, lanes {sorted(DEAD)} cut (4.2.6.3)",
              "the link")
    # The RC's lanes outside the link: electrically idle (4.2.6.3.5)
    idle = int(dut.dn_tx_elec_idle.value)
    on = [p for p in range(link.want_width, link.lanes) if not (idle >> p) & 1]
    link.rule(not on, "PL.WIDTH", f"keeps lanes {on} out of electrical idle, outside its x{link.want_width} link "
              "(4.2.6.3.5)")
    await link.end(res, BASE_RULES + SPEED_RULES)


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_rc_reversal(dut):
    """The firmware, the lanes crossed on the line (PIPE_CROSS=1). The RC
    numbers its lanes 0 to 3, the endpoint gets them 3 to 0, keeps them and
    reverses its own lanes (4.2.6.3.2.2, 4.2.4.9.1); packets start on
    logical lane 0 (4.2.2)."""
    link, res = await _firmware(dut)
    lt = link.ep_lt
    want = list(range(link.lanes))[::-1]
    link.rule(CROSS and lt.cfg == want, "PL.WIDTH",
              f"logical lanes on the endpoint's lanes {lt.cfg}, not {want}, the lanes crossed (4.2.4.9.1)",
              "the link")
    await link.end(res, BASE_RULES + SPEED_RULES)


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_rc_polarity(dut):
    """The firmware, lanes PIPE_INV with their polarity swapped toward the
    endpoint: it sees D21.5 in TS1 and D26.5 in TS2, sets RxPolarity in
    Polling and trains the full width (4.2.4.4, 4.2.6.2.3)."""
    link, res = await _firmware(dut)
    lt = link.ep_lt
    link.rule(INV and all(lt.rx_polarity[lane] == (lane in INV) for lane in range(link.lanes)), "PL.POLARITY",
              f"RxPolarity {lt.rx_polarity}, lanes {sorted(INV)} swapped (4.2.4.4)", "the endpoint's")
    await link.end(res, BASE_RULES + SPEED_RULES)


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_rc_gen1_ep(dut):
    """The firmware, an endpoint of 2.5 GT/s only (EP_GENS=1): its TS say so
    (4.2.4.1), the RC directs no speed change and the link stays at 2.5
    GT/s (4.2.6.4.1); Link Status Gen1 (7.8.8)."""
    link, res = await _firmware(dut)
    await link.end(res, BASE_RULES)


@cocotb.test(timeout_time=3, timeout_unit="ms")
async def test_rc_gen2_fail(dut):
    """Step 4c. The firmware on a line that fails at 5.0 GT/s (PIPE_GEN2_BAD),
    Recovery.RcvrLock's 24 ms scaled to 20 us on both sides: the speed change
    fails, both time out in Recovery.RcvrLock at 5.0 GT/s, go back to 2.5
    GT/s through Recovery.Speed and reach L0 there; LinkUp held (4.2.6.4.1,
    4.2.6.4.2)."""
    link, res = await _firmware(dut)
    rates = (int(dut.dn_rate.value), int(dut.up_rate.value))
    link.rule(GEN2_BAD and rates == (0, 0) and link.ep_lt.gen == 1, "PL.SPEED",
              f"left the link at Rate {rates} (RC, endpoint), not 2.5 GT/s, after the failed speed change (4.2.6.4.2)",
              "the link")
    await link.end(res, BASE_RULES + SPEED_RULES)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_rc_reversal_rc(dut):
    """Step 4c. Tester, CASE=msi at x4, the lanes crossed on the line
    (PIPE_CROSS=1) and an endpoint that does not reverse (EP_LANE_REV=0): it
    answers with its own Lane numbers, and the RC reverses its lanes
    (A7RC_LANE_REV=1): its lane 0 is logical lane 3 (4.2.4.9.1, 4.2.6.3).
    Packets start on logical lane 0 (4.2.2)."""
    link = RcLink(dut)
    res = await link.rc_result(4000)
    lt, fn = link.ep_lt, link.fn
    own = list(range(link.lanes))
    link.rule(CROSS and not EP_LANE_REV and lt.cfg == own, "PL.WIDTH",
              f"logical lanes on the endpoint's lanes {lt.cfg}, not {own}: the endpoint keeps its order", "the link")
    order = link.chks[0].order
    link.rule(order == own[::-1], "PL.WIDTH",
              f"logical lanes on the RC's lanes {order}, not {own[::-1]}: it did not reverse (4.2.4.9.1)")
    link.rule(fn.msis >= 2 and fn.markers == fn.msis, "TL.MSI",
              f"got {fn.markers} markers and {fn.msis} MSIs from its doorbells (6.1.4)")
    await link.end(res)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_rc_dma(dut):
    """Tester, CASE=dma: the endpoint writes 48 blocks to the RC's memory and
    reads them back, the RC's UpdateFCs held; one read the RC splits."""
    link = RcLink(dut)
    res = await link.rc_result(4000)
    fn = link.fn
    link.expect(fn.dma is not None, f"{RC_NAME} never kicked the DMA (ep_dma.h, Interrupt Line {EP_DMA_KICK:#x})")
    await link.until(lambda: fn.dma.done(), 100, "the DMA did not end")
    link.rule(not fn.dma_bad, "TL.CPL-DATA", f"returned other data than written: {fn.dma_bad} (2.2.9, 2.4.1)")
    n = len(fn.dma_split)
    link.rule(n >= DMA_SPLIT_BYTES // 128, "TL.CPL-SPLIT",
              f"answered the {DMA_SPLIT_BYTES}-byte read in {n} Completion(s): no split (2.3.1.1)")
    link.rule(not link.reqs, "TL.CPL-ALL", f"left reads without their Completions: tags {sorted(link.reqs)} (2.3.1)")
    await link.end(res)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_rc_msi(dut):
    """Tester, CASE=msi: the RC programs MSI and rings the doorbell: a
    marker, then an MSI, each ring; one to a 64-bit address; none once off."""
    link = RcLink(dut)
    res = await link.rc_result(4000)
    fn = link.fn
    link.rule(fn.msis >= 2 and fn.markers == fn.msis, "TL.MSI",
              f"got {fn.markers} markers and {fn.msis} MSIs from its doorbells (6.1.4)")
    addrs = {a for a, d in fn.msi_seen}
    link.rule(0xFEE00000 in addrs and any(a >> 32 for a in addrs), "CFG.MSI-CAP",
              f"programmed Message Addresses {[hex(a) for a in sorted(addrs)]}: not FEE00000h and one above 4 GB (7.7)")
    link.rule(not fn.msi_cap.msi_enable, "CFG.MSI-CAP", "left MSI Enable set (7.7)")
    await link.end(res)


@cocotb.test(timeout_time=5, timeout_unit="ms")
async def test_rc_mix(dut):
    """Tester, CASE=stress,mix, MPS 128: writes and reads of 1 byte to 512 at
    random; the endpoint splits its Completions over 128 bytes."""
    link = RcLink(dut)
    res = await link.rc_result(4000)
    fn = link.fn
    mps = 128 << fn.pcie_cap.max_payload_size
    link.rule(mps == 128, "CFG.DEV-CTL", f"set Max_Payload_Size {mps}, not 128 (A7RC_MPS, 7.8.4)")
    big = [t for t in link.rx if t.fmt_type == TlpType.MEM_READ and t.length * 4 > mps]
    link.rule(len(big) > 0, "TL.CPL-SPLIT", f"sent no read over Max_Payload_Size {mps}: no split asked")
    await link.end(res)
