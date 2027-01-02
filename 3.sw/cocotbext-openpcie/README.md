# cocotbext-openpcie

Our own copy of Alex Forencich's [cocotbext-pcie](https://github.com/alexforencich/cocotbext-pcie), the PCIE model for [cocotb](https://www.cocotb.org), with a link layer that works on the wire and an LTSSM that drives a PIPE.

- **Based on:** upstream master [`4befa5e`](https://github.com/alexforencich/cocotbext-pcie/commit/4befa5e) (August 2026). Its `cocotbext/` is release 0.2.16 apart from the version number.
- **Imports as:** `cocotbext.openpcie`, so it lives next to a pip `cocotbext-pcie` without a clash.
- **Version:** `0.2.17+openpcie.5`.

## Why our own copy

Our cocotb benches drive an endpoint's Data Link Layer through its MAC interface, symbol by symbol, and next its PIPE. Upstream works on packet objects: it has no LCRC or DLLP CRC, no `REPLAY_TIMER`, it raises `TODO` on a Nak, and it has no PIPE or LTSSM. Upstream has had no library change since September 2025, so these now live here, in the model.

## What we changed

- **Renamed:** package `cocotbext.pcie` to `cocotbext.openpcie`, loggers `cocotb.pcie.*` to `cocotb.openpcie.*`.
- **`core/framing.py` (new):** STP/SDP/END framing, `lcrc()`, `dllp_crc_ok()`. Ordered sets: TS1, TS2, EIOS, EIEOS, SKP (4.2.4), and the scrambler of 4.2.3.
- **`core/port.py`, `Port`:**
  - Nak: replays the retry buffer, oldest TLP first (PCIe 2.1, 3.5.2.1).
  - `REPLAY_TIMER`: `set_replay_timer(7500, "ns")` turns it on; off by default. It starts at the end of a TLP and restarts on an Ack that frees TLPs and on each replay. It replays on timeout.
  - REPLAY_NUM: the fourth replay without an Ack that frees TLPs rolls it over, counted in `replay_rollover_count`; `on_retrain()` then retrains the link (`attach_port()` sets it to the LTSSM's `retrain`), and the replay follows (3.5.2.1). `attach_port()` also holds REPLAY_TIMER while the LTSSM is out of L0 (`hold_replay_timer()`).
  - `ext_recv_tlp_bytes(seq, tlp_bytes, lcrc)`: a bad LCRC drops the TLP and sends a Nak (3.5.3.1).
  - `ext_recv_dllp_bytes(raw)`: a bad DLLP CRC drops the DLLP.
  - `on_replay(reason)` hook, `tx_is_replay` while a replay is sent, and counters `replay_count`, `bad_tlp_count`, `bad_dllp_count`.
  - Flow control init: each set all InitFC1 or all InitFC2, P, NP, Cpl in order, and no InitFC2 once FC_INIT2 is done (3.3.1).
  - Credit counters as wide as the DLLP fields, 8 bits of headers and 12 of data, modulo 2^n (2.6.1). Upstream's 12 and 16 bits lost the partner's limits after 256 TLPs of one type or 64 KB of data.
  - A TLP past the credits it advertised counted in `fc_overflow_count` (2.6.1.2); `hold_fc(True)` holds its UpdateFCs back (a starved link, for tests).
  - A TLP lost to a receive or framing error at the PHY Nak'd (3.5.3.1), counted in `rx_error_tlp_count`, a DLLP in `rx_error_dllp_count`; `nak_sent_count`, `nak_rcvd_count`.
  - PM DLLPs counted in `pm_dllp_count`, not answered (L1 and L2 are not modelled); vendor-specific and unknown types dropped, counted in `ignored_dllp_count`. Upstream raised `TODO` on both.
  - An UpdateFC names its own VC, not the last one initialized; a TLP up to 2048 behind NEXT_RCV_SEQ is a duplicate (3.5.3.1; upstream took 2048 as out of order).
  - `link_reset()`: DL_Down, as on LinkUp 0 (3.2.1): queues, retry buffer, sequence numbers and flow control back to their reset values. A TLP that passed its credit gate before it is dropped; no TLP goes out before flow control is initialized again (3.3.1).

- **`core/ltssm.py` (new), `Ltssm`:** a port's LTSSM, one PCLK per `step()`, x1 to x4 (PCIe 2.1, 4.2.6):
  - Detect (receiver detection in P1), Polling, Configuration (the Downstream Port numbers the link and lanes, the Upstream Port echoes them), L0, Recovery.
  - The speed change to 5.0 GT/s and back: `change_speed(2)`, as Target Link Speed and Retrain Link do. EIOS, 800 ns of electrical idle, EIEOS at 5.0 GT/s. A link that fails at the new rate falls back to 2.5 GT/s.
  - `retrain()`; a partner's TS1 in L0 or a lost line also start Recovery. Spec timeouts by default: `LtssmTiming().scaled(f)` shortens the ms ones for tests.
  - Recovery.RcvrLock's timeout at 2.5 GT/s: Configuration if a lane of the link got a TS with its Link and Lane numbers, else Detect (4.2.6.4.1).
  - Lanes: polarity inversion on any lane, from the inverted TS1/TS2 in Polling (4.2.4.4). An Upstream Port reverses its lanes (`lane_reversal`, on by default) and trains narrower than the port: Polling.Active leaves at its timeout with the lanes that got 8 TS, the link takes lanes 0 up, the rest go to electrical idle (4.2.6.2.1, 4.2.6.3). `width` is the trained width.
  - A Downstream Port's Hot Reset and Disabled, directed (`hot_reset_req`, `disable_req`): TS1 with the bit through Recovery, then EIOS and Detect (4.2.6.11, 4.2.6.9).
  - `rx_error_count`: PCLKs with a decode error in L0 (Receiver Error, 4.2.1.3); `framing_error_count`: a DLLP not 8 symbols long, a TLP under 8, a K symbol inside a packet (4.2.2.1). `on_rx_error` for either in a packet.
  - Wide PIPE words (8 symbols a lane): EIOS repeated to the end of the word, and a SKP Ordered Set ends a half-sent word before electrical idle, so no data symbol goes out there (4.2.4.2).
  - Not modelled: Polling.Compliance, L0s, L1, L2, Loopback; Hot Reset and Disabled at an Upstream Port; lane reversal and a narrower link at a Downstream Port.
- **The endpoint's config space and Completions**, as our Artix-7 RC model checks them ([Root Complexes at the PIPE](../../5.sim-regression/cocotb/README.md#root-complexes-at-the-pipe)):
  - Byte Count 4 in every Completion but a memory read's (2.2.9).
  - `Tlp.get_lower_address()`: the DW address bits 6:2 plus the byte enable offset (an operator precedence slip dropped the address).
  - `Tlp.check()`: Length out of range, and the Length and Last BE of Configuration and I/O Requests, now checked (both tests could never fail).
  - Messages packed and unpacked (`message_code`, `msg_hdr`, 2.2.8), and routed by a `Function`; before, an ERR_COR from an endpoint stopped the RC.
  - UR Detected set on every Unsupported Request, also one no function takes (7.8.5).
  - Link Capabilities' Maximum Link Width in its place (bits 9:4, 7.8.6).
  - Read-only 0: Phantom Functions Enable without the support (7.8.4), Enable Clock Power Management without Clock Power Management (7.8.7), PMCSR Data Scale; a PowerState it lacks is ignored (7.6).
  - The MSI Capability's unused DWs read 0.
- **`core/pipe.py` (new):** `PipeMac` drives an `Ltssm` on the MAC side of a PIPE (PIPE 3.0: Reset, PowerDown, Rate, TxDetectRx, TxElecIdle, RxPolarity if the PHY has it, PhyStatus, RxStatus, RxValid). `attach_port()` runs a `Port`'s link layer over it: TLPs and DLLPs in L0, held otherwise, `link_reset()` on LinkUp 0. `attach_root_port()` ties a Root Port's registers to the LTSSM: Secondary Bus Reset (7.5.3.6) to Hot Reset, Link Disable and Retrain Link (7.8.7), Link Status from the LTSSM (7.8.8).
- **`core/mem/` (copied):** `AddressSpace`, `Region` and their helpers from Alex Forencich's [cocotbext-axi](https://github.com/alexforencich/cocotbext-axi) 0.1.28 (PyPI), MIT, unchanged apart from the SPDX header. So the package needs no `cocotbext-axi`.

Everything else is upstream's code. Links between `SimPort`s behave as before: nothing is lost there, and the timer is off.

## How to use it

Put this folder on `PYTHONPATH`; `5.sim-regression/cocotb/Makefile` does that. Then:

```python
from cocotbext.openpcie.core import RootComplex
from cocotbext.openpcie.core.framing import tlp_frame, tlp_unframe

rc = RootComplex()
port = rc.make_port().downstream_port
port.handle_tx = my_wire_tx          # frame each TLP/DLLP onto your wire
port.set_replay_timer(7500, "ns")    # 1.5 times Table 3-4, x1 Gen1, MPS 256
# from your wire: await port.ext_recv_tlp_bytes(*tlp_unframe(buf))
#                 port.ext_recv_dllp_bytes(raw6)
```

At the PIPE, the RC and an endpoint model each on a `PipeMac`:

```python
from cocotbext.openpcie.core import Device, MemoryEndpoint
from cocotbext.openpcie.core.ltssm import Ltssm, LtssmTiming
from cocotbext.openpcie.core.pipe import PipeMac, attach_port

lt = Ltssm("RC", downstream=True, lanes=1, gens=(1, 2), timing=LtssmTiming())
mac = PipeMac(lt, dut, "dn_")        # dut.dn_tx_data, dut.dn_phy_status, ...
attach_port(lt, rc.make_port().downstream_port)
cocotb.start_soon(mac.run(dut.pclk))
lt.change_speed(2)                   # once in L0
```

Two full examples:

- `5.sim-regression/cocotb/test_dll_rc.py` ties the RC to openCologne-PCIE's `mac_if` and injects link faults ([README](../../5.sim-regression/cocotb/README.md#faults)).
- `5.sim-regression/cocotb/test_pipe_ltssm.py` trains the RC and an EP model over two PIPE PHYs ([README](../../5.sim-regression/cocotb/README.md#ltssm)).

It needs cocotb 2.x; the Intel hard-IP models also need `cocotb-bus`.

Upstream's tests are not copied: its five suites take about 16 minutes in Icarus. All 91 tests pass on this copy.

## License and credit

**Thank you, Alex Forencich,** for cocotbext-pcie and cocotbext-axi. The copied files keep his copyright and the MIT license ([LICENSE](LICENSE)). Our new files are BSD-3-Clause, CHILI.CHIPS.LLC; each file says which in its SPDX header.
