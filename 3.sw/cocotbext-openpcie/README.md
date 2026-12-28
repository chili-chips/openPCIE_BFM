# cocotbext-openpcie

Our own copy of Alex Forencich's [cocotbext-pcie](https://github.com/alexforencich/cocotbext-pcie), the PCIE model for [cocotb](https://www.cocotb.org), with a link layer that works on the wire.

- **Based on:** upstream master [`4befa5e`](https://github.com/alexforencich/cocotbext-pcie/commit/4befa5e) (August 2026). Its `cocotbext/` is release 0.2.16 apart from the version number.
- **Imports as:** `cocotbext.openpcie`, so it lives next to a pip `cocotbext-pcie` without a clash.
- **Version:** `0.2.17+openpcie.1`.

## Why our own copy

Our cocotb benches drive an endpoint's Data Link Layer through its MAC interface, symbol by symbol. Upstream works on packet objects: it has no LCRC or DLLP CRC, no `REPLAY_TIMER`, and it raises `TODO` on a Nak. Our benches had a stand-in for these. Upstream has had no library change since September 2025, so the link layer now lives here, in the model.

## What we changed

- **Renamed:** package `cocotbext.pcie` to `cocotbext.openpcie`, loggers `cocotb.pcie.*` to `cocotb.openpcie.*`.
- **`core/framing.py` (new):** STP/SDP/END framing, `lcrc()`, `dllp_crc_ok()`.
- **`core/port.py`, `Port`:**
  - Nak: replays the retry buffer, oldest TLP first (PCIe 2.1, 3.5.2.1).
  - `REPLAY_TIMER`: `set_replay_timer(7500, "ns")` turns it on; off by default. It starts at the end of a TLP and restarts on an Ack that frees TLPs and on each replay. It replays on timeout.
  - `ext_recv_tlp_bytes(seq, tlp_bytes, lcrc)`: a bad LCRC drops the TLP and sends a Nak (3.5.3.1).
  - `ext_recv_dllp_bytes(raw)`: a bad DLLP CRC drops the DLLP.
  - `on_replay(reason)` hook, `tx_is_replay` while a replay is sent, and counters `replay_count`, `bad_tlp_count`, `bad_dllp_count`.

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

`5.sim-regression/cocotb/test_dll_rc.py` is a full example: it ties the RC to openCologne-PCIE's `mac_if` and injects link faults ([README](../../5.sim-regression/cocotb/README.md#faults)). It needs cocotb 2.x; the Intel and Xilinx hard-IP models also need `cocotbext-axi`.

Upstream's tests are not copied: its five suites take about 16 minutes in Icarus. All 91 tests pass on this copy.

## License and credit

**Thank you, Alex Forencich,** for cocotbext-pcie. The copied files keep his copyright and the MIT license ([LICENSE](LICENSE)). Our new files are BSD-3-Clause, CHILI.CHIPS.LLC; each file says which in its SPDX header.
