<!--
SPDX-FileCopyrightText: 2026 NK Verif Labs
SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC

SPDX-License-Identifier: BSD-3-Clause
-->

# Cocotb + cocotbext-pcie Step 1 (tl_top + trn_compat)

Drives openCologne-PCIE's Transaction Layer (`tl_top`) and 7-series TRN shim (`trn_compat`) with `cocotbext-pcie`'s `RootComplex` (`cocotb 2.x`).

- **Tested `openCologne-PCIE` commit:** `e23a09b` (`6db7b0b` or newer: the TL's streams on `axis_if`; older commits need the wrappers before it)
- **Simulators:** Verilator (`--timing --timescale 1ns/10ps`, with scoped `cocotb_waivers.vlt` for upstream `tlp_rx.sv::h_ctx` `UNOPTFLAT`). Not Icarus: `openCologne-PCIE` uses SystemVerilog interface ports and unpacked structs in `csr_pkg.sv`.

## Tests

1. `test_enum_and_bar0_rw`: enumerates the endpoint, assigns `BAR0`, enables Memory Space + Bus Master, then writes and reads back BAR0 with 2 DWs and 1 DW.
2. `test_compare_with_rc_model` (Issue #9, Item 1b): runs `pcieVHost` (`make -C .. run SIM=verilator A7RC=1` with `RC_TLP_LOG=1`) and `cocotbext-pcie` through the same Config + `BAR0` 1-DW `MWr32`/`MRd32` sequence. It prints every TLP each model sends and fails on any mismatch in `type`, `address`, `length` or `data`.
3. `test_backpressure` (Issue #9, Item 1c): random stalls on `trn_rdst_rdy` and `tx_ready` from a printed `SEED=` (`SEED ?= 1`), verified across 5 seeds.
4. `test_more_transactions` (Issue #9, Item 1d): every `MWr32`/`MRd32` length from 1 DW to `Max_Payload_Size` (64 DWs / 256 B); sub-DW and unaligned `first_be`/`last_be`; a 512 B read over several completions; an unmapped BAR address must return a `Cpl` with Unsupported Request (`UR`) status.

## Usage

Run `make -C 5.sim-regression cocotb OC_RTL=/path/to/openCologne-PCIE`.

- `OC_RTL` defaults to `$(HOME)/openCologne-PCIE`. The EP RTL comes from its `2.rtl/pcie_top.filelist` and `2.rtl/5.tlp/trn_compat.filelist`, rendered by its `4.build/hw_build/filelist.sh`, so it needs `f5931b2` or newer. A missing file fails with a message naming it.
- `make sanity` and `make regression` run `cocotb` too. They take `OC_RTL`, else the openCologne-PCIE checkout this BFM is a submodule of, else `~/openCologne-PCIE`.
- They print `SKIPPED` only without `cocotb-config` or any of these. They fail if `OC_RTL` is missing, or if `COCOTB=1` is passed and `cocotb` cannot start.
- openCologne-PCIE's `5.sim/run-regression.sh` runs it too, on its own RTL.

To test another endpoint without editing `test_trn_rc.py`, pass a file list and a TRN-port wrapper:

- `DUT_FILELIST=path/to/dut.f`: a plain list of RTL files. `#` and `//` comments are ignored, relative entries resolve against the `.f` file's folder, `-`/`+` flags are rejected. Overrides `OC_RTL`.
- `DUT_WRAPPER=path/to/dut_trn_wrap.sv`: instantiates the DUT with the TRN ports `test_trn_rc.py` expects (default `cocotb/cocotb_tl_trn_wrap.sv`; must not be empty).
- `TOPLEVEL=dut_trn_wrap`: the top module (default: the basename of `DUT_WRAPPER`).

Relative paths start from the folder you run `make` in, also through `make -C`, `make sanity` and `make regression`. For example, from the repo root: `make -C 5.sim-regression cocotb DUT_FILELIST=my_ep/dut.f DUT_WRAPPER=my_ep/dut_trn_wrap.sv`. With `DUT_FILELIST`, `sim-all` runs only `test_trn_rc`: the DLL suite below wraps openCologne-PCIE's `dll_top`, so it is skipped.

## Unsupported Endpoint Features (as found at `openCologne-PCIE` `8393d36`, not rechecked since)

- **64-bit and prefetchable BARs:** Only 32-bit non-prefetchable `BAR0` (64 KB) and `BAR2` (`PLUS_BAR2_BURSTPIO`, 64 KB) are implemented; 64-bit BARs are absent, so prefetchable BARs are unsupported per PCIe 2.1 §7.5.2.1.
- **I/O requests, Type 1 Config, Locked Reads, and AtomicOps (`IORd`/`IOWr`, `CfgRd1`/`CfgWr1`, `MRdLk`, `AtomicOp`):** Not implemented on the endpoint; `tlp_rx_dispatch` returns `Cpl`/`CplLk` with `UR` status.
- **ECRC checking/generation (`TD`):** Digest length is accounted for during framing, but ECRC is not verified (`trn_recrc_err` is tied to `0` and `trn_tecrc_gen` is ignored).
- **Legacy INTx and multi-vector MSI:** Only single-vector MSI is supported (`cfg_interrupt_assert` and `cfg_interrupt_mmenable` have no ports).
- **ASPM L0s/L1:** Link Capabilities advertises `ASPM_NONE` because the MAC implements neither L0s nor L1.
- **Multiple Virtual Channels / Traffic Classes:** Only `VC0` is implemented.
- **TRN error/cut-through sidebands:** `trn_tsrc_dsc`, `trn_terrfwd`, `trn_tstr`, `trn_trem`, `trn_rerrfwd`, and `trn_rsrc_dsc` are unsupported (poisoned completions reach user logic unflagged, and TX length is decoded from the TLP header).

## Data Link Layer (`mac_if`) Tests (`test_dll_rc.py`)

This suite is `openCologne-PCIE`-specific. `cocotb_dll_tl_trn_wrap.sv` wraps its `dll_top` + `tl_top` + `trn_compat` at `mac_if` (tested at commit `e23a09b`). `test_dll_rc.py` bridges `cocotbext-pcie`'s `RootComplex` / `Port` DLL to `mac_if` and runs `SideChecker` on **both** `openCologne-PCIE` and `cocotbext-pcie` for:

- **`DL.*` rules:** `DL.DLLP-CRC`, `DL.DLLP-TYPE`, `DL.DLLP-RSVD`, `DL.LCRC`, `DL.SEQ`, `DL.ACK-SEQ`, `DL.ACK-LAT` (Table 3-7 Ack latency limit), `DL.NAK`, `DL.REPLAY` (`openCologne-PCIE`'s timeout replays within the `REPLAY_TIMER` limit, Table 3-4, -0%/+100%, plus 1 us), `DL.REPLAY-ORDER`, `DL.DUPLICATE`, `DL.BAD-TLP`
- **`FC.*` rules:** `FC.INIT-ORDER`, `FC.INIT-MIN`, `FC.INIT-SAME`, `FC.INFINITE`, `FC.FORWARD`, `FC.RANGE`, `FC.UPDATE-PERIOD`, `FC.TLP-EARLY`, `FC.CPL-INF`, `FC.RETURN`, `FC.EP-CREDITS`
- **`cocotbext-pcie` RC N/A note:** upstream `cocotbext-pcie` has no Nak replay (`Port.handle_dllp` raises `TODO` on Nak), no `REPLAY_TIMER` and no wire framing (`STP`/`SDP`/`END`/`EDB`, LCRC, DLLP CRC). It Acks one simulation step after a TLP (`max_latency_timer_steps` is `0`). So on the RC side, `DL.REPLAY`, `DL.REPLAY-ORDER`, `DL.LCRC`, `DL.DLLP-CRC` and `DL.ACK-LAT` are **N/A** for `cocotbext-pcie`; a labelled bridge stub exercises them. It replays on a Nak and on its own replay timer (7.5 us, 1.5 times Table 3-4), drops a DLLP with a bad CRC, and Naks a TLP with a bad LCRC through `cocotbext-pcie`'s own Nak. `openCologne-PCIE` gets all `DL.*` and `FC.*` rules.

```bash
# Run both TRN and DLL suites (also invoked by `make -C 5.sim-regression cocotb`)
make -C 5.sim-regression/cocotb sim-all

# Run only the DLL suite with Verilator
make -C 5.sim-regression/cocotb sim DUT_WRAPPER=5.sim-regression/cocotb/cocotb_dll_tl_trn_wrap.sv COCOTB_TEST_MODULES=test_dll_rc SIM_BUILD=../work/cocotb_dll

# One fault test: add COCOTB_TEST_FILTER=test_fault_held_acks
```

### Faults

Five link faults, one test each (issue #9, step 2b). Each test injects its fault on the RC -> EP wire, then on the EP -> RC wire, and checks both ends. A different reaction fails the test and names the rule. Section numbers are PCIe 2.1. `openCologne-PCIE`'s error logging is read from its AER Correctable Error Status register (7.10.5).

<table>
<tr><th><sub>Fault (test)</sub></th><th><sub>Expected reaction</sub></th><th><sub>openCologne-PCIE</sub></th><th><sub>cocotbext-pcie</sub></th></tr>
<tr><td><sub>Bad LCRC, one bit flipped (<code>test_fault_bad_lcrc</code>)</sub></td><td><sub>The receiver drops the TLP, Naks the last good one and logs a Bad TLP; the sender replays from there (3.5.3.1, 3.5.2.1)</sub></td><td><sub>✅ Naks, logs Bad TLP, replays</sub></td><td><sub>✅ Naks; ⚠️ no LCRC check, the stub finds it; no replay on a Nak, the stub replays</sub></td></tr>
<tr><td><sub>Lost TLP, alone (<code>test_fault_dropped_tlp</code>)</sub></td><td><sub>The sender's <code>REPLAY_TIMER</code> runs out (Table 3-4: 4.99 to 9.98 us at x1 Gen1, Max_Payload_Size 256); it replays and logs a Replay Timer Timeout (3.5.2.1)</sub></td><td><sub>✅ replays 10.1 us after the TLP: its timer, 9.92 us, plus the transmit path; logs it</sub></td><td><sub>⚠️ no <code>REPLAY_TIMER</code>: the stub replays</sub></td></tr>
<tr><td><sub>Lost TLP, one after it (same test)</sub></td><td><sub>The receiver Naks the gap and logs a Bad TLP; the sender replays (3.5.3.1)</sub></td><td><sub>✅ Naks, logs Bad TLP</sub></td><td><sub>✅ Naks</sub></td></tr>
<tr><td><sub>Duplicate TLP, sent again after its Ack (<code>test_fault_duplicate</code>)</sub></td><td><sub>The receiver Acks it within the Ack latency limit and drops it (3.5.3.1)</sub></td><td><sub>✅ Acks, drops</sub></td><td><sub>✅ Acks, drops</sub></td></tr>
<tr><td><sub>Acks held for 15 us, then the newest sent (<code>test_fault_held_acks</code>)</sub></td><td><sub>The sender's <code>REPLAY_TIMER</code> runs out; it replays, oldest TLP first, and logs a Replay Timer Timeout; the late Ack frees the TLP (3.5.2.1)</sub></td><td><sub>✅ replays in order, logs it</sub></td><td><sub>⚠️ no <code>REPLAY_TIMER</code>: the stub replays</sub></td></tr>
<tr><td><sub>Bad DLLP CRC, one bit flipped: an UpdateFC, then an Ack (<code>test_fault_bad_dllp_crc</code>)</sub></td><td><sub>The receiver drops it and logs a Bad DLLP; the next good one is taken. A dropped Ack ends in a timeout replay (3.5.2.1)</sub></td><td><sub>✅ logs Bad DLLP both times; replays after the bad Ack</sub></td><td><sub>⚠️ no DLLP CRC check, the stub drops it; ✅ keeps its credit limit until the next good UpdateFC-P</sub></td></tr>
</table>

✅ as the spec says. ⚠️ `cocotbext-pcie` 0.2.16 lacks it: it works on packet objects, without LCRC, DLLP CRC or `REPLAY_TIMER`, and raises `TODO` on a Nak. The stub stands in, so the test still checks the other end.

**Planted bugs:** `make -C 5.sim-regression cocotb-mutants` (also in `make regression`) runs each fault test with one bug planted, `<fault>.<wire>`, e.g. `held-ack.rc2ep`. The bug leaves the fault out on that wire, so the reaction it needs never comes (for `dup`: a new sequence number, so the receiver must take it). One more, `replay-timer.ep2rc`, narrows the endpoint's replay window to 1 to 1.5 times Table 3-4. The test must fail and name the rule and the model that should have reacted. All 15 are caught, in about 40 s. `SELFTEST_BUG=<name>[,<name>]` runs some; the list is in `run-mutants.sh`.
