<!--
SPDX-FileCopyrightText: 2026 NK Verif Labs
SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC

SPDX-License-Identifier: BSD-3-Clause
-->

# Cocotb + cocotbext-pcie Step 1 (tl_top + trn_compat)

Drives openCologne-PCIE's Transaction Layer (`tl_top`) and 7-series TRN shim (`trn_compat`) with the `RootComplex` of [`cocotbext-openpcie`](../../3.sw/cocotbext-openpcie/README.md), our copy of Alex Forencich's `cocotbext-pcie` (`cocotb 2.x`). The Makefile puts it on `PYTHONPATH`; a pip `cocotbext-pcie` is not needed.

- **Tested `openCologne-PCIE` commit:** `e23a09b` (`6db7b0b` or newer: the TL's streams on `axis_if`; older commits need the wrappers before it)
- **Simulators:** Verilator (`--timing --timescale 1ns/10ps`, with scoped `cocotb_waivers.vlt` for upstream `tlp_rx.sv::h_ctx` `UNOPTFLAT`). Not Icarus: `openCologne-PCIE` uses SystemVerilog interface ports and unpacked structs in `csr_pkg.sv`.

## Tests

1. `test_enum_and_bar0_rw`: enumerates the endpoint, assigns `BAR0`, enables Memory Space + Bus Master, then writes and reads back BAR0 with 2 DWs and 1 DW.
2. `test_compare_with_rc_model` (Issue #9, Item 1b): runs `pcieVHost` (`make -C .. run SIM=verilator A7RC=1` with `RC_TLP_LOG=1`) and `cocotbext-openpcie` through the same Config + `BAR0` 1-DW `MWr32`/`MRd32` sequence. It prints every TLP each model sends and fails on any mismatch in `type`, `address`, `length` or `data`.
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

Relative paths start from the folder you run `make` in, also through `make -C`, `make sanity` and `make regression`. For example, from the repo root: `make -C 5.sim-regression cocotb DUT_FILELIST=my_ep/dut.f DUT_WRAPPER=my_ep/dut_trn_wrap.sv`. With `DUT_FILELIST`, `sim-all` runs `test_trn_rc`, the [LTSSM](#ltssm) suite and `pipe-bfm` ([endpoints at the PIPE](#endpoints-at-the-pipe)): the DLL suite and `pipe-ocp` wrap openCologne-PCIE's `dll_top`, so they are skipped.

## Unsupported Endpoint Features (as found at `openCologne-PCIE` `8393d36`, not rechecked since)

- **64-bit and prefetchable BARs:** Only 32-bit non-prefetchable `BAR0` (64 KB) and `BAR2` (`PLUS_BAR2_BURSTPIO`, 64 KB) are implemented; 64-bit BARs are absent, so prefetchable BARs are unsupported per PCIe 2.1 §7.5.2.1.
- **I/O requests, Type 1 Config, Locked Reads, and AtomicOps (`IORd`/`IOWr`, `CfgRd1`/`CfgWr1`, `MRdLk`, `AtomicOp`):** Not implemented on the endpoint; `tlp_rx_dispatch` returns `Cpl`/`CplLk` with `UR` status.
- **ECRC checking/generation (`TD`):** Digest length is accounted for during framing, but ECRC is not verified (`trn_recrc_err` is tied to `0` and `trn_tecrc_gen` is ignored).
- **Legacy INTx and multi-vector MSI:** Only single-vector MSI is supported (`cfg_interrupt_assert` and `cfg_interrupt_mmenable` have no ports).
- **ASPM L0s/L1:** Link Capabilities advertises `ASPM_NONE` because the MAC implements neither L0s nor L1.
- **Multiple Virtual Channels / Traffic Classes:** Only `VC0` is implemented.
- **TRN error/cut-through sidebands:** `trn_tsrc_dsc`, `trn_terrfwd`, `trn_tstr`, `trn_trem`, `trn_rerrfwd`, and `trn_rsrc_dsc` are unsupported (poisoned completions reach user logic unflagged, and TX length is decoded from the TLP header).

## Data Link Layer (`mac_if`) Tests (`test_dll_rc.py`)

This suite is `openCologne-PCIE`-specific. `cocotb_dll_tl_trn_wrap.sv` wraps its `dll_top` + `tl_top` + `trn_compat` at `mac_if` (tested at commit `e23a09b`). `test_dll_rc.py` bridges `cocotbext-openpcie`'s `RootComplex` / `Port` DLL to `mac_if` and runs `SideChecker` on **both** `openCologne-PCIE` and `cocotbext-openpcie` for:

- **`DL.*` rules:** `DL.DLLP-CRC`, `DL.DLLP-TYPE`, `DL.DLLP-RSVD`, `DL.LCRC`, `DL.SEQ`, `DL.ACK-SEQ`, `DL.ACK-LAT` (Table 3-7 Ack latency limit), `DL.NAK`, `DL.REPLAY` (`openCologne-PCIE`'s timeout replays within the `REPLAY_TIMER` limit, Table 3-4, -0%/+100%, plus 1 us), `DL.REPLAY-ORDER`, `DL.DUPLICATE`, `DL.BAD-TLP`
- **`FC.*` rules:** `FC.INIT-ORDER`, `FC.INIT-MIN`, `FC.INIT-SAME`, `FC.INFINITE`, `FC.FORWARD`, `FC.RANGE`, `FC.UPDATE-PERIOD`, `FC.TLP-EARLY`, `FC.CPL-INF`, `FC.RETURN`, `FC.EP-CREDITS`
- **The RC's link layer:** `cocotbext-openpcie`'s own. It checks LCRC and DLLP CRC, Naks a bad TLP, and replays on a Nak and on its replay timer (7.5 us, 1.5 times Table 3-4). The bridge only frames symbols and injects faults. The RC Acks one simulation step after a TLP (`max_latency_timer_steps` is `0`). `openCologne-PCIE` gets all `DL.*` and `FC.*` rules.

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
<tr><th><sub>Fault (test)</sub></th><th><sub>Expected reaction</sub></th><th><sub>openCologne-PCIE</sub></th><th><sub>cocotbext-openpcie</sub></th></tr>
<tr><td><sub>Bad LCRC, one bit flipped (<code>test_fault_bad_lcrc</code>)</sub></td><td><sub>The receiver drops the TLP, Naks the last good one and logs a Bad TLP; the sender replays from there (3.5.3.1, 3.5.2.1)</sub></td><td><sub>✅ Naks, logs Bad TLP, replays</sub></td><td><sub>✅ checks the LCRC, Naks, replays</sub></td></tr>
<tr><td><sub>Lost TLP, alone (<code>test_fault_dropped_tlp</code>)</sub></td><td><sub>The sender's <code>REPLAY_TIMER</code> runs out (Table 3-4: 4.99 to 9.98 us at x1 Gen1, Max_Payload_Size 256); it replays and logs a Replay Timer Timeout (3.5.2.1)</sub></td><td><sub>✅ replays 10.1 us after the TLP: its timer, 9.92 us, plus the transmit path; logs it</sub></td><td><sub>✅ replays on its <code>REPLAY_TIMER</code>, 7.5 us</sub></td></tr>
<tr><td><sub>Lost TLP, one after it (same test)</sub></td><td><sub>The receiver Naks the gap and logs a Bad TLP; the sender replays (3.5.3.1)</sub></td><td><sub>✅ Naks, logs Bad TLP</sub></td><td><sub>✅ Naks</sub></td></tr>
<tr><td><sub>Duplicate TLP, sent again after its Ack (<code>test_fault_duplicate</code>)</sub></td><td><sub>The receiver Acks it within the Ack latency limit and drops it (3.5.3.1)</sub></td><td><sub>✅ Acks, drops</sub></td><td><sub>✅ Acks, drops</sub></td></tr>
<tr><td><sub>Acks held for 15 us, then the newest sent (<code>test_fault_held_acks</code>)</sub></td><td><sub>The sender's <code>REPLAY_TIMER</code> runs out; it replays, oldest TLP first, and logs a Replay Timer Timeout; the late Ack frees the TLP (3.5.2.1)</sub></td><td><sub>✅ replays in order, logs it</sub></td><td><sub>✅ replays in order</sub></td></tr>
<tr><td><sub>Bad DLLP CRC, one bit flipped: an UpdateFC, then an Ack (<code>test_fault_bad_dllp_crc</code>)</sub></td><td><sub>The receiver drops it and logs a Bad DLLP; the next good one is taken. A dropped Ack ends in a timeout replay (3.5.2.1)</sub></td><td><sub>✅ logs Bad DLLP both times; replays after the bad Ack</sub></td><td><sub>✅ drops it; keeps its credit limit until the next good UpdateFC-P; replays after the bad Ack</sub></td></tr>
</table>

✅ as the spec says. Upstream `cocotbext-pcie` 0.2.16 lacks the RC's LCRC and DLLP CRC checks, `REPLAY_TIMER` and Nak replay; `cocotbext-openpcie` has them ([what we changed](../../3.sw/cocotbext-openpcie/README.md#what-we-changed)).

**Planted bugs:** `make -C 5.sim-regression cocotb-mutants` (also in `make regression`) runs each fault test with one bug planted, `<fault>.<wire>`, e.g. `held-ack.rc2ep`. The bug leaves the fault out on that wire, so the reaction it needs never comes (for `dup`: a new sequence number, so the receiver must take it). One more, `replay-timer.ep2rc`, narrows the endpoint's replay window to 1 to 1.5 times Table 3-4. The test must fail and name the rule and the model that should have reacted. All 15 are caught, in about 40 s. `SELFTEST_BUG=<name>[,<name>]` runs some; the list is in `run-mutants.sh`.

## LTSSM

The physical side of step 3 (issue #9, step 3b): `cocotbext-openpcie`'s LTSSM on a PIPE. `cocotb_pipe_link.sv` puts two PIPE MACs on their own `pipe_phy_core`, with the line between the PHYs. `test_pipe_ltssm.py` drives both MACs: the RC's (Downstream Port) and an EP model's (Upstream Port), each an `Ltssm` on a `PipeMac` ([what we changed](../../3.sw/cocotbext-openpcie/README.md#what-we-changed)). No endpoint RTL, so it needs no openCologne-PCIE: `make -C 5.sim-regression/cocotb pipe`.

- **Checker:** `pl_checker.py`, one per MAC. It sees only that MAC's PIPE signals and infers its LTSSM state from what it sends. So step 3c can put it on an endpoint's MAC.
- **Simulators:** Verilator, x1 (all seven tests) and x4 (`PIPE_LANES=4`: train, speed change, packets), about 25 s and 15 s plus the builds. Not Icarus: `pipe_phy_core` imports `openPCIE_BFM_pkg.sv`, which declares pcieVHost's VPI tasks (`$vinit`, ...), and vvp will not run without VProc's VPI module.
- **Timeouts:** the spec's ms timeouts divided by 100; Detect.Quiet 2 µs, Recovery.RcvrLock and Configuration.Linkwidth.Start 20 µs (`TIMING`). Polling.Active stays above 1024 TS1 (65.5 µs). Recovery.Speed's 800 ns and 6 µs are the spec's.

<table>
<tr><th><sub>Test</sub></th><th><sub>What it does</sub></th></tr>
<tr><td><sub><code>test_train</code></sub></td><td><sub>No receiver for 20 µs: both stay in Detect. Then the whole training to L0 at 2.5 GT/s: Link number 1, lanes 0 to N-1</sub></td></tr>
<tr><td><sub><code>test_speed_change</code></sub></td><td><sub>The RC directs 5.0 GT/s, then the EP directs 2.5 GT/s; LinkUp held</sub></td></tr>
<tr><td><sub><code>test_gen1_partner</code></sub></td><td><sub>An EP of 2.5 GT/s only: the RC sees it in the TS and asks for no more; a retrain stays at 2.5 GT/s, no EIOS</sub></td></tr>
<tr><td><sub><code>test_retrain</code></sub></td><td><sub>Recovery directed by the RC, then by the EP; LinkUp held, no EIOS</sub></td></tr>
<tr><td><sub><code>test_gen2_fallback</code></sub></td><td><sub>A line that fails at 5.0 GT/s: both time out in Recovery.RcvrLock and fall back to 2.5 GT/s through Recovery.Speed; LinkUp held</sub></td></tr>
<tr><td><sub><code>test_link_down</code></sub></td><td><sub>The line cut in L0: Recovery, Configuration, Detect, LinkUp 0; trained again once joined</sub></td></tr>
<tr><td><sub><code>test_packets</code></sub></td><td><sub><code>RootComplex</code> enumerates a <code>MemoryEndpoint</code> over the link; writes and reads of 4 to 128 bytes, through a speed change to 5.0 GT/s and a Recovery under traffic</sub></td></tr>
</table>

The rules, each judged on both MACs. Section numbers are PCIe 2.1.

<table>
<tr><th><sub>Rule</sub></th><th><sub>Section</sub></th><th><sub>What the MAC must do</sub></th></tr>
<tr><td><sub><code>PL.DETECT</code></sub></td><td><sub>4.2.6.1</sub></td><td><sub>TxDetectRx only in P1 with the transmitter idle; the transmitter on only in P0, after a detection found a receiver</sub></td></tr>
<tr><td><sub><code>PL.TS-FIELDS</code></sub></td><td><sub>4.2.4.1, 4.2.6.3</sub></td><td><sub>TS1/TS2: Data Rate Identifier bit 1 set, bits 0 and 3-6 0; speed_change only in Recovery; Training Control 0 but Disable Scrambling; Link and Lane PAD in Polling; the rates and N_FTS kept through a training. Numbers: the Downstream Port keeps its Link number and gives lane l the number l; the Upstream Port echoes what it gets</sub></td></tr>
<tr><td><sub><code>PL.TS-COUNT</code></sub></td><td><sub>4.2.6.2.1, 4.2.6.2.3, 4.2.6.3.5, 4.2.6.3.6, 4.2.6.4.3, 4.2.6.4.4</sub></td><td><sub>At least 1024 TS1 in Polling.Active; 16 TS2 sent after one received, before it leaves Polling.Configuration, Configuration.Complete or Recovery.RcvrCfg; 16 Idle data sent after one received, before its first packet</sub></td></tr>
<tr><td><sub><code>PL.TS-RX8</code></sub></td><td><sub>the same, 4.2.6.4.1</sub></td><td><sub>8 in a row received before it moves on: TS1/TS2 before its first TS2 in Polling and Recovery; TS2 before its Idle data; Idle data before its first packet</sub></td></tr>
<tr><td><sub><code>PL.OS-ONLY</code></sub></td><td><sub>4.2.6, 4.2.4.1</sub></td><td><sub>In Polling, Configuration and Recovery only whole ordered sets; Idle data only after its TS2. Out of electrical idle: a COM in the first word (symbols before it not judged); after an EIOS 2 symbols not judged (20 UI, TTX-IDLE-SET-TO-IDLE)</sub></td></tr>
<tr><td><sub><code>PL.L0-ONLY</code></sub></td><td><sub>4.2.6.5</sub></td><td><sub>TLPs and DLLPs only in L0</sub></td></tr>
<tr><td><sub><code>PL.SKP</code></sub></td><td><sub>4.2.7.1</sub></td><td><sub>SKP Ordered Sets at most 1538 Symbol Times apart (plus Max_Payload_Size + 28 with a packet between); in L0 one per 1180 at most, on average over the L0 period</sub></td></tr>
<tr><td><sub><code>PL.EIOS</code></sub></td><td><sub>4.2.4.2, 4.2.6.4.2, 4.2.6.4.3</sub></td><td><sub>EIOS only on the way to Recovery.Speed: after 32 TS2 with speed_change sent since one received, or after Recovery.RcvrLock timed out at 5.0 GT/s or a changed rate. One at 2.5 GT/s, two at 5.0. Then electrical idle until the partner is, and 800 ns longer (6 µs after a timeout)</sub></td></tr>
<tr><td><sub><code>PL.EIEOS</code></sub></td><td><sub>4.2.4.2</sub></td><td><sub>At 5.0 GT/s, an EIEOS before the first TS1 of Recovery.RcvrLock and Configuration, and at most 32 TS1/TS2 apart there and in Recovery.RcvrCfg, counted again from its first TS2 received (one TS of receive lag allowed)</sub></td></tr>
<tr><td><sub><code>PL.SPEED</code></sub></td><td><sub>4.2.6.4.2, 4.2.6.4.3</sub></td><td><sub>Rate changes only in Recovery.Speed, with the transmitter idle; up to 5.0 GT/s only after TS2 with speed_change both ways, both advertising 5.0 GT/s; then out of Recovery.Speed at 5.0 GT/s</sub></td></tr>
</table>

The tests also fail with a rule name when a link does not get where it should: `PL.LINK-UP` (L0 and its numbers), `PL.SPEED` (the new rate, the fallback), `PL.TIMEOUT` (back to Detect after the line was cut, 4.2.6.4.1, 4.2.6.3.1).

**Results:** all rules pass on both models, x1 and x4.

**Planted bugs:** `make -C 5.sim-regression cocotb-mutants` also runs 17 in the LTSSM, `<bug>.<rc|ep>`, e.g. `no-eieos.ep`. Each breaks one rule in one model; the checker must name the rule and the model. All 17 are caught, in about 2 minutes. The list is in `run-mutants.sh`.

## Endpoints at the PIPE

Step 3c (issue #9): the cocotb RC (`RootComplex` on an `Ltssm` and a `PipeMac`) drives our endpoints at their PIPE, as pcieVHost does, through the same `pipe_phy_core` pair and line as above. A `pl_checker.py` sits on each MAC. `test_pipe_ep.py`:

- **pcieVHost-EP:** the BFM's endpoint model (`PIPExN__pcieVHost` on `pipe_mac_adapter`), x1 and x4. `make pipe-bfm` builds its C code (`make -C .. userlib`, scrambling on: `EP_SCRAMBLE=1`) and links it in. No openCologne-PCIE needed.
- **openCologne-EP:** openCologne-PCIE's `mac_top`, `dll_top`, `tl_top` and `trn_compat` at their `pipe_if`, BAR0 on `trn_bar0_responder()`. `make pipe-ocp OC_RTL=...`; tested at `4a48449`.

<table>
<tr><th><sub>Test</sub></th><th><sub>What it does</sub></th></tr>
<tr><td><sub><code>test_train_rw</code></sub></td><td><sub>Training to L0, enumeration, BAR0 writes and reads back of 4 to 256 bytes; lossless</sub></td></tr>
<tr><td><sub><code>test_speed_change</code></sub></td><td><sub>pcieVHost-EP: the RC directs 5.0 GT/s from L0 under traffic, then 2.5 GT/s; LinkUp held, lossless</sub></td></tr>
<tr><td><sub><code>test_gen1_endpoint</code></sub></td><td><sub>openCologne-EP: it advertises 2.5 GT/s only; the RC asks for no more, a retrain stays at 2.5 GT/s, no EIOS</sub></td></tr>
<tr><td><sub><code>test_compare_with_rc_model</code></sub></td><td><sub>x1: Command write, MWr32 and MRd32 at BAR0, TLP by TLP against our pcieVHost RC (<code>make -C .. run A7RC=1</code>), as in step 1b</sub></td></tr>
</table>

<table>
<tr><th><sub>Endpoint</sub></th><th><sub>x1 2.5 GT/s</sub></th><th><sub>x1 5.0 GT/s</sub></th><th><sub>x4 2.5 GT/s</sub></th><th><sub>x4 5.0 GT/s</sub></th></tr>
<tr><td><sub>pcieVHost-EP</sub></td><td><sub>✅ 3 tests</sub></td><td><sub>✅ speed change</sub></td><td><sub>✅ 2 tests</sub></td><td><sub>✅ speed change</sub></td></tr>
<tr><td><sub>openCologne-EP</sub></td><td><sub>✅ 3 tests</sub></td><td><sub>not run: 2.5 GT/s only (<code>test_gen1_endpoint</code>)</sub></td><td><sub>not run: one lane</sub></td><td><sub>not run</sub></td></tr>
</table>

- **Lossless (`PL.LOSSLESS`):** no replay on the clean line, no Bad TLP or Bad DLLP at the RC; every TLP the RC sent taken once, in order (pcieVHost-EP's DLL tap), or no AER Correctable Error bits set (openCologne-EP).
- **Known findings:** logged, not failed (`KNOWN` in `test_pipe_ep.py`). openCologne-PCIE's MAC dropped TxElecIdle one PCLK before its first TS1: 8 data symbols (`PL.OS-ONLY`). Fixed in its PR #84 (`mac_top` holds TxElecIdle until a word starts with COM); until that merges the entry stays, and a run without the finding logs that it is gone.
- **Simulators:** Verilator: `pipe-bfm` about 15 s (x1) and 9 s (x4), `pipe-ocp` about 8 s, plus the builds. Not Icarus: both run on `pipe_phy_core`, which needs VProc's VPI module (above).
- **Planted bugs:** six more in `run-mutants.sh`: a wrong Lane number echoed (`lane-num.ep`, both endpoints, `PL.TS-FIELDS`), the model's rate not reaching its MAC after a speed change (`rate.ep`, `PL.SPEED`), its EIEOS sent as four SKP Ordered Sets (`no-eieos.ep`, `PL.EIEOS`), and a TLP the RC drops at its PIPE (`drop.rc`, both, `PL.LOSSLESS`). All six are caught.
