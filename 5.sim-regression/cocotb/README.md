<!--
SPDX-FileCopyrightText: 2026 NK Verif Labs
SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC

SPDX-License-Identifier: BSD-3-Clause
-->

# Cocotb + cocotbext-openpcie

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

Relative paths start from the folder you run `make` in, also through `make -C`, `make sanity` and `make regression`. For example, from the repo root: `make -C 5.sim-regression cocotb DUT_FILELIST=my_ep/dut.f DUT_WRAPPER=my_ep/dut_trn_wrap.sv`. With `DUT_FILELIST`, `sim-all` runs `test_trn_rc`, the [LTSSM](#ltssm) suite, `pipe-bfm` ([endpoints at the PIPE](#endpoints-at-the-pipe)) and `pipe-rc` ([Root Complexes at the PIPE](#root-complexes-at-the-pipe)): the DLL suite and `pipe-ocp` wrap openCologne-PCIE's `dll_top`, so they are skipped.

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
- **`FC.*` rules:** `FC.INIT-ORDER`, `FC.INIT-MIN`, `FC.INIT-SAME`, `FC.INFINITE`, `FC.FORWARD`, `FC.RANGE`, `FC.UPDATE-PERIOD`, `FC.TLP-EARLY` (each side: no TLP before its own InitFC1s and an InitFC2, and from the partner InitFC1 or InitFC2 of all three types and an InitFC2, UpdateFC or TLP, 3.3.1; `test_fc_tlp_early_rule` checks the checker), `FC.CPL-INF`, `FC.RETURN`, `FC.EP-CREDITS`
- **The RC's link layer:** `cocotbext-openpcie`'s own. It checks LCRC and DLLP CRC, Naks a bad TLP, and replays on a Nak and on its replay timer (7.5 us, 1.5 times Table 3-4). The bridge only frames symbols and injects faults. The RC Acks one simulation step after a TLP (`max_latency_timer_steps` is `0`). `openCologne-PCIE` gets all `DL.*` and `FC.*` rules.

```bash
# All six suites: TRN, DLL, pipe, pipe-bfm, pipe-ocp, pipe-rc (also invoked by `make -C 5.sim-regression cocotb`)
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
- **Simulators:** Verilator, x1 (all twelve tests) and x4 (`PIPE_LANES=4`: train, speed change, packets), about 25 s and 15 s plus the builds. Not Icarus: `pipe_phy_core` imports `openPCIE_BFM_pkg.sv`, which declares pcieVHost's VPI tasks (`$vinit`, ...), and vvp will not run without VProc's VPI module.
- **Timeouts:** the spec's ms timeouts divided by 100; Detect.Quiet 2 µs, Recovery.RcvrLock and Configuration.Linkwidth.Start 20 µs (`TIMING`). Polling.Active stays above 1024 TS1 (65.5 µs). Recovery.Speed's 800 ns and 6 µs are the spec's.

<table>
<tr><th><sub>Test</sub></th><th><sub>What it does</sub></th></tr>
<tr><td><sub><code>test_train</code></sub></td><td><sub>No receiver for 20 µs: both stay in Detect. Then the whole training to L0 at 2.5 GT/s: Link number 1, lanes 0 to N-1</sub></td></tr>
<tr><td><sub><code>test_speed_change</code></sub></td><td><sub>The RC directs 5.0 GT/s, then the EP directs 2.5 GT/s; LinkUp held</sub></td></tr>
<tr><td><sub><code>test_gen1_partner</code></sub></td><td><sub>An EP of 2.5 GT/s only: the RC sees it in the TS and asks for no more; a retrain stays at 2.5 GT/s, no EIOS</sub></td></tr>
<tr><td><sub><code>test_retrain</code></sub></td><td><sub>Recovery directed by the RC, then by the EP; LinkUp held, no EIOS</sub></td></tr>
<tr><td><sub><code>test_gen2_fallback</code></sub></td><td><sub>A line that fails at 5.0 GT/s: both time out in Recovery.RcvrLock and fall back to 2.5 GT/s through Recovery.Speed; LinkUp held</sub></td></tr>
<tr><td><sub><code>test_link_down</code></sub></td><td><sub>The line cut in L0: Recovery, then Detect, as Recovery.RcvrLock gets no TS with the link's numbers (4.2.6.4.1); LinkUp 0; trained again once joined</sub></td></tr>
<tr><td><sub><code>test_rcvrlock_timeout</code></sub></td><td><sub>TS with the link's numbers in Recovery.RcvrLock, but never 8 in a row: both time out to Configuration, not Detect, and train to L0 again; LinkUp held (4.2.6.4.1)</sub></td></tr>
<tr><td><sub><code>test_recovery_idle_lanes</code></sub></td><td><sub>The <code>Ltssm</code> alone, x4 trained x2: Recovery.Idle goes back to Recovery.RcvrLock on a TS1 received there on a lane of the link, not on an old one of a lane outside it (4.2.6.4.4)</sub></td></tr>
<tr><td><sub><code>test_packets</code></sub></td><td><sub><code>RootComplex</code> enumerates a <code>MemoryEndpoint</code> over the link; writes and reads of 4 to 128 bytes, through a speed change to 5.0 GT/s and a Recovery under traffic</sub></td></tr>
<tr><td><sub><code>test_link_down_traffic</code></sub></td><td><sub>The line cut under traffic, to an endpoint of 4 PH credits with its UpdateFCs held after: the TLP queued before DL_Down is dropped; after it the RC sends no TLP before its InitFC1s, none past the new credits (3.2.1, 3.3.1, 2.6.1.2)</sub></td></tr>
<tr><td><sub><code>test_odd_packets</code></sub></td><td><sub>The EP's MAC sends PM DLLPs, a vendor DLLP and one of a reserved type: the RC counts and drops them, no answer (L1 is not modelled). Then a DLLP of 4 bytes, a TLP of 3 and a K symbol inside a TLP: framing errors, each a Receiver Error, the TLPs Nak'd (4.2.2.1, 3.5.3.1); L0 held</sub></td></tr>
<tr><td><sub><code>test_port_rules</code></sub></td><td><sub>A <code>Port</code> alone: a TLP 2048 behind NEXT_RCV_SEQ is a duplicate (3.5.3.1); an UpdateFC names its own VC; <code>Tlp.check()</code> finds a Length of 0 and a Configuration Request of 2 DW</sub></td></tr>
<tr><td><sub><code>test_replay_timer_hold</code></sub></td><td><sub>A <code>Port</code> alone: REPLAY_TIMER held 3 µs while the link trains goes off 3 µs later, not during the hold (3.5.2.1)</sub></td></tr>
<tr><td><sub><code>test_fc_wrap</code></sub></td><td><sub>300 posted writes of 256 bytes to an endpoint of 32 PH and 256 PD credits, its UpdateFCs held back 30 µs in every 40: the RC stops at the limit each time and goes on, past the wrap of the 8-bit and 12-bit credit fields (2.6.1); <code>FC.OVERFLOW</code> at the endpoint</sub></td></tr>
</table>

The rules, each judged on both MACs. Section numbers are PCIe 2.1.

<table>
<tr><th><sub>Rule</sub></th><th><sub>Section</sub></th><th><sub>What the MAC must do</sub></th></tr>
<tr><td><sub><code>PL.DETECT</code></sub></td><td><sub>4.2.6.1</sub></td><td><sub>TxDetectRx only in P1 with the transmitter idle; the transmitter on only in P0, after a detection found a receiver</sub></td></tr>
<tr><td><sub><code>PL.TS-FIELDS</code></sub></td><td><sub>4.2.4.1, 4.2.6.3</sub></td><td><sub>TS1/TS2: Data Rate Identifier bit 1 set, bits 0 and 3-5 0 (bit 6 is Autonomous Change or Selectable De-emphasis); speed_change only in Recovery; Training Control 0 but Disable Scrambling; Link and Lane PAD in Polling; the rates and N_FTS kept through a training. Numbers: the Downstream Port keeps its Link number and gives lane l the number l; the Upstream Port echoes what it gets</sub></td></tr>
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

**Planted bugs:** `make -C 5.sim-regression cocotb-mutants` also runs 18 in the LTSSM, `<bug>.<rc|ep>`, e.g. `no-eieos.ep`. Each breaks one rule in one model; the checker must name the rule and the model. All 18 are caught, in about 2 minutes. The list is in `run-mutants.sh`.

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
<tr><td><sub>pcieVHost-EP</sub></td><td><sub>✅ 3 tests, 4 line tests</sub></td><td><sub>✅ speed change</sub></td><td><sub>✅ 2 tests</sub></td><td><sub>✅ speed change</sub></td></tr>
<tr><td><sub>openCologne-EP</sub></td><td><sub>✅ 3 tests, the 9 of step 4c</sub></td><td><sub>not run: 2.5 GT/s only (<code>test_gen1_endpoint</code>)</sub></td><td><sub>not run: one lane</sub></td><td><sub>not run</sub></td></tr>
</table>

- **Lossless (`PL.LOSSLESS`):** no replay on the clean line, no Bad TLP or Bad DLLP at the RC; every TLP the RC sent taken once, in order (pcieVHost-EP's DLL tap), or no AER Correctable Error bits set (openCologne-EP).
- **Known findings:** logged, not failed (`KNOWN` in `test_pipe_ep.py`). openCologne-PCIE's MAC dropped TxElecIdle one PCLK before its first TS1: 8 data symbols (`PL.OS-ONLY`). Fixed in its PR #84 (`mac_top` holds TxElecIdle until a word starts with COM); until that merges the entry stays, and a run without the finding logs that it is gone.
- **Simulators:** Verilator: `pipe-bfm` about 30 s (x1) and 9 s (x4), `pipe-ocp` about 70 s (`test_hot_reset` alone 28 s: 2 ms of openCologne-PCIE's unscaled timer), plus the builds. Not Icarus: both run on `pipe_phy_core`, which needs VProc's VPI module (above).
- **Planted bugs:** six more in `run-mutants.sh`: a wrong Lane number echoed (`lane-num.ep`, both endpoints, `PL.TS-FIELDS`), the model's rate not reaching its MAC after a speed change (`rate.ep`, `PL.SPEED`), its EIEOS sent as four SKP Ordered Sets (`no-eieos.ep`, `PL.EIEOS`), and a TLP the RC drops at its PIPE (`drop.rc`, both, `PL.LOSSLESS`). All six are caught.

### Faults, resets and random traffic

Step 4c (issue #9): `test_pipe_ep_link.py`, in the same runs (`make pipe-ocp`; `make pipe-bfm` runs the five line tests at x1). Seeds are fixed (`SEED ?= 1`).

- **The line in cocotb** (`pipe_line.py`, `line_py=1` in `cocotb_pipe_link.sv`): it descrambles what it passes on, so it finds packets and SKP Ordered Sets. It flips bits, puts symbols without an 8b/10b code (`pipe_phy_core` turns them into decode errors), drops symbols, rewrites a DLLP with a good CRC, and adds or removes SKP symbols as an elastic buffer does (a lost symbol is made up at the next SKP Ordered Set).
- **The Root Port's registers drive the RC's LTSSM** (`attach_root_port()`): Secondary Bus Reset to Hot Reset, Link Disable to Disabled, Retrain Link to Recovery.
- **openCologne-EP counts:** AER's Correctable Error Status (7.10.5) and its link counters at A4h-ACh (`link_counters.sv`: code errors, Naks received, Recoveries, Replay Timer Timeouts, link downs), wired into the wrapper as in `pcie_core`. BAR0 is on `trn_mem_responder()`: memory with byte enables, Completions split at the 64-byte RCB and at MPS.

<table>
<tr><th><sub>Test</sub></th><th><sub>Sections</sub></th><th><sub>What it does</sub></th></tr>
<tr><td><sub><code>test_line_bit_flips</code></sub></td><td><sub>3.5.2.1, 3.5.3.1, 7.10.5</sub></td><td><sub>A bit flipped in 4 TLPs to the endpoint, in 3 CplDs from it, in a DLLP each way: one Nak per bad TLP each way, the replay, Bad TLP and Bad DLLP logged and counted; nothing lost</sub></td></tr>
<tr><td><sub><code>test_line_code_errors</code></sub></td><td><sub>4.2.1.3, 3.5.3.1, 7.10.5</sub></td><td><sub>Symbols without a code in 2 MemRds, an UpdateFC and Idle data to the endpoint, in 2 CplDs from it: each MemRd Nak'd, Receiver Error logged, each error counted once; the RC Naks the CplDs</sub></td></tr>
<tr><td><sub><code>test_line_dropped_symbols</code></sub></td><td><sub>4.2.3, 4.2.7, 3.5.3.1</sub></td><td><sub>A symbol lost in a MemWr and in a CplD: the rest descrambles wrong until the next SKP Ordered Set, which brings one SKP more; Naks and replays until the link is clean, LinkUp held, nothing lost</sub></td></tr>
<tr><td><sub><code>test_line_skp</code></sub></td><td><sub>4.2.7</sub></td><td><sub>SKP Ordered Sets of 5, 1, 4 and 2 SKP each way under traffic: no error, no Nak, nothing counted</sub></td></tr>
<tr><td><sub><code>test_line_rollover</code></sub></td><td><sub>3.5.2.1</sub></td><td><sub>openCologne-EP: one CplD bad four times. The RC Naks once, the endpoint's <code>REPLAY_TIMER</code> brings the rest; the fourth replay rolls <code>REPLAY_NUM</code> over: one Recovery, REPLAY_NUM Rollover logged, then the CplD</sub></td></tr>
<tr><td><sub><code>test_line_rollover_rc</code></sub></td><td><sub>3.5.2.1</sub></td><td><sub>Both endpoints: one MemWr bad four times toward the endpoint. It Naks once, the RC's <code>REPLAY_TIMER</code> brings the rest; the RC's fourth replay rolls its <code>REPLAY_NUM</code> over: one Recovery, then the MemWr; lossless</sub></td></tr>
<tr><td><sub><code>test_hot_reset</code></sub></td><td><sub>7.5.3.6, 4.2.6.11, 6.6.1, 7.4</sub></td><td><sub>openCologne-EP: Secondary Bus Reset. TS1 with Hot Reset both ways, LinkUp 0, Detect, L0 again (it leaves Hot Reset 2 ms after the last TS1 with it, unscaled); the registers reset, sticky ones kept; BAR0 works again</sub></td></tr>
<tr><td><sub><code>test_link_disable</code></sub></td><td><sub>7.8.7, 4.2.6.9</sub></td><td><sub>openCologne-EP: Link Disable. TS1 with Disable Link, EIOS, both transmitters idle; cleared, L0 again; the registers reset as after a Hot Reset</sub></td></tr>
<tr><td><sub><code>test_retrain_link</code></sub></td><td><sub>7.8.7, 7.8.8, 4.2.6.4</sub></td><td><sub>openCologne-EP: Retrain Link. One Recovery, Link Training 0 and DL_Active after; registers kept; lossless</sub></td></tr>
<tr><td><sub><code>test_random_traffic</code></sub></td><td><sub>2.2.9, 2.3.1.1, 2.3.2, 2.6.1, 7.8.4</sub></td><td><sub>openCologne-EP: MemWr and MemRd of 1 to 1024 bytes at any alignment, 4 reads in flight; MPS/MRRS 128/128, 256/512, 128/512, 256/256; the RC advertises 4 CplH and 32 CplD and holds its UpdateFCs back 5 to 20 µs at a time</sub></td></tr>
</table>

The rules, on top of those above. `PL.*` in `pl_checker.py`, the rest in the tests.

<table>
<tr><th><sub>Rule</sub></th><th><sub>Section</sub></th><th><sub>What must happen</sub></th></tr>
<tr><td><sub><code>PL.HOT-RESET</code></sub></td><td><sub>4.2.6.11</sub></td><td><sub>Hot Reset only in TS1 with Link and Lane numbers; an Upstream Port answers two received with its own within 64 symbols; EIOS, then Detect</sub></td></tr>
<tr><td><sub><code>PL.DISABLE</code></sub></td><td><sub>4.2.6.9</sub></td><td><sub>Disable Link only in TS1, 16 to 32 of them, then EIOS and electrical idle; an Upstream Port answers</sub></td></tr>
<tr><td><sub><code>PL.SKP-RX</code></sub></td><td><sub>4.2.7</sub></td><td><sub>SKP Ordered Sets of 1 to 5 SKP received with no error logged, no Nak</sub></td></tr>
<tr><td><sub><code>PL.RX-ERR</code></sub></td><td><sub>4.2.1.3, 7.10.5</sub></td><td><sub>A symbol without a code logged as a Receiver Error</sub></td></tr>
<tr><td><sub><code>DL.BAD-TLP</code>, <code>DL.BAD-DLLP</code></sub></td><td><sub>3.5.3.1, 3.5.2.1</sub></td><td><sub>One Nak per bad TLP (NAK_SCHEDULED), Bad TLP and Bad DLLP logged; both ends</sub></td></tr>
<tr><td><sub><code>DL.RX-ERR-NAK</code></sub></td><td><sub>3.5.3.1</sub></td><td><sub>A TLP lost to a receive error Nak'd, once; both ends</sub></td></tr>
<tr><td><sub><code>DL.ROLLOVER</code></sub></td><td><sub>3.5.2.1</sub></td><td><sub>A replay per bad copy (Nak or timeout); the fourth replay of one TLP retrains the link, logs REPLAY_NUM Rollover</sub></td></tr>
<tr><td><sub><code>LINK.CNT</code></sub></td><td><sub>openCologne-PCIE</sub></td><td><sub>A4h-ACh count what the test did: code errors, Naks the RC sent, the RC's Recoveries, link downs; kept through a reset</sub></td></tr>
<tr><td><sub><code>CFG.RESET</code></sub></td><td><sub>6.6.1, 7.4, 7.5.1.1, 7.8.4, 7.8.5, 7.10.5</sub></td><td><sub>After Hot Reset or Disabled: Command, BAR0, MSI Enable 0; Device Control to its defaults (MPS 128, MRRS 512); Device Status error bits 0; AER's sticky bits kept. A Recovery changes none</sub></td></tr>
<tr><td><sub><code>TL.CPL-TAG</code></sub></td><td><sub>2.3.2</sub></td><td><sub>Every Completion for a read in flight; every read completed</sub></td></tr>
<tr><td><sub><code>TL.CPL-ORDER</code></sub></td><td><sub>2.3.1.1</sub></td><td><sub>A read's Completions in address order</sub></td></tr>
<tr><td><sub><code>TL.CPL-FIELDS</code></sub></td><td><sub>2.2.9, 2.3.1.1, 2.2.2</sub></td><td><sub>IDs, TC, Attr, status; Byte Count the bytes left, Lower Address the first byte; all but the last end on the 64-byte RCB; none over MPS</sub></td></tr>
<tr><td><sub><code>TL.CPL-DATA</code></sub></td><td><sub>2.3.1.1</sub></td><td><sub>Each byte as the RC's writes left it</sub></td></tr>
<tr><td><sub><code>FC.OVERFLOW</code></sub></td><td><sub>2.6.1.2</sub></td><td><sub>No TLP past the credits the RC advertised</sub></td></tr>
</table>

`PL.EIOS` takes more EIOS than one at 2.5 GT/s when they fill the PIPE word: TxElecIdle takes whole words, and the transmitter must be idle 20 UI after the last (4.2.4.2). openCologne-EP sends two in its 8-symbol word; the RC model does the same.

- **Results:** all nine pass on openCologne-EP (`4a48449`), the four line tests on pcieVHost-EP at x1. openCologne-EP Nak'd every bad TLP once, replayed on its timer where the RC's NAK_SCHEDULED held back more Naks, counted each error once in A4h-ACh, reset and kept its registers as 7.4 says, and lost, doubled or reordered no TLP. Seen, not failed: it also Naks after a code error in Idle data, with no TLP lost (harmless: the Nak replays nothing new); it sends ERR_COR once Correctable Error Reporting is on (6.2.5).
- **Not run:** openCologne-EP at x4 or 5.0 GT/s (x1 Gen1 only), its DMA (`PLUS_DMA=0` in this build) and MPS 512 (`PLUS_MPS512B=0`). On pcieVHost-EP the rollover, reset and random-traffic tests (they read openCologne-PCIE's AER and counters and need its TRN responder). Hot Reset and Disabled of an Upstream Port (the cocotb endpoint does not model them, so our RC models are not tested for them).
- **Planted bugs:** 16 more in `run-mutants.sh`, one per new rule: a line fault left out on one wire (`flip.rc2ep`, `flip-dllp.ep2rc`, `code-tlp.rc2ep`, `code-cpl.ep2rc`), code errors sent as flipped bits (`code.rc2ep`), one code error more than counted (`code-extra.rc2ep`), added SKP symbols without a code (`skp-bad.rc2ep`), three bad copies instead of four (`rollover.ep2rc`), no Hot Reset echo (`hot-reset-echo.ep`, `cocotb_pipe_fault.sv`), a retrain for the Hot Reset (`no-reset.rc`), 8 TS1 with Disable Link (`disable-ts1.rc`), a CplD's Byte Count, data byte, tag or order wrong at the responder (`cpl-*.ep`), UpdateFC-Cpl forged 64 credits higher on the line (`fc-forge.rc2ep`). All 16 are caught.

## Root Complexes at the PIPE

Step 4a (issue #9): the other way round. A cocotb endpoint (`RcEp`, a `MemoryEndpoint` in a `Device`, on an `Ltssm` and a `PipeMac`) drives our Root Complexes at their PIPE, through the same `pipe_phy_core` pair and line. `test_pipe_rc.py`, `make pipe-rc`:

- **Artix-7-RC-model:** the BFM's RC model (`PIPExN__pcieVHost`, node 2, on `pipe_mac_adapter`), x1, x2 (`<test>-x2`) and x4 (`<test>-x4`). Its C code is built twice (`make -C .. userlib RC_SCRAMBLE=1 EP_EXPECT=cocotb/cocotb_ep_expect.h`): literal (`A7RC=1`) and the tester (`A7RC=0`). It runs its program once per simulation, so each test is a run of its own: `A7RC_CASE` picks the stage, `A7RC_RESULT_FILE` brings back its verdict. PCLK follows the RC's rate, as in `tb.sv`.
- **openPCIE's RC:** not run. It is the Artix-7 `PCIE_2_1` hard macro, whose encrypted model only XSIM runs, and cocotb has no XSIM support (no VPI). Its `RC=model` is the model above.

<table>
<tr><th><sub>Test</sub></th><th><sub>What it does</sub></th><th><sub>PCIe 2.1</sub></th></tr>
<tr><td><sub><code>test_rc_firmware</code></sub></td><td><sub>Literal, the lab RC's firmware: L0 at 2.5 GT/s, Recovery to 5.0 GT/s; Vendor and Device ID read, bus number captured, BAR0 sized with all ones and placed at 8000_0000h, Command Memory Space and Bus Master Enable; MWr32 and MRd32 at BAR0</sub></td><td><sub>4.2.6.4, 7.5.1, 2.2.6.2, 7.5.2.1, 7.5.1.1, 2.2.7</sub></td></tr>
<tr><td><sub><code>test_rc_dma</code></sub></td><td><sub><code>CASE=dma</code>, host CplDs of 64 bytes: the endpoint writes 48 blocks of 64 bytes to the RC's memory and reads them back, the RC holding its UpdateFCs; one 512-byte read the RC splits on its 64-byte RCB: Byte Count, Lower Address, data</sub></td><td><sub>2.2.9, 2.3.1.1, 2.4.1</sub></td></tr>
<tr><td><sub><code>test_rc_msi</code></sub></td><td><sub><code>CASE=msi</code>: the RC programs MSI and rings the doorbell; each ring a marker write, then the MSI; one at a 64-bit address; none with MSI Enable off</sub></td><td><sub>6.1.4, 7.7, 2.4.1</sub></td></tr>
<tr><td><sub><code>test_rc_mix</code></sub></td><td><sub><code>CASE=stress,mix</code>, MPS 128: random writes and reads of 1 to 512 bytes; the endpoint splits its Completions, the RC model judges them. Step 4c: also at x2 (<code>mix-x2</code>), judged against the x2 rows</sub></td><td><sub>2.3.1.1, 7.8.4, 3.5.2.1, 3.5.3.1</sub></td></tr>
<tr><td><sub><code>test_rc_downtrain</code></sub></td><td><sub>Step 4b. The firmware at x4, the endpoint's lanes 2-3 cut (<code>downtrain-x2</code>) or 1-3 (<code>downtrain-x1</code>): its Polling.Active ends at the 24 ms timeout (scaled) with the lanes that got 8 TS; the link trains x2 or x1 on lanes 0 up; the rest go electrically idle, on both sides; Link Status says the width</sub></td><td><sub>4.2.6.2.1, 4.2.6.3, 4.2.6.3.5, 7.8.8</sub></td></tr>
<tr><td><sub><code>test_rc_reversal</code></sub></td><td><sub>The firmware at x4, the lanes crossed on the line: the RC's lane 0 meets the endpoint's lane 3. The endpoint takes the Lane numbers 3 to 0 and reverses its lanes; packets start on logical lane 0</sub></td><td><sub>4.2.4.9.1, 4.2.6.3.2.2, 4.2.2</sub></td></tr>
<tr><td><sub><code>test_rc_polarity</code></sub></td><td><sub>The firmware at x4, lane 1's wires swapped toward the endpoint: it sees D21.5 in TS1, sets RxPolarity on that lane in Polling and trains x4</sub></td><td><sub>4.2.4.4, 4.2.6.2.3</sub></td></tr>
<tr><td><sub><code>test_rc_gen1_ep</code></sub></td><td><sub>The firmware at x1, an endpoint of 2.5 GT/s only: its TS and Link Capabilities say so; the RC directs no speed change, no Recovery.Speed, no EIOS; Link Status Gen1</sub></td><td><sub>4.2.4.1, 4.2.6.4.1, 7.8.6, 7.8.8</sub></td></tr>
<tr><td><sub><code>test_rc_reversal_rc</code></sub></td><td><sub>Step 4c. The tester's <code>CASE=msi</code> at x4, the lanes crossed on the line and an endpoint that keeps its own lane order (<code>EP_LANE_REV=0</code>): the RC reverses its lanes (<code>A7RC_LANE_REV=1</code>), its lane 0 is logical lane 3; packets start on logical lane 0; MSI works</sub></td><td><sub>4.2.4.9.1, 4.2.6.3, 4.2.2, 6.1.4</sub></td></tr>
<tr><td><sub><code>test_rc_gen2_fail</code></sub></td><td><sub>Step 4c. The firmware at x1 on a line that fails at 5.0 GT/s, Recovery.RcvrLock's 24 ms scaled to 20 µs on both sides (<code>A7RC_RCVRLOCK_US</code>): the speed change fails, both time out in Recovery.RcvrLock, go back to 2.5 GT/s through Recovery.Speed (EIOS, 6 µs idle) and reach L0 there; LinkUp held</sub></td><td><sub>4.2.6.4.1, 4.2.6.4.2, 4.2.4.2</sub></td></tr>
</table>

- **Both sides judged:** the RC model's checker (124 rules, profile full) judges the endpoint; a `pl_checker.py` sits on each MAC; the endpoint judges every TLP from the RC: Memory Space Enable, Max_Payload_Size, 4 KB, Byte Enables (7.5.1.1, 2.2.2, 2.2.7, 2.2.5) and the fields of each Completion (2.2.9, 2.3.1.1). Lossless: no replay, no Bad TLP or Bad DLLP.
- **Results:** all four pass at x1 and at x4, 2.5 then 5.0 GT/s, `mix` also at x2, and so do the four of step 4b and the two of step 4c. Not run: polarity toward the RC (its receiver inverts only with 8b/10b, `IFACE=serial`; `pipe_mac_adapter` has no RxPolarity). Verilator, about 10 to 35 s a test plus the builds, 16 runs in about 7 minutes. Not Icarus: the PHY needs VProc's VPI module (above).
- **Widths** (step 4c): the RC model's checker judges Ack latency (Tables 3-6/3-7) and the replay timer (Tables 3-4/3-5, three times it) by the trained width, x1, x2 or x4; so do its own replay timer (`pcievhost-speed.patch`) and Ack delay (112 symbol times at x2). Each run logs its row, e.g. `===> RC model: x2 link, the checker's Ack latency limit 128 / 179 symbol times at 2.5 / 5.0 GT/s`. `downtrain-x2` and `mix-x2` use it.
- **The RC's own lane reversal** (step 4c): the tester may reverse its lanes (`make -C .. userlib LANE_REV_RC=1`, or `A7RC_LANE_REV=1` at run time); the literal firmware never does, as the Artix-7 RC.
- **RC model shortcuts:** its PIPE checker allows two: 17 TS1 in Polling.Active (`SIM_FAST_TRAIN`, as the hard macro in simulation), and Recovery.Speed on the endpoint's EIOS after 31 TS2 with speed_change, where 4.2.6.4.3 asks 32 (`3.sw/ltssm/ltssm.c`, RcvrCfg).
- **The line** (`cocotb_pipe_link.sv`): lanes cut (`dead`), crossed (`swap_lanes`), or with their polarity swapped toward the endpoint (`inv_up`), which its PHY undoes while the MAC sets RxPolarity. `test_pipe_rc.py` sets them from `PIPE_DEAD`, `PIPE_CROSS` and `PIPE_INV`, and a line dead at 5.0 GT/s (`gen2_bad`) from `PIPE_GEN2_BAD`; `EP_GENS=1` makes the endpoint Gen1, `EP_LANE_REV=0` keeps its lane order.
- **Checker rules of step 4b** (`pl_checker.py`, both MACs): `PL.WIDTH`, lanes outside the link electrically idle in L0; `PL.STRIPE`, STP and SDP on logical lane 0; `PL.POLARITY`, no inverted TS after Polling. It takes the lane order from the Lane numbers the MAC sends.
- **Planted bugs:** four more in `run-mutants.sh`, each in what the RC sends: no EIEOS at 5.0 GT/s (`no-eieos.rc`, `PL.EIEOS`), Command without Bus Master Enable (`cmd-bme.rc`, `CFG.COMMAND`), a CplD's Lower Address off by 4 (`cpl-la.rc`, `TL.CPL-FIELDS`) and a CplD data byte flipped (`cpl-data.rc`, `TL.CPL-DATA`). Four in the endpoint's LTSSM, for step 4b: it never inverts a lane (`polarity.ep`, `PL.POLARITY`), it numbers its lanes reversed but sends in its own order (`reverse.ep`, `PL.STRIPE`), it keeps the lanes outside a narrower link on (`narrow.ep`, `PL.WIDTH`), its TS advertise 5.0 GT/s at a 2.5 GT/s endpoint (`gen1-ts.ep`, `PL.TS-FIELDS`). One for step 4c, in the endpoint's Data Link Layer: its Acks 680 ns late at x2 (`ack-late.ep`, `downtrain-x2`), over the x2 Ack latency limit at 5.0 GT/s with the link (626 ns), under x1's (844 ns), so only the x2 row catches it (`DL.ACK-LAT`, in the RC model's checker: its `**** CHECK` line). All nine are caught.
- **RC model bugs found in step 4b**, fixed in its patches: its descrambler and TS detection followed the last lane, so a lane in electrical idle broke the others, and Polling never ended (`codec.c`, now per lane, as 4.2.3 asks); Configuration took the highest lane that answered as the width, so a dead lane 2 still gave x4 (`ltssm.c`, now lanes 0 up); after a narrower Configuration it still striped packets over all its lanes (`SetLinkLanes()`, the lanes outside go electrically idle).
