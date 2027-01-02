[![Stars](https://badgen.net/github/stars/chili-chips/openPCIE_BFM?label=Stars)](https://github.com/chili-chips/openPCIE_BFM/stargazers)
[![GitLab:Mirror](https://badgen.net/badge/GitLab/Mirror/08C)](https://gitlab.com/chili-chips/openPCIE_BFM)
[![License:GPL-3/BSD-3](https://badgen.net/badge/License/GPL-3%2FBSD-3/blue)](LICENSES)
[![REUSE:Compliant](https://badgen.net/badge/REUSE/Compliant/green)](REUSE.toml)
[![pcievhost:YES](https://badgen.net/badge/pcievhost/YES/green)](https://github.com/wyvernSemi/pcievhost)
[![VProc:YES](https://badgen.net/badge/VProc/YES/green)](https://github.com/wyvernSemi/vproc)
[![Verilator:Pass](https://badgen.net/badge/Verilator/Pass/green)](#self-test)
[![Icarus:no x4](https://badgen.net/badge/Icarus/no%20x4/orange)](#self-test)
[![XSIM:Pass](https://badgen.net/badge/XSIM/Pass/green)](#self-test)
[![JanusHDL:YES](https://badgen.net/badge/JanusHDL/YES/green)](#self-test)
[![selftest](https://github.com/chili-chips/openPCIE_BFM/actions/workflows/selftest.yml/badge.svg)](https://github.com/chili-chips/openPCIE_BFM/actions/workflows/selftest.yml)
[![cocotb:YES](https://badgen.net/badge/cocotb/YES/green)](https://www.cocotb.org)
[![WaveCrux:YES](https://badgen.net/badge/WaveCrux/YES/green)](https://wavecrux.app)
[![Verible:YES](https://badgen.net/badge/Verible/YES/green)](https://github.com/chipsalliance/verible)

# openPCIE_BFM

<div align="center">
  <img alt="openPCIE_BFM logo" width="25%" src="0.doc/artwork/openPCIE_BFM.hex.png">
</div>

A PCIE simulation model (bus functional model) for PIPE-based PCIE designs, built on **Simon Southwell's [pcieVHost](https://github.com/wyvernSemi/pcievhost) and [VProc](https://github.com/wyvernSemi/vproc)**. One model plays:
- **Root Complex** or **Endpoint**
- **x1** or **x4**
- **Gen1** or **Gen2**
- **PIPE** or **Serial Line**

Above the PIPE, it also **opens the Data Link and Transaction layers**: taps show every DLLP and TLP to waveform decoders and checkers, and a C API sends and checks transactions.

`Cross-checked with Xilinx/AMD PCIE_2_1 HM within Artix7 FPGAs`
> Simulated side by side with the PCIE_2_1 HM, our golden model

`Cross-checked with the` [`WaveCrux`](https://wavecrux.app) `Protocol Decoders`
> Ferrite's _PIPE_ and _Data Link Layer_ decoders and the _openPCIE TLP_ decoder read the same link in the waveform. Model and decoders were brought up together, each checking the other

To our knowledge, this makes openPCIE_BFM the first open-source PCIE transaction generator and protocol checker both calibrated against a silicon-proven PCIE hard macro and cross-checked by 3rd party protocol decoders.


### Ecosystem
A git submodule of [openPCIE](https://github.com/chili-chips/openPCIE) (Artix-7 Root Complex) and [openCologne-PCIE](https://github.com/chili-chips/openCologne-PCIE) (GateMate Endpoint).

<div align="center">
  <a href="https://github.com/chili-chips/openPCIE"><img width="13%" alt="openPCIE Root Complex project logo" src="0.doc/artwork/pcie2rootc.hex.png"></a>
  <a href="https://github.com/chili-chips/openCologne-PCIE"><img width="16%" alt="openCologne-PCIE project logo" src="0.doc/artwork/openCologne-PCIE.hex.png"></a>
</div>

### Made for portability

<table>
<tr><th><sub></sub></th><th><sub>Options</sub></th></tr>
<tr><td><sub>Role</sub></td><td><sub>Root Complex or Endpoint</sub></td></tr>
<tr><td><sub>Link</sub></td><td><sub>x1 or x4; Gen1 (2.5 GT/s) or Gen2 (5 GT/s)</sub></td></tr>
<tr><td><sub>Attach to</sub></td><td><sub>another model on the line, an RTL MAC (PHY side of PIPE) or a PIPE PHY (MAC side of PIPE): <a href="2.rtl/README.md#three-ways-to-attach-pcievhost">three ways</a></sub></td></tr>
<tr><td><sub>Simulators</sub></td><td><sub>Verilator, Vivado XSIM, JanusHDL (DPI-C); Icarus (VPI, x1)</sub></td></tr>
<tr><td><sub>FPGAs</sub></td><td><sub>AMD Artix-7 (openPCIE), Cologne Chip GateMate (openCologne-PCIE)</sub></td></tr>
</table>

### How is it made?!

<div align="center">
  <img alt="openPCIE_BFM block diagram: two pcieVHost nodes, the Artix-7 RC model and an Endpoint, each a C program on VProc over the pcieVHost C model and its HDL wrappers, joined by a PIPE link (optionally through pipe_mac_adapter and pipe_phy_core, or on the serial line); taps of both nodes at the Transaction, Data Link and PIPE layers feed the WaveCrux decoders" width="100%" src="0.doc/images/openPCIE_BFM.block-diagram.drawio.png">
</div>

What it adds to the upstream _pcieVHost_:

#### The Artix-7 RC model
> pcieVHost set up as the AMD `PCIE_2_1` root port, calibrated against the hard macro. It trains the link, runs the RC firmware's requests and checks the Endpoint against 124 rules of the PCIE spec.

<table>
<tr><th><sub>What it has</sub></th><th><sub>Count</sub></th><th><sub>Details</sub></th></tr>
<tr><td><sub>Checker rules, each with its PCIe 2.1 section; profiles lite (what a Linux host uses: 106) and full (all 124)</sub></td><td><sub>124</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">checkers</a>, <a href="3.sw/a7rc/README.md#profiles-lite-and-full">profiles</a></sub></td></tr>
<tr><td><sub>Host faults: 12 Data Link (<code>Faults()</code>), a framing error, a code error (serial line, or RxStatus 100 at the PIPE), a disparity error on the serial line, 6 Malformed TLPs (<code>Malformed()</code>), a Receiver Overflow; requests with the memory space off or AtomicOps (<code>UrState()</code>); SKP Ordered Sets of 1 to 5 SKP, TS cut short (<code>RxFaults()</code>); SKP Ordered Sets at every byte of the word, back to back, between TLPs and DLLPs (<code>SkpPhase()</code>); odd Completions to the endpoint's reads (<code>CplRx()</code>); MWr with a digest (TD 1), every posted header credit at once (<code>Digest()</code>)</sub></td><td><sub>31</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Stress stages: slow Acks, posted bursts, UpdateFCs held during the EP's DMA, speed changes, Recovery at random points, Recovery with bursts or the DMA in flight</sub></td><td><sub>6</sub></td><td><sub></sub></td></tr>
<tr><td><sub>Soak, on request: N reads at the highest rate, all 32 tags busy (<code>make SOAK=N</code>; 20000 reads, 16 a microsecond, about 10 min)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Silent-endpoint trigger, on request: BAR0 and BAR2 reads, all 32 tags busy, config reads of 00h-FFh among them, at random gaps and densely; every read checked, the endpoint must still answer (<code>make CFG_RACE=N</code>, <code>CASE=cfg-race</code>)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Config reads during the EP's DMA, on request: its writes and reads both ways, config reads steady, then in bursts; each completes within 50 us, the DMA data intact (<code>make CFG_DMA=N</code>, <code>CASE=cfg-dma</code>). With <code>CFG_DMA_C2H=1</code> the EP streams posted writes only, without pause: a Completion must not wait for writes queued after its request (<code>TL.CPL-WAIT</code>; limit <code>CFG_DMA_LIMIT_US</code>, default 50)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Rate sweep, on request: the same with the host ever slower, from the link's rate to about 60 MB/s; per pace the waits, min, mean and max, as a table and a CSV. Each within 50 us, or over it only below the limit the EP's TX queue sets: D2a's own (<code>make rate-sweep</code>, <code>4.build/rate-sweep.sh</code>)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Producer and consumer, on request: the EP writes data, then a flag, then counts it in a register; the RC reads the count at random, by BAR0 and config reads, Max_Payload_Size and host pace random. Each Completion's data is in memory, whole and right (<code>TL.ORDER-PC</code>; <code>make ORDER_PC=N</code>, <code>CASE=order-pc</code>)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Host writes into BAR0 during the EP's reads, on request: the DMA's MB/s alone, with the writes, and with D2a kept in the RC model (Completions behind a write waiting for credits); no deadlock, the data right, the slowdown reported (<code>make BAR_DMA=N</code>, <code>CASE=bar-dma</code>)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Host profiles: the host behind the RC, its CPU, its memory's read latency and Completion size (RCB), and the link it sets: <code>max_perf</code> (no host limit), <code>cm5_rpi</code> (fitted to a Raspberry Pi CM5 board), <code>linux_pc</code> (an x86 desktop, estimated) (<code>make RC_HOST=name</code>, <code>HOST_CPL_NS</code>, <code>HOST_CPL_BYTES</code>)</sub></td><td><sub>3</sub></td><td><sub><a href="3.sw/a7rc/README.md#host-profiles-the-host-behind-the-rc">host profiles</a></sub></td></tr>
<tr><td><sub>Recovery.Idle timeout, on request: the RC withholds Idle data, the EP must time out to Recovery.RcvrLock (<code>make IDLE_TO=1</code>; 2-4 ms more)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Line noise, on request: random symbols each way, reads outstanding; the EP must recover through Recovery, LinkUp held (<code>make NOISE=20</code>)</sub></td><td><sub>1</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stimulus</a></sub></td></tr>
<tr><td><sub>Stage goals: a stage that aims at a state says if it reached it; one that reached nothing fails <code>GOAL.&lt;stage&gt;</code>. Each run ends with a machine-readable <code>A7RC-RESULT v1</code> line</sub></td><td><sub>9</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">stage goals, result line</a></sub></td></tr>
<tr><td><sub>Mutants: broken EP models, each must fail its rule (<code>make mutants</code>; planted bugs: <code>make mutants SELFTEST_BUG=&lt;name&gt;</code>)</sub></td><td><sub>106</sub></td><td><sub><a href="3.sw/a7rc/README.md#drive-and-check">the checker against broken endpoints</a></sub></td></tr>
<tr><td><sub>Regression runs (<code>make regression</code>): 3 simulators (Verilator, Icarus, xsim) x 9 configurations (27), plus sim-match, regress (seeds 1-10), load, soak, cm5-soak, cfg-race, cfg-dma, cfg-c2h, rate-sweep, order-pc, bar-dma, bar-dma-slow, host-max_perf, host-cm5_rpi, host-linux_pc, idle-to, lock-to, lite, headers, cases, np-pass, bme-dma, d3-dma, txn-pend, aer, aer-off, cam, cam-fifo, the checker's legal corners (5), noise, noise-serial and the mutants</sub></td><td><sub>63</sub></td><td><sub><a href="5.sim-regression/run-regression.sh">regression</a></sub></td></tr>
<tr><td><sub>Sanity runs (<code>make sanity</code>): Verilator default, x4, PHY core, A7RC=1; Icarus x1; xsim; JanusHDL; the PIPE adapters' unit test (<code>make pipe-unit</code>)</sub></td><td><sub>8</sub></td><td><sub><a href="5.sim-regression/run-sanity.sh">sanity</a></sub></td></tr>
<tr><td><sub>PCIe 2.1 Endpoint requirements (chapters 2-7): 174 covered, 31 partly, 11 not covered, 32 n/a</sub></td><td><sub>248</sub></td><td><sub><a href="3.sw/a7rc/COVERAGE.md">coverage and gaps</a></sub></td></tr>
<tr><td><sub>Endpoint lessons: the rules endpoints most often break, each with its check; a bring-up order; the BER bound</sub></td><td><sub>39</sub></td><td><sub><a href="3.sw/a7rc/LESSONS.md">lessons</a></sub></td></tr>
</table>

#### Fixes and new features
> Gen2 speed change through Recovery, lane reversal and polarity, one electrical-idle rule with no X or Z, transaction taps, fault injection, coroutines in VProc (about 22 times faster), no `#` delays on register outputs (Verilator 2 to 3 times faster; [timescale and delays](2.rtl/README.md#timescale)). Details: [what we added or removed](1.upstream/README.md#pcievhost-what-we-added-or-removed), [the issues we fixed](1.upstream/README.md#simulation-issues).

#### PIPE adapters
> Our wrappers put the model on a PIPE link (x1 or x4) and show it at three layers to waveform decoders. They also act as the MAC or PHY side of a PIPE, handshakes included.

### pcieVHost
A PCIE C model on a VProc virtual processor, driving the lanes of a link. Its HDL side, wrapped for N PIPE lanes:

<div align="center">
  <img alt="PIPExN__pcieVHost: PcieVhost and the PIPE-to-symbol logic inside pcieVHostPipexN, its clocks, and the layer views from the taps" width="100%" src="0.doc/images/pcievhost-pipe-wrapper.drawio.png">
</div>

Its C side: user code calls the API; send and receive run through VProc to `pcieVHost.sv`:

<div align="center">
  <img alt="The pcieVHost C model: user code calls the API; the send path goes through the send queue, SendPacket and codec.c to VProc and pcieVHost.sv; the receive path through ExtractPhyInput to ProcessInput and ProcessOs; mem.c and displink.c; our patches and tap ports" width="100%" src="0.doc/images/pcievhost-architecture.drawio.png">
</div>

The API, configuration, display and limits: [pcieVHost summary](1.upstream/pcievhost-guide/README.md).

### Integration
How to attach, what it exposes, how to build: [integration notes](2.rtl/README.md).

**Transaction taps:** each node reports every TLP and DLLP it sends and receives, one per clock, under the names WaveCrux decoders bind to:

<div align="center">
  <img alt="Inside PIPEx1__pcieVHost, used by both sides: the pcieVHost C model writes each TLP and DLLP through VProc, in zero time, into four SV queues in pcieVHost.sv, which play them out one per clock on TlpTx/TlpRx/DllpTx/DllpRx ports; our wrapper turns them into dll_rx beats for a TL under test and into the names WaveCrux decoders auto-bind, next to the PIPE link" width="100%" src="0.doc/images/pcievhost-taps.drawio.png">
</div>

**VProc and mem_model:** a node's program runs on VProc; mem_model is one memory for the C API and every HDL instance:

<div align="center">
  <img alt="VProc, the HDL side of a node: Clk, Node, Interrupt and the Update handshake in; a memory-mapped bus (Addr, BE, WE, RD, DataOut, DataIn, WRAck, RDAck) and optional bursts out; our coroutine patch" width="49%" src="0.doc/images/vproc-component.drawio.png">
  <img alt="mem_model HDL component: a memory-mapped port, a write port, clk and rst_n on one side; burst write (tx_) and burst read (rx_) ports on the other" width="49%" src="0.doc/images/mem-model-component.drawio.png">
</div>

### File Structure

<table>
<tr><th><sub>Path</sub></th><th><sub>What</sub></th><th><sub>License</sub></th></tr>
<tr><td><sub><code>2.rtl/</code></sub></td><td><sub><a href="2.rtl/README.md">integration notes</a>: three ways to attach, taps, VProc and mem_model, timescale, build defines. Our SystemVerilog: <code>PIPExN__pcieVHost.sv</code> (x1/x4, Gen1/Gen2), <code>pcieVHostPipexN.sv</code> (our PIPE wrapper for N lanes, derived from upstream's <code>pcieVHostPipex1</code>), <code>PIPEx1__pcieVHost.sv</code> and <code>RCPIPEx1__pcieVHost.sv</code> (x1 Gen1), <code>pipe_mac_adapter.sv</code> (MAC side of PIPE), <code>pipe_phy_core.sv</code> (PHY side of PIPE), <code>pipe_x4_view.sv</code>; <code>openPCIE_BFM_pkg.sv</code>, what every model shares, in place of upstream's <code>`include</code> headers and macros; <code>bfm.filelist</code>, all of them in compile order</sub></td><td><sub>BSD-3-Clause; <code>pcieVHostPipexN.sv</code>, <code>openPCIE_BFM_pkg.sv</code> GPL-3.0-or-later</sub></td></tr>
<tr><td><sub><code>3.sw/a7rc/</code></sub></td><td><sub><a href="3.sw/a7rc/README.md">the Artix-7 RC model and its 124 rules</a>: <code>VUserMain2.cpp</code> (VProc node 2) with <code>host_dma.h</code>, <code>host_aer.h</code>, its checker <code>a7rc_check.cpp</code>, <code>ep_dma.h</code>, <code>ep_cam.h</code>, <code>ep_aer.h</code>, <code>ep_msi.h</code>, <code>ep_msg.h</code></sub></td><td><sub>BSD-3-Clause</sub></td></tr>
<tr><td><sub><code>3.sw/cocotbext-openpcie/</code></sub></td><td><sub><a href="3.sw/cocotbext-openpcie/README.md">our copy of Alex Forencich's cocotbext-pcie</a>, the cocotb RC model, with a wire-level link layer (LCRC and DLLP CRC checks, Nak and timer replay) and an LTSSM on a PIPE</sub></td><td><sub>MIT; our new files BSD-3-Clause</sub></td></tr>
<tr><td><sub><code>3.sw/ltssm/</code></sub></td><td><sub>the LTSSM helper both nodes link in: <code>ltssm.c</code> (ours), <code>ltssm.c.orig</code> (upstream), <code>ltssm-openpcie.patch</code></sub></td><td><sub>GPL-3.0-or-later</sub></td></tr>
<tr><td><sub><code>1.upstream/</code></sub></td><td><sub><a href="1.upstream/README.md">what we changed in upstream</a>, and the issues fixed</sub></td><td><sub>BSD-3-Clause</sub></td></tr>
<tr><td><sub><code>1.upstream/patches/</code></sub></td><td><sub>our changes to upstream: <code>pcievhost-taps.patch</code> (applied at import), <code>pcievhost-speed.patch</code>, <code>vproc-coroutine.patch</code>, <code>f_VProc.patch</code>, <code>f_mem_model.patch</code> (applied at build)</sub></td><td><sub>GPL-3.0-or-later</sub></td></tr>
<tr><td><sub><code>1.upstream/vip/</code></sub></td><td><sub>upstream copies: VProc, pcieVHost, mem_model (<a href="1.upstream/vip/README.md">versions</a>)</sub></td><td><sub>GPL-3.0-or-later</sub></td></tr>
<tr><td><sub><code>4.build/</code></sub></td><td><sub><code>vip-import.sh</code> (upstream to <code>1.upstream/vip/</code>), <code>build-vip.sh</code> (libraries and HDL), <code>regress.sh</code> (seeds), <code>wavecrux.py</code> (a run in WaveCrux at the first violation), <code>wavecrux-session.py</code> (a WaveCrux session for a dump), <code>lint.verible</code> (the lint rules)</sub></td><td><sub>BSD-3-Clause</sub></td></tr>
<tr><td><sub><code>5.sim-regression/</code></sub></td><td><sub>the self-test: the RC model against the Endpoint model, back to back; sanity and regression lists</sub></td><td><sub>BSD-3-Clause</sub></td></tr>
<tr><td><sub><code>1.upstream/pcievhost-guide/</code></sub></td><td><sub><a href="1.upstream/pcievhost-guide/README.md">how to configure and drive pcieVHost</a></sub></td><td><sub>GPL-3.0-or-later</sub></td></tr>
<tr><td><sub><code>0.doc/</code></sub></td><td><sub>the diagrams (<code>images/</code>, draw.io masters and PNGs) and logos (<code>artwork/</code>)</sub></td><td><sub>BSD-3-Clause; third-party logos their owners', the tool's user interface in a screenshot its owner's</sub></td></tr>
</table>

### Self-test

Two pcieVHost nodes on one PIPE link: the Artix-7 RC model (node 2) against an Endpoint model (node 1, `5.sim-regression/usercode/VUserMain1.cpp`). It passes when the RC model prints `RC MODEL RESULT: PASS` (link up, every request completed, 0 rule violations), the simulator exits 0 and the log has no `Fatal:` or `Error:` line. Sanity, regression and `regress` judge the same way.

```sh
cd 5.sim-regression
make run                  # Verilator (default); plain make runs too
make all                  # build only
make SIM=icarus run       # Icarus: x1 only (default or WRAP=x1)
make SIM=xsim run         # Vivado simulator
make SIM=janushdl run     # JanusHDL (jhdl)
make all-sims             # each simulator, one line each
make regress SEEDS=10     # the tester over seeds 1 to 10 (Verilator, Icarus)
make sanity               # the sanity list
make regression           # the regression list
make lint                 # Verible on our SystemVerilog (4.build/lint.verible)
make pipe-unit            # the PIPE adapters alone, no model (tb_pipe.sv)
make clean                # removes work/
cd ..
bash 4.build/run-fw-qa.sh            # cppcheck, clang-tidy on our C++ (qa-kit)
bash qa-kit/hygiene/run-hygiene.sh   # reuse, line endings, local paths, AI credits
```

The QA scripts are [qa-kit](qa-kit) (chili-qa-kit), the same in every repo. The C++ checks report only in CI until their findings are cleared (`FW_GATE_STEPS: none` in `fw-lite.yml`).

`make all-sims` runs all four on the default x1 Gen2 configuration; `make all-sims WRAP=x1` on the x1 wrappers.

Options: `LANES=1|4`, `GEN=1|2`, `PHY=none|core` (`core`: the RC model is the MAC of `pipe_mac_adapter.sv` over `pipe_phy_core.sv`), `WRAP=n|x1` (`x1`: the x1 Gen1 wrappers), `A7RC=0|1` (tester or literal), `SEED=N`. Everything goes to `work/` (git-ignored). Each option also works without `run`: `make SOAK=2000` builds and runs.

- **Sanity** (`make sanity`, after every change): 7 runs and `make pipe-unit`, about 3 minutes. Verilator default, `LANES=4`, `PHY=core`, `A7RC=1`; Icarus `WRAP=x1`; XSIM and JanusHDL default.
- **Regression** (`make regression`, before a push): Verilator, Icarus and XSIM in 9 configurations each (default, `WRAP=x1`, `WRAP=x1 A7RC=1`, `LANES=4`, `LANES=4 GEN=2`, `PHY=core`, `LANES=4 PHY=core`, `A7RC=1`, `GEN=1`), the same `===>` lines at `WRAP=x1` on all three, 10 seeds on Verilator; about 6 minutes. JanusHDL on request (`SIMS="verilator icarus xsim janushdl"`).
- **CI** (`selftest.yml`, every push and pull request): Verilator default, `LANES=4`, `LANES=4 GEN=2`, `PHY=core`, `A7RC=1` and `make pipe-unit`; Icarus default and `WRAP=x1`. XSIM needs a license and JanusHDL is slow: they stay in the local lists.
- Both lists end with [cocotb](5.sim-regression/cocotb/README.md#usage), when it is installed; the regression also runs its [fault tests' planted bugs](5.sim-regression/cocotb/README.md#faults).
- Runs that do not work yet (Icarus `LANES=4`, also with `GEN=2` or `PHY=core`) are listed as known. They don't fail the list, and pass it once fixed.

Results (WSL2 Ubuntu 26.04, run time without the build; `WRAP=x1` is x1 Gen1, `LANES=4` Gen1; 🟢 passes, 🟠 partly, 🔴 does not run). Within a column, every PASS prints the same `===>` lines (faults, rule counts, result):

<table>
<tr><th><sub>Simulator</sub></th><th><sub>default</sub></th><th><sub><code>WRAP=x1</code></sub></th><th><sub><code>LANES=4</code></sub></th><th><sub><code>PHY=core</code></sub></th></tr>
<tr><td><sub>🟢 Verilator 5.055</sub></td><td><sub>PASS, 1.9 s</sub></td><td><sub>PASS, 1.6 s</sub></td><td><sub>PASS, 2.5 s</sub></td><td><sub>PASS, 1.9 s</sub></td></tr>
<tr><td><sub>🟠 Icarus 14.0 (devel)</sub></td><td><sub>PASS, 10 s</sub></td><td><sub>PASS, 4.2 s</sub></td><td><sub>no: <a href="https://github.com/steveicarus/iverilog/issues/521">iverilog#521</a> (<code>pcieVHostPipexN.sv:141</code>)</sub></td><td><sub>PASS, its rules as immediate assertions: <a href="https://github.com/steveicarus/iverilog/issues/120">iverilog#120</a></sub></td></tr>
<tr><td><sub>🟢 Vivado XSIM 2026.2</sub></td><td><sub>PASS, 8.7 s</sub></td><td><sub>PASS, 8.4 s</sub></td><td><sub>PASS, 9.9 s</sub></td><td><sub>PASS, 11.0 s</sub></td></tr>
<tr><td><sub>🟢 JanusHDL 0.42.0</sub></td><td><sub>PASS, 56 s</sub></td><td><sub>PASS, 52 s</sub></td><td><sub>PASS, 94 s</sub></td><td><sub>PASS, 82 s</sub></td></tr>
</table>

**Open upstream issues behind the results above:**

<table>
<tr><th><sub>Tool</sub></th><th><sub>Issue</sub></th><th><sub>What</sub></th><th><sub>State</sub></th></tr>
<tr><td><sub>Icarus</sub></td><td><sub><a href="https://github.com/steveicarus/iverilog/issues/521">iverilog#521</a></sub></td><td><sub>a loop index on the outer dimension of a packed array (<code>LANES=4</code>)</sub></td><td><sub>open</sub></td></tr>
<tr><td><sub>Icarus</sub></td><td><sub><a href="https://github.com/steveicarus/iverilog/issues/120">iverilog#120</a></sub></td><td><sub>no SVA, <code>assert property</code>: <code>pipe_mac_adapter.sv</code> has its rules as immediate assertions there (<code>PHY=core</code>)</sub></td><td><sub>open (feature request)</sub></td></tr>
</table>

JanusHDL issues live in our repos: [Community Outreach](#community-outreach).

Needs gcc/g++, ar, make, patch, flock (util-linux), and the simulator. Icarus needs its `vpi_user.h`; XSIM finds Vivado via `XILINX_VIVADO`.

### Waveforms

`make WAVES=1 run` (any option, any simulator) also writes `work/waves/<SIM>.<config>.fst` and, but for `IFACE=serial` (its line model has no taps), a [WaveCrux](https://wavecrux.app) session, `work/waves/<SIM>.<config>.wavecrux`. Open the session (File > Open). It shows the link both ways, RC -> EP blue, EP -> RC orange: lane 0 at the PIPE (all four at `LANES=4`), the DLLPs and the TLPs, with Ferrite's PIPE and Data Link Layer decoders and the openPCIE TLP decoder. The LTSSM runs in C (`3.sw/ltssm`), so the PIPE decoder shows its ordered sets.

<div align="center">
  <img alt="WaveCrux Pro on the Verilator x1 Gen2 dump, at 155.5 us: the RC's first configuration read (CfgRd0, TLP seq 0, 18 symbols) goes down; the Endpoint answers with a CplD (ID 0x000214FC, 22 symbols), then Ack seq 0 and UpdateFC; the same exchange at the PIPE, Data Link and Transaction layers, RC to EP blue, EP to RC orange" width="100%" src="0.doc/images/wavecrux.cfgrd-cpld.png">
</div>

The first configuration read of a run, at 155.5 µs: `CfgRd0` down, `CplD` up 48 ns later, then the Endpoint's `Ack` and `UpdateFC`, decoded at all three layers.

A session binds by signal number, which differs between simulators, so each FST gets its own (`4.build/wavecrux-session.py`). The two next to the Makefile fit Verilator's default and `LANES=4` dumps: `tb.x1g2.TLP-DLL-PIPE.wavecrux`, `tb.x4g1.TLP-DLL-PIPE.wavecrux`. Needs `fst2vcd` (GTKWave), and `vcd2fst` for XSIM and JanusHDL, which write VCD.

### How to use it in your project

Add it as a submodule, e.g. at `5.sim/openPCIE_BFM`:

```sh
git submodule add https://github.com/chili-chips/openPCIE_BFM.git 5.sim/openPCIE_BFM
```

Then, as `5.sim-regression/Makefile` does:

1. Build the VIP once: `VIP_DIR=$(VIP_PATCH=<bfm>/1.upstream/patches/pcievhost-speed.patch VPROC_PATCH=<bfm>/1.upstream/patches/vproc-coroutine.patch bash <bfm>/4.build/build-vip.sh)`. It prints the directory with `lib/` (DPI-C: `libcosimlnx.a`, `libpcielnx.a`; VPI: `libcosimica.a`, `libpcieica.a`), `include/`, `hdl/` and `vip.filelist`.
2. Compile your node programs with `3.sw/ltssm/ltssm.c` and, for the RC model, `3.sw/a7rc/VUserMain2.cpp` and `3.sw/a7rc/a7rc_check.cpp`. Defines: `-DVPROC -DEXCLUDE_LTSSM`, plus `-DVPROC_SV` (Verilator, XSIM, JanusHDL) or `-DICARUS`.
3. Compile `-F <bfm>/2.rtl/bfm.filelist` first (the models, `openPCIE_BFM_pkg.sv` at the top), then `-F $VIP_DIR/vip.filelist` (the VIP's HDL, which imports the package). Paths are relative to each list, comments are `//`; `4.build/filelist.sh` renders them as absolute paths. No include path, no defines, any top-module name. Pass the timescale on the command line ([per simulator](2.rtl/README.md#timescale)).
4. Your project keeps its own test benches, socket wrappers around these models, Endpoint programs and waveform views of the DUT.

Another Endpoint tells the RC model what to expect with `-DA7RC_EP_EXPECT='"file.h"'` (IDs and BAR sizes; see `3.sw/a7rc/VUserMain2.cpp`).

#### License

Three licenses, per file (`REUSE.toml`, `LICENSES/`; `reuse lint` passes):

- **GPL-3.0-or-later:** pcieVHost, VProc and mem_model (`1.upstream/vip/`), our changes to them (`1.upstream/patches/`, `3.sw/ltssm/`), `2.rtl/pcieVHostPipexN.sv`, `2.rtl/openPCIE_BFM_pkg.sv`, `1.upstream/pcievhost-guide/`.
- **MIT:** Alex Forencich's cocotbext-pcie in `3.sw/cocotbext-openpcie/`, with our changes to his files.
- **BSD-3-Clause:** everything else: the wrappers and adapters in `2.rtl/`, the RC model (`3.sw/a7rc/`), tools, self-test.

Not open-licensed: the third-party logos in `0.doc/artwork/`, and the tool screenshots (`0.doc/images/wavecrux.*.png`), whose user interface stays its owner's (`LICENSES/LicenseRef-Screenshot.txt`).

#### Credits and Acknowledgments

**This model stands on Simon Southwell's work.** pcieVHost (the PCIE link model: LTSSM, Data Link and Transaction layers, the C API), VProc (the virtual processor that runs C programs against HDL) and mem_model (the sparse memory model) are his, GPL-3.0-or-later. We carry copies with our changes; upstream stays the reference for the model and its manual. His help on _openPCIE_ and _openCologne-PCIE_ made a world of difference. Thank you, Simon!

<div align="center">
  <a href="https://github.com/wyvernSemi"><img width="15%" alt="wyvernSemi logo" src="0.doc/artwork/wyvernSemi-logo-rounded.png"></a>
</div>

**WaveCrux, by Ferrite Engineering, is our second pair of eyes.** Its PIPE and Data Link Layer decoders read every link this model drives, independently of it. They fixed the decoder timing in WaveCrux 1.0.1 on our report, wrote the PIPE, Data Link Layer and serial-line decoders for openPCIE and openCologne-PCIE, and host our TLP decoder in [wavecrux-decoders](https://github.com/Ferrite-Engineering/wavecrux-decoders). Thank you, Ferrite!

<div align="center">
  <a href="https://wavecrux.app"><img width="30%" alt="WaveCrux logo" src="0.doc/artwork/WaveCrux.logo.png"></a>
</div>

The PIPE adapters and the Artix-7 RC model are by Chili.CHIPS, as volunteer work. They were proven in the test jigs of our two PCIE projects, both sponsored by [NLnet](https://nlnet.nl):

- [openPCIE](https://github.com/chili-chips/openPCIE): the RC model against the AMD `PCIE_2_1` hard macro, at x1 and x4, Gen1 and Gen2.
- [openCologne-PCIE](https://github.com/chili-chips/openCologne-PCIE): the RC model against an open-source GateMate Endpoint, at the PIPE and on the serial line.

Used outside them too: the [GateMate port of pci_eerie](https://github.com/goran-mahovlic/pci_eerie/tree/gatemate-w8/gatemate) (Goran Mahovlić, Intergalaktik), on the serial line with [openSERDES_BFM](https://github.com/chili-chips/openSERDES_BFM). The rules found four bugs in that Endpoint before its first link on the board ([post, 2026-11-19](https://lnkd.in/p/gkBUxmdS)):

<table>
<tr><th><sub>Rule</sub></th><th><sub>Found</sub></th><th><sub>State</sub></th></tr>
<tr><td><sub><code>PL.SKP</code></sub></td><td><sub>two SKP Ordered Sets per interval (64-bit PIPE word alignment)</sub></td><td><sub>fixed</sub></td></tr>
<tr><td><sub><code>FC.UPDATE-PERIOD</code></sub></td><td><sub>UpdateFC every 48 µs: the timer assumed a 62.5 MHz clock</sub></td><td><sub>fixed</sub></td></tr>
<tr><td><sub><code>FC.INIT-ORDER</code></sub></td><td><sub>InitFC1 to InitFC2: the type counter not restarted (upstream pci_eerie)</sub></td><td><sub>fixed</sub></td></tr>
<tr><td><sub><code>DL.ACK-LAT</code></sub></td><td><sub>Ack latency 3288 ns under load, limit 2588 ns</sub></td><td><sub>open: the likely cause of its data errors under load on the board</sub></td></tr>
</table>

The RC model is calibrated against the AMD (Xilinx) 7 Series `PCIE_2_1` hard macro and its user guide, [UG477](https://docs.xilinx.com/v/u/en-US/ug477_7Series_IntBlock_PCIe). We measured its link training, timing and requests on the hard macro and modelled them.

#### References

- [pcieVHost](https://github.com/wyvernSemi/pcievhost), Simon Southwell: the PCIE model, and its [manual](https://github.com/wyvernSemi/pcievhost/blob/master/doc/pcieVHost.pdf)
- [VProc](https://github.com/wyvernSemi/vproc), Simon Southwell: the virtual processor co-simulation element
- [mem_model](https://github.com/wyvernSemi/mem_model), Simon Southwell: the sparse memory model
- [PCI Express Primer](http://www.anita-simulators.org.uk/wyvernsemi/articles/pci_express.pdf), Simon Southwell
- [openPCIE](https://github.com/chili-chips/openPCIE) and [openCologne-PCIE](https://github.com/chili-chips/openCologne-PCIE): the projects this model came from
- [WaveCrux](https://wavecrux.app) and [wavecrux-decoders](https://github.com/Ferrite-Engineering/wavecrux-decoders), Ferrite Engineering: the waveform viewer and the PCIE protocol decoders we cross-check with
- AMD (Xilinx) [UG477](https://docs.xilinx.com/v/u/en-US/ug477_7Series_IntBlock_PCIe): 7 Series FPGAs Integrated Block for PCI Express, the `PCIE_2_1` hard macro the RC model is calibrated against
- [pci_eerie](https://github.com/regymm/pci_eerie), regymm: open-source PCIE EP core, plug-and-play compatible with the Xilinx `PCIE_2_1` HM; and its [GateMate port](https://github.com/goran-mahovlic/pci_eerie/tree/gatemate-w8/gatemate), Goran Mahovlić
- [cocotbext-pcie](https://github.com/alexforencich/cocotbext-pcie), Alex Forencich: a PCIE transaction-level model for cocotb (Python), the base of our `3.sw/cocotbext-openpcie`
- [ngscopeclient](https://www.ngscopeclient.org): open-source signal analysis for oscilloscopes and logic analyzers, with protocol decoders

---
---
# Community Outreach

**Contributions upstream**: issues, ideas, offers and test cases, open and closed. Thanks to the maintainers who took them on. The open ones in detail: [Self-test](#self-test). Earlier issues, from the openPCIE work: [openPCIE](https://github.com/chili-chips/openPCIE#community-outreach).

<table>
<tr><th><sub>Tool</sub></th><th><sub>Contribution</sub></th><th><sub>What</sub></th><th><sub>State</sub></th></tr>
<tr><td><sub>Icarus Verilog</sub></td><td><sub><a href="https://github.com/steveicarus/iverilog/issues/1789">iverilog#1789</a>, ours <a href="https://github.com/chili-chips/openPCIE_BFM/issues/2">#2</a></sub></td><td><sub>an <code>automatic</code> variable in a static <code>always</code> block (<code>PIPExN__pcieVHost.sv:104</code>)</sub></td><td><sub>closed (fixed in our Icarus build <code>837b0c0e5</code>)</sub></td></tr>
<tr><td><sub>JanusHDL</sub></td><td><sub><a href="https://github.com/chili-chips/openPCIE_BFM/issues/1">#1</a></sub></td><td><sub>0.17.0: a size cast by a parameter, <code>W'(x)</code>, at run time (<code>LANES=4</code>)</sub></td><td><sub>closed (fixed in 0.20.0)</sub></td></tr>
<tr><td><sub>JanusHDL</sub></td><td><sub><a href="https://github.com/chili-chips/openCologne-PCIE/issues/1">openCologne-PCIE#1</a></sub></td><td><sub>0.17.0: no assertions yet; a labelled one gives a parse error (<code>PHY=core</code>)</sub></td><td><sub>assertions fixed in 0.18.0; the issue stays open for other items</sub></td></tr>
<tr><td><sub>JanusHDL</sub></td><td><sub><a href="https://github.com/chili-chips/openPCIE_BFM/issues/3">#3</a></sub></td><td><sub>0.17.0: no command-line default timescale; <code>+timescale+</code> ignored: always 1ns/1ps</sub></td><td><sub>closed (fixed in 0.21.0)</sub></td></tr>
<tr><td><sub>JanusHDL</sub></td><td><sub><a href="https://github.com/chili-chips/openPCIE_BFM/issues/5">#5</a></sub></td><td><sub>0.21.0: <code>$fell</code> after a <code>disable iff</code> reset compares with a stale value (<code>PHY=core</code>)</sub></td><td><sub>closed (fixed in 0.22.0)</sub></td></tr>
<tr><td><sub>Verilator</sub></td><td><sub><a href="https://github.com/verilator/verilator/issues/9240">verilator#9240</a>, ours <a href="https://github.com/chili-chips/openPCIE_BFM/issues/4">#4</a></sub></td><td><sub>a time literal finer than the time precision is not rounded (<code>1ps</code> at 1ns/10ps); our clocks no longer depend on it</sub></td><td><sub>closed: Verilator keeps the literal, as XSIM does, and now warns (<code>TIMEPRECTRUNC</code>, on master, not yet released)</sub></td></tr>
<tr><td><sub>LitePCIe</sub></td><td><sub><a href="https://github.com/enjoy-digital/litepcie/issues/271">litepcie#271</a></sub></td><td><sub>offer: this model and its checker as LitePCIe's open Root Complex for simulation, with openCologne-PCIE's GateMate soft PHY</sub></td><td><sub>open</sub></td></tr>
</table>

JanusHDL has no public tracker (closed source, so it can read encrypted IP): its issues are in our repos, under the [`JanusHDL` label](https://github.com/issues?q=org%3Achili-chips+label%3AJanusHDL).

A sampler of relevant posts:
- [2026-11-19, LinkedIn (pci_eerie)](https://lnkd.in/p/gkBUxmdS)
- [2026-11-20, LinkedIn (End2End sim of PCIE link between Lattice and GateMate)](https://lnkd.in/p/gpXvyHxD)

<div align="center">
  <img width="80%" alt="Lab view of a solid End2End sim" src="0.doc/images/lab-view-of-solid-end2end-sim.png">
</div>

---
---
# Opensource Tooling

The model is **`purposely designed to run on open-source and/or free simulators`**. We are grateful to their developers, maintainers and users. We also want to give them first-hand feedback and a solid regression jig. Vivado XSIM serves as the reference point.

<div align="center">
  <a href="https://www.veripool.org/verilator"><img width="25%" alt="Verilator logo" src="0.doc/artwork/Verilator.logo.png"></a>
  <a href="https://github.com/steveicarus/iverilog"><img width="10%" alt="Icarus Verilog logo" src="0.doc/artwork/Icarus-Verilog.logo.png"></a>
  <a href="https://que.no/janushdl"><img width="25%" alt="JanusHDL logo" src="0.doc/artwork/JanusHDL.logo.png"></a>
  <a href="https://www.cocotb.org"><img width="15%" alt="cocotb logo" src="0.doc/artwork/cocotb.logo.png"></a>
</div>

<div align="center">
  <a href="https://github.com/chipsalliance/verible"><img width="18%" alt="Verible logo" src="0.doc/artwork/Verible.logo.png"></a>
</div>

- **Simulators and Linters**: [Verilator](https://www.veripool.org/verilator), [Icarus Verilog](https://github.com/steveicarus/iverilog), [JanusHDL](https://que.no/janushdl/), Vivado XSIM
- **Python Testbenches**: [cocotb](https://www.cocotb.org), with [cocotbext-openpcie](3.sw/cocotbext-openpcie/README.md) as the RC model
- **Waveforms, Protocol Decoders, Checkers**: [WaveCrux](https://wavecrux.app)
- **Neat Formatting, Lint**: [Verible](https://github.com/chipsalliance/verible), `make lint` in `5.sim-regression`

---
## GenAI

Parts of this repo were made with GenAI tools <img alt="Claude" height="16" src="https://cdn.simpleicons.org/claude/D97757">, guided and supervised by flesh-and-blood developers.

We, the human devs, are fully responsible for any shortfalls you find.

---
## Star and cite

If this project helps your work, give it a ⭐ and cite it 📚:

> Chili.CHIPS (2026). *openPCIE_BFM: a PCIe protocol-stack generator and checker for open-source simulators*. https://github.com/chili-chips/openPCIE_BFM

```bibtex
@software{openpcie_bfm,
  author = {{Chili.CHIPS}},
  title  = {openPCIE_BFM: a PCIe protocol-stack generator and checker for open-source simulators},
  year   = {2026},
  url    = {https://github.com/chili-chips/openPCIE_BFM}
}
```

--------------------
#### End of Document
