# openPCIE_BFM: integration notes

How the model attaches to a design, what it exposes, and how to build it for each simulator.

## Three ways to attach pcieVHost

One model (the same core, C model and patches), with an adapter for what it talks to. A fix or a calibration holds for all three:

<table>
<tr><th><sub>Adapter</sub></th><th><sub>The model plays</sub></th><th><sub>It talks to</sub></th><th><sub>Files</sub></th><th><sub>PIPE</sub></th></tr>
<tr><td><sub><b>Line</b></sub></td><td><sub>a whole node on the wire</sub></td><td><sub>another model</sub></td><td><sub><code>pcieVHostPipex1.sv</code>, <code>pcieVHostPipexN.sv</code>; <code>Serialiser.sv</code> on the serial line (openPCIE: <code>IFACE=serial</code>)</sub></td><td><sub>not PIPE: it models the line. Idle is <code>NOSIG</code> (<a href="../1.upstream/pcievhost-guide/README.md#special-values-on-the-line">special values</a>). The fastest at the PIPE (openPCIE: <code>IFACE=pipe</code>): a symbol per clock, no 8b/10b, no scrambling; the regression runs on it. <code>IFACE=serial</code> steps every bit, 8b/10b and scrambling on, so it is slower</sub></td></tr>
<tr><td><sub><b>PIPE-PHY</b></sub></td><td><sub>the PHY and the far node</sub></td><td><sub>an RTL MAC directly, with no SerDes</sub></td><td><sub>openPCIE_BFM's <code>pipe_phy_core.sv</code>, wrapped by <code>models/phy_top.EP-PIPE-BFM.sv</code> (the hard macro's MAC); in openCologne-PCIE by <code>phy_vproc_rc.sv</code> (its EP's MAC)</sub></td><td><sub>the PHY side of PIPE with its handshakes: PhyStatus on power-state and rate changes (and in PIPE reset, but not for the hard macro: <code>RST_LAT = 0</code>), receiver detection; TxElecIdle in, RxElecIdle and RxValid out. Shortcuts: a receiver is always present for the hard macro (<code>rcvr_present</code> tied to 1; <code>PHY=core</code> ties it to the endpoint's reset, so the first detection fails), PCLK switches at once on a rate change. A code error from the far node (<code>BAD_CODE_SYM</code>, K0.0: its <code>FAULT_TX_BAD_CODE</code> at the PIPE) reaches the MAC as an 8b/10b decode error: EDB in its place, RxStatus 100 on that lane (<code>rx_status_lane</code>: an instance lists it, open if unused; <code>rx_status</code> is one for all lanes). Unit test: <code>make pipe-unit</code></sub></td></tr>
<tr><td><sub><b>PIPE-MAC</b></sub></td><td><sub>the MAC</sub></td><td><sub>a PIPE PHY</sub></td><td><sub>openPCIE_BFM's <code>pipe_mac_adapter.sv</code>; on <code>pipe_phy_core.sv</code> (<code>make PHY=core</code>; openPCIE: <code>RC=model PHY=core</code>), and in openPCIE in the hard macro's socket (<code>PHY=hm</code>, <code>models/pcie_core.RC-model.sv</code>): x1 and x4, Gen1 and Gen2 pass as without it</sub></td><td><sub>the MAC side of PIPE, with its handshakes: PIPE reset, receiver detection in P1 (again after a quiet time if none), P0, rate change; TX live and idle per lane; a lane's RxStatus 100 (decode error), 101 or 110 (elastic buffer overflow, underflow) or 111 (disparity error) marks its symbols of the PCLK as Receiver Errors for the model (PIPE has one RxStatus per lane per PCLK, so an error at a TLP's END can also drop a TLP starting in the same word: one more Nak and replay). Its rules are assertions that end the run</sub></td></tr>
</table>

The SerDes BFM stays below all three, at the level of the GateMate silicon.

The model's PIPE ports carry one symbol per element, as `openPCIE_BFM_pkg` structs:

- `Tx` is `vh_sym_t` (`k`, `data`); `Rx` is `vh_rx_sym_t` (`err`, `sym`). Lane l is in elements `[l*DataWidth/8 +: DataWidth/8]`.
- `pipe_mac_adapter` (`vh_tx`, `vh_rx`), `pipe_phy_core` (`host_tx`, `host_rx`) and `pipe_x4_view` take the same.
- `err` is a Receiver Error the PHY reported for the symbol (`pipe_mac_adapter`, from RxStatus). It is 0 on the plain link and from `pipe_phy_core`, which has no 8b/10b.
- Inside the wrappers, `TxData`/`TxDataK`/`RxData`/`RxDataK` stay words: the WaveCrux sessions bind those names.

## Transaction taps

Each pcieVHost reports every TLP and DLLP it sends and receives on ports of its own. We added these taps with `1.upstream/patches/pcievhost-taps.patch`.

- **C side** (`src/displink.c`): `TapTl()` / `TapDll()` write each TLP DW and DLLP word to new addresses in `src/pcie_vhost_map.h`. VProc delta writes take no simulation time. Sent: from `DispTl()` / `DispDll()`, every transmission, replays too. Received: from `ProcessInput()`, only what the Data Link Layer takes, once: a good DLLP, or a TLP with a good LCRC and the expected sequence number.
- **HDL side** (`pcieVHost.sv`): SystemVerilog queues play the words out one per clock on `TlpTx*` / `TlpRx*` (`Data`, `Sop`, `Eop`, `Valid`) and `DllpTx*` / `DllpRx*` (`Data`, `Valid`). `pcieVHostPipex1.sv` passes them through.
- **TLP format:** byte 0 in bits 31:24; no framing, sequence number or LCRC. Nullified TLPs (EDB) are left out. DLLPs carry their 4 bytes, no CRC.
- Our wrappers `PIPExN__pcieVHost` and `PIPEx1__pcieVHost` always offer each packet at three layers, from one run.
- Both sides use them. In `5.sim-regression/tb.sv`: the RC model `u_rc` (`EndPoint=0`; `RCPIPEx1__pcieVHost` at `WRAP=x1`) and the EP model `u_ep` (`EndPoint=1`).
- Each side has its decoder page, `tb.u_rc` and `tb.u_ep`, with names by link direction (dn = RC -> EP, up = EP -> RC). A packet shows on both, a link latency apart.

Diagram: [Integration, in the top README](../README.md#integration).

<table>
<tr><th><sub>Layer</sub></th><th><sub>Ports of <code>tb.u_rc</code>, <code>tb.u_ep</code></sub></th><th><sub>For</sub></th></tr>
<tr><td><sub>PIPE</sub></td><td><sub><code>pipe_dn_*</code>, <code>pipe_up_*</code> (<code>pclk</code>, <code>data</code>, <code>datak</code>)</sub></td><td><sub>the link; PIPE and DLL decoders</sub></td></tr>
<tr><td><sub>Data Link</sub></td><td><sub><code>dll_rx_*</code>, on <code>dll_clk</code>: TLPs (<code>data</code>, <code>tlp_valid</code>, <code>tlp_first</code>, <code>tlp_last</code>) and DLLPs (<code>hdr_credit</code>, <code>data_credit</code>, <code>update_type</code>, <code>packet_type</code>, <code>dllp_valid</code>)</sub></td><td><sub>RC -> EP traffic. On the EP model (<code>tb.dut.bfm_pcie</code> in openCologne-PCIE), as its DLL hands it to its TL (<code>dll_if</code> RX side), no replay, bad or duplicate TLP: drives a TL under test. On the RC, as sent, replays too</sub></td></tr>
<tr><td><sub>Data Link</sub></td><td><sub><code>dllp_dn_*</code>, <code>dllp_up_*</code></sub></td><td><sub>every DLLP, one word each</sub></td></tr>
<tr><td><sub>Transaction</sub></td><td><sub><code>tx_*</code> (RC -> EP), <code>rx_*</code> (EP -> RC)</sub></td><td><sub>the TLP decoder</sub></td></tr>
</table>

The `dll_rx_*` fields follow the DLL ([DLL draft v2](https://github.com/chili-chips/openCologne-PCIE/blob/main/2.rtl/0.doc/260711-DLL_draft_v2.pdf), slides 7 and 9): TLP byte 0 in `data[7:0]`, the first byte on the wire; DLLP Type = {`packet_type`, `update_type`, 0, VC}, so `packet_type` 01 InitFC1, 11 InitFC2, 10 UpdateFC, and `update_type` 00 P, 01 NP, 10 Cpl. Like the DLL, every DLLP raises `dllp_valid`. The wrapper's reset empties its queues, so nothing from before a reset plays out after it. Give `dll_clk` a clock whose edges are not the model's symbol clock (`dllp_clk`): on a shared edge the order of two processes decides a TLP's beat. The self-test gives it PCLK and checks `dll_rx_*` against the tap.

What it gives us:

- **RTL driven from the model.** `dll_rx_*` has the shape of `dll_if`'s RX side, so a TL can be tested on its own clock, without the MAC and DLL. openCologne-PCIE's `make TL=1` feeds its TL from the EP model's taps and checks its completions against the model's.
- **A reference for the DUT.** What the host sent and received, packet by packet, to compare with the DUT's own TL and DLL interfaces (openCologne-PCIE: `make EP=rtl`).
- **Self-checking tests.** A checker reads the taps, not the console log.
- **Decoder fixtures from an open simulator.** Verilator and Icarus give the same TLPs at the same times (50 each way in the enumeration run), with expected values from the model, not from a decoder.
- **Any link partner.** The host's taps work with the EP model and the EP RTL alike; with the EP model, both ends of the link are tapped.

## VProc and mem.h API

A VProc program is ordinary C or C++. Its entry point is `VUserMain<n>()`, with C linkage, not `main()`: the simulator has the `main()`, and each node has its own program. VProc offers a low-level C API and a C++ one, the `VProc` class in `VProcClass.h` (headers in `$VIP_DIR/include`, see [Running the co-simulation](https://github.com/chili-chips/openCologne-PCIE/blob/main/5.sim/README.md#running-the-co-simulation)):

```c++
VProc (const uint32_t node);

int  write (const unsigned addr, const unsigned  data, const int delta=0);
int  read  (const unsigned addr,       unsigned *data, const int delta=0);
int  tick  (const unsigned ticks);
```

Addresses are byte addresses; leave `delta` at its default. `tick()` advances time by cycles of the node's clock, with no bus transaction. Finer accesses: `writeByte`, `writeHword`, `writeWord` and their `read` twins; the rest is in the [VProc manual](https://github.com/wyvernSemi/vproc/blob/master/doc/VProc.pdf).

A program reaches the sparse memory model directly through `mem.h` (C functions: `extern "C"` from C++):

```c++
void     WriteRamByte  (const uint64_t addr, const uint32_t data, const uint32_t node);
void     WriteRamHWord (const uint64_t addr, const uint32_t data, const int little_endian, const uint32_t node);
void     WriteRamWord  (const uint64_t addr, const uint32_t data, const int little_endian, const uint32_t node);
uint32_t ReadRamByte   (const uint64_t addr, const uint32_t node);
uint32_t ReadRamHWord  (const uint64_t addr, const int little_endian, const uint32_t node);
uint32_t ReadRamWord   (const uint64_t addr, const int little_endian, const uint32_t node);
```

No default arguments (C). `node` selects a memory space, not a VProc node; we use one, 0. Every `mem_model` instance in the HDL sees this same memory, so programs and logic exchange data through it.

## VProc and mem_model

_VProc_ (virtual processor) and _mem_model_ (sparse memory, part of _pcievhost_) share one memory. Programs, the pcieVHost's own VProc included, reach it through the API; logic through the `mem_model` HDL component. Diagram: [Integration, in the top README](../README.md#integration).

### _VProc_

_VProc_ runs a natively compiled program on an HDL processor component. Its API issues reads and writes on the HDL bus and advances simulation time.

* **Bus:** generic memory mapped. openPCIE's `soc_cpu.VPROC.native` wrapper turns it into picorv32's native interface (`mem_valid`/`mem_ready`) with a little logic.
* **Nodes:** as many as needed, each with a unique number. Node *n* runs `VUserMain<n>` (e.g. `VUserMain0`).
* **Link to the simulator:** SystemVerilog DPI-C (VPI on Icarus). The program runs as a coroutine on the simulator's thread, in lock-step with it.
* **Build:** programs link with the _VProc_ library. Verilator: into the simulator executable, `Vtb`. XSIM and JanusHDL: into a shared object, `VProc.so`, loaded at run time. Icarus: into a VPI module, `VProc.vpi`.

C and C++ APIs, abbreviated:

```c++
// C API                                      // C++ API (VProcClass.h)
VWrite   (addr,  data,     delta, node);      vp->writeByte  (addr,  data, delta=0);
VWriteBE (addr,  data, be, delta, node);      vp->writeHword (addr,  data, delta=0);
VRead    (addr, *data,     delta, node);      vp->writeWord  (addr,  data, delta=0);
VTick    (ticks,                  node);      vp->readByte   (addr, *data, delta=0);
                                              vp->readHword  (addr, *data, delta=0);
                                              vp->readWord   (addr, *data, delta=0);
                                              vp->tick       (ticks);
```

User code runs in zero simulation time. Time advances on each transaction, or with `tick`. These calls are enough for a test program:

```c++
#include "VProcClass.h"
extern "C" {
#include "mem.h"
}

static const int node = 0;

extern "C" void VUserMain0(void)        // VProc "main" entry for node 0
{
    VProc* vp0 = new VProc(node);       // VProc API object for node 0

    vp0->tick(100);                     // wait a bit

    uint32_t addr  = 0x10001000;
    uint32_t wdata = 0x900dc0de;
    vp0->writeWord(addr, wdata);
    VPrint("Written   0x%08x  to  addr 0x%08x\n", wdata, addr);

    vp0->tick(3);                       // emulate some processing

    uint32_t rdata;
    vp0->readWord(addr, &rdata);
    if (rdata == wdata)
        VPrint("Read back 0x%08x from addr 0x%08x\n", rdata, addr);
    else
        VPrint("***ERROR: data mismatch at addr = 0x%08x\n", addr);

    while (true)                        // sleep forever, the simulation goes on
        vp0->tick(GO_TO_SLEEP);
}
```

### _mem_model_

[mem_model](https://github.com/wyvernSemi/mem_model) is a sparse memory in C, part of [_pcievhost_](https://github.com/wyvernSemi/pcievhost), plus a `mem_model` HDL component with Avalon style ports (memory mapped, burst, write). _VProc_ code calls its C API, [`mem.h`, above](#vproc-and-memh-api). Instantiate the HDL component any number of times: all instances see the same memory.

## Timescale

No `` `timescale `` in the HDL. The simulator command line gives it; 1ns/10ps here:

<table>
<tr><th><sub>Simulator</sub></th><th><sub>Option</sub></th></tr>
<tr><td><sub>Verilator</sub></td><td><sub><code>--timescale 1ns/10ps</code></sub></td></tr>
<tr><td><sub>Icarus</sub></td><td><sub><code>+timescale+1ns/10ps</code> in a <code>-c</code> command file</sub></td></tr>
<tr><td><sub>XSIM</sub></td><td><sub><code>xelab --timescale 1ns/10ps</code></sub></td></tr>
<tr><td><sub>JanusHDL</sub></td><td><sub><code>jhdl --timescale 1ns/10ps</code></sub></td></tr>
</table>

The models' delays carry units, so any unit works. Clocks set in ps are written `#(N * 1ns / 1000.0)`, not `#(N * 1ps)`. The standard rounds a time literal to the precision (IEEE 1800-2017 5.8): at 10 ps, `1ps` is 0 and the clock stops. Icarus and JanusHDL round; Verilator and XSIM do not. Upstream's timescale macros (`WsTimeScale`, `VProcTimeScale`) are gone from the HDL.

No `#` delay on register outputs or inputs. Our patches delete:

- upstream's `` #`RegDel `` (its registers) and `` #`PcieVHostSampleDel `` (its link inputs);
- VProc's `` <= `MINDELAY `` (`Update`). Its `` `MINDELAY `` (`#0`) before `VInit` becomes a non-blocking assignment whose edge calls it (`1.upstream/patches/f_VProc.patch`).

With plain non-blocking assignments, no delay hides a race at a clock edge. Verilator also runs 2 to 3 times faster without them; Icarus, XSIM and JanusHDL change within 3%.

## Build defines

<table>
<tr><th><sub>Define</sub></th><th><sub>Set by</sub></th><th><sub>Effect</sub></th></tr>
<tr><td><sub><code>EXCLUDE_LTSSM</code></sub></td><td><sub>the user's make file</sub></td><td><sub>leaves the LTSSM out of the pcieVHost model; the user code links <code>3.sw/ltssm/ltssm.c</code> instead</sub></td></tr>
<tr><td><sub><code>VPROC_SV</code></sub></td><td><sub><code>4.build/build-vip.sh</code> (DPI-C build), the C user code</sub></td><td><sub>VProc's C side over SystemVerilog DPI-C: Verilator, XSIM, JanusHDL</sub></td></tr>
<tr><td><sub><code>ICARUS</code>, <code>VPROC_PLI_VPI</code>, <code>EXTERN_VPI_TABLE</code>, <code>ENABLE_MEM_PLI</code>, <code>_REENTRANT</code></sub></td><td><sub><code>4.build/build-vip.sh</code> (VPI build)</sub></td><td><sub>VProc, pcieVHost and mem_model over VPI for Icarus; the VPI table comes from pcieVHost's <code>veriuser.c</code> (with <code>$memread</code>, <code>$memwrite</code>); thread-safe C library calls</sub></td></tr>
<tr><td><sub><code>VPROC_THREADS</code></sub></td><td><sub>the user's make file</sub></td><td><sub>VProc keeps one thread per node instead of coroutines (sanitizer runs)</sub></td></tr>
</table>

These are C defines. The HDL takes none: no include file, no macro. [`openPCIE_BFM_pkg.sv`](openPCIE_BFM_pkg.sv), compiled first, holds what upstream's headers did, typed: the register map, the symbol codes, VProc's access word, the C calls. Its one tool split is Icarus's own `` `__ICARUS__ ``: VPI system tasks there, DPI-C imports elsewhere.

- VProc's byte enables are always on and its burst interface off, as every build set upstream's `VPROC_BYTE_ENABLE`, `VPROC_BURST_IF`.
- mem_model has no RX stall port and no TX byte enables.
- `f_mem_model.sv` (upstream's `mem_model.v`) carries Verilator `lint_off` pragmas from `1.upstream/patches/f_mem_model.patch`, so third-party code stays out of a user's lint.

## From XSIM to Verilator, via Icarus

openPCIE ran this model on XSIM only; openCologne-PCIE moved it to Verilator and Icarus. What that took:

1. **Libraries built from source, per simulator.** XSIM loaded prebuilt `libcosimlnx.a` / `libpcielnx.a`. Verilator needs a DPI-C build of the C models, Icarus a VPI one. `4.build/build-vip.sh` builds both: `libcosimlnx.a` / `libpcielnx.a` for DPI-C, `libcosimica.a` / `libpcieica.a` for VPI. The VPI library also carries pcieVHost's `veriuser.c`, which registers the models' system tasks with Icarus.
2. **Every referenced module must exist.** The pcieVHost wrappers instantiate `clkmux` and `Serialiser` (pcieVHost's `verilog/lib`), which the XSIM file list never compiled. Verilator wants them all, so the VIP build collects them.
3. **Electrical idle: `NOSIG`.** An idle PCIE line carries no signal. Upstream models it as `Z` on a 4-state simulator, and under Verilator (2-state) as zeros plus a side-band, `ElecIdleOut` and `ElecIdleIn`. openPCIE's patch drops both: each idle symbol on the PIPE is `NOSIG`, the K flag and `0xFF` (no 8b/10b code), on every simulator. Verilator can't be trusted with `Z` here: its `=== 'z` reads a driven 0 as `Z` ([#17](https://github.com/chili-chips/openCologne-PCIE/issues/17)).
4. **One LTSSM on both sides.** On openPCIE the model plays the EP, an upstream port, against a real `PCIE_2_1` downstream port. The patch makes it spec-correct: an upstream port sends Link/Lane = PAD in its TS1 until the downstream port assigns the numbers. Upstream's RC relies on a shortcut that only works against a copy of itself, so the patched EP deadlocks against it in Configuration.Start. Our host is now openPCIE's Artix-7 RC model, which assigns Link and Lane numbers as the hard macro does. So both sides use openPCIE's `ltssm.c`, patch included.
5. **A package, not macros.** The pcieVHost models took macros (`WsTimeScale`, `RegDel`, the comma symbols, the register map) from `` `include `` headers. Under Verilator the first file in the list happened to pull them in for all others; under Icarus it did not. Now `openPCIE_BFM_pkg.sv` comes first in every file list, and each model imports it.
6. **Portable delays.** Delays carry units, and the command line sets the timescale ([Timescale](#timescale)). The run limit is a 64-bit constant: 10 ms in picoseconds overflows 32 bits.

--------------------
#### End of Document
