# The _pcievhost_ Verification IP

## Table of Contents

* [Introduction](#introduction)
* [The HDL Component](#the-hdl-component)
  * [Special values on the line](#special-values-on-the-line)
* [Link Traffic Display](#link-traffic-display)
* [The Pcie C Model](#the-pcie-c-model)
  * [Internal Architecture](#internal-architecture)
  * [User API Summary](#user-api-summary)
    * [Model Initialisation and Configuration](#model-initialisation-and-configuration)
    * [Transaction Layer Packet Generation](#transaction-layer-packet-generation)
    * [Data Link Layer Packet Generation](#data-link-layer-packet-generation)
    * [Ordered Set Generation](#ordered-set-generation)
    * [Internal Memory Access](#internal-memory-access)
    * [Internal Configuration Space Access](#internal-configuration-space-access)
    * [Receiving Data](#receiving-data)
* [Additionally Provided Functionality](#additionally-provided-functionality)
  * [C plus plus Support](#c-plus-plus-support)
  * [Running the Model as an Endpoint](#running-the-model-as-an-endpoint)
    * [Configuration Space Helper Structures](#configuration-space-helper-structures)
    * [Setting Up the Configuration Space](#setting-up-the-configuration-space)
  * [Model Limitations](#model-limitations)
    * [Endpoint Feature Limitations](#endpoint-feature-limitations)
    * [LTSSM Limitations](#ltssm-limitations)
    * [Model Verification](#model-verification)

## Introduction

[_pcievhost_](https://github.com/wyvernSemi/pcievhost) runs a PCIe C model on a [_VProc_](https://github.com/wyvernSemi/vproc) virtual processor and drives the lanes of a PCIe 1.1 or 2.0 link, up to 16 lanes. It gives you:

* an API to generate PCIe traffic on the link;
* helper code for _some_ LTSSM link training features (not strictly part of the model);
* a sparse memory, as target for MemRd and MemWr;
* as an endpoint, a configuration space for CfgRd and CfgWr, pre-loadable, with a read-only mask. No special bit types (write one to clear etc.).

Details: the [_pcievhost_ manual](https://github.com/wyvernSemi/pcievhost/blob/master/doc/pcieVHost.pdf).

## The HDL component

`pcieVHost.sv` (in `verilog/pcieVHost`) is the model. `pcieVHostPipex1.sv`, in the same directory, wraps it as one link port of PIPE TX and RX data. Our `pcieVHostPipexN.sv` (in `2.rtl/`) does the same for any number of lanes.

Diagram: [pcieVHost, in the top README](../../README.md#pcievhost).

Clocks:

* `pcieclk` runs at the raw bit rate $\div$ 10: 250MHz (4000ps) at GEN1, 500MHz (2000ps) at GEN2. Its reset must come from the same clock domain.
* For PIPE widths of 16, 32 or 64, internal logic converts to and from the symbol stream on `pclk` = `pcieclk` / (width / 8). E.g. 64 bits: `pcieclk` / 8 = 31.25MHz (GEN1) or 62.5MHz (GEN2).

By default the model sends 8b10b encoded data. Software can switch it to unencoded, unscrambled data: bits 7:0 a byte, bit 8 the K flag. openPCIE needs this mode.

<table>
<tr><th><sub>Parameter</sub></th><th><sub>Default</sub></th><th><sub>Sets</sub></th></tr>
<tr><td><sub><code>LinkWidth</code></sub></td><td><sub>16</sub></td><td><sub>active lanes, from lane 0. Unused lane ports may be left open. <code>pcieVHostPipex1</code> hardwires 1</sub></td></tr>
<tr><td><sub><code>EndPoint</code></sub></td><td><sub>0</sub></td><td><sub>non-zero enables endpoint features. openPCIE sets 1</sub></td></tr>
<tr><td><sub><code>NodeNum</code></sub></td><td><sub>8</sub></td><td><sub>node number of the internal <i>VProc</i>; unique per <i>VProc</i> in the simulation</sub></td></tr>
<tr><td><sub><code>DataWidth</code></sub></td><td><sub></sub></td><td><sub>PIPE data port width</sub></td></tr>
</table>

### Special values on the line

One rule: the line never carries X or Z, on any simulator. Electrical idle is a driven value, and inside the model it reaches the core on its `ElecIdleIn` and `ElecIdleOut` ports. Upstream had Z on 4-state simulators, and those ports under Verilator only. Issue numbers are in the [5.sim README](https://github.com/chili-chips/openPCIE/blob/main/5.sim/README.md#simulation-issues).

<table>
<tr><th><sub>On</sub></th><th><sub>Value</sub></th><th><sub>Means</sub></th></tr>
<tr><td><sub>PIPE (<code>pcieVHostPipex1.sv</code>, <code>pcieVHostPipexN.sv</code>)</sub></td><td><sub><code>NOSIG_SYM</code> (the K flag and <code>0xFF</code>), per symbol</sub></td><td><sub>electrical idle, both ways. <code>0xFF</code> with K has no 8b/10b code, so PCIe never sends it (4.2.1). Defined once, in <code>2.rtl/openPCIE_BFM_pkg.sv</code></sub></td></tr>
<tr><td><sub>serial (<code>pcieVHost.sv</code>, <code>Serialiser.sv</code>)</sub></td><td><sub>constant 0</sub></td><td><sub>electrical idle</sub></td></tr>
<tr><td><sub></sub></td><td><sub>a symbol of ten equal bits</sub></td><td><sub>idle seen: symbol sync dropped, and the core told the partner is idle. No 8b/10b symbol runs past five bits; a symbol of 1s is idle too, as with the lane's polarity inverted</sub></td></tr>
<tr><td><sub></sub></td><td><sub>K28.5 (<code>`PCOMMA</code>, <code>`NCOMMA</code>)</sub></td><td><sub>symbol sync; the symbol count restarts there (issue 49)</sub></td></tr>
<tr><td><sub></sub></td><td><sub>an inverted TS1 or TS2 identifier (D21.5 <code>0xB5</code>, D26.5 <code>0xBA</code>)</sub></td><td><sub>lane polarity inverted (4.2.4.4): the lane inverts itself (issue 52)</sub></td></tr>
</table>

The same on Verilator, Icarus and XSIM.

## Link Traffic Display

The model prints link traffic to the simulation console. You choose the layers, the cycles it is on, and the link end. Colour separates downstream from upstream; turn it off for GUI consoles that can't show it.

Control it with `hex/ContDisps.hex`, below the run directory. Each line: a hex control value, then the <u>decimal</u> cycle it takes effect.

```
// Example ContDisps.hex file
// Copy to the appropriate test/hex directory, and edit as necessary.
//                      +8              +4              +2              +1
//  ,---> 11 - 8:    DispSwNoColour     DispSwEnIfEp   DispSwEnIfRc    DispSwTx
//  |,-->  7 - 4:    DispRawSym         DispPL         DispDL          DispTL
//  ||,->  3 - 0:    Unused             DispStop       DispFinish      DispAll
//  ||| ,-> Time (clock cycles, decimal)
//  ||| |
    370 000000000000
    002 009999999999
```

<table>
<tr><th><sub>Bit</sub></th><th><sub>Name</sub></th><th><sub>Effect</sub></th></tr>
<tr><td><sub>11</sub></td><td><sub><code>DispSwNoColour</code></sub></td><td><sub>1 = no colour codes</sub></td></tr>
<tr><td><sub>10, 9</sub></td><td><sub><code>DispSwEnIfEp</code>, <code>DispSwEnIfRc</code></sub></td><td><sub>display at an endpoint / root complex end (lets other link displays coexist)</sub></td></tr>
<tr><td><sub>8</sub></td><td><sub><code>DispSwTx</code></sub></td><td><sub>show transmitted traffic too (default: received only)</sub></td></tr>
<tr><td><sub>7</sub></td><td><sub><code>DispRawSym</code></sub></td><td><sub>raw link symbols: a lot of output, hard to read</sub></td></tr>
<tr><td><sub>6, 5, 4</sub></td><td><sub><code>DispPL</code>, <code>DispDL</code>, <code>DispTL</code></sub></td><td><sub>physical, data link, transaction layer. Higher layers indent when lower ones are on</sub></td></tr>
<tr><td><sub>2</sub></td><td><sub><code>DispStop</code></sub></td><td><sub>stop the simulation (no exit)</sub></td></tr>
<tr><td><sub>1</sub></td><td><sub><code>DispFinish</code></sub></td><td><sub>finish the simulation</sub></td></tr>
<tr><td><sub>0</sub></td><td><sub><code>DispAll</code></sub></td><td><sub>all layers, whatever the other bits</sub></td></tr>
</table>

Output for the example file above (screenshot by Simon Southwell, contributed to openPCIE):

<div align=center>
<img  width=750 src="images/pcie_disp_terminal.png" style="box-shadow: 5px 5px 5px gray;">
</div>

More in the [_pcievhost_ manual](https://github.com/wyvernSemi/pcievhost/blob/master/doc/pcieVHost.pdf).

## The PCIe C Model

### Internal Architecture

Diagram: [pcieVHost, in the top README](../../README.md#pcievhost).

* **User code** (left): `VUserMain`<i>n</i> is the entry point and calls the [API](#user-api-summary). An optional callback (`VUserInput`) gets received packets the model does not handle, e.g. read completions.
* **Send path:** TLP and DLLP calls queue packets for `SendPacket`; manual ACKs and NAKs skip the queue. `SendPacket` hands them to the `codec`, which scrambles, encodes and drives the link.
* **Receive path:** the `codec` decodes and descrambles into `ExtractPhyInput`. Ordered sets go to `ProcessOs` (the API reads its event counts); TLPs and DLLPs go to `ProcessInput`.
* `ProcessInput` serves MemRd/MemWr from the internal memory and, at an endpoint, CfgRd/CfgWr from the config space. It queues valid completions for reads itself. Every other TLP goes to the user callback.

### User API Summary

This is a summary of a large API; the [_pcievhost_ manual](https://github.com/wyvernSemi/pcievhost/blob/master/doc/pcieVHost.pdf) has the arguments. These are the C functions; the C++ class `pcieModelClass` wraps them as methods ([C plus plus Support](#c-plus-plus-support)).

#### Model Initialisation and Configuration

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>InitialisePcie</code></sub></td><td><sub>Initialise the model</sub></td></tr>
<tr><td><sub><code>ConfigurePcie</code></sub></td><td><sub>Configure the model</sub></td></tr>
<tr><td><sub><code>ConfigurePcieLtssm</code></sub></td><td><sub>Configure the model's LTSSM (part of the external LTSSM model, API defined in <code>ltssm.h</code>)</sub></td></tr>
<tr><td><sub><code>PcieSeed</code></sub></td><td><sub>Seed internal random number generator</sub></td></tr>
</table>

* `InitialisePcie` comes first. It takes an optional callback for all unhandled received packets, and an optional user pointer passed back to the callback untouched (e.g. for cross checking).
* `ConfigurePcie` and `ConfigurePcieLtssm` set one parameter per call: a type and, where needed, a value.
* `PcieSeed` seeds the generator behind `PcieRand`, which the API also exposes. `GetCycleCount` returns the model's cycle count.

##### Configuration via ConfigurePcie

`ConfigurePcie(type, value)`:

<table>
<tr><th><sub><b>TYPE</b></sub></th><th><sub><b>VALUE</b></sub></th><th><sub><b>UNITS</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub>CONFIG_FC_HDR_RATE</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Rx Header consumption rate (default 4)</sub></td></tr>
<tr><td><sub>CONFIG_FC_DATA_RATE</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Rx Data consumption rate (default 4)</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_FC</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable auto flow control (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_FC</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable auto flow control</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_ACK</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Enable auto acknowledges with processing rate (default rate 1)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_ACK</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable auto acknowledges</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_MEM</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable internal memory (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_MEM</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable internal memory</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_SKIPS</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Enable regular Skip ordered sets, with interval (default interval 1180)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_SKIPS</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable regular Skip ordered sets</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_SCRAMBLING</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable data scrambling</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_SCRAMBLING</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable data scrambling (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_8B10B</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable 8b10b encoding and decoding</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_8B10B</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable 8b10b encoding and decoding (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_ECRC_CMPL</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable ECRC auto-generation on completions for requests with ECRCs</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_ECRC_CMPL</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable ECRC auto-generation on completions for requests with ECRCs (default)</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_UR_CPL</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable auto unsupported request completions (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_UR_CPL</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable auto unsupported request completions</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_INTERNAL_MEM</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable internal memory (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_INTERNAL_MEM</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable internal memory (packets passed to user callback if registered)</sub></td></tr>
<tr><td><sub>CONFIG_ENABLE_DISPLINK_COLOUR</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Enable colour formatting of link display output (default)</sub></td></tr>
<tr><td><sub>CONFIG_DISABLE_DISPLINK_COLOUR</sub></td><td><sub>no</sub></td><td><sub></sub></td><td><sub>Disable colour formatting of link display output</sub></td></tr>
<tr><td><sub>CONFIG_POST_HDR_CR†</sub></td><td><sub>yes</sub></td><td><sub>credits</sub></td><td><sub>Initial advertised posted header credits (default 32)</sub></td></tr>
<tr><td><sub>CONFIG_POST_DATA_CR†</sub></td><td><sub>yes</sub></td><td><sub>credits</sub></td><td><sub>Initial advertised posted data credits (default 1K)</sub></td></tr>
<tr><td><sub>CONFIG_NONPOST_HDR_CR†</sub></td><td><sub>yes</sub></td><td><sub>credits</sub></td><td><sub>Initial advertised non-posted header credits (default 32)</sub></td></tr>
<tr><td><sub>CONFIG_NONPOST_DATA_CR†</sub></td><td><sub>yes</sub></td><td><sub>credits</sub></td><td><sub>Initial advertised non-posted data credits (default 1)</sub></td></tr>
<tr><td><sub>CONFIG_CPL_HDR_CR†</sub></td><td><sub>yes</sub></td><td><sub>credits</sub></td><td><sub>Initial advertised completion header credits (default ∞)</sub></td></tr>
<tr><td><sub>CONFIG_CPL_DATA_CR†</sub></td><td><sub>yes</sub></td><td><sub>credits</sub></td><td><sub>Initial advertised non-posted data credits (default ∞)</sub></td></tr>
<tr><td><sub>CONFIG_CPL_DELAY_RATE†</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Auto completion delay rate (default 0)</sub></td></tr>
<tr><td><sub>CONFIG_CPL_DELAY_SPREAD†</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Auto completion delay randomised spread (default 0)</sub></td></tr>
</table>

† Call immediately after `InitialisePcie()` to take effect from time 0

##### Configuration via ConfigurePcieLtssm

`ConfigurePcieLtssm(type, value)`:

<table>
<tr><th><sub><b>TYPE</b></sub></th><th><sub><b>VALUE</b></sub></th><th><sub><b>UNITS</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub>CONFIG_LTSSM_LINKNUM††</sub></td><td><sub>yes</sub></td><td><sub>integer</sub></td><td><sub>Training sequence advertised link number (default 0)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_N_FTS††</sub></td><td><sub>yes</sub></td><td><sub>integer</sub></td><td><sub>Training sequence number of fast training sequences (default 255)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_TS_CTL††</sub></td><td><sub>yes</sub></td><td><sub>integer</sub></td><td><sub>Five bit TS control field (default 0)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_DETECT_QUIET_TO††</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Detect quiet timeout (default 1500/6M, depending if <code>LTSSM_ABBREVIATED</code> defined or not)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_POLL_ACTIVE_TO_COUNT††</sub></td><td><sub>yes</sub></td><td><sub>cycles</sub></td><td><sub>Polling active TX count (default 16/1024, depending if <code>LTSSM_ABBREVIATED</code> defined or not)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_ENABLE_TESTS††</sub></td><td><sub>yes</sub></td><td><sub>bit mask</sub></td><td><sub>Enable LTSSM test exceptions (default 0)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_FORCE_TESTS††</sub></td><td><sub>yes</sub></td><td><sub>bit mask</sub></td><td><sub>Force LTSSM test exceptions (default 0)</sub></td></tr>
<tr><td><sub>CONFIG_LTSSM_DISABLE_DISP_STATE††</sub></td><td><sub>yes</sub></td><td><sub>integer</sub></td><td><sub>Disable display of LTSSM state to console (default 0 = display state)</sub></td></tr>
</table>

†† Call before calling `InitLink()` to take effect in training sequences.

#### Transaction Layer Packet Generation

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>MemWrite</code></sub></td><td><sub>Generate a memory write transaction</sub></td></tr>
<tr><td><sub><code>MemRead</code></sub></td><td><sub>Generate a memory read transaction</sub></td></tr>
<tr><td><sub><code>Completion</code></sub></td><td><sub>Generate a Completion transaction</sub></td></tr>
<tr><td><sub><code>PartCompletion</code></sub></td><td><sub>Generate a partial completion transaction</sub></td></tr>
<tr><td><sub><code>CfgWrite</code></sub></td><td><sub>Generate a configuration space write transaction</sub></td></tr>
<tr><td><sub><code>CfgRead</code></sub></td><td><sub>Generate a configuration space read transaction</sub></td></tr>
<tr><td><sub><code>IoWrite</code></sub></td><td><sub>Generate an IO write transaction</sub></td></tr>
<tr><td><sub><code>IoRead</code></sub></td><td><sub>Generate an IO read transaction</sub></td></tr>
<tr><td><sub><code>Message</code></sub></td><td><sub>Generate a message transaction</sub></td></tr>
</table>

* Each has a `...Digest` version (e.g. `MemWriteDigest`) with an argument to choose ECRC on or off. The plain versions generate the digest.
* `Completion` and `PartCompletion` also have delay versions, which send after the delay set at initialisation.
* `WaitForCompletion` and `WaitForCompletionN` wait for one or N completions.

#### Data Link Layer Packet Generation

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>SendAck</code></sub></td><td><sub>Send an acknowledgement packet</sub></td></tr>
<tr><td><sub><code>SendNak</code></sub></td><td><sub>Send a not-acknowledgement packet</sub></td></tr>
<tr><td><sub><code>SendFC</code></sub></td><td><sub>Send a flow control packet</sub></td></tr>
<tr><td><sub><code>SendPM</code></sub></td><td><sub>Send a power management packet</sub></td></tr>
<tr><td><sub><code>SendVendor</code></sub></td><td><sub>Send a vendor specific packet</sub></td></tr>
</table>

#### Ordered Set Generation

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>SendIdle</code></sub></td><td><sub>Send idle symbols on all active lanes</sub></td></tr>
<tr><td><sub><code>SendOs</code></sub></td><td><sub>Send an ordered set down all active lanes</sub></td></tr>
<tr><td><sub><code>SendTs</code></sub></td><td><sub>Send a training sequence ordered set on all active lanes</sub></td></tr>
</table>

`SendTs` fills in lane numbers unless asked for `PAD`. The model counts received training sequences per lane: read them with `ReadEventCount`, clear them with `ResetEventCount`. `GetTS` returns the last TS processed on a lane.

#### Internal Memory Access

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>WriteRamByte</code></sub></td><td><sub>Write a byte to internal memory</sub></td></tr>
<tr><td><sub><code>WriteRamHWord</code></sub></td><td><sub>Write a 16-bit half-word to internal memory</sub></td></tr>
<tr><td><sub><code>WriteRamWord</code></sub></td><td><sub>Write a 32-bit word to internal memory</sub></td></tr>
<tr><td><sub><code>WriteRamDWord</code></sub></td><td><sub>Write a 64-bit double word to internal memory</sub></td></tr>
<tr><td><sub><code>ReadRamByte</code></sub></td><td><sub>Read a byte from internal memory</sub></td></tr>
<tr><td><sub><code>ReadRamHWord</code></sub></td><td><sub>Read a 16-bit half-word from internal memory</sub></td></tr>
<tr><td><sub><code>ReadRamWord</code></sub></td><td><sub>Read a 32-bit word from internal memory</sub></td></tr>
<tr><td><sub><code>ReadRamDWord</code></sub></td><td><sub>Read a 64-bit double word from internal memory</sub></td></tr>
<tr><td><sub><code>WriteRamByteBlock</code></sub></td><td><sub>Write a block of bytes to internal memory</sub></td></tr>
<tr><td><sub><code>ReadRamByteBlock</code></sub></td><td><sub>Read a block of bytes from internal memory</sub></td></tr>
</table>

The internal sparse memory covers the full 64-bit address space. It is the target of received MemWr and MemRd; these functions access it directly.

#### Internal Configuration Space Access

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>WriteConfigSpace</code></sub></td><td><sub>Write a 32-bit value to the configuration space</sub></td></tr>
<tr><td><sub><code>ReadConfigSpace</code></sub></td><td><sub>Read a 32-bit value from the configuration space</sub></td></tr>
<tr><td><sub><code>WriteConfigSpaceMask</code></sub></td><td><sub>Write a 32-bit mask value to the configuration space mask (bits set to 1 become read only over PCIe)</sub></td></tr>
<tr><td><sub><code>ReadConfigSpaceMask</code></sub></td><td><sub>Read a 32-bit value from the configuration space mask</sub></td></tr>
</table>

An endpoint has a 4096 x 32-bit configuration memory, blank by default, read and written by CfgRd and CfgWr. A shadow mask of the same size, all 0s by default, makes bits read-only: where a mask bit is 1, CfgWr over the link does not change the config bit.

#### Receiving Data

The registered callback gets every received packet the model did not handle itself, most often completions for memory or configuration reads. Arguments: the packet (`pPkt_t`), a status, and the user pointer, if one was registered.

`status` ORs together these flags (`PKT_STATUS_GOOD` is 0):

<table>
<tr><th><sub><b>Status Value</b></sub></th><th><sub><b>Packet type</b></sub></th></tr>
<tr><td><sub>PKT_STATUS_GOOD</sub></td><td><sub>all</sub></td></tr>
<tr><td><sub>PKT_STATUS_BAD_LCRC</sub></td><td><sub>TLP and DLLP</sub></td></tr>
<tr><td><sub>PKT_STATUS_BAD_ECRC</sub></td><td><sub>TLP</sub></td></tr>
<tr><td><sub>PKT_STATUS_UNSUPPORTED</sub></td><td><sub>TLP completion</sub></td></tr>
<tr><td><sub>PKT_STATUS_NULLIFIED</sub></td><td><sub>TLP</sub></td></tr>
</table>

The packet structure:

```C
typedef struct  pkt_struct {
    pPkt_t      NextPkt;     // Pointer to next packet to be sent
    PktData_t   *data;       // Pointer to a raw data packet, terminated by -1
    int         seq;         // DLL sequence number for packet (-1 for DLLP)
    int         Retry;
    uint32_t    TimeStamp;
    uint32_t    ByteCount;
} sPkt_t;
```

<table>
<tr><th><sub>Field</sub></th><th><sub>Holds</sub></th></tr>
<tr><td><sub><code>NextPkt</code></sub></td><td><sub>ignore in the callback</sub></td></tr>
<tr><td><sub><code>data</code></sub></td><td><sub>the whole raw packet, one <code>PktData_t</code> per byte, ended by -1. <code>PktData_t</code> is not 8 bits wide: don't overlay it as <code>char</code></sub></td></tr>
<tr><td><sub><code>seq</code></sub></td><td><sub>sequence number of the packet</sub></td></tr>
<tr><td><sub><code>Retry</code></sub></td><td><sub>retries already made for the packet</sub></td></tr>
<tr><td><sub><code>TimeStamp</code></sub></td><td><sub>cycle count when the packet was fully received</sub></td></tr>
<tr><td><sub><code>ByteCount</code></sub></td><td><sub>payload size in bytes, may be 0</sub></td></tr>
</table>

Helper macros decode the raw data. `GET_TLP_PAYLOAD_PTR(pkt)` points at the payload, for 3- or 4-word headers; with `ByteCount` that gives the data. Some others:

<table>
<tr><th><sub><b>Macro</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub>GET_TLP_TYPE(pkt)</sub></td><td><sub>Get the type code of the TLP packet (as defined in <code>pci_express.h</code>)</sub></td></tr>
<tr><td><sub>GET_TLP_ADDRESS(pkt)</sub></td><td><sub>Get a TLP's address as <code>uint64_t</code></sub></td></tr>
<tr><td><sub>GET_TLP_FBE(pkt)</sub></td><td><sub>Get a TLP packet's first byte enable value</sub></td></tr>
<tr><td><sub>GET_TLP_LBE(pkt)</sub></td><td><sub>Get a TLP packet's last byte enable value</sub></td></tr>
<tr><td><sub>GET_TLP_RID(pkt)</sub></td><td><sub>Get a TLP packet's requester ID</sub></td></tr>
<tr><td><sub>GET_TLP_TAG(pkt)</sub></td><td><sub>Get a TLP packet's tag value</sub></td></tr>
<tr><td><sub>TLP_HAS_DIGEST(pkt)</sub></td><td><sub>Flag if a TLP has an ECRC digest</sub></td></tr>
<tr><td><sub>TLP_IS_POSTED(pkt)</sub></td><td><sub>Flag if a TLP is a posted request</sub></td></tr>
</table>

TLP types (`pci_express.h`):

<table>
<tr><th><sub><b>TYPE</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub>TL_MRD32</sub></td><td><sub>A memory read request with a 32-bit address</sub></td></tr>
<tr><td><sub>TL_MRD64</sub></td><td><sub>A memory read request with a 64-bit address</sub></td></tr>
<tr><td><sub>TL_MRDLCK32</sub></td><td><sub>A locked memory read request with a 32-bit address</sub></td></tr>
<tr><td><sub>TL_MRDLCK64</sub></td><td><sub>A locked memory read request with a 64-bit address</sub></td></tr>
<tr><td><sub>TL_MWR32</sub></td><td><sub>A memory write with a 32-bit address</sub></td></tr>
<tr><td><sub>TL_MWR64</sub></td><td><sub>A memory write with a 64-bit address</sub></td></tr>
<tr><td><sub>TL_IORD</sub></td><td><sub>A memory I/O read request</sub></td></tr>
<tr><td><sub>TL_IOWR</sub></td><td><sub>A memory I/O write</sub></td></tr>
<tr><td><sub>TL_CFGRD0</sub></td><td><sub>A Type 0 configuration space read request</sub></td></tr>
<tr><td><sub>TL_CFGWR0</sub></td><td><sub>A Type 0 configuration space write</sub></td></tr>
<tr><td><sub>TL_CFGRD1</sub></td><td><sub>A Type 1 configuration space read request</sub></td></tr>
<tr><td><sub>TL_CFGWR1</sub></td><td><sub>A Type 1 configuration space write</sub></td></tr>
<tr><td><sub>TL_MSG</sub></td><td><sub>A message with no payload</sub></td></tr>
<tr><td><sub>TL_MSGD</sub></td><td><sub>A message with payload</sub></td></tr>
<tr><td><sub>TL_CPL</sub></td><td><sub>A completion with no payload</sub></td></tr>
<tr><td><sub>TL_CPLD</sub></td><td><sub>A completion with payload</sub></td></tr>
<tr><td><sub>TL_CPLLK</sub></td><td><sub>A locked access completion with no payload</sub></td></tr>
<tr><td><sub>TL_CPLDLK</sub></td><td><sub>A locked access completion with payload</sub></td></tr>
</table>

The callback <u>must</u> free each packet with `DISCARD_PACKET(pkt)`, usually as its last line. Copy out anything you keep first, e.g. into a queue reached through the user pointer.

A simple callback for a root complex:

```C
 void VUserInput_0(pPkt_t pkt, int status, void* usrptr)
{
    int idx;

    // Is a DLLP
    if (pkt->seq == DLLP_SEQ_ID)
    {
        DebugVPrint("---> VUserInput_0 received DLLP\n");
    }
    // A TLP
    else
    {
        DebugVPrint("---> VUserInput_0 received TLP sequence %d of %d bytes at %d\n",
                       pkt->seq, GET_TLP_LENGTH(pkt->data), pkt->TimeStamp);

        // If a completion, extract the TPL payload data and display
        if (pkt->ByteCount)
        {
            // Get a pointer to the start of the payload data
            pPktData_t payload = GET_TLP_PAYLOAD_PTR(pkt->data);

            // Display the data
            DebugVPrint("---> ");
            for (idx = 0; idx < pkt->ByteCount; idx++)
            {
                DebugVPrint("%02x ", payload[idx]);
                if ((idx % 16) == 15)
                {
                    DebugVPrint("\n---> ");
                }
            }

            if ((idx % 16) != 0)
            {
                DebugVPrint("\n");
            }
        }
    }

    // Once packet is finished with, the allocated space *must* be freed.
    // All input packets have their own memory space to avoid overwrites
    // with shared buffers.
    DISCARD_PACKET(pkt);
}
```

At an endpoint with the internal memory and auto-completions on (the default), the callback only sees unhandled packets, such as messages and I/O accesses; it may be left out.

## Additionally Provided Functionality

The model began as a root complex PCIe 1.1/2.0 traffic generator, with no LTSSM or DLL initialisation. <i><b>Partial</b></i> versions of both are now included, for demonstration and education:

<table>
<tr><th><sub><b>API Function</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>InitLink</code></sub></td><td><sub>Go through an LTSSM link training sequence (part of the separate LTSSM model, defined in <code>ltssm.h</code>)</sub></td></tr>
<tr><td><sub><code>InitFC</code></sub></td><td><sub>Initialise DLL flow control credits</sub></td></tr>
</table>

* They cover an initialisation with no exception conditions.
* The upstream LTSSM trains once: no Recovery, no retrain at a higher generation (GEN1 to GEN2). openPCIE adds this ([LTSSM Limitations](#ltssm-limitations)).
* Define `LTSSM_ABBREVIATED` when compiling `ltssm.c` for a short power-up: `Polling.Active` TX count 1024 -> 16, `Detect.Quiet` timeout 12ms -> 1500 cycles.
* Hooks exist for the other LTSSM paths but are not implemented. The LTSSM is a guide and reference, not part of the model proper.
* The DLL initialisation is complete; it too is example code.

### C plus plus Support

`pcieModelClass` (declared in `pcieModelClass.h`, compiled into the library) maps the C functions one to one onto methods, with some defaulted arguments. The node number is set once, at construction. The LTSSM API (`ConfigurePcieLtssm()`, `InitLink()`, in `ltssm.c`/`ltssm.h`) is not part of the class.

```C++
class pcieModelClass
{
public:
               pcieModelClass       (const unsigned nodeIn) : node (nodeIn) {};

    // TLP generation
    pPktData_t memWrite             (const uint64_t addr, const PktData_t *data, const int length, const int tag,
                                     const uint32_t rid, const bool queue = false, const bool digest = false);

    pPktData_t memRead              (const uint64_t addr, const int length, const int tag, const uint32_t rid,
                                    const bool queue = false, const bool digest = false);

    pPktData_t completion           (const uint64_t addr, const PktData_t *data, const int status, const int fbe, const int lbe,
                                     const int length,  const int tag, const uint32_t cid, const uint32_t rid,
                                     const bool queue = false, const bool digest = false);

    pPktData_t partCompletion       (const uint64_t addr, const PktData_t *data, const int status, const int fbe, const int lbe,
                                     const int rlength, const int length, const int tag, const uint32_t cid, const uint32_t rid,
                                     const bool queue = false, const bool digest = false);

    pPktData_t cfgWrite             (const uint64_t addr, const PktData_t *data, const int length, const int tag,
                                    const uint32_t rid, const bool queue = false, const bool digest = false);

    pPktData_t cfgRead              (const uint64_t addr, const int length, const int tag, const uint32_t rid,
                                     const bool queue = false, const bool digest = false);

    pPktData_t ioWrite              (const uint64_t addr, const PktData_t *data, const int length, const int tag,
                                     const uint32_t rid, const bool queue = false, const bool digest = false);

    pPktData_t ioRead               (const uint64_t addr, const int length, const int tag, const uint32_t rid,
                                     const bool queue = false, const bool digest = false);

    pPktData_t message              (const int code, const PktData_t *data, const int length, const int tag, const uint32_t rid,
                                    const bool queue = false, const bool digest = false);


    // Flow control initialisation
    void       initFc               (void);

    // Queue flushing
    void       sendPacket           (void)

    // Dllps
    void       sendAck              (const int seq);
    void       sendNak              (const int seq);
    void       sendFC               (const int type,  const int vc,    const int hdrfc, const int datafc, const bool queue);
    void       sendPM               (const int type,  const bool queue = false);

    void       sendVendor           (const bool queue = false);
    void       sendVendor           (const int data,  const bool queue = false);

    // Physical layer Ordered sets etc.
    void       sendIdle             (const int ticks = 1);
    void       sendOs               (const int type);
    void       sendTs               (const int identifier, const int lane_num, const int link_num, const int n_fts,
                                     const int control, const bool is_gen2 = false);

    void       waitForCompletion    (const uint32_t count = 1);
    void       initialisePcie       (const callback_t    cb_func, void *usrptr);
    void       registerOsCallback   (const os_callback_t cb_func);
    uint32_t   getCycleCount        (void);
    void       configurePcie        (const config_t type, const int value = 0);

    // Physical layer event routines
    int        resetEventCount      (const int type);
    int        readEventCount       (const int type, uint32_t *ts_data);
    TS_t       getTS                (const int lane);

    // Miscellaneous support routines
    uint32_t   pcieRand             (void);
    void       pcieSeed             (const uint32_t seed);
    void       setTxEnabled         (void);
    void       setTxDisabled        (void);
    void       getPcieVersionStr    (char* sbuf, const int bufsize);

    // Memory access
    void       writeRamByteBlock    (const uint64_t addr, const PktData_t* const data, const int fbe, const int lbe,
                                     const int length);
    int        readRamByteBlock     (const uint64_t addr, PktData_t* const data, const int length);

    void       writeRamByte         (const uint64_t addr, const uint32_t data);
    void       writeRamHWord        (const uint64_t addr, const uint32_t data, const int little_endian = 0);
    void       writeRamWord         (const uint64_t addr, const uint32_t data, const int little_endian = 0);
    void       writeRamDWord        (const uint64_t addr, const uint64_t data, const int little_endian = 0);
    uint32_t   readRamByte          (const uint64_t addr);
    uint32_t   readRamHWord         (const uint64_t addr, const int little_endian = 0);
    uint32_t   readRamWord          (const uint64_t addr, const int little_endian = 0);
    uint64_t   readRamDWord         (const uint64_t addr, const int little_endian = 0);

    // Configuration space access
    void       writeConfigSpace     (const uint32_t addr, const uint32_t data);
    uint32_t   readConfigSpace      (const uint32_t addr);
    void       writeConfigSpaceMask (const uint32_t addr, const uint32_t data);
    uint32_t   readConfigSpaceMask  (const uint32_t addr);

private:
    unsigned node;
};
```

### Running the Model as an Endpoint

Endpoint features exist to give the root complex model a target: a configuration space, and automatic completions from the internal memory and the config space. An endpoint that only responds needs little code:

```C
#include <stdio.h>
#include <stdlib.h>
#include "pcieModelClass.h"
#include "ltssm.h"

static void VUserInput_1(pPkt_t pkt, int status, void* usrptr)
{
  /* Do stuff here with input */
}

static void ConfigureType0PcieCfg (pcieModelClass *pcie)
{
  /* Initialise the configuration space and mask here */
}

extern "C" void VUserMain1(int node)
{
    // Create a pcie model API object for this node 
    pcieModelClass *pcie = new pcieModelClass(node);

    // Initialise PCIe VHost, with input callback function and no user pointer.
    pcie->initialisePcie(VUserInput_1, NULL);

    // Configure the model for PIPE operation
    pcie->configurePcie(CONFIG_DISABLE_SCRAMBLING);
    pcie->configurePcie(CONFIG_DISABLE_8B10B);

    // Configure LTSSM for full timings (longer link training simulation time)
    ConfigurePcieLtssm(CONFIG_LTSSM_DETECT_QUIET_TO,      6000000, node);
    ConfigurePcieLtssm(CONFIG_LTSSM_POLL_ACTIVE_TO_COUNT, 1024,    node);

    // Make sure the link is out of electrical idle
    VWrite(LINK_STATE, 0, 0, node);

    // Use node number as seed
    pcie->pcieSeed(node);

    // Construct an endpoint PCIe configuration space
    ConfigureType0PcieCfg(pcie);

    // Initialise the link for 16 lanes
    InitLink(16, node);

    // Initialise flow control
    pcie->initFc();

    // Send out idles forever
    while (true)
    {
        pcie->sendIdle(100);
    }
}
```

The program, in order:

1. initialises the model with the callback `VUserInput_1`;
2. overrides defaults, then configures the LTSSM;
3. takes the link out of electrical idle with a low-level _VProc_ call (`VWrite(LINK_STATE, ...)`);
4. seeds the random generator and builds the config space;
5. trains the link, then initialises flow control;
6. sends idles forever. The model replaces them with its responses (completions, ACKs, flow control DLLPs) as needed.

Unless the endpoint starts transactions itself, nothing more is needed.

#### Configuration Space Helper Structures

`pci_express.h` has structures for building a valid Type 0 configuration space, limited to the PCI compatible region and the minimal capabilities. Each structure has a matching union with an array of 32-bit words of the same size.

<table>
<tr><th><sub><b>Structure</b></sub></th><th><sub><b>Union</b></sub></th><th><sub><b>Description</b></sub></th></tr>
<tr><td><sub><code>cfg_spc_type0_struct_t</code></sub></td><td><sub><code>cfg_spc_type0_t</code></sub></td><td><sub>Type 0 configuration space</sub></td></tr>
<tr><td><sub><code>cfg_spc_pcie_caps_struct_t</code></sub></td><td><sub><code>cfg_spc_pcie_caps_t</code></sub></td><td><sub>PCIe capabilities</sub></td></tr>
<tr><td><sub><code>cfg_spc_msi_caps_struct_t</code></sub></td><td><sub><code>cfg_spc_msi_caps_t</code></sub></td><td><sub>Message Signalled Interrupt capabilities</sub></td></tr>
<tr><td><sub><code>cfg_spc_pwr_mgmnt_caps_struct_t</code></sub></td><td><sub><code>cfg_spc_pwr_mgmnt_caps_t</code></sub></td><td><sub>Power Management capabilities</sub></td></tr>
</table>

Fill in the fields, then pass the words to `WriteConfigSpace`.

#### Setting Up the Configuration Space

By default the config space is a plain 4K x 32-bit memory, all 0: CfgWr writes every bit, CfgRd reads it back. To model a real one, fill it in `ConfigureType0PcieCfg`, left empty above. Below: a <u>minimal</u> Type 0 space for a proprietary network card, no PCIe extended capabilities. Background: [PCIe Primer](https://drive.google.com/file/d/1CECftcznLwcKDADtjpHhW13-IBHTZVXx), Part 4.

```C
static void ConfigureType0PcieCfg (pcieModelClass *pcie)
{
    unsigned        next_cap_ptr = 0;
    
    // -------------------------------------
    // PCI compatible header
    // -------------------------------------
    
    cfg_spc_type0_t     type0;
    cfg_spc_type0_t     type0_mask;
    cfg_spc_pcie_caps_t pcie_caps;
    cfg_spc_pcie_caps_t pcie_caps_mask;
    cfg_spc_msi_caps_t  msi_caps;
    cfg_spc_msi_caps_t  msi_caps_mask;
    pwr_mgmnt_caps_t    pwr_mgmnt_caps;
    pwr_mgmnt_caps_t    pwr_mgmnt_caps_mask;

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_PCI_HDR_SIZE_BYTES/4); idx++)
    {
        type0.words[idx]      = 0x00000000;
        type0_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_PCI_HDR_SIZE_BYTES;

    // Construct PCI compatible structure value, and set writable bits where appropriate
    type0.type0_struct.vendor_id               = 0x14fc;
    type0.type0_struct.device_id               = 0x0002;
    type0.type0_struct.command                 = 0x0006;     type0_mask.type0_struct.command = 0xfab8;
    type0.type0_struct.status                  = 0x0010;
    type0.type0_struct.revision_id             = 0x01;
    type0.type0_struct.prog_if                 = 0x00;       // don't care
    type0.type0_struct.subclass                = 0x80;       // other
    type0.type0_struct.class_code              = 0x02;       // network controller
    type0.type0_struct.cache_line_size         = 0x00;       type0_mask.type0_struct.cache_line_size = 0x00; 
    type0.type0_struct.bar[0]                  = 0x00000008; type0_mask.type0_struct.bar[0]          = 0x00000fff; // 32-bit, prefetchable, 4K
    type0.type0_struct.bar[1]                  = 0x00000008; type0_mask.type0_struct.bar[1]          = 0x000003ff; // 32-bit, prefetchable, 1K
    type0.type0_struct.bar[2]                  = 0x00000000;
    type0.type0_struct.bar[3]                  = 0x00000000;
    type0.type0_struct.bar[4]                  = 0x00000000;
    type0.type0_struct.bar[5]                  = 0x00000000;
    type0.type0_struct.expansion_rom_base_addr = 0x00000000; type0_mask.type0_struct.expansion_rom_base_addr = 0x000007fe;
    type0.type0_struct.capabilities_ptr        = next_cap_ptr;

    // Update config space and mask with values
    for (int idx = 0; idx < (CFG_PCI_HDR_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_PCI_HDR_SIZE_BYTES + idx*4, type0.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_PCI_HDR_SIZE_BYTES + idx*4, type0_mask.words[idx]);
    }
    
    // -------------------------------------
    // PCIe capability
    // -------------------------------------

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_PCIE_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie_caps.words[idx]      = 0x00000000;
        pcie_caps_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_PCIE_CAPS_SIZE_BYTES;

    pcie_caps.pcie_caps_struct.cap_id         = 0x10;
    pcie_caps.pcie_caps_struct.next_cap_ptr   = next_cap_ptr;
    pcie_caps.pcie_caps_struct.device_caps    = 0x00000001;   // max payload = 256 bytes
    pcie_caps.pcie_caps_struct.device_control = 0x2810;       pcie_caps_mask.pcie_caps_struct.device_control = 0x0000;
    pcie_caps.pcie_caps_struct.link_caps      = 0x0003fc12;   
    pcie_caps.pcie_caps_struct.link_control   = 0x0000;       pcie_caps_mask.pcie_caps_struct.link_control   = 0xf004;
    pcie_caps.pcie_caps_struct.link_status    = 0x0091;       
    pcie_caps.pcie_caps_struct.link_control2  = 0x0002;       pcie_caps_mask.pcie_caps_struct.link_control2  = 0xe06f;

    for (int idx = 0; idx < (CFG_PCIE_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_PCIE_CAPS_SIZE_BYTES + idx*4, pcie_caps.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_PCIE_CAPS_SIZE_BYTES + idx*4, pcie_caps_mask.words[idx]);
    }
    
    // -------------------------------------
    // MSI capability
    // -------------------------------------

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_MSI_CAPS_SIZE_BYTES/4); idx++)
    {
        msi_caps.words[idx]      = 0x00000000;
        msi_caps_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_MSI_CAPS_SIZE_BYTES;

    msi_caps.msi_caps_struct.cap_id           = 0x05;
    msi_caps.msi_caps_struct.next_cap_ptr     = next_cap_ptr;
    msi_caps.msi_caps_struct.mess_control     = 0x0080;     msi_caps_mask.msi_caps_struct.mess_control = 0xff8e;
    msi_caps.msi_caps_struct.mess_addr_lo     = 0x00000000; msi_caps_mask.msi_caps_struct.mess_addr_lo = 0x00000003;
    msi_caps.msi_caps_struct.mess_addr_hi     = 0x00000000; msi_caps_mask.msi_caps_struct.mess_addr_hi = 0x00000000;
    msi_caps.msi_caps_struct.mess_data        = 0x0000;     msi_caps_mask.msi_caps_struct.mess_data    = 0x0000;
    msi_caps.msi_caps_struct.mask             = 0x00000000; msi_caps_mask.msi_caps_struct.mask         = 0x00000000;
    msi_caps.msi_caps_struct.pending          = 0x00000000;

    for (int idx = 0; idx < (CFG_MSI_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_MSI_CAPS_SIZE_BYTES + idx*4, msi_caps.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_MSI_CAPS_SIZE_BYTES + idx*4, msi_caps_mask.words[idx]);
    }

    // -------------------------------------
    // Power managment capability
    // -------------------------------------

    // Default to all zeros and read-only
    for (int idx = 0; idx < (CFG_PWR_MGMT_CAPS_SIZE_BYTES/4); idx++)
    {
        pwr_mgmnt_caps.words[idx]      = 0x00000000;
        pwr_mgmnt_caps_mask.words[idx] = 0xffffffff;
    }

    next_cap_ptr += CFG_PWR_MGMT_CAPS_SIZE_BYTES;

    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.cap_id                        = 0x01;
    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.next_cap_ptr                  = 0x00; // last capability
    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.pwr_mgmnt_caps                = 0x0003;
    pwr_mgmnt_caps.pwr_mgmnt_caps_struct.pwr_mgmnt_control_status      = 0x0008;
    pwr_mgmnt_caps_mask.pwr_mgmnt_caps_struct.pwr_mgmnt_control_status = 0xe0fc;

    for (int idx = 0; idx < (CFG_PWR_MGMT_CAPS_SIZE_BYTES/4); idx++)
    {
        pcie->writeConfigSpace     (next_cap_ptr - CFG_PWR_MGMT_CAPS_SIZE_BYTES + idx*4, pwr_mgmnt_caps.words[idx]);
        pcie->writeConfigSpaceMask (next_cap_ptr - CFG_PWR_MGMT_CAPS_SIZE_BYTES + idx*4, pwr_mgmnt_caps_mask.words[idx]);
    }
}
```

### Model Limitations

_pcievhost_ is a traffic pattern generator, first built to drive an endpoint design before a commercial sign-off VIP was available. The API generates any mix of PHY, DLL and TLP patterns. It is not a root complex or endpoint implementation: user code must sequence the patterns into valid traffic. Extra functions exist _in a limited capacity_.

#### Endpoint Feature Limitations

* Targets: internal memory for MemRd/MemWr, configuration space for CfgRd/CfgWr.
* The config space is blank until the user program fills it ([Setting Up the Configuration Space](#setting-up-the-configuration-space)).
* A mask makes bits read-only. No other register bit types, such as write one to clear.

#### LTSSM Limitations

The LTSSM in `ltssm.c` is an example, not part of the model. It goes from electrical idle to L0 at a given speed. Upstream it does not:

  * Support any exception, error or timeout routes through the LTSSM
  * Support switching speeds through Recovery and retrain automatically
  * Switch to lower power states
  * Switch to directed states such as Disabled, Loopback or Hot Reset
  * Auto reverse lanes
  * Auto invert lane polarity
  * Auto limit link width

Hooks for all of these are in the code. Lane width is a parameter, fixed for the simulation. GEN1 to GEN2 switching also needs the clocks switched at the right LTSSM sub-state.

**openPCIE:** our `ltssm.c` adds the speed change through Recovery, both ways, and `LinkIdle()`/`ChangeLinkSpeed()` to follow or start one from L0. It also adds the Configuration and Recovery timeouts, lane reversal (`SetLaneReversal()`) and lane polarity inversion ([issues 52, 59-63](https://github.com/chili-chips/openPCIE/blob/main/5.sim/README.md#simulation-issues)). Here the PIPE PHY model switches the clocks, following the RC's PIPE rate. See [the Gen2 speed change](https://github.com/chili-chips/openPCIE/blob/main/5.sim/README.md#example-the-gen2-speed-change).

#### Model Verification

First deployment: driving an endpoint as 16 lanes GEN1 or 8 lanes GEN2; almost all testing is at these widths and speeds. Other widths are implemented and tested with two _pcieVHost_ modules back to back, one RC, one EP.
