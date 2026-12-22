# Endpoint lessons, as checks

The mistakes endpoints make most often, each as a PCI Express Base Specification 2.1 rule with the check that catches it. They come from bringing up openCologne-PCIE's endpoint against the [Artix-7 RC model](README.md) and on boards. Section numbers are 2.1's.

**Kind:** **wire**, a BFM check judges it on the link today; **new**, it can become one; **tool**, the BFM offers a tool or guide; **own**, it belongs to one endpoint's design and is not judged here.

## The table

<table>
<tr><th><sub>Rule</sub></th><th><sub>§</sub></th><th><sub>Kind</sub></th><th><sub>Check or plan</sub></th></tr>
<tr><td><sub>A TLP not Acked is sent again when the replay timer expires</sub></td><td><sub>3.5.2.1</sub></td><td><sub>wire</sub></td><td><sub><code>DL.REPLAY</code></sub></td></tr>
<tr><td><sub>An Acked TLP is purged: never sent again</sub></td><td><sub>3.5.2.1</sub></td><td><sub>wire</sub></td><td><sub><code>DL.REPLAY-ORDER</code> (a TLP behind the oldest unAcked); not self-tested, as pcieVHost has no hook to plant it (<a href="README.md#drive-and-check">Self-test</a>)</sub></td></tr>
<tr><td><sub>TLPs back to back: each one Acked or Naked, none lost</sub></td><td><sub>3.5.3.1</sub></td><td><sub>wire</sub></td><td><sub><code>DL.SEQ</code>, <code>DL.NAK</code>, <code>TL.CPL-ALL</code></sub></td></tr>
<tr><td><sub>One Nak until the TLP after it comes again (NAK_SCHEDULED); TLPs before the replay dropped without a Nak</sub></td><td><sub>3.5.3.1</sub></td><td><sub>wire</sub></td><td><sub><code>DL.BAD-TLP</code></sub></td></tr>
<tr><td><sub>A nullified TLP is dropped without a Nak</sub></td><td><sub>3.5.2.1</sub></td><td><sub>wire</sub></td><td><sub><code>DL.NAK</code> (<code>Faults()</code>, <code>FAULT_TX_NULLIFY</code>)</sub></td></tr>
<tr><td><sub>An Ack for a TLP never sent is a Data Link Protocol Error, discarded</sub></td><td><sub>3.5.2.1</sub></td><td><sub>wire</sub></td><td><sub><code>CFG.ERR-STATUS</code>, <code>TL.ERR-MSG</code> (<code>Faults()</code>)</sub></td></tr>
<tr><td><sub>DL_Inactive: retry buffer discarded, sequence numbers from 0</sub></td><td><sub>3.2.1</sub></td><td><sub>wire</sub></td><td><sub><code>DL.DOWN</code></sub></td></tr>
<tr><td><sub>InitFC1 sent again at least every 34 µs until FC_INIT1 is done</sub></td><td><sub>3.3.1</sub></td><td><sub>new</sub></td><td><sub>plan, M: the RC holds its InitFC1 past 34 µs (an <code>ltssm.c</code> or <code>initFc()</code> option); the checker times the endpoint's repeats</sub></td></tr>
<tr><td><sub>Advertised credits match what the endpoint can take; all returned</sub></td><td><sub>2.6.1</sub></td><td><sub>wire</sub></td><td><sub><code>FC.FORWARD</code>, <code>FC.RANGE</code>, <code>FC.RETURN</code>, <code>TL.ORDER</code> (a write lost to an overflow)</sub></td></tr>
<tr><td><sub>UpdateFC at least every 30 µs (+50 %) for a finite type</sub></td><td><sub>2.6.1.2</sub></td><td><sub>wire</sub></td><td><sub><code>FC.UPDATE-PERIOD</code></sub></td></tr>
<tr><td><sub>A Posted Request not held more than 10 µs</sub></td><td><sub>2.3.1</sub></td><td><sub>wire</sub></td><td><sub><code>FC.RETURN-10US</code></sub></td></tr>
<tr><td><sub>SKP Ordered Set every 1180 to 1538 symbols, also when a TLP is due</sub></td><td><sub>4.2.7.1</sub></td><td><sub>wire</sub></td><td><sub><code>PL.SKP</code></sub></td></tr>
<tr><td><sub>Ordered sets whole: no TS cut by an SKP</sub></td><td><sub>4.2.4.1, 4.2.7</sub></td><td><sub>wire</sub></td><td><sub><code>PL.OS-ONLY</code></sub></td></tr>
<tr><td><sub>A TS1 received in L0 starts Recovery</sub></td><td><sub>4.2.6.5</sub></td><td><sub>wire</sub></td><td><sub><code>Retrain()</code>, <code>PL.L0-ONLY</code>, <code>TL.CPL-ALL</code></sub></td></tr>
<tr><td><sub>16 Idle data symbols after the first received, counted from it</sub></td><td><sub>4.2.6.3.6, 4.2.6.4.4</sub></td><td><sub>wire</sub></td><td><sub><code>PL.TS-COUNT</code></sub></td></tr>
<tr><td><sub>Recovery.Idle times out after 2 ms</sub></td><td><sub>4.2.6.4.4</sub></td><td><sub>wire</sub></td><td><sub><code>PL.IDLE-TO</code> (<code>IDLE_TO=1</code>)</sub></td></tr>
<tr><td><sub>Recovery.RcvrLock times out after 24 ms to Configuration when TS were seen, not Detect</sub></td><td><sub>4.2.6.4.1</sub></td><td><sub>wire</sub></td><td><sub><code>LockTimeout()</code> (<code>LOCK_TO=1</code>; a tester error)</sub></td></tr>
<tr><td><sub>No SKP for 128 µs: electrical idle inferred, Recovery</sub></td><td><sub>4.2.6.5, Table 4-6</sub></td><td><sub>wire</sub></td><td><sub><code>NoSkp()</code> (<code>NO_SKP=1</code>), <code>PL.NOISE</code></sub></td></tr>
<tr><td><sub>EIOS sent whole before electrical idle</sub></td><td><sub>4.2.4.2</sub></td><td><sub>wire</sub></td><td><sub><code>PL.EIOS</code></sub></td></tr>
<tr><td><sub>Scrambling off only after two TS1 or TS2 in a row with Disable Scrambling</sub></td><td><sub>4.2.6.3.5</sub></td><td><sub>new</sub></td><td><sub>plan, M: on the serial line the RC sets Disable Scrambling in its TS; the checker sees the endpoint scramble until the second</sub></td></tr>
<tr><td><sub>Bad TLP and Bad DLLP logged as Correctable in Device Status</sub></td><td><sub>6.2.5, 7.8.5</sub></td><td><sub>wire</sub></td><td><sub><code>CFG.ERR-STATUS</code></sub></td></tr>
<tr><td><sub>Completion Timeout: not before 50 µs, by 50 ms</sub></td><td><sub>2.8</sub></td><td><sub>wire</sub></td><td><sub><code>TL.CPL-TO</code></sub></td></tr>
<tr><td><sub>No request of its own with Bus Master Enable clear</sub></td><td><sub>7.5.1.1</sub></td><td><sub>wire</sub></td><td><sub><code>TL.REQ-BME</code></sub></td></tr>
<tr><td><sub>A configuration request of more than 1 DW is Malformed; an unsupported request gets UR</sub></td><td><sub>2.3.1, 2.2.7</sub></td><td><sub>wire</sub></td><td><sub><code>TL.MALFORMED</code>, <code>TL.UR</code></sub></td></tr>
<tr><td><sub>A read returns what was written before it</sub></td><td><sub>2.4.1</sub></td><td><sub>wire</sub></td><td><sub><code>TL.ORDER</code></sub></td></tr>
<tr><td><sub>A configuration read answered well inside 50 µs while DMA runs both ways: neither a stream of Completions into the endpoint nor a long queue of its own writes (each Completion waits for those, 2.4.1) may hold it</sub></td><td><sub>2.4.1, 2.8</sub></td><td><sub>wire</sub></td><td><sub><code>TL.CPL-WAIT</code> (case <code>cfg-dma</code>; with <code>CFG_DMA_C2H=1</code>, <code>FC_RATE=</code>: writes only). Run several seeds: the wait depends on the stream's pattern</sub></td></tr>
<tr><td><sub>An MSI goes behind the data writes queued before it, and only those: waiting for an empty Tx queue starves it while DMA runs. Nor may it take the Completion engine from a request already taken</sub></td><td><sub>2.4.1</sub></td><td><sub>wire</sub></td><td><sub>Prog mode: the n-th MSI finds n &times; <code>MSI_EVERY</code> buffers in memory. <code>MSI_EVERY=1</code>, an MSI a buffer, with <code>cfg-dma</code>: no MSI lost, <code>TL.CPL-WAIT</code></sub></td></tr>
<tr><td><sub>The endpoint's line: bit errors</sub></td><td><sub>4.2</sub></td><td><sub>tool</sub></td><td><sub>the BER bound line, serial (below)</sub></td></tr>
<tr><td><sub>Throughput and latency</sub></td><td><sub>–</sub></td><td><sub>tool</sub></td><td><sub>the <code>===&gt; Probe:</code> lines, <code>Stream()</code>'s <code>===&gt; CPU</code> lines; <code>ACK=N</code> and <code>RC_HOST=</code> for a slower host. Plan, M: a <code>run-perf.sh</code> for the BFM's own regression</sub></td></tr>
<tr><td><sub>TLPs in a waveform</sub></td><td><sub>–</sub></td><td><sub>tool</sub></td><td><sub>plan, M: the RC's PIPE TLPs, both ways, as a DW stream in the bench, for a waveform viewer's TLP decoder</sub></td></tr>
<tr><td><sub>AER: each error its own status bit, RW1C, a First Error Pointer that names a set bit; a Requester's UR/CA Completion sets Status only</sub></td><td><sub>7.10, 6.2.3.2.4</sub></td><td><sub>wire</sub></td><td><sub><code>CFG.AER</code> (<code>Aer()</code>, <code>CASE=aer</code>); skipped without AER</sub></td></tr>
<tr><td><sub>Advisory Non-Fatal: UE status only when ANF unmasked. Correctable bit 13 always; the Uncorrectable bit, First Error Pointer and ERR_COR only with the Advisory Non-Fatal Mask clear (masked by default)</sub></td><td><sub>6.2.4.3, Figure 6-2</sub></td><td><sub>wire</sub></td><td><sub><code>CFG.AER</code> (<code>Aer()</code>, both mask settings when writable)</sub></td></tr>
<tr><td><sub>A board's DMA beats the simulation's: the bench's status polls cost link time a driver does not spend</sub></td><td><sub>–</sub></td><td><sub>tool</sub></td><td><sub><code>CASE=dma-rate</code> (host_dma.h): Loop mode, 8 KB buffers, the handler's reads at each MSI only, as LitePCIe's driver</sub></td></tr>
<tr><td><sub>A host that rewrites a DMA buffer late or early: sum errors in place, sync errors only where a frame starts; a lost chunk moves every header after it</sub></td><td><sub>–</sub></td><td><sub>tool</sub></td><td><sub><code>CASE=stale-buf</code>: the planted ones found, and what a frame checker would count</sub></td></tr>
<tr><td><sub>A host's RCB (64 at the CM5 and on x86) is only where a split Completion must end, not its size: the CM5 sends 256-byte CplDs (224 MB/s host to EP); 64-byte ones would cap it near 180</sub></td><td><sub>–</sub></td><td><sub>tool</sub></td><td><sub><code>cm5_rpi</code> refit to Largest CplD 256; <code>HOST_CPL_BYTES</code> sets it, the RCB rule stays in the self-check</sub></td></tr>
<tr><td><sub>An endpoint FIFO deep enough for a camera's lines behind a host's credit pace</sub></td><td><sub>2.6.1</sub></td><td><sub>tool</sub></td><td><sub><code>CASE=cam</code> (<code>cam_ov5647</code>): the FIFO's peak; <code>CAM_FIFO=N</code> too small shows as loss</sub></td></tr>
<tr><td><sub>The order to bring an endpoint up</sub></td><td><sub>–</sub></td><td><sub>tool</sub></td><td><sub><a href="#bringing-up-an-endpoint">Bringing up an endpoint</a></sub></td></tr>
<tr><td><sub>A retry buffer of one TLP, slow posted credits</sub></td><td><sub>3.5.2.1, 2.6.1</sub></td><td><sub>tool</sub></td><td><sub>throughput only, not a rule: see the probes above</sub></td></tr>
<tr><td><sub>Internal buses, clocking, the FPGA tools, the board</sub></td><td><sub>–</sub></td><td><sub>own</sub></td><td><sub>not on the link: the endpoint's own assertions and lab tests</sub></td></tr>
</table>

## The BER bound

On the serial line (`IFACE=serial`) the checker sums up the endpoint's line as a bound:

`===> Checker: the endpoint's line: N bits in L0, k TLP(s) rejected unasked: BER < X (95 % upper bound; ...)`

- **N:** time in L0 × line rate × lanes.
- **k:** the endpoint's TLPs the RC rejected (bad LCRC or Receiver Error) outside its error injection.
- **X:** a Poisson bound, chi²(0.95, 2k+2) / 2N. That is 3.0/N for k = 0, 4.7/N for 1, 6.3/N for 2.

A run with line noise (`NOISE=US`) prints none. A bound of 1e-12 needs 3e12 error-free bits, hours of link time. So in simulation it only shows the model's line is clean. On a board, the same formula over the endpoint's own error counters gives its real bound.

## Bringing up an endpoint

Enable the stages in this order; each needs the ones before it.

1. **Link up, literal:** `make run A7RC=1`. Only what the lab RC sends: training, flow control, the firmware's requests. Fails here are `PL.*` (training, ordered sets) and `FC.INIT-*`.
2. **Enumeration:** `make run CASE=be`. Every `CASE=` run starts with the firmware, the configuration sweep and Max_Payload_Size, then one small stage. Fails here are `CFG.*`: the header, capabilities, read-only and RW1C bits.
3. **Requests, lite:** `make run PROFILE=lite CASE=mix,ur,burst,stream`. `TL.*` and `FC.*`: Completions, ordering, credits.
4. **The link under faults:** `CASE=faults,retrain,speed`. `DL.*`: Ack/Nak, replay, the RC's bad TLPs; `PL.SPEED`, Recovery.
5. **Everything, lite:** `make run PROFILE=lite`; then the full profile and `make regress SEEDS=10`.
6. **The endpoint's own counters:** an error-injection adapter (`err-inj`) checks its replays too.

What a failure points to:

<table>
<tr><th><sub>Fails</sub></th><th><sub>Where to look</sub></th></tr>
<tr><td><sub><code>PL.*</code></sub></td><td><sub>the LTSSM: TS counts and fields, SKP pacing, EIOS, timeouts</sub></td></tr>
<tr><td><sub><code>DL.NAK</code>, <code>DL.BAD-TLP</code></sub></td><td><sub>the receive path: LCRC, sequence numbers; on a board, the host-to-endpoint signal</sub></td></tr>
<tr><td><sub><code>DL.REPLAY*</code>, <code>DL.DUPLICATE</code></sub></td><td><sub>the retry buffer: what is kept, when it is purged and replayed; duplicates mean lost Acks</sub></td></tr>
<tr><td><sub><code>FC.*</code></sub></td><td><sub>credit counters: advertised vs buffer size, UpdateFC timing</sub></td></tr>
<tr><td><sub><code>TL.CPL-ALL</code>, <code>TL.ORDER</code></sub></td><td><sub>a lost or reordered request or Completion, often a TX arbiter</sub></td></tr>
<tr><td><sub><code>CFG.*</code></sub></td><td><sub>the configuration space: masks of read-only and RW1C bits</sub></td></tr>
<tr><td><sub><code>**** ERROR: RC model</code></sub></td><td><sub>the tester: a request without its Completion, a stage that could not run</sub></td></tr>
</table>

On a board, read the endpoint's link counters first:

- **Code errors:** the host-to-endpoint signal.
- **Naks received, replay timeouts:** the endpoint-to-host signal.
- **Recoveries, link downs:** a link that retrains or drops.

--------------------
#### End of Document
