# Endpoint lessons, as checks

What an endpoint built on this BFM most often gets wrong, each as a rule of the PCI Express Base Specification 2.1 and what checks it here. The list comes from bringing up openCologne-PCIE's endpoint against the [Artix-7 RC model](README.md) and on boards. Section numbers are 2.1's.

**Kind:** **wire**, a BFM check judges it on the link today; **new**, it can become one; **tool**, the BFM gives a tool or a guide for it; **own**, it belongs to one endpoint's design and is not judged here.

## The table

| Rule | § | Kind | Check or plan |
|---|---|---|---|
| A TLP not Acked is sent again when the replay timer expires | 3.5.2.1 | wire | `DL.REPLAY` |
| An Acked TLP is purged: never sent again | 3.5.2.1 | wire | `DL.REPLAY-ORDER` (a TLP behind the oldest unAcked); not self-tested: pcieVHost has no hook to plant it ([Self-test](README.md#drive-and-check)) |
| TLPs back to back: each one Acked or Naked, none lost | 3.5.3.1 | wire | `DL.SEQ`, `DL.NAK`, `TL.CPL-ALL` |
| One Nak until the TLP after it comes again (NAK_SCHEDULED): the TLPs before the replay dropped without a Nak | 3.5.3.1 | wire | `DL.BAD-TLP` |
| A nullified TLP is dropped without a Nak | 3.5.2.1 | wire | `DL.NAK` (`Faults()`, `FAULT_TX_NULLIFY`) |
| An Ack for a TLP never sent is a Data Link Protocol Error, discarded | 3.5.2.1 | wire | `CFG.ERR-STATUS`, `TL.ERR-MSG` (`Faults()`) |
| DL_Inactive: the retry buffer discarded, sequence numbers from 0 | 3.2.1 | wire | `DL.DOWN` |
| InitFC1 sent again at least every 34 µs until FC_INIT1 is done | 3.3.1 | new | plan, M: the RC holds back its InitFC1 past 34 µs (an `ltssm.c` or `initFc()` option); the checker times the endpoint's repeats |
| Advertised credits match what the endpoint can take; all returned | 2.6.1 | wire | `FC.FORWARD`, `FC.RANGE`, `FC.RETURN`, `TL.ORDER` (a write lost to an overflow) |
| UpdateFC at least every 30 µs (+50 %) for a finite type | 2.6.1.2 | wire | `FC.UPDATE-PERIOD` |
| A Posted Request not held more than 10 µs | 2.3.1 | wire | `FC.RETURN-10US` |
| SKP Ordered Set every 1180 to 1538 symbols, also when a TLP is due | 4.2.7.1 | wire | `PL.SKP` |
| Ordered sets whole: no TS cut by an SKP | 4.2.4.1, 4.2.7 | wire | `PL.OS-ONLY` |
| A TS1 received in L0 starts Recovery | 4.2.6.5 | wire | `Retrain()`, `PL.L0-ONLY`, `TL.CPL-ALL` |
| 16 Idle data symbols after the first received, counted from it | 4.2.6.3.6, 4.2.6.4.4 | wire | `PL.TS-COUNT` |
| Recovery.Idle times out after 2 ms | 4.2.6.4.4 | wire | `PL.IDLE-TO` (`IDLE_TO=1`) |
| Recovery.RcvrLock times out after 24 ms to Configuration when TS were seen, not Detect | 4.2.6.4.1 | wire | `LockTimeout()` (`LOCK_TO=1`; a tester error) |
| No SKP for 128 µs: electrical idle inferred, Recovery | 4.2.6.5, Table 4-6 | wire | `NoSkp()` (`NO_SKP=1`), `PL.NOISE` |
| EIOS sent whole before electrical idle | 4.2.4.2 | wire | `PL.EIOS` |
| Scrambling off only after two TS1 or TS2 in a row with Disable Scrambling | 4.2.6.3.5 | new | plan, M: the RC sets Disable Scrambling in its TS on the serial line; the checker sees the endpoint scramble until the second |
| Bad TLP and Bad DLLP logged as Correctable in Device Status | 6.2.5, 7.8.5 | wire | `CFG.ERR-STATUS` |
| Completion Timeout: not before 50 µs, by 50 ms | 2.8 | wire | `TL.CPL-TO` |
| No request of its own with Bus Master Enable clear | 7.5.1.1 | wire | `TL.REQ-BME` |
| A configuration request of more than 1 DW is Malformed; an unsupported request gets UR | 2.3.1, 2.2.7 | wire | `TL.MALFORMED`, `TL.UR` |
| A read returns what was written before it | 2.4.1 | wire | `TL.ORDER` |
| The endpoint's line: bit errors | 4.2 | tool | the BER bound line, serial (below) |
| Throughput and latency | – | tool | the `===> Probe:` lines, `Stream()`'s `===> CPU` lines, `ACK=N` and `RC_HOST=` for a slower host; plan, M: a `run-perf.sh` for the BFM's own regression |
| TLPs in a waveform | – | tool | plan, M: the RC's PIPE TLPs, both ways, as a DW stream in the bench for a waveform viewer's TLP decoder |
| The order to bring an endpoint up | – | tool | [Bringing up an endpoint](#bringing-up-an-endpoint) |
| A retry buffer of one TLP, slow posted credits | 3.5.2.1, 2.6.1 | tool | throughput only, not a rule: the probes above |
| Internal buses, clocking, the FPGA tools, the board | – | own | not on the link; the endpoint's own assertions and lab tests |

## The BER bound

On the serial line (`IFACE=serial`) the checker prints the endpoint's line as a bound:

`===> Checker: the endpoint's line: N bits in L0, k TLP(s) rejected unasked: BER < X (95 % upper bound; ...)`

N is the time in L0 times the line rate times the lanes. k counts the endpoint's TLPs the RC rejected (bad LCRC or Receiver Error) outside its error injection. The bound is Poisson: X = chi²(0.95, 2k+2) / 2N: 3.0/N for k = 0, 4.7/N for 1, 6.3/N for 2. A run with line noise (`NOISE=US`) prints none. A bound of 1e-12 needs 3e12 bits without an error: hours of link time, so in simulation it shows only that the model's line is clean; on a board, the same formula over the endpoint's own error counters gives its real bound.

## Bringing up an endpoint

Enable the stages in this order. Each step needs the ones before it.

1. **Link up, literal:** `make run A7RC=1`. Only what the lab RC sends: training, flow control, the firmware's requests. Fails here are `PL.*` (training, ordered sets) and `FC.INIT-*`.
2. **Enumeration:** `make run CASE=be`: every `CASE=` run starts with the firmware, the configuration sweep and Max_Payload_Size, then one small stage. `CFG.*` fails here: the header, capabilities, read-only and RW1C bits.
3. **Requests, lite:** `make run PROFILE=lite CASE=mix,ur,burst,stream`. `TL.*` and `FC.*`: Completions, ordering, credits.
4. **The link under faults:** `CASE=faults,retrain,speed`. `DL.*`: Ack/Nak, replay, the RC's bad TLPs; `PL.SPEED`, Recovery.
5. **Everything, lite:** `make run PROFILE=lite`; then the full profile and `make regress SEEDS=10`.
6. **The endpoint's own counters:** with an error-injection adapter (`err-inj`), its replays are checked too.

What a failure means:

| Fails | Where to look |
|---|---|
| `PL.*` | the LTSSM: TS counts and fields, SKP pacing, EIOS, timeouts |
| `DL.NAK`, `DL.BAD-TLP` | the receive path: LCRC, sequence numbers; on a board, the host-to-endpoint signal |
| `DL.REPLAY*`, `DL.DUPLICATE` | the retry buffer: what is kept, when it is purged and replayed; duplicates mean lost Acks |
| `FC.*` | credit counters: advertised vs buffer size, UpdateFC timing |
| `TL.CPL-ALL`, `TL.ORDER` | a lost or reordered request or Completion, often a TX arbiter |
| `CFG.*` | the configuration space: masks of read-only and RW1C bits |
| `**** ERROR: RC model` | the tester: a request without its Completion, a stage that could not run |

On a board, read the endpoint's link counters first: code and disparity errors judge the host-to-endpoint signal; Naks received and replay timeouts the endpoint-to-host one; receive buffer over- and underflows a missing shared REFCLK.

--------------------
#### End of Document
