# Co-simulation VIP: upstream copies

The files of the [wyvernSemi](https://github.com/wyvernSemi) models this BFM builds, with LF line endings and the changes [`../../4.build/vip-import.sh`](../../4.build/vip-import.sh) applies (VProc byte-enable ports left open, `` `fatal`` calls `tb.Fatal`, the transaction taps, `.sv`/`.svh` names). GPL-3.0-or-later, by Simon Southwell (each folder has its `LICENSE`).

<table>
<tr><th><sub>Folder</sub></th><th><sub>Upstream</sub></th><th><sub>Version</sub></th></tr>
<tr><td><sub><code>vproc</code></sub></td><td><sub><a href="https://github.com/wyvernSemi/vproc">wyvernSemi/vproc</a></sub></td><td><sub><code>VERSION_1_13_4</code> (8fa7a6d)</sub></td></tr>
<tr><td><sub><code>pcievhost</code></sub></td><td><sub><a href="https://github.com/wyvernSemi/pcievhost">wyvernSemi/pcievhost</a></sub></td><td><sub><code>VESRSION_1_9_3</code> (sic, 77d6462)</sub></td></tr>
<tr><td><sub><code>mem_model</code></sub></td><td><sub><a href="https://github.com/wyvernSemi/mem_model">wyvernSemi/mem_model</a></sub></td><td><sub><code>main</code> c7b9c62</sub></td></tr>
</table>

Only the files the build uses are here; docs and examples stay upstream. [`../../4.build/build-vip.sh`](../../4.build/build-vip.sh) builds them, with [`../patches`](../patches) applied.

To upgrade: set the new version in [`../../4.build/vip-import.sh`](../../4.build/vip-import.sh), run it, update this table, run the self-test on every simulator.

--------------------
#### End of Document
