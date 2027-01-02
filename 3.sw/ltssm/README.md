# LTSSM support code for _pcieVHost_

A _partial_ model of the PCIE LTSSM, the link training state machine. It is incomplete, but it powers up from electrical idle to link up in L0.

It is not part of _pcievhost_ proper: it sits on top of the model's API. User code can link it in. In this repo's self-test, `5.sim-regression/Makefile` compiles it with the user code into `libuser.a` (in `work/<SIM>/<config>/`).

Our additions (`ltssm-openpcie.patch` against upstream's `ltssm.c.orig`; the API in `ltssm.h`, which `4.build/build-vip.sh` also installs as the VIP's `include/ltssm.h`: one header for ltssm.c and the user code): speed changes and Recovery from L0 (`LinkIdle()`, `ChangeLinkSpeed()`, `RetrainLink()`), EIEOS at 5.0 GT/s (`SendTsEie()`, 4.2.4.2), the Artix-7 RC profile, the substates' timeouts, and the states upstream only sketched:

- Hot Reset, Disabled, Loopback (4.2.6.9-4.2.6.11): directed from Recovery.Idle (`HotResetLink()`, `DisableLink()`, `LoopbackLink()`) or entered on two TS1s with the bit; a loopback slave echoes its receiver (`SetLoopback()`).
- A link narrower than the port (4.2.6.3): Configuration takes lanes 0 up that answered in Polling, x1, x2, x4, x8 or x16; from Configuration.Complete the model sends on those only, the rest electrically idle (`GetLinkWidth()`; `SetLinkLanes()` in `pcievhost-speed.patch`). Upstream took the highest lane that answered and striped over all.
- LinkUp lost (`SetLinkDownMonitor()`, `GetLinkDowns()`): the Data Link Layer reset (`ResetDll()`), flow control again once back in L0.
- L1 and L2/L3 Ready as `LinkIdle()`'s resting states (`LinkEnterL1()`, `LinkEnterL2()`); a Downstream Port answers the partner's PM_Enter_L1/L23 (`PmRespond()`); Tx_L0s (`LinkTxL0s()`); Polling.Compliance after 24 ms in Polling.Active without the partner (`SendCompliance()`).
