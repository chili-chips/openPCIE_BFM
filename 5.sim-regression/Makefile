# SPDX-FileCopyrightText: 2026 Chili.CHIPS
#
# SPDX-License-Identifier: BSD-3-Clause

# =============================================================================
# openPCIE_BFM self-test: the Artix-7 RC model (node 2) against the endpoint model
# (node 1), two pcieVHost nodes back to back on a PIPE link (tb.sv).
#
# Run FROM THIS FOLDER, on Linux or WSL:
#   make [SIM=...] [run]   build and run (the default goal): exit 0 on RC MODEL
#                          RESULT: PASS, the simulator's exit 0, no Fatal:/Error:
#                          line; make OPTION=... alone runs too
#   make all               build only
#   make all-sims          run on every simulator, one line each
#   make regress           the tester over seeds 1 to SEEDS
#   make mutants           the checker against broken endpoints: each must fail
#                          its rule (../4.build/mutants.py, MUTANT_JOBS at a time)
#   make mutants SELFTEST_BUG=<name>[,<name>]  those mutants only (the
#                          planted bugs: README.md, Self-test)
#   make cocotb-mutants    cocotb's fault tests against planted bugs: each
#                          must fail its rule (cocotb/run-mutants.sh);
#                          SELFTEST_BUG=<name>[,<name>] those only
#   make sanity            the sanity list (run-sanity.sh), a few minutes
#   make regression        the regression list (run-regression.sh)
#   make rate-sweep        config reads during a posted stream, the host ever
#                          slower (FC_RATE 4 to 70): every Completion within
#                          50 us (../4.build/rate-sweep.sh), GEN=1
#   make userlib           the models' C code only (libuser.a): cocotb's
#                          endpoint at the PIPE links it (cocotb/Makefile pipe-bfm),
#                          and cocotb's RC at the PIPE (pipe-rc)
#   make lint              Verible on our SystemVerilog (../4.build/lint.verible)
#   make pipe-unit         the PIPE adapters alone, no model (tb_pipe.sv)
#   make clean             removes work/
#
# Everything a build or run makes goes to work/: work/<SIM>/<config>/ (the
# build, run.log), work/regress/<config>/<seed>/, work/logs/.
#
# SIM    verilator (default), icarus, xsim (Vivado), janushdl (jhdl)
# LANES  1 (default) or 4
# GEN    the fastest rate both sides advertise: 1 or 2 (default 2 at x1, 1 at x4)
# PHY    none (default): the models meet at the PIPE; core: the RC model is
#        the MAC (2.rtl/pipe_mac_adapter.sv) of a PIPE PHY (2.rtl/pipe_phy_core.sv)
# A7RC   0 (default): the RC model is a tester; 1: literal, only what the lab
#        RC sends
# WRAP   n (default): both nodes in PIPExN__pcieVHost; x1: RCPIPEx1__pcieVHost
#        and PIPEx1__pcieVHost (x1, Gen1 only)
# EP_SCRAMBLE 1: the endpoint model scrambles at the PIPE, as a MAC on a PIPE
#        PHY (cocotb pipe-bfm). Default 0: unscrambled, as the RC model asks
# RC_SCRAMBLE 1: the RC model scrambles at the PIPE, for an endpoint MAC that
#        does (cocotb pipe-rc). Default 0: Disable Scrambling in its TS
# EP_EXPECT  a header with the endpoint's IDs and BAR sizes for the RC model's
#        checks (A7RC_EP_EXPECT; cocotb pipe-rc). Default: the endpoint model's
# SEED   the tester's random stimulus (default 1), read at run time
# INIT_SEED  Verilator: the registers start at random values, so a missing
#        reset shows; the seed is printed (default: a random one). INIT_SEED=<n>
#        repeats a run, INIT_SEED=off starts them at 0
# MIX    the tester's random mix: N writes and reads (default 64), read at
#        run time; sustained load, as on hardware. About 0.4 us a request:
#        MIX=1000 ends at 890 us; above MIX=3000 raise RUN_US
# SOAK   the tester's read soak: N 1-DW reads at the highest rate, all 32
#        tags busy (default 0, off), read at run time; raise RUN_US to fit
# HDR    N rounds of a write and a read with random Requester IDs (bus not 0),
#        Tags and Byte Enables: DW0 told from DW1 (default 0, off; CASE=headers:
#        200), read at run time
# CFG_RACE the silent-endpoint trigger: N 1-DW reads of BAR0 and BAR2, all 32
#        tags busy, config reads of 00h-FFh among them (default 0, off; CASE=cfg-race:
#        4000), read at run time
# CFG_RACE_GAP  the first half: a config read after 0 to 2G memory reads, by
#        seed (default 8); the second half dense. 0: all dense
# CFG_RACE_DW  a memory read's DWs at most, 1 to 16 at random (default 16)
# CFG_DMA  config reads during the endpoint's DMA, both ways: N reads, steady,
#        then in bursts (default 0, off; CASE=cfg-dma: 1000), read at run time
# CFG_DMA_C2H 1: ... the endpoint streams posted writes only, without pause;
#        each read must complete within CFG_DMA_LIMIT_US (TL.CPL-WAIT)
# CFG_DMA_LIMIT_US  ... the limit, us (default 50: the shortest Completion Timeout)
# REG_REGIONS  BAR space of registers, not memory: "bar:offset:bytes,..."; no
#        TL.ORDER read-back there (LitePCIe's CSR window is one already)
# FC_RATE  a slow host: the RC frees a credit every N symbol times (default 4;
#        24: about 167 MB/s of writes at 2.5 GT/s), read at run time
# ORDER_PC producer and consumer: the endpoint writes blocks, a flag after
#        each, then counts them; about N reads of the count, each Completion's
#        blocks in memory (TL.ORDER-PC; default 0, off; CASE=order-pc: 400),
#        read at run time
# BAR_DMA  N KB of host writes into BAR0 while the endpoint's DMA reads the
#        host's memory, then the same again with D2a kept: the DMA's MB/s each
#        time (default 0, off; CASE=bar-dma: 16), read at run time.
#        BAR_DMA_TLP bytes a write (128), BAR_DMA_BURST bytes a burst (4096),
#        BAR_DMA_GAP_NS between bursts (0)
# IDLE_TO 1: a Recovery whose Recovery.Idle has no Idle data from the RC: the
#        endpoint must time out to Recovery.RcvrLock (PL.IDLE-TO); 2-4 ms more,
#        RUN_US 15000 (default 0, off), read at run time
# LOCK_TO 1: a disturbed link: a Recovery in which the RC never sends 8 good TS1
#        in a row; after 24 ms the endpoint must go from Recovery.RcvrLock to
#        Configuration, LinkUp held; RUN_US 30000 (default 0, off), read at run time
# NO_SKP 1: the RC sends no SKP Ordered Set in L0; after 128 us the endpoint
#        must go to Recovery by itself. Optional in the spec, and the endpoint
#        here does not, so it fails (default 0, off), read at run time
# BURST  the tester's posted burst: N 1-DW writes back to back (default 64;
#        0 skips it), read at run time
# BURST_ROUNDS  R rounds of the burst, each read back (default 1)
# ACK    the RC's Ack delay, symbol times (default: the profile's, 92 at x1)
# HOT_RESET 0: the tester's Hot Reset left out (default 1: 2 ms of link time)
# LOOPBACK 0: the tester's Loopback left out (default 1: 2 ms of link time)
# COMPLIANCE 1: Hot Reset, then the RC electrically idle 60 ms: the endpoint's
#        Polling.Compliance (PL.COMPLIANCE; default 0, off), read at run time
# PERST  0: the tester's second Fundamental Reset (PERST#, PL.PERST) left out
#        (default 1: 100 us of PERST#, then training), read at run time
# NOISE  US: line noise for US microseconds, towards the endpoint, then the RC,
#        reads outstanding (PL.NOISE; default 0, off; 20 is past four replay
#        timers at Gen1), read at run time
# PROFILE lite or full (default): lite judges only what a Linux host uses
# CASE   one testcase: after the firmware and the configuration sweep, only
#        that stage of the tester (3.sw/a7rc/README.md, Testcases), e.g.
#        CASE=ur; read at run time (A7RC_CASE; default: every stage)
# RUN_US time limit in us (default 12000: a Gen1 run takes about 9.2 ms; 15000 with IDLE_TO=1 or IFACE=serial, 35000 with
#        LOCK_TO=1, 70000 with COMPLIANCE=1)
# SEEDS  make regress: seeds 1 to SEEDS (default 10), REGRESS_JOBS at a time
#        (default 4), by ../4.build/regress.sh; Verilator or Icarus
# WAVES  1: make run also writes the waveform, work/waves/<SIM>.<config>.fst,
#        and a WaveCrux session for it, work/waves/<SIM>.<config>.wavecrux
#        (../4.build/wavecrux-session.py; default 0)
#
# The VIP (VProc, pcieVHost, mem_model) is built once per version by
# ../4.build/build-vip.sh into ~/.cache/openPCIE_BFM/vip.d/<stamp>, with
# 1.upstream/patches/pcievhost-speed.patch and
# 1.upstream/patches/vproc-coroutine.patch.
# =============================================================================

COCOTB ?= 0
export COCOTB

SIM    ?= verilator
WRAP   ?= n
LANES  ?= 1
GEN    ?= $(if $(or $(filter 4,$(LANES)),$(filter x1,$(WRAP))),1,2)
PHY    ?= none
A7RC   ?= 0
SEED   ?= 1
ifndef INIT_SEED
  INIT_SEED := $(shell bash -c 'echo $$((RANDOM + 1))')
endif
export INIT_SEED
INIT_ARGS = $(if $(filter off,$(INIT_SEED)),,+verilator+rand+reset+2 +verilator+seed+$(INIT_SEED))
MIX    ?= 64
SOAK   ?= 0
HDR    ?= 0
export A7RC_HDR = $(HDR)
CFG_RACE ?= 0
export A7RC_CFG_RACE = $(CFG_RACE)
CFG_RACE_GAP ?=
export A7RC_CFG_RACE_GAP = $(CFG_RACE_GAP)
CFG_RACE_DW ?=
export A7RC_CFG_RACE_DW = $(CFG_RACE_DW)
CFG_DMA ?= 0
export A7RC_CFG_DMA = $(CFG_DMA)
CFG_DMA_C2H ?= 0
export A7RC_CFG_DMA_C2H = $(CFG_DMA_C2H)
CFG_DMA_LIMIT_US ?=
export A7RC_CFG_DMA_LIMIT_US = $(CFG_DMA_LIMIT_US)
REG_REGIONS ?=
export A7RC_REG_REGIONS = $(REG_REGIONS)
FC_RATE ?=
export A7RC_FC_RATE = $(FC_RATE)
ORDER_PC ?= 0
export A7RC_ORDER_PC = $(ORDER_PC)
BAR_DMA ?= 0
export A7RC_BAR_DMA = $(BAR_DMA)
BAR_DMA_TLP ?=
export A7RC_BAR_DMA_TLP = $(BAR_DMA_TLP)
BAR_DMA_BURST ?=
export A7RC_BAR_DMA_BURST = $(BAR_DMA_BURST)
BAR_DMA_GAP_NS ?=
export A7RC_BAR_DMA_GAP_NS = $(BAR_DMA_GAP_NS)
IDLE_TO ?= 0
LOCK_TO ?= 0
export A7RC_LOCK_TO = $(LOCK_TO)
NO_SKP ?= 0
export A7RC_NO_SKP = $(NO_SKP)
BURST  ?= 64
export A7RC_BURST = $(BURST)
BURST_ROUNDS ?= 1
export A7RC_BURST_ROUNDS = $(BURST_ROUNDS)
CASE   ?=
export A7RC_CASE = $(CASE)
ACK    ?=
START_US ?=
export A7RC_START_US = $(START_US)
export A7RC_ACK_TICKS = $(ACK)

# MPS: Max_Payload_Size the RC sets, 128, 256 or 512 bytes, at most what the
# endpoint supports (default: by RC_HOST's policy; without one 512 for seeds
# 1, 5, 9..., 256 for 3, 7..., 128 for even ones)
# MPS_POLICY: Linux's, default (the root port's MPS, RP_MPS) or perf
# (pci=pcie_bus_perf: the most both support, MRRS = MPS); default: RC_HOST's
# RP_MPS: the root port's MPS at reset, 128, 256 or 512 (default: RC_HOST's)
MPS ?=
export A7RC_MPS = $(MPS)
MPS_POLICY ?=
export A7RC_MPS_POLICY = $(MPS_POLICY)
RP_MPS ?=
export A7RC_RP_MPS = $(RP_MPS)

# MRRS: Max_Read_Request_Size the RC sets at enumeration, 128, 256 or 512 bytes
# (default 512, Device Control's reset value)
MRRS ?=
export A7RC_MRRS = $(MRRS)

# INITFC: the RC's InitFC credits, 0 the lab RC's, 1 infinite Posted and
# Non-Posted, 2 the least a Root Port may give (default: by seed, SEED % 4: 2
# for 2, 1 for 3, else 0)
INITFC ?=
export A7RC_INITFC = $(INITFC)

# STREAM: the tester's long transfers, us of link time each way and BAR (default
# 60; 0: none)
STREAM ?=
export A7RC_STREAM = $(STREAM)

# RC_HOST: the host behind the RC (3.sw/a7rc/README.md, Host profiles):
# max_perf, cm5_rpi or linux_pc. Unset: max_perf's host times, the link by
# seed. Read at run time. Not HOST: tcsh exports that as the machine's name.
# HOST_CPL_NS, HOST_CPL_BYTES: its memory read latency (MRd to the first
# Completion) and largest Completion (64 to 512), over the profile's
RC_HOST ?=
export A7RC_HOST = $(RC_HOST)
HOST_CPL_NS ?=
export A7RC_HOST_CPL_NS = $(HOST_CPL_NS)
HOST_CPL_BYTES ?=
export A7RC_HOST_CPL_BYTES = $(HOST_CPL_BYTES)
# HOST_IRQ_NS: MSI to its handler; HOST_FC_NS: the host's UpdateFCs, together
# every N ns; HOST_CPL_HIST, HOST_IRQ_HIST: "ns:weight,..." drawn per read or
# MSI; HOST_CPL_SLOW "ns:per_mille": that share of reads that slow (README.md,
# Host profiles)
HOST_IRQ_NS ?=
export A7RC_HOST_IRQ_NS = $(HOST_IRQ_NS)
HOST_FC_NS ?=
export A7RC_HOST_FC_NS = $(HOST_FC_NS)
# HOST_FC_EAGER: the types that get an UpdateFC for each credit freed: p, np,
# cpl (comma-separated) or none, over the profile's (cm5_rpi: np)
HOST_FC_EAGER ?=
export A7RC_HOST_FC_EAGER = $(HOST_FC_EAGER)
HOST_CPL_HIST ?=
export A7RC_HOST_CPL_HIST = $(HOST_CPL_HIST)
HOST_IRQ_HIST ?=
export A7RC_HOST_IRQ_HIST = $(HOST_IRQ_HIST)
HOST_CPL_SLOW ?=
export A7RC_HOST_CPL_SLOW = $(HOST_CPL_SLOW)
# FC_STALL_NS, FC_STALL_PERIOD_NS: no UpdateFC-P for FC_STALL_NS in every
# period (FC_STALL_TYPES: p, np, cpl or all; FC_STALL_START_NS: the first,
# default one period); off by default. SRC_MBS=r,...: the bytes a source at
# r MB/s in front of the endpoint's DMA must hold; SRC_FIFO=bytes: the
# stalls over it (README.md, Host profiles)
FC_STALL_NS ?=
export A7RC_FC_STALL_NS = $(FC_STALL_NS)
FC_STALL_PERIOD_NS ?=
export A7RC_FC_STALL_PERIOD_NS = $(FC_STALL_PERIOD_NS)
FC_STALL_START_NS ?=
export A7RC_FC_STALL_START_NS = $(FC_STALL_START_NS)
FC_STALL_TYPES ?=
export A7RC_FC_STALL_TYPES = $(FC_STALL_TYPES)
SRC_MBS ?=
export A7RC_SRC_MBS = $(SRC_MBS)
SRC_FIFO ?=
export A7RC_SRC_FIFO = $(SRC_FIFO)
# SRC_FIFO: the card's FIFO, default 16384; a stall window over it fails
# SRC.OVERFLOW (0: not judged). CASE=cm5-soak: the CM5 soak, squeezed.
# EP_FC_NS: the endpoint model frees a posted header that many ns apart in
# CASE=bar-dma (default 8000), as slow firmware: over 10 us, FC.RETURN-10US
# notes a slow consumer. DMA_RESUME_US: DMA.RESUME's longest stand-still
# after Bus Master Enable back on (default 200). CTO_SENT_US: TxnPend()
# watches AER's Completion Timeout Status so long after a read dropped at
# Bus Master Enable 0 (TL.CTO-SENT; default 500; 50000 for any timer, with
# a RUN_US to fit)
EP_FC_NS ?=
export A7RC_EP_FC_NS = $(EP_FC_NS)
DMA_RESUME_US ?=
export A7RC_DMA_RESUME_US = $(DMA_RESUME_US)
CTO_SENT_US ?=
export A7RC_CTO_SENT_US = $(CTO_SENT_US)
# Recovery bursts (CASE=rec-burst; REC_BURST=1 in the full run): REC_MODE
# code, idle, noise, ts1 (comma-separated; default code,idle,ts1), REC_COUNT
# a mode (3), REC_PERIOD_US (50), REC_START_US (10), REC_SYMS code errors a
# burst (16), REC_NS idle or noise a burst (3000), REC_LOCK_NS the
# endpoint's own limit for a lost lock: a Recovery owed after it
REC_BURST ?=
export A7RC_REC_BURST = $(REC_BURST)
REC_MODE ?=
export A7RC_REC_MODE = $(REC_MODE)
REC_COUNT ?=
export A7RC_REC_COUNT = $(REC_COUNT)
REC_PERIOD_US ?=
export A7RC_REC_PERIOD_US = $(REC_PERIOD_US)
REC_START_US ?=
export A7RC_REC_START_US = $(REC_START_US)
REC_SYMS ?=
export A7RC_REC_SYMS = $(REC_SYMS)
REC_NS ?=
export A7RC_REC_NS = $(REC_NS)
REC_LOCK_NS ?=
export A7RC_REC_LOCK_NS = $(REC_LOCK_NS)

# The DMA as on a board (3.sw/a7rc/host_dma.h; LitePCIe's DMA only), each off
# by default, read at run time. DMA_RATE: US each way, then both; DMA_NOISE:
# US clean, then US with line error bursts (NOISE_TX_PER_MS, NOISE_RX_PER_MS,
# NOISE_SYMS, NOISE_REC); STALE_BUF: N host buffers refilled late or early.
# CAM 1: a camera's lines through the endpoint's DMA (ep_cam.h; profile
# CAM_PROFILE, default cam_ov5647; CAM_LINES, CAM_FIFO, CAM_MBS)
DMA_RATE ?=
export A7RC_DMA_RATE_US = $(DMA_RATE)
DMA_NOISE ?=
export A7RC_DMA_NOISE_US = $(DMA_NOISE)
NOISE_TX_PER_MS ?=
export A7RC_NOISE_TX_PER_MS = $(NOISE_TX_PER_MS)
NOISE_RX_PER_MS ?=
export A7RC_NOISE_RX_PER_MS = $(NOISE_RX_PER_MS)
NOISE_SYMS ?=
export A7RC_NOISE_SYMS = $(NOISE_SYMS)
NOISE_REC ?=
export A7RC_NOISE_REC = $(NOISE_REC)
STALE_BUF ?=
export A7RC_STALE_BUF = $(STALE_BUF)
CAM ?=
export A7RC_CAM_RUN = $(CAM)
CAM_PROFILE ?=
export A7RC_CAM = $(CAM_PROFILE)
CAM_LINES ?=
export A7RC_CAM_LINES = $(CAM_LINES)
CAM_FIFO ?=
export A7RC_CAM_FIFO = $(CAM_FIFO)
CAM_MBS ?=
export A7RC_CAM_MBS = $(CAM_MBS)
# EP_AER 0: the endpoint model without AER (ep_aer.h), the RC's Aer() skips
EP_AER ?=
export A7RC_EP_AER = $(EP_AER)

# HOT_RESET, LOOPBACK: 0 leaves the tester's Hot Reset, Loopback out (2 ms of
# link time each; off unless set, so off in another project's runs);
# COMPLIANCE: 1 adds Polling.Compliance (60 ms); read at run time
HOT_RESET ?= 1
export A7RC_HOT_RESET = $(HOT_RESET)
LOOPBACK ?= 1
export A7RC_LOOPBACK = $(LOOPBACK)
COMPLIANCE ?= 0
export A7RC_COMPLIANCE = $(COMPLIANCE)

# PERST: 0 leaves the tester's PERST# out (on unless set to 0 here; off unless
# set in another project's runs); NOISE: line noise, us each way (default 0,
# off); read at run time
PERST ?= 1
export A7RC_PERST = $(PERST)
NOISE ?= 0
export A7RC_NOISE = $(NOISE)

# PROFILE: lite, what a Linux host uses with an endpoint driver: the full-only
# rules not judged, the full-only stimulus left out; full, everything (default
# here; another project's run is full unless it sets A7RC_PROFILE). Read at run
# time (3.sw/a7rc/README.md, Profiles: lite and full)
PROFILE ?= full
export A7RC_PROFILE = $(PROFILE)
RUN_US ?= $(if $(filter 1,$(COMPLIANCE)),70000,$(if $(filter 1,$(LOCK_TO)),35000,$(if $(filter 1,$(IDLE_TO))$(filter serial,$(IFACE)),15000,12000)))
WAVES  ?= 0
IFACE  ?= pipe
PPM    ?= 0
RETIME ?= 1

ifeq ($(filter n x1,$(WRAP)),)
  $(error WRAP must be n or x1 (got "$(WRAP)"))
endif
ifeq ($(WRAP),x1)
  ifneq ($(LANES)$(GEN),11)
    $(error WRAP=x1 is x1 Gen1: LANES=1 GEN=1)
  endif
endif

ifeq ($(filter verilator icarus xsim janushdl,$(SIM)),)
  $(error SIM must be verilator, icarus, xsim or janushdl (got "$(SIM)"))
endif
ifeq ($(filter 1 4,$(LANES)),)
  $(error LANES must be 1 or 4 (got "$(LANES)"))
endif
ifeq ($(filter 1 2,$(GEN)),)
  $(error GEN must be 1 or 2 (got "$(GEN)"))
endif
ifeq ($(filter none core,$(PHY)),)
  $(error PHY must be none or core (got "$(PHY)"))
endif
ifeq ($(filter 0 1,$(A7RC)),)
  $(error A7RC must be 0 or 1 (got "$(A7RC)"))
endif
ifeq ($(filter 0 1,$(WAVES)),)
  $(error WAVES must be 0 or 1 (got "$(WAVES)"))
endif

SEEDS         ?= 10
REGRESS_JOBS  ?= 4
REGRESS_S     ?= 300
REGRESS_TRIES ?= 2
REGRESS_QUIET ?= 1

BFM        := $(abspath $(CURDIR)/..)
WORK       := $(CURDIR)/work
CFG         = $(if $(filter serial,$(IFACE)),serial.x$(LANES)g$(GEN).ppm$(PPM).rt$(RETIME),$(WRAP).x$(LANES)g$(GEN).$(PHY))$(if $(filter 1,$(A7RC)),.a7rc)$(if $(filter 1,$(EP_SCRAMBLE)),.epscr)$(if $(filter 1,$(RC_SCRAMBLE)),.rcscr)$(if $(EP_EXPECT),.$(basename $(notdir $(EP_EXPECT))))
OBJDIR      = $(WORK)/$(SIM)/$(CFG)$(if $(filter 1,$(WAVES)),.waves)
WAVES_OUT   = $(WORK)/waves/$(SIM).$(CFG)

# ---- tools --------------------------------------------------------------------
HOST_CC    ?= gcc
HOST_CXX   ?= g++
HOST_AR    ?= ar
VERILATOR  ?= verilator
IVERILOG   ?= iverilog
VVP        ?= vvp
JHDL       ?= jhdl
XILINX_VIVADO ?= $(HOME)/Xilinx/2026.2/Vivado
XVLOG      ?= $(XILINX_VIVADO)/bin/xvlog
XELAB      ?= $(XILINX_VIVADO)/bin/xelab
XSIM       ?= $(XILINX_VIVADO)/bin/xsim

# ---- the VIP ------------------------------------------------------------------
VIP_ENV     = VIP_PATCH=$(BFM)/1.upstream/patches/pcievhost-speed.patch \
              VPROC_PATCH=$(BFM)/1.upstream/patches/vproc-coroutine.patch
# Goals that build nothing here (they call make again, or need no VIP) skip it
NO_VIP_GOALS = lint clean help sanity regression all-sims mutants rate-sweep cocotb cocotb-mutants pipe-unit
NEED_VIP     = $(if $(MAKECMDGOALS),$(filter-out $(NO_VIP_GOALS),$(MAKECMDGOALS)),all)
ifneq ($(NEED_VIP),)
ifndef VIP_DIR
VIP_DIR    := $(shell $(VIP_ENV) bash $(BFM)/4.build/build-vip.sh)
$(if $(VIP_DIR),,$(error building the VIP failed: $(VIP_ENV) bash $(BFM)/4.build/build-vip.sh))
endif
export VIP_DIR
endif

# ---- C/C++: the two programs, the checker, the LTSSM helper -------------------
# LANE_REV_RC=1: the RC model's tester may reverse its lanes (4.2.4.9.1); the
# literal firmware never does, as the Artix-7 RC. A7RC_LANE_REV=0/1 at run time
LANE_REV_RC ?= 0
#   usercode/VUserMain1.cpp  the endpoint (node 1)
#   3.sw/a7rc/VUserMain2.cpp      the Artix-7 RC model (node 2), 3.sw/a7rc/a7rc_check.cpp
#   3.sw/ltssm/ltssm.c            link training, for both
OPTFLAG    ?= -O2 -g
CPPSTD      = -std=c++20
INCLPATHS   = -I$(CURDIR)/usercode -I$(BFM)/3.sw/a7rc -I$(VIP_DIR)/include
DEFS        = -DVPROC -DEXCLUDE_LTSSM -DEP_GEN=$(GEN) -DRC_GEN=$(GEN) -DA7RC_LITERAL=$(A7RC) \
              -DLANE_REV_EP=1 -DLANE_REV_RC=$(LANE_REV_RC) $(if $(filter serial,$(IFACE)),-DSIM_SERIAL) \
              $(if $(filter 1,$(EP_SCRAMBLE)),-DEP_PIPE_SCRAMBLE) $(if $(filter 1,$(RC_SCRAMBLE)),-DA7RC_PIPE_SCRAMBLE) \
              $(if $(EP_EXPECT),-DA7RC_EP_EXPECT='"$(abspath $(EP_EXPECT))"')
ifeq ($(SIM),icarus)
  ICA_INC   = $(dir $(shell command -v $(IVERILOG)))../include/iverilog
  ICA_LIB   = $(dir $(shell command -v $(IVERILOG)))../lib
  DEFS     += -DICARUS -I$(ICA_INC)
else
  DEFS     += -DVPROC_SV
endif
USER_SRC    = $(CURDIR)/usercode/VUserMain1.cpp $(BFM)/3.sw/a7rc/VUserMain2.cpp $(BFM)/3.sw/a7rc/a7rc_check.cpp \
              $(BFM)/3.sw/ltssm/ltssm.c
VOBJS       = $(addprefix $(OBJDIR)/,$(patsubst %.cpp,%.o,$(patsubst %.c,%.o,$(notdir $(USER_SRC)))))
USERLIB     = $(OBJDIR)/libuser.a
# the VIP's libraries (build-vip.sh): a patch changes them, and the models
# must be linked again then too
VIP_LIBS    = $(wildcard $(VIP_DIR)/lib/*.a)

# ---- HDL ----------------------------------------------------------------------
# The sources, rendered by ../4.build/filelist.sh (absolute paths, in order):
# ../2.rtl/bfm.filelist (the models, openPCIE_BFM_pkg first), the VIP's
# $(VIP_DIR)/vip.filelist (build-vip.sh), then the bench, tb.filelist or
# tb_serial.filelist (IFACE=serial). No include files, no include path.
# Every simulator gets them in $(OBJDIR)/hdl.f (XSIM: hdl.prj), written when
# the set changes. Verilator, XSIM and JanusHDL read them all, so the
# self-test also compiles what it does not run. Icarus 14 leaves out what
# this run does not use, so it does not parse pipe_mac_adapter.sv's assertions
FILELIST    = bash $(BFM)/4.build/filelist.sh
BENCH_LIST  = $(CURDIR)/$(if $(filter serial,$(IFACE)),tb_serial,tb).filelist
ifneq ($(NEED_VIP),)
HDL_LIST   := $(shell $(FILELIST) $(BFM)/2.rtl/bfm.filelist $(VIP_DIR)/vip.filelist $(BENCH_LIST))
$(if $(filter 0,$(.SHELLSTATUS)),,$(error filelist.sh failed: $(FILELIST) $(BFM)/2.rtl/bfm.filelist $(VIP_DIR)/vip.filelist $(BENCH_LIST)))
endif
USE_PIPE    = $(filter pipe,$(IFACE))
ICA_SKIP    = $(if $(and $(USE_PIPE),$(filter n,$(WRAP))),,%/pcieVHostPipexN.sv %/PIPExN__pcieVHost.sv) \
              $(if $(and $(USE_PIPE),$(filter x1,$(WRAP))),,%/PIPEx1__pcieVHost.sv %/RCPIPEx1__pcieVHost.sv) \
              $(if $(filter core,$(PHY)),,%/pipe_phy_core.sv %/pipe_mac_adapter.sv) \
              $(if $(WAVES_X4),,%/pipe_x4_view.sv)
HDL_SRC     = $(if $(filter icarus,$(SIM)),$(filter-out $(ICA_SKIP),$(HDL_LIST)),$(HDL_LIST))
# No `timescale in the HDL: each simulator gets 1ns/10ps on its command line
# (Verilator --timescale, Icarus +timescale+ in a command file, xelab
# --timescale, JanusHDL --timescale). The models' delays carry units.
TIMESCALE   = 1ns/10ps
# The bench's parameters, name=value, each simulator's way (no macros): only
# those the bench has, tb.sv (PIPE) or tb_serial.sv (IFACE=serial)
TB_PARAMS   = LANES=$(LANES) RUN_US=$(RUN_US) $(WAVES_PARAMS) \
              $(if $(filter serial,$(IFACE)),PPM=$(PPM) RX_RETIME=$(RETIME), \
                PHY=$(if $(filter core,$(PHY)),1,0) X1=$(if $(filter x1,$(WRAP)),1,0))

# make WAVES=1: the dump in tb.sv; Verilator and Icarus write FST, XSIM and
# JanusHDL VCD (converted by vcd2fst)
WAVES_ON    = $(filter 1,$(WAVES))
WAVES_X4    = $(and $(WAVES_ON),$(filter 4,$(LANES)))
WAVES_VCD   = $(and $(WAVES_ON),$(filter xsim janushdl,$(SIM)))
WAVES_PARAMS = $(if $(WAVES_ON),WAVES=1 $(if $(WAVES_VCD),WAVES_VCD=1) \
               $(if $(and $(WAVES_X4),$(filter-out serial,$(IFACE))),WAVES_X4=1))
VCD2FST    ?= vcd2fst
PYTHON     ?= python3

# =============================================================================
.PHONY: all userlib run all-sims regress mutants lint pipe-unit sanity regression rate-sweep clean help FORCE
# run: the documented make OPTION=... commands run, not only build
.DEFAULT_GOAL := run

$(OBJDIR):
	@mkdir -p $@/hex

# the sources of this build (HDL_SRC), rewritten only when they change
$(OBJDIR)/hdl.f: FORCE | $(OBJDIR)
	@printf '%s\n' $(HDL_SRC) > $@.new; cmp -s $@.new $@ && rm -f $@.new || mv -f $@.new $@

$(OBJDIR)/%.o: $(CURDIR)/usercode/%.cpp | $(OBJDIR)
	@$(HOST_CXX) -c -fPIC -MMD -MP $(OPTFLAG) $(CPPSTD) -Wno-write-strings $(DEFS) $(INCLPATHS) $< -o $@

$(OBJDIR)/%.o: $(BFM)/3.sw/a7rc/%.cpp | $(OBJDIR)
	@$(HOST_CXX) -c -fPIC -MMD -MP $(OPTFLAG) $(CPPSTD) -Wno-write-strings $(DEFS) $(INCLPATHS) $< -o $@

$(OBJDIR)/%.o: $(BFM)/3.sw/ltssm/%.c | $(OBJDIR)
	@$(HOST_CC) -c -fPIC -MMD -MP $(OPTFLAG) $(DEFS) $(INCLPATHS) $< -o $@

$(USERLIB): $(VOBJS)
	@rm -f $@
	@$(HOST_AR) cr $@ $(VOBJS)

# the VIP the objects were compiled against: another VIP_DIR (VIP version)
# recompiles them with its headers, and so relinks
$(OBJDIR)/vip.ref: FORCE | $(OBJDIR)
	@[ "$$(cat $@ 2>/dev/null)" = "$(VIP_DIR)" ] || echo "$(VIP_DIR)" > $@
$(VOBJS): $(OBJDIR)/vip.ref

# ---- Verilator: one native executable, the models linked in (DPI-C) ----------
# CFG_LDFLAGS_VERILATED cleared: a Verilator built with mold links through it,
# and mold fails on network shares. A width mismatch in 2.rtl/ or the benches
# is an error; tb.vlt waives the VIP's own (upstream HDL)
ifeq ($(SIM),verilator)
SIMEXE      = $(OBJDIR)/Vtb
$(SIMEXE): $(USERLIB) $(VIP_LIBS) $(OBJDIR)/hdl.f FORCE
	@for f in $(USERLIB) $(VIP_LIBS); do [ $$f -nt $@ ] && rm -f $@; done; true
	@$(VERILATOR) --binary -sv --timing --timescale $(TIMESCALE) --top-module tb -Mdir $(OBJDIR) $(if $(WAVES_ON),--trace-fst) \
	    -Wno-fatal -Wno-lint -Wno-style -Wwarn-WIDTH -Werror-WIDTH $(CURDIR)/tb.vlt \
	    $(addprefix -G,$(TB_PARAMS)) -f $(OBJDIR)/hdl.f \
	    -MAKEFLAGS "--quiet CFG_LDFLAGS_VERILATED=" -CFLAGS "$(CPPSTD) -Wno-attributes" \
	    -LDFLAGS "-Wl,-whole-archive $(USERLIB) -Wl,-no-whole-archive -L$(VIP_DIR)/lib -lcosimlnx -lpcielnx -lpthread -lrt -ldl -rdynamic"
SIM_CMD     = $(SIMEXE) $(INIT_ARGS)
endif

# ---- Icarus: the models over VPI ---------------------------------------------
ifeq ($(SIM),icarus)
SIMEXE      = $(OBJDIR)/sim
$(OBJDIR)/VProc.vpi: $(USERLIB) $(VIP_LIBS)
	@$(HOST_CXX) -shared -fPIC -pthread -rdynamic -o $@ \
	    -Wl,-whole-archive $(USERLIB) -Wl,-no-whole-archive \
	    -Wl,-whole-archive -L$(VIP_DIR)/lib -lpcieica -lcosimica -Wl,-no-whole-archive \
	    -L$(ICA_LIB) -lvpi -lrt -ldl
$(SIMEXE): $(OBJDIR)/VProc.vpi $(OBJDIR)/hdl.f FORCE
	@echo '+timescale+$(TIMESCALE)' > $(OBJDIR)/timescale.f
	@$(IVERILOG) -g2012 -c $(OBJDIR)/timescale.f -o $@ -s tb $(addprefix -Ptb.,$(TB_PARAMS)) -c $(OBJDIR)/hdl.f
SIM_CMD     = $(VVP) -n -M $(OBJDIR) -m VProc $(SIMEXE) $(if $(WAVES_ON),-fst)
endif

# ---- XSIM and JanusHDL: the models as a DPI-C library, VProc.so ---------------
# xsim loads Vivado's own, older libstdc++ first: ours is linked in statically.
# -u: mem_model.o (f_mem_model.sv's DPI-C side) is in the archive, which
# nothing in the .so calls; the simulator looks its functions up by name
ifneq ($(filter xsim janushdl,$(SIM)),)
$(OBJDIR)/VProc.so: $(USERLIB) $(VIP_LIBS)
	@$(HOST_CXX) -shared -fPIC -rdynamic -static-libstdc++ -static-libgcc -o $@ \
	    -Wl,-whole-archive $(USERLIB) -Wl,-no-whole-archive -Wl,-u,MemModelRead -Wl,-u,MemModelWrite \
	    -L$(VIP_DIR)/lib -lcosimlnx -lpcielnx -lpthread -lrt
endif

ifeq ($(SIM),xsim)
SIMEXE      = $(OBJDIR)/xsim.dir/tb/xsimk
$(SIMEXE): $(OBJDIR)/VProc.so $(OBJDIR)/hdl.f FORCE
	@cd $(OBJDIR) && sed 's/^/sv work /' hdl.f > hdl.prj && $(XVLOG) --nolog -prj hdl.prj > xvlog.out || { cat xvlog.out; exit 1; }
	@cd $(OBJDIR) && $(XELAB) --nolog -sv_root $(OBJDIR) -sv_lib VProc --timescale $(TIMESCALE) $(if $(WAVES_ON),--debug typical) $(foreach p,$(TB_PARAMS),-generic_top $(p)) \
	    --snapshot tb work.tb > xelab.out || { cat xelab.out; exit 1; }
SIM_CMD     = $(XSIM) --nolog -R tb
endif

# JanusHDL compiles the sources at each run
# --xprop merge: an if or a case on X runs every branch and merges the
# results, and the run lists where that happened. --strict: code IEEE 1800
# forbids is an error, also where its meaning is clear (without it: a
# warning, simulated as written; jhdl 0.31 or later)
ifeq ($(SIM),janushdl)
SIMEXE      = $(OBJDIR)/VProc.so
SIM_CMD     = $(JHDL) --top tb --timescale $(TIMESCALE) --xprop merge --strict $(addprefix -g,$(TB_PARAMS)) -f $(OBJDIR)/hdl.f \
              --sv-lib $(OBJDIR)/VProc.so
endif

FORCE:

all: $(SIMEXE) $(OBJDIR)/hdl.f

# The models' C code alone, for cocotb at the PIPE (cocotb/Makefile pipe-bfm,
# pipe-rc): prints the library and the VIP it was built against
userlib: $(USERLIB)
	@echo "USERLIB=$(USERLIB)"; echo "VIP_DIR=$(VIP_DIR)"

# Runs in $(OBJDIR), with hex/ContDisps.hex (the model's packet display).
# A pass, as in ../4.build/regress.sh: RC MODEL RESULT: PASS, the simulator's
# exit 0, no Fatal: or Error: line. xsim exits 0 after $fatal, hence the grep.
# WAVES=1: a missing FST or a failed vcd2fst fails the run too
run: all
	@cp -f $(CURDIR)/hex/ContDisps.hex $(OBJDIR)/hex/
	@$(if $(filter verilator,$(SIM)),echo "INIT_SEED=$(INIT_SEED)")
	@cd $(OBJDIR) && rm -f tb.fst tb.vcd sim.rc && { A7RC_SEED=$(SEED) A7RC_MIX=$(MIX) A7RC_SOAK=$(SOAK) A7RC_IDLE_TO=$(IDLE_TO) $(SIM_CMD) 2>&1; echo $$? > sim.rc; } | tee run.log; \
	r=0; grep -a -q 'RC MODEL RESULT: PASS' run.log || r=1; \
	s=$$(cat sim.rc); [ "$$s" = 0 ] || { echo "make run: the simulator exited $$s"; r=1; }; \
	! grep -a -q -E '^(Fatal|Error):' run.log || { echo "make run: Fatal: or Error: lines in run.log"; r=1; }; \
	if [ -n "$(WAVES_ON)" ]; then \
	  mkdir -p $(WORK)/waves; rm -f $(WAVES_OUT).fst; \
	  if [ -n "$(WAVES_VCD)" ]; then timeout 600 $(VCD2FST) tb.vcd $(WAVES_OUT).fst > /dev/null && rm -f tb.vcd; \
	  else mv -f tb.fst $(WAVES_OUT).fst; fi; \
	  [ -s $(WAVES_OUT).fst ] || { echo "make run: no waveform $(WAVES_OUT).fst"; r=1; }; \
	  $(if $(filter serial,$(IFACE)),: no session: PcieVhostSerial has no taps;) \
	  $(if $(filter serial,$(IFACE)),,$(PYTHON) $(BFM)/4.build/wavecrux-session.py x$(LANES) $(WAVES_OUT).fst $(WAVES_OUT).wavecrux || r=1;) \
	fi; exit $$r

# Every simulator in turn, one line each: result and wall time
all-sims:
	@mkdir -p $(WORK)/logs; for s in verilator icarus xsim janushdl; do \
	    t0=$$(date +%s); \
	    if $(MAKE) --no-print-directory SIM=$$s run > $(WORK)/logs/$$s.make.log 2>&1; then r=PASS; else r=FAIL; fi; \
	    echo "$$s: $$r, $$(( $$(date +%s) - t0 )) s (work/logs/$$s.make.log)"; \
	done

# The tester over seeds 1 to SEEDS, each in work/regress/<config>/<seed>/
regress: all
	@[ -n "$(filter verilator icarus,$(SIM))" ] || { echo "make regress: SIM=verilator or icarus"; exit 1; }
	@$(if $(filter verilator,$(SIM)),echo "INIT_SEED=$(INIT_SEED)")
	@A7RC_MIX=$(MIX) bash $(BFM)/4.build/regress.sh $(SEEDS) $(REGRESS_JOBS) $(REGRESS_S) $(REGRESS_TRIES) $(REGRESS_QUIET) \
	    $(WORK)/regress/$(SIM).$(CFG) "" -- $(SIM_CMD)

# The PIPE adapters alone, no model (tb_pipe.sv): TxElecIdle and RxStatus
# per lane, every RxStatus code. Verilator. PER_LANE=0: the PHY's one
# RxStatus on every lane, which must fail the lane check
PER_LANE  ?= 1
UNIT_DIR   = $(WORK)/pipe-unit/per_lane$(PER_LANE)
UNIT_SRC   = $(BFM)/2.rtl/openPCIE_BFM_pkg.sv $(BFM)/2.rtl/pipe_phy_core.sv $(BFM)/2.rtl/pipe_mac_adapter.sv $(CURDIR)/tb_pipe.sv
pipe-unit:
	@mkdir -p $(UNIT_DIR) && $(VERILATOR) --binary -sv --timing --timescale $(TIMESCALE) --top-module tb_pipe -Mdir $(UNIT_DIR) \
	    -Wno-fatal -Wno-lint -Wno-style -Wwarn-WIDTH -Werror-WIDTH -GPER_LANE=$(PER_LANE) $(UNIT_SRC) \
	    -MAKEFLAGS "--quiet CFG_LDFLAGS_VERILATED=" > $(UNIT_DIR)/build.log 2>&1 || { cat $(UNIT_DIR)/build.log; exit 1; }
	@$(UNIT_DIR)/Vtb_pipe | tee $(UNIT_DIR)/run.log; grep -q 'tb_pipe: PASS' $(UNIT_DIR)/run.log

# Verible on our SystemVerilog: 2.rtl/bfm.filelist but the GPL files from
# upstream (pcieVHostPipexN.sv, openPCIE_BFM_pkg.sv), the test benches and
# cocotb's benches (cocotb/*.sv)
VERIBLE_LINT ?= verible-verilog-lint
LINT_SRC      = $(filter-out %/pcieVHostPipexN.sv %/openPCIE_BFM_pkg.sv, \
                  $(shell $(FILELIST) $(BFM)/2.rtl/bfm.filelist $(CURDIR)/tb.filelist $(CURDIR)/tb_serial.filelist)) \
                $(CURDIR)/tb_pipe.sv $(wildcard $(CURDIR)/cocotb/*.sv)

lint:
	@$(VERIBLE_LINT) --rules_config=$(BFM)/4.build/lint.verible $(LINT_SRC) && echo "lint: Verible, $(words $(LINT_SRC)) files, clean"

# The checker against broken endpoints, each in work/mutants/<name>/: each
# must fail the rule it breaks. x1, at the PIPE, without a PHY
MUTANT_JOBS ?= 3
mutants:
	@$(PYTHON) $(BFM)/4.build/mutants.py --jobs $(MUTANT_JOBS) --out work/mutants --need gen2= --need idle-to=IDLE_TO=1 --need idle-count= --need hot-reset= --need loopback= --need compliance="COMPLIANCE=1 RUN_US=70000" --need noise="NOISE=20 GEN=1 MPS=128" --need rec-burst="CASE=rec-burst REC_MODE=ts1 GEN=1" --need perst= --need cfg-race="CASE=cfg-race CFG_RACE=400" --need cfg-dma="CASE=cfg-dma CFG_DMA=200" --need cfg-c2h="CASE=cfg-dma CFG_DMA=200 CFG_DMA_C2H=1" --need order-pc="CASE=order-pc ORDER_PC=200" --need bme-dma="CASE=bme-dma" --need txn-pend="CASE=txn-pend" --need goal-dma="CASE=dma" --need goal-msi="CASE=msi" --need goal-cpl-pass="CASE=cpl-pass" --need aer="CASE=aer" --need mps512="MPS=512" --need bar-dma="CASE=bar-dma BAR_DMA=8" --need cm5-soak="CASE=cm5-soak GEN=1" --need narrow="LANES=4 A7RC_LINK_LANES=2" $(if $(SELFTEST_BUG),--only $(SELFTEST_BUG)) -- run SIM=$(SIM) RUN_US=30000

# The rate sweep: one run per FC_RATE, one after the other (they share a build)
RATE_SWEEP_OUT ?= work/logs/rate-sweep
rate-sweep:
	@bash $(BFM)/4.build/rate-sweep.sh --out $(RATE_SWEEP_OUT) -- $(MAKE) --no-print-directory run SIM=$(SIM) GEN=1 CASE=cfg-dma CFG_DMA=400 CFG_DMA_C2H=1

# A relative DUT_FILELIST or DUT_WRAPPER is taken from the caller's folder
caller_path = $(abspath $(if $(filter /%,$(1)),,$(PWD)/)$(1))
DUT_PATHS = $(foreach v,DUT_FILELIST DUT_WRAPPER,$(if $(strip $($(v))),$(v)="$(call caller_path,$(strip $($(v))))"))

sanity:
	@$(DUT_PATHS) bash run-sanity.sh

regression:
	@$(DUT_PATHS) bash run-regression.sh

help:
	@sed -n '/^# openPCIE_BFM/,/^# ====/p' Makefile

.PHONY: cocotb cocotb-mutants
cocotb:
	@$(MAKE) -C cocotb sim-all

cocotb-mutants:
	@$(MAKE) -C cocotb mutants

clean:
	@rm -rf $(WORK) cocotb/results.xml

# -----------------------------------------------------------------------------
# Project:     openPCIE_BFM
# Description: PCIE simulation model, built on pcieVHost
# Version:     1.0
# Date:        Nov 14, 2026
# -----------------------------------------------------------------------------

# Header dependencies of the user objects (-MMD -MP)
-include $(wildcard $(OBJDIR)/*.d)
