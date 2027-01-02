# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

SIM ?= verilator
TOPLEVEL_LANG = verilog
OC_RTL ?= $(HOME)/openCologne-PCIE
DUT_FILELIST ?=
DUT_WRAPPER ?= $(CURDIR)/cocotb_tl_trn_wrap.sv

# make pipe, pipe-bfm and pipe-rc need no openCologne-PCIE: our RTL only
ifneq ($(filter $(strip $(MAKECMDGOALS)),pipe pipe-bfm pipe-rc),)
  override DUT_FILELIST := $(CURDIR)/cocotb_pipe_link.f
  override DUT_WRAPPER := $(CURDIR)/cocotb_pipe_link.sv
endif

# A relative DUT_FILELIST or DUT_WRAPPER is taken from the caller's folder:
# make keeps it in $(PWD) through -C
caller_path = $(abspath $(if $(filter /%,$(1)),,$(PWD)/)$(1))
ifneq ($(strip $(DUT_FILELIST)),)
  override DUT_FILELIST := $(call caller_path,$(strip $(DUT_FILELIST)))
endif
ifneq ($(strip $(DUT_WRAPPER)),)
  override DUT_WRAPPER := $(call caller_path,$(strip $(DUT_WRAPPER)))
endif

ifneq ($(strip $(DUT_FILELIST)),)
  ifeq ($(wildcard $(DUT_FILELIST)),)
    $(error DUT_FILELIST=$(DUT_FILELIST) not found)
  endif
  DUT_SRCS := $(shell python3 -c 'import os,re,sys; f=sys.argv[1]; d=os.path.dirname(os.path.abspath(f)); out=[]; \
  [sys.exit("unsupported filelist option: "+l) if l.startswith(("-","+")) else out.append(l if os.path.isabs(l) else os.path.normpath(os.path.join(d,l))) for raw in open(f) for l in [re.sub(r"(\x23|//).*","",raw).strip()] if l]; \
  print(" ".join(out))' "$(DUT_FILELIST)" || echo DUT_FILELIST_ERR)
  ifneq ($(filter DUT_FILELIST_ERR,$(DUT_SRCS)),)
    $(error Failed to parse DUT_FILELIST=$(DUT_FILELIST) (unsupported -/+ flag or unreadable file))
  endif
else
  # Default endpoint: openCologne-PCIE's 2.rtl/pcie_top.filelist and
  # trn_compat.filelist, rendered by its 4.build/hw_build/filelist.sh (f5931b2+)
  OC_LISTS = $(OC_RTL)/2.rtl/pcie_top.filelist $(OC_RTL)/2.rtl/5.tlp/trn_compat.filelist
  OC_RENDER = $(OC_RTL)/4.build/hw_build/filelist.sh
  OC_MISSING := $(strip $(foreach f,$(OC_LISTS) $(OC_RENDER),$(if $(wildcard $(f)),,$(f))))
  ifneq ($(OC_MISSING),)
    $(error OC_RTL=$(OC_RTL) lacks $(OC_MISSING): pass OC_RTL=/path/to/openCologne-PCIE or DUT_FILELIST=path/to/dut.f)
  endif
  DUT_SRCS := $(shell bash $(OC_RENDER) $(OC_LISTS) || echo OC_RENDER_FAILED)
  ifneq ($(filter OC_RENDER_FAILED,$(DUT_SRCS)),)
    $(error $(OC_RENDER) failed on $(OC_LISTS))
  endif
endif

ifeq ($(strip $(DUT_WRAPPER)),)
  $(error DUT_WRAPPER must not be empty (pass DUT_WRAPPER=path/to/dut_trn_wrap.sv))
endif
ifeq ($(wildcard $(DUT_WRAPPER)),)
  $(error DUT_WRAPPER=$(DUT_WRAPPER) not found)
endif

# EXTRA_SOURCES: our RTL beside an endpoint's (pipe-ocp)
VERILOG_SOURCES = $(EXTRA_SOURCES) $(DUT_SRCS) $(DUT_WRAPPER)
SIM_BUILD ?= ../work/cocotb
COCOTB_RESULTS_FILE ?= $(SIM_BUILD)/results.xml
export COCOTB_RESULTS_FILE
TOPLEVEL ?= $(basename $(notdir $(DUT_WRAPPER)))
ifeq ($(strip $(TOPLEVEL)),)
  $(error TOPLEVEL must not be empty)
endif
COCOTB_TEST_MODULES ?= test_trn_rc
# The RC model: our cocotbext-openpcie, ahead of any pip install
export PYTHONPATH := $(abspath $(CURDIR)/../../3.sw/cocotbext-openpcie)$(if $(PYTHONPATH),:$(PYTHONPATH))
EXTRA_ARGS += --timing --timescale 1ns/10ps ./cocotb_waivers.vlt
# The PIPE link's width (cocotb_pipe_link.sv LANES), for test_pipe_ltssm
ifneq ($(strip $(PIPE_LANES)),)
  EXTRA_ARGS += -GLANES=$(PIPE_LANES)
endif
# test_pipe_ep.py's endpoint: bfm or ocp; test_pipe_rc.py's RC: bfm
export PIPE_EP PIPE_RC
# pipe-bfm: the endpoint model's C code and the VIP's libraries, linked in
# (DPI-C), as ../Makefile links Vtb
ifneq ($(strip $(EP_LIB)),)
  COMPILE_ARGS += -LDFLAGS "-Wl,-whole-archive $(EP_LIB) -Wl,-no-whole-archive -L$(VIP_DIR)/lib -lcosimlnx -lpcielnx -lpthread -lrt -ldl -rdynamic"
  CUSTOM_COMPILE_DEPS += $(EP_LIB)
endif
include $(shell cocotb-config --makefiles)/Makefile.sim

# The LTSSM at the PIPE (test_pipe_ltssm.py): our RTL only, no endpoint
PIPE_SIM = $(MAKE) sim DUT_FILELIST=$(CURDIR)/cocotb_pipe_link.f DUT_WRAPPER=$(CURDIR)/cocotb_pipe_link.sv \
	TOPLEVEL=cocotb_pipe_link COCOTB_TEST_MODULES=test_pipe_ltssm
.PHONY: pipe
pipe:
	@status=0; \
	$(PIPE_SIM) SIM_BUILD=../work/cocotb_pipe COCOTB_RESULTS_FILE=../work/cocotb_pipe/results.xml || status=1; \
	$(PIPE_SIM) PIPE_LANES=4 SIM_BUILD=../work/cocotb_pipe_x4 COCOTB_RESULTS_FILE=../work/cocotb_pipe_x4/results.xml \
	    COCOTB_TEST_FILTER="'test_(train|speed_change|packets)'" || status=1; \
	exit $$status

# Our endpoints at the PIPE (test_pipe_ep.py; test_pipe_ep_link.py: a faulty
# line, resets, random traffic). pipe-bfm: the BFM's endpoint model, x1 and
# x4; it links the model's C code (../Makefile userlib).
# pipe-ocp: openCologne-PCIE's endpoint (OC_RTL), x1 Gen1.
# A changed model library links Vtop again: cocotb's make does not see it
# BFM_LANES: the widths pipe-bfm runs; EP_TESTS: a test filter instead of
# the default ones (run-mutants.sh)
BFM_LANES ?= 1 4
EP_TESTS ?=
EP_SIM = $(MAKE) sim COCOTB_TEST_MODULES=test_pipe_ep,test_pipe_ep_link
EP_LINE = line_bit_flips|line_code_errors|line_dropped_symbols|line_skp|line_rollover_rc
EP_OCP = line_rollover|hot_reset|link_disable|retrain_link|random_traffic
BFM_F = $(abspath ../work/cocotb_bfm.f)
OCP_PIPE = $(abspath ../../2.rtl/openPCIE_BFM_pkg.sv ../../2.rtl/pipe_phy_core.sv) \
           $(CURDIR)/cocotb_pipe_link.sv $(CURDIR)/cocotb_pipe_fault.sv
.PHONY: pipe-bfm pipe-ocp
pipe-bfm:
	@eval "$$($(MAKE) -s --no-print-directory -C .. userlib SIM=verilator GEN=2 EP_SCRAMBLE=1 | grep -E '^(USERLIB|VIP_DIR)=')"; \
	[ -n "$${USERLIB:-}" ] || { echo "pipe-bfm: the models' C code did not build (make -C .. userlib)"; exit 1; }; \
	mkdir -p $(dir $(BFM_F)); \
	{ bash ../../4.build/filelist.sh ../../2.rtl/bfm.filelist $$VIP_DIR/vip.filelist && \
	  echo $(CURDIR)/cocotb_pipe_link.sv && echo $(CURDIR)/cocotb_pipe_fault.sv; } > $(BFM_F) || exit 1; \
	status=0; \
	for l in $(BFM_LANES); do \
	  t="train_rw|speed_change"; [ $$l = 1 ] && t="$$t|compare_with_rc_model|$(EP_LINE)"; \
	  v=../work/cocotb_bfm_x$$l/Vtop; [ -f $$v ] && [ $$USERLIB -nt $$v ] && rm -f $$v; \
	  $(EP_SIM) PIPE_EP=bfm PIPE_LANES=$$l DUT_FILELIST=$(BFM_F) DUT_WRAPPER=$(CURDIR)/cocotb_pipe_bfm_ep.sv \
	      TOPLEVEL=cocotb_pipe_bfm_ep EP_LIB=$$USERLIB VIP_DIR=$$VIP_DIR SIM_BUILD=../work/cocotb_bfm_x$$l \
	      COCOTB_RESULTS_FILE=../work/cocotb_bfm_x$$l/results.xml \
	      COCOTB_TEST_FILTER="'test_($(or $(EP_TESTS),$$t))'" || status=1; \
	done; \
	exit $$status

pipe-ocp:
	@$(EP_SIM) PIPE_EP=ocp EXTRA_SOURCES="$(OCP_PIPE)" DUT_WRAPPER=$(CURDIR)/cocotb_pipe_ocp_ep.sv \
	    TOPLEVEL=cocotb_pipe_ocp_ep SIM_BUILD=../work/cocotb_ocp COCOTB_RESULTS_FILE=../work/cocotb_ocp/results.xml \
	    COCOTB_TEST_FILTER="'test_($(or $(EP_TESTS),train_rw|gen1_endpoint|compare_with_rc_model|$(EP_LINE)|$(EP_OCP)))'"

# Our Root Complexes at the PIPE (test_pipe_rc.py), cocotb's endpoint.
# pipe-rc: the BFM's Artix-7 RC model (3.sw/a7rc), its C code linked in,
# built twice: literal (A7RC=1) for the firmware's tests, the tester (A7RC=0)
# for the others. The model runs once per simulation: one test a run, its
# stage in A7RC_CASE, its verdict in A7RC_RESULT_FILE. RC_TESTS: the runs,
# <test>[-x4]: x1, or x4. Step 4b's line and endpoint (test_pipe_rc.py):
#   downtrain-x2, -x1  x4, the endpoint's lanes 2-3 or 1-3 cut
#   reversal           x4, the lanes crossed
#   polarity           x4, lane 1's polarity swapped toward the endpoint
#   gen1-ep            x1, an endpoint of 2.5 GT/s only
# Step 4c:
#   mix-x2             x2, the tester's mix on a link of two lanes
#   reversal-rc        x4, the lanes crossed, the RC reverses its own (tester)
#   gen2-fail          x1, a line that fails at 5.0 GT/s, RcvrLock's 24 ms scaled
RC_TESTS ?= firmware dma msi mix firmware-x4 dma-x4 msi-x4 mix-x4 downtrain-x2 downtrain-x1 reversal \
            polarity gen1-ep mix-x2 reversal-rc gen2-fail
RC_F = $(abspath ../work/cocotb_rc.f)
RC_ENV_dma = A7RC_CASE=dma A7RC_HOST_CPL_BYTES=64
RC_ENV_msi = A7RC_CASE=msi
RC_ENV_mix = A7RC_CASE=stress,mix A7RC_MPS=128
.PHONY: pipe-rc
pipe-rc:
	@mkdir -p $(dir $(RC_F)); \
	for a in 1 0; do \
	  eval "$$($(MAKE) -s --no-print-directory -C .. userlib SIM=verilator GEN=2 A7RC=$$a RC_SCRAMBLE=1 \
	      EP_EXPECT=$(CURDIR)/cocotb_ep_expect.h | grep -E '^(USERLIB|VIP_DIR)=')"; \
	  [ -n "$${USERLIB:-}" ] || { echo "pipe-rc: the RC model's C code did not build (make -C .. userlib)"; exit 1; }; \
	  eval "lib$$a=$$USERLIB"; \
	done; \
	{ bash ../../4.build/filelist.sh ../../2.rtl/bfm.filelist $$VIP_DIR/vip.filelist && \
	  echo $(CURDIR)/cocotb_pipe_link.sv && echo $(CURDIR)/cocotb_pipe_fault.sv; } > $(RC_F) || exit 1; \
	status=0; \
	for t in $(RC_TESTS); do \
	  l=1; case $$t in *-x4|downtrain-*|reversal*|polarity) l=4 ;; *-x2) l=2 ;; esac; \
	  case $$t in \
	    firmware|firmware-x4) a=1; f=firmware; env= ;; \
	    dma|dma-x4) a=0; f=dma; env="$(RC_ENV_dma)" ;; \
	    msi|msi-x4) a=0; f=msi; env="$(RC_ENV_msi)" ;; \
	    mix|mix-x4|mix-x2) a=0; f=mix; env="$(RC_ENV_mix)" ;; \
	    downtrain-x2) a=1; f=downtrain; env="PIPE_DEAD=2,3" ;; \
	    downtrain-x1) a=1; f=downtrain; env="PIPE_DEAD=1,2,3" ;; \
	    reversal) a=1; f=reversal; env="PIPE_CROSS=1" ;; \
	    polarity) a=1; f=polarity; env="PIPE_INV=1" ;; \
	    gen1-ep) a=1; f=gen1_ep; env="EP_GENS=1" ;; \
	    reversal-rc) a=0; f=reversal_rc; env="PIPE_CROSS=1 EP_LANE_REV=0 A7RC_LANE_REV=1 $(RC_ENV_msi)" ;; \
	    gen2-fail) a=1; f=gen2_fail; env="PIPE_GEN2_BAD=1 A7RC_GEN2_FAILS=1 A7RC_RCVRLOCK_US=20" ;; \
	    *) echo "pipe-rc: no test $$t"; exit 1 ;; esac; \
	  eval "lib=\$$lib$$a"; b=../work/cocotb_rc_a$${a}_x$$l; \
	  v=$$b/Vtop; [ -f $$v ] && [ $$lib -nt $$v ] && rm -f $$v; \
	  mkdir -p ../work/cocotb_rc_$$t; \
	  env $$env A7RC_RESULT_FILE=$(abspath ../work)/cocotb_rc_$$t/a7rc-result.txt \
	  $(MAKE) sim COCOTB_TEST_MODULES=test_pipe_rc PIPE_RC=bfm PIPE_LANES=$$l DUT_FILELIST=$(RC_F) \
	      DUT_WRAPPER=$(CURDIR)/cocotb_pipe_bfm_rc.sv TOPLEVEL=cocotb_pipe_bfm_rc EP_LIB=$$lib VIP_DIR=$$VIP_DIR \
	      SIM_BUILD=$$b COCOTB_RESULTS_FILE=../work/cocotb_rc_$$t/results.xml \
	      COCOTB_TEST_FILTER="'test_rc_$$f(?!_)'" || status=1; \
	done; \
	exit $$status

# The fault tests against planted bugs (run-mutants.sh)
.PHONY: mutants
mutants:
	@SELFTEST_BUG="$(SELFTEST_BUG)" bash run-mutants.sh OC_RTL="$(OC_RTL)"

.PHONY: sim-all
sim-all:
	@status=0; \
	$(MAKE) sim DUT_FILELIST="$(DUT_FILELIST)" DUT_WRAPPER="$(DUT_WRAPPER)" || status=1; \
	if [ -z "$(strip $(DUT_FILELIST))" ]; then \
		$(MAKE) sim DUT_WRAPPER=$(CURDIR)/cocotb_dll_tl_trn_wrap.sv COCOTB_TEST_MODULES=test_dll_rc SIM_BUILD=../work/cocotb_dll COCOTB_RESULTS_FILE=../work/cocotb_dll/results.xml || status=1; \
		$(MAKE) --no-print-directory pipe-ocp || status=1; \
	fi; \
	$(MAKE) --no-print-directory pipe || status=1; \
	$(MAKE) --no-print-directory pipe-bfm || status=1; \
	$(MAKE) --no-print-directory pipe-rc || status=1; \
	exit $$status
