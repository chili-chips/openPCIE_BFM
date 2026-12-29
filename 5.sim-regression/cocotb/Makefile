# SPDX-FileCopyrightText: 2026 NK Verif Labs
# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

SIM ?= verilator
TOPLEVEL_LANG = verilog
OC_RTL ?= $(HOME)/openCologne-PCIE
DUT_FILELIST ?=
DUT_WRAPPER ?= $(CURDIR)/cocotb_tl_trn_wrap.sv

# make pipe needs no endpoint: its own RTL
ifeq ($(strip $(MAKECMDGOALS)),pipe)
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

VERILOG_SOURCES = $(DUT_SRCS) $(DUT_WRAPPER)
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
	fi; \
	$(MAKE) --no-print-directory pipe || status=1; \
	exit $$status
