// SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
//
// SPDX-License-Identifier: BSD-3-Clause

// What the Artix-7 RC model expects of cocotb's endpoint (test_pipe_rc.py):
// its IDs and the six BAR sizing reads. make pipe-rc builds the model with
// it (A7RC_EP_EXPECT, 3.sw/a7rc/VUserMain2.cpp).

#ifndef COCOTB_EP_EXPECT_H
#define COCOTB_EP_EXPECT_H

#define EP_VENDOR_ID          0x1234  // = VENDOR_ID in test_pipe_rc.py
#define EP_DEVICE_ID          0x0004  // = DEVICE_ID there

// BAR0 4 KB, 32-bit, non-prefetchable: memory, and ep_msi.h's doorbell at
// its end. BAR1-5 not implemented
static const uint32_t ep_bar_size[FW_NUM_BARS] = {0xfffff000, 0x00000000, 0x00000000,
                                                  0x00000000, 0x00000000, 0x00000000};

// The tester's memory requests stay below the doorbell
#define EP_SCRATCH_BYTES      0x0f00

#endif
