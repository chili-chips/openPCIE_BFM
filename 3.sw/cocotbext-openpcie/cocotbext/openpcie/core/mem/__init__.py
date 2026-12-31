# SPDX-FileCopyrightText: 2026 CHILI.CHIPS.LLC
#
# SPDX-License-Identifier: BSD-3-Clause

"""Regions and address spaces, copied from cocotbext-axi 0.1.28 (MIT).

The modules here are upstream's, unchanged apart from their SPDX header,
so this package needs no cocotbext-axi.
"""

from .address_space import MemoryInterface, Window, WindowPool
from .address_space import Region, MemoryRegion, SparseMemoryRegion, PeripheralRegion
from .address_space import AddressSpace, Pool
