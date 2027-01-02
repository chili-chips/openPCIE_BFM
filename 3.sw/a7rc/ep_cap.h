// SPDX-FileCopyrightText: 2026 Chili.CHIPS
//
// SPDX-License-Identifier: BSD-3-Clause
//
// The endpoint model's capability list walk, for ep_*.h: one copy.

#ifndef EP_CAP_H
#define EP_CAP_H

#include <stdint.h>

#define EP_CAP_PM       0x01                    // Power Management (7.6)
#define EP_CAP_MSI      0x05                    // MSI (7.7)
#define EP_CAP_PCIE     0x10                    // PCI Express (7.8)

// The offset of capability 'id' in the list from 34h, or 0: none. At most
// 48 steps, so a looped list ends
static inline uint32_t EpFindCap(pcieModelClass *pcie, const uint32_t id)
{
    for (uint32_t ptr = pcie->readConfigSpace(0x34) & 0xfc, n = 0; n < 48 && ptr >= 0x40; n++)
    {
        const uint32_t cap = pcie->readConfigSpace(ptr);
        if ((cap & 0xff) == id)
        {
            return ptr;
        }
        ptr = (cap >> 8) & 0xfc;
    }
    return 0;
}

#endif // EP_CAP_H

// -----------------------------------------------------------------------------
// Project:     openPCIE_BFM
// Description: PCIE simulation model on pcieVHost
// Version:     1.0
// Date:        Jan 1, 2027
// -----------------------------------------------------------------------------
