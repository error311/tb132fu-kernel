/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef TB132FU_VDEC_REGISTERS_H
#define TB132FU_VDEC_REGISTERS_H

#include <linux/errno.h>
#include <linux/types.h>
#include "../vcodec_ipi_msg.h"

/* Fitted deployed HAL decoder banks, shared by CPU faults and GCE operands.
 * MTK_VDEC_HW_NUM means an actual live job holds the common SOC resources;
 * it is not another engine. Every caller still authenticates its record,
 * context/epoch/sequence, provider lease, deadline and access retirement.
 * These are whole-page grants for the same trusted K52 vendor ABI, not
 * per-register value or DMA-address validation.
 */
static inline int tb132fu_vdec_register_page_engine(u64 page)
{
 switch (page) {
 case 0x16000000: /* SOC/UFO0 requires CORE */
 case 0x16003000: /* alternate CORE UFO1 */
 case 0x1600e000: /* CORE sleep controller; no L6 DMA provider */
  return MTK_VDEC_CORE;
 case 0x16001000: /* SOC LATTOP */
  return MTK_VDEC_LAT;
 case 0x16002000: /* shared SOC wrapper, deployed vdec_hal_*_soc_wrap_top */
 case 0x16004000: /* common racing */
 case 0x1600d000: /* fitted L5 SOC/LAT sleep and DMA control */
 case 0x1600f000: /* common SOC GCON/CKGEN */
  return MTK_VDEC_HW_NUM;
 case 0x16010000: case 0x16011000: case 0x16012000:
 case 0x16013000: case 0x16014000: case 0x16015000:
 case 0x16016000: case 0x16017000: case 0x16018000:
  return MTK_VDEC_LAT;
 case 0x16020000: case 0x16021000: case 0x16022000:
 case 0x16023000: case 0x16024000: case 0x16025000:
 case 0x16026000: case 0x16027000: case 0x16028000:
 case 0x16029000:
 case 0x1602e000: /* fitted L4 CORE DMA control */
 case 0x1602f000: /* CORE GCON/CKGEN */
  return MTK_VDEC_CORE;
 default:
  return -EOPNOTSUPP;
 }
}

#endif
