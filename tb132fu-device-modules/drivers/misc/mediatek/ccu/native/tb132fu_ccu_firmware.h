/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CCU_FIRMWARE_H
#define TB132FU_CCU_FIRMWARE_H
#include <linux/firmware.h>
#include <linux/io.h>
#include "tb132fu_ccu_fw_plan.h"
#include "tb132fu_ccu_fw_metadata.h"

struct tb132fu_ccu_firmware {
	const struct firmware *image;
	struct tb132fu_ccu_fw_plan plan;
	struct tb132fu_ccu_fw_metadata metadata;
};

int tb132fu_ccu_firmware_get(struct device *dev, size_t ddr_bytes,
			    struct tb132fu_ccu_firmware *fw);
void tb132fu_ccu_firmware_put(struct tb132fu_ccu_firmware *fw);
/* DDR CPU access bracket is owned by the memory layer, not this loader. */
int tb132fu_ccu_firmware_load_ddr(const struct tb132fu_ccu_firmware *fw,
				 void *ddr, size_t ddr_bytes);
int tb132fu_ccu_firmware_load_sram(const struct tb132fu_ccu_firmware *fw,
				  void __iomem *pmem, void __iomem *dmem);
#endif
