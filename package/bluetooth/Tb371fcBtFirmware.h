/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Read-only QCA6390 Bluetooth firmware loader from UFS LUN 4 bluetooth_a FAT16 partition. */
#ifndef TB371FC_BT_FIRMWARE_H
#define TB371FC_BT_FIRMWARE_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Returns 0 on success (positive errno on failure). Allocates *data via IOMallocData(*size). */
int tb371fc_bt_fw_read(const char *qca_name, uint8_t **data, size_t *size);
void tb371fc_bt_fw_release(uint8_t *data, size_t size);

#ifdef __cplusplus
}
#endif

#endif /* TB371FC_BT_FIRMWARE_H */
