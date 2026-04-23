#ifndef EEG_DATA_SEND_H
#define EEG_DATA_SEND_H

#ifdef __cplusplus
extern "C" {
#endif

#include <zephyr/types.h>
#include <stdbool.h>
#include <stddef.h>

#include "dummy_eeg_data.h"

#define BT_UUID_EEG_VAL \
    BT_UUID_128_ENCODE(0x00001533, 0x1212, 0xefde, 0x1523, 0x785feabcd123)

#define BT_UUID_EEG_FRAME_VAL \
    BT_UUID_128_ENCODE(0x00001534, 0x1212, 0xefde, 0x1523, 0x785feabcd123)

#define BT_UUID_EEG_CONFIG_VAL \
    BT_UUID_128_ENCODE(0x00001535, 0x1212, 0xefde, 0x1523, 0x785feabcd123)

#define BT_UUID_EEG           BT_UUID_DECLARE_128(BT_UUID_EEG_VAL)
#define BT_UUID_EEG_FRAME     BT_UUID_DECLARE_128(BT_UUID_EEG_FRAME_VAL)

int data_sender_init(void);
uint8_t data_sender_set_samples_per_packet(uint8_t requested_samples);
uint8_t data_sender_get_samples_per_packet(void);
bool eeg_try_compress_frame(const eeg_frame_t *frame, uint8_t *buffer, size_t *length);
void process_frames(void);

#ifdef __cplusplus
}
#endif

#endif /* EEG_DATA_SEND_H */