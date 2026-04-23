#include <zephyr/types.h>
#include <stddef.h>
#include <string.h>
#include <errno.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/kernel.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>

#include "eeg_data_send.h"
#include "dummy_eeg_data.h"

#define EEG_CODEC_RAW 0x00
#define EEG_CODEC_DELTA_VARINT 0x01
#define EEG_PACKET_HEADER_LEN 3

static uint8_t g_samples_per_packet = EEG_MAX_SAMPLES_PER_FRAME;

static int32_t decode_int24_be(const uint8_t *src)
{
    int32_t value = ((int32_t)src[0] << 16) | ((int32_t)src[1] << 8) | (int32_t)src[2];

    if (value & 0x00800000) {
        value |= (int32_t)0xFF000000;
    }

    return value;
}

static uint32_t zigzag32(int32_t value)
{
    return ((uint32_t)value << 1) ^ ((uint32_t)(value >> 31));
}

static bool append_varint_u32(uint8_t *dst, size_t capacity, size_t *idx, uint32_t value)
{
    while (value >= 0x80U) {
        if (*idx >= capacity) {
            return false;
        }

        dst[*idx] = (uint8_t)(value | 0x80U);
        (*idx)++;
        value >>= 7;
    }

    if (*idx >= capacity) {
        return false;
    }

    dst[*idx] = (uint8_t)value;
    (*idx)++;

    return true;
}

static bool encode_raw_frame(const eeg_frame_t *frame, uint8_t *buffer, size_t capacity, size_t *length)
{
    size_t payload_len = (size_t)frame->sample_count * sizeof(frame->samples[0]);
    size_t total_len = EEG_PACKET_HEADER_LEN + payload_len;

    if (capacity < total_len) {
        return false;
    }

    buffer[0] = EEG_CODEC_RAW;
    buffer[1] = frame->sequence_number;
    buffer[2] = frame->sample_count;
    memcpy(&buffer[EEG_PACKET_HEADER_LEN], frame->samples, payload_len);

    *length = total_len;
    return true;
}

static bool encode_delta_varint_frame(const eeg_frame_t *frame, uint8_t *buffer, size_t capacity, size_t *length)
{
    size_t idx = 0;
    int32_t prev[3];

    if (frame->sample_count == 0U) {
        return false;
    }

    if (capacity < (EEG_PACKET_HEADER_LEN + sizeof(frame->samples[0]))) {
        return false;
    }

    buffer[idx++] = EEG_CODEC_DELTA_VARINT;
    buffer[idx++] = frame->sequence_number;
    buffer[idx++] = frame->sample_count;

    memcpy(&buffer[idx], frame->samples[0].data, sizeof(frame->samples[0]));
    idx += sizeof(frame->samples[0]);

    prev[0] = decode_int24_be(&frame->samples[0].data[0]);
    prev[1] = decode_int24_be(&frame->samples[0].data[3]);
    prev[2] = decode_int24_be(&frame->samples[0].data[6]);

    for (uint8_t sample = 1; sample < frame->sample_count; sample++) {
        for (uint8_t channel = 0; channel < 3; channel++) {
            uint8_t offset = (uint8_t)(channel * 3U);
            int32_t current = decode_int24_be(&frame->samples[sample].data[offset]);
            int32_t delta = current - prev[channel];

            if (!append_varint_u32(buffer, capacity, &idx, zigzag32(delta))) {
                return false;
            }

            prev[channel] = current;
        }
    }

    *length = idx;
    return true;
}

/* CCCD Configuration Change Callback */
static void eeg_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    printk("CCC changed: %d\n", value);
}

BT_GATT_SERVICE_DEFINE(eeg_svc,
    BT_GATT_PRIMARY_SERVICE(BT_UUID_EEG),
    /* EEG Frame Characteristic - Notify only */
    /* Attribute index 1: Declaration */
    /* Attribute index 2: Value */
    /* Attribute index 3: CCCD */
    BT_GATT_CHARACTERISTIC(BT_UUID_EEG_FRAME, BT_GATT_CHRC_NOTIFY, BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(eeg_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

int data_sender_init(void)
{
    g_samples_per_packet = EEG_MAX_SAMPLES_PER_FRAME;
    printk("EEG sender samples/packet: %u\n", g_samples_per_packet);
    return 0;
}

uint8_t data_sender_set_samples_per_packet(uint8_t requested_samples)
{
    if (requested_samples == 0U) {
        g_samples_per_packet = 1U;
    } else if (requested_samples > EEG_MAX_SAMPLES_PER_FRAME) {
        g_samples_per_packet = EEG_MAX_SAMPLES_PER_FRAME;
    } else {
        g_samples_per_packet = requested_samples;
    }

    return g_samples_per_packet;
}

uint8_t data_sender_get_samples_per_packet(void)
{
    return g_samples_per_packet;
}

bool eeg_try_compress_frame(const eeg_frame_t *frame, uint8_t *buffer, size_t *length)
{
    size_t capacity;
    size_t compressed_len = 0;
    size_t raw_len;

    if (frame == NULL || buffer == NULL || length == NULL) {
        return false;
    }

    capacity = *length;
    raw_len = EEG_PACKET_HEADER_LEN + ((size_t)frame->sample_count * sizeof(frame->samples[0]));

    if (capacity < raw_len) {
        return false;
    }

    if (encode_delta_varint_frame(frame, buffer, capacity, &compressed_len) && compressed_len < raw_len) {
        *length = compressed_len;
        return true;
    }

    if (!encode_raw_frame(frame, buffer, capacity, length)) {
        return false;
    }

    return true;
}

void process_frames(void)
{
    /* Static variables to accumulate samples across multiple calls */
    static eeg_frame_t frame;
    static uint8_t tx_buffer[EEG_PACKET_HEADER_LEN + (EEG_MAX_SAMPLES_PER_FRAME * sizeof(eeg_sample_t))];
    static uint8_t sample_idx = 0;
    static uint8_t packet_sequence = 0;
    uint8_t samples_per_packet = g_samples_per_packet;

    dummy_eeg_generate_sample(&frame.samples[sample_idx]);

    sample_idx++;
    if (sample_idx < samples_per_packet) {
        return;
    }

    sample_idx = 0;

    /* Only send when we have collected the defined number of samples */
    size_t tx_len = sizeof(tx_buffer);

    frame.sequence_number = packet_sequence;
    frame.sample_count = samples_per_packet;

    if (!eeg_try_compress_frame(&frame, tx_buffer, &tx_len)) {
        return;
    }

    /* Notify subscribers */
    int rc = bt_gatt_notify(NULL, &eeg_svc.attrs[2], tx_buffer, tx_len);
    if (rc != 0 && rc != -ENOTCONN) {
        printk("Notify failed: %d\n", rc);
    }

    if (rc == 0) {
        packet_sequence++;
    }
}