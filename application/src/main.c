/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include <zephyr/types.h>
#include <stddef.h>
#include <stdlib.h> /* Added for abs() */
#include <string.h>
#include <errno.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <soc.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>

#include <zephyr/settings/settings.h>
#include <dk_buttons_and_leds.h>

#include "mock_data.h" 

#define DEVICE_NAME             CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN         (sizeof(DEVICE_NAME) - 1)

#define RUN_STATUS_LED          DK_LED1
#define RUN_LED_BLINK_INTERVAL  200

#define MAX_BLE_PACKET_SIZE     240
#define PACKET_TYPE_EEG         0x01

/* --- UUID Definitions --- */
#define BT_UUID_EEG_VAL \
    BT_UUID_128_ENCODE(0x00001533, 0x1212, 0xefde, 0x1523, 0x785feabcd123)
#define BT_UUID_EEG_FRAME_VAL \
    BT_UUID_128_ENCODE(0x00001534, 0x1212, 0xefde, 0x1523, 0x785feabcd123)

static struct bt_uuid_128 eeg_uuid = BT_UUID_INIT_128(BT_UUID_EEG_VAL);
static struct bt_uuid_128 eeg_frame_uuid = BT_UUID_INIT_128(BT_UUID_EEG_FRAME_VAL);

/* --- State Variables --- */
static struct k_work adv_work;
static struct k_timer eeg_timer;
static bool app_connected = false;
static bool notify_enabled = false;
static struct bt_conn *current_conn;

static uint32_t mock_cursor = 0;

struct eeg_raw_sample {
    int16_t ch[3];
};

K_MSGQ_DEFINE(eeg_msgq, sizeof(struct eeg_raw_sample), 50, 4);

/* --- GATT Configuration --- */
static void eeg_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    notify_enabled = (value == BT_GATT_CCC_NOTIFY);
    printk("Notifications %s\n", notify_enabled ? "enabled" : "disabled");
}

BT_GATT_SERVICE_DEFINE(eeg_svc,
    BT_GATT_PRIMARY_SERVICE(&eeg_uuid),
    BT_GATT_CHARACTERISTIC(&eeg_frame_uuid.uuid,
                   BT_GATT_CHRC_NOTIFY,
                   BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(eeg_ccc_cfg_changed,
            BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

/* --- Producer: Timer Handler --- */
static void eeg_timer_handler(struct k_timer *dummy)
{
    if (!app_connected || !notify_enabled) return; 

    struct eeg_raw_sample sample;
    sample.ch[0] = dummy_data[mock_cursor][0];
    sample.ch[1] = dummy_data[mock_cursor][1];
    sample.ch[2] = dummy_data[mock_cursor][2];

    mock_cursor++;
    if (mock_cursor >= MOCK_DATA_ROWS) {
        mock_cursor = 0;
    }

    k_msgq_put(&eeg_msgq, &sample, K_NO_WAIT);
}

/* --- Consumer: 5/3 DPCM Compression Thread --- */
void consumer_thread_fn(void *arg1, void *arg2, void *arg3)
{
    struct eeg_raw_sample current, last = {0};
    uint8_t packet[MAX_BLE_PACKET_SIZE];
    uint16_t offset = 0;
    uint16_t s_offset = 0;
    uint8_t s = 0;
    uint8_t current_shift = 0;
    bool in_block = false;

    while (1) {
        k_msgq_get(&eeg_msgq, &current, K_FOREVER);

        if (!app_connected || !notify_enabled) {
            offset = 0;
            in_block = false;
            continue;
        }

        if (offset == 0) {
            packet[offset++] = PACKET_TYPE_EEG; 
        }

        bool need_new_block = !in_block;
        int32_t diff[3] = {0, 0, 0};
        uint8_t req_shift = 0;

        if (in_block) {
            diff[0] = current.ch[0] - last.ch[0];
            diff[1] = current.ch[1] - last.ch[1];
            diff[2] = current.ch[2] - last.ch[2];

            /* Find maximum absolute difference across all 3 channels */
            int32_t max_diff = abs(diff[0]);
            if (abs(diff[1]) > max_diff) max_diff = abs(diff[1]);
            if (abs(diff[2]) > max_diff) max_diff = abs(diff[2]);

            /* Calculate minimum shift required to fit within 8-bit (-128 to +127) */
            int32_t temp = max_diff;
            while (temp > 127 && req_shift < 7) {
                req_shift++;
                temp >>= 1;
            }

            /* Break block if limits exceeded */
            if (temp > 127 || s >= 31) {
                need_new_block = true; /* Exceeds max shift scale OR max samples (31) */
            } else if (s > 0 && req_shift > current_shift) {
                need_new_block = true; /* Spike requires higher scale than current block allows */
            }
        }

        /* Send packet if we run out of room */
        if (need_new_block && (offset + 7 > MAX_BLE_PACKET_SIZE)) {
            bt_gatt_notify(current_conn, &eeg_svc.attrs[1], packet, offset);
            offset = 0; packet[offset++] = PACKET_TYPE_EEG;
        } else if (!need_new_block && (offset + 3 > MAX_BLE_PACKET_SIZE)) {
            bt_gatt_notify(current_conn, &eeg_svc.attrs[1], packet, offset);
            offset = 0; packet[offset++] = PACKET_TYPE_EEG;
            need_new_block = true;
        }

        /* Pack Data */
        if (need_new_block) {
            s_offset = offset++;
            s = 0;
            current_shift = 0; /* Will update on first delta */
            packet[s_offset] = (current_shift << 5) | s; 

            /* Write Anchor */
            sys_put_le16(current.ch[0], &packet[offset]); offset += 2;
            sys_put_le16(current.ch[1], &packet[offset]); offset += 2;
            sys_put_le16(current.ch[2], &packet[offset]); offset += 2;
            
            in_block = true;
            last = current; /* Exact Anchor */
        } else {
            /* Set block shift based on the first delta */
            if (s == 0) {
                current_shift = req_shift;
            }
            
            /* Divide diff by 2^shift (Safe math for negatives) */
            int8_t d0 = (int8_t)(diff[0] / (1 << current_shift));
            int8_t d1 = (int8_t)(diff[1] / (1 << current_shift));
            int8_t d2 = (int8_t)(diff[2] / (1 << current_shift));

            packet[offset++] = d0;
            packet[offset++] = d1;
            packet[offset++] = d2;
            
            s++;
            packet[s_offset] = (current_shift << 5) | s; /* Update 5/3 Header */
            
            /* DPCM DRIFT PREVENTION: Reconstruct 'last' exactly as Python will */
            last.ch[0] += (d0 << current_shift);
            last.ch[1] += (d1 << current_shift);
            last.ch[2] += (d2 << current_shift);
        }
    }
}

K_THREAD_DEFINE(consumer_tid, 1024, consumer_thread_fn, NULL, NULL, NULL, 7, 0, 0);

/* --- BLE Advertising & Connection callbacks (Unchanged) --- */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_EEG_VAL),
};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static void adv_work_handler(struct k_work *work) {
    bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
}

static void advertising_start(void) { k_work_submit(&adv_work); }

static void connected(struct bt_conn *conn, uint8_t err) {
    if (err) return;
    app_connected = true;
    current_conn = bt_conn_ref(conn);

    struct bt_conn_le_data_len_param my_data_len = { .tx_max_len = 251, .tx_max_time = 5120 };
    bt_conn_le_data_len_update(conn, &my_data_len);

    const struct bt_conn_le_phy_param my_phy = { .options = BT_CONN_LE_PHY_OPT_NONE, .pref_tx_phy = BT_GAP_LE_PHY_2M, .pref_rx_phy = BT_GAP_LE_PHY_2M };
    bt_conn_le_phy_update(conn, &my_phy);

    struct bt_le_conn_param *my_param = BT_LE_CONN_PARAM(6, 6, 0, 400);
    bt_conn_le_param_update(conn, my_param);
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
    app_connected = false; notify_enabled = false;
    if (current_conn) { bt_conn_unref(current_conn); current_conn = NULL; }
}

static void recycled_cb(void) { advertising_start(); }

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected, .disconnected = disconnected, .recycled = recycled_cb,
};

int main(void) {
    int blink_status = 0;
    dk_leds_init();
    bt_enable(NULL);
    if (IS_ENABLED(CONFIG_SETTINGS)) settings_load();

    k_timer_init(&eeg_timer, eeg_timer_handler, NULL);
    k_timer_start(&eeg_timer, K_MSEC(4), K_MSEC(4)); /* 250Hz */

    k_work_init(&adv_work, adv_work_handler);
    advertising_start();

    for (;;) {
        if (app_connected) {
            dk_set_led(RUN_STATUS_LED, 1);
            k_sleep(K_MSEC(1000));
        } else {
            dk_set_led(RUN_STATUS_LED, (++blink_status) % 2);
            k_sleep(K_MSEC(RUN_LED_BLINK_INTERVAL));
        }
    }
}