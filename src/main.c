/*
 * Copyright (c) 2018 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: LicenseRef-Nordic-5-Clause
 */

#include <zephyr/types.h>
#include <stddef.h>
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

#define MAX_BLE_PACKET_SIZE     249 // Safely under 251 MTU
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

/* --- Queue Definition --- */
struct eeg_raw_sample {
    int16_t ch[3];
};

/* Queue holds up to 50 samples to absorb BLE latency spikes */
K_MSGQ_DEFINE(eeg_msgq, sizeof(struct eeg_raw_sample), 50, 4);

/* --- GATT Notification Configuration --- */
static void eeg_ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    notify_enabled = (value == BT_GATT_CCC_NOTIFY);
    printk("Notifications %s\n", notify_enabled ? "enabled" : "disabled");
}

/* GATT Service Definition */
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
    if (!app_connected || !notify_enabled) {
        return; 
    }

    /* 1. Fetch data from mock array */
    struct eeg_raw_sample sample;
    sample.ch[0] = dummy_data[mock_cursor][0];
    sample.ch[1] = dummy_data[mock_cursor][1];
    sample.ch[2] = dummy_data[mock_cursor][2];

    mock_cursor++;
    /* Assuming MOCK_DATA_ROWS is defined in mock_data.h (e.g., 1250) */
    if (mock_cursor >= MOCK_DATA_ROWS) {
        mock_cursor = 0;
    }

    /* 2. Push to thread queue (Non-blocking from ISR context) */
    k_msgq_put(&eeg_msgq, &sample, K_NO_WAIT);
}

/* --- Consumer: Compression & BLE Transmission Thread --- */
void consumer_thread_fn(void *arg1, void *arg2, void *arg3)
{
    struct eeg_raw_sample current, last = {0};
    uint8_t packet[MAX_BLE_PACKET_SIZE];
    uint16_t offset = 0;
    uint16_t s_offset = 0;
    uint8_t s = 0;
    bool in_block = false;

    while (1) {
        /* 1. Block until a sample is available */
        k_msgq_get(&eeg_msgq, &current, K_FOREVER);

        if (!app_connected || !notify_enabled) {
            offset = 0;
            in_block = false;
            continue;
        }

        /* 2. Initialize new packet if needed */
        if (offset == 0) {
            packet[offset++] = PACKET_TYPE_EEG; 
        }

        /* 3. Determine if we need a new block (Anchor) */
        bool need_new_block = !in_block;
        int32_t diff[3] = {0, 0, 0};

        if (in_block) {
            diff[0] = current.ch[0] - last.ch[0];
            diff[1] = current.ch[1] - last.ch[1];
            diff[2] = current.ch[2] - last.ch[2];

            /* Check Delta Bounds or Max S */
            if (diff[0] < -128 || diff[0] > 127 ||
                diff[1] < -128 || diff[1] > 127 ||
                diff[2] < -128 || diff[2] > 127 || 
                s == 255) {
                need_new_block = true;
            }
        }

        /* 4. Check Packet Capacity Limits */
        if (need_new_block && (offset + 7 + 3 > MAX_BLE_PACKET_SIZE)) {
            /* No room for new anchor + 1 row. Send packet now. */
            bt_gatt_notify(current_conn, &eeg_svc.attrs[1], packet, offset);
            offset = 0;
            packet[offset++] = PACKET_TYPE_EEG;
            /* Update block states will be handled below */
        } else if (!need_new_block && (offset + 3 > MAX_BLE_PACKET_SIZE)) {
            /* No room for 3 deltas. Send packet, force new anchor in next packet. */
            bt_gatt_notify(current_conn, &eeg_svc.attrs[1], packet, offset);
            offset = 0;
            packet[offset++] = PACKET_TYPE_EEG;
            need_new_block = true;
        }

        /* 5. Pack the Data */
        if (need_new_block) {
            s_offset = offset++;
            s = 0;
            packet[s_offset] = s; /* Placeholder */

            /* Write Anchor (Little Endian) */
            sys_put_le16(current.ch[0], &packet[offset]); offset += 2;
            sys_put_le16(current.ch[1], &packet[offset]); offset += 2;
            sys_put_le16(current.ch[2], &packet[offset]); offset += 2;
            
            in_block = true;
            last = current;
        } else {
            /* Write Deltas */
            packet[offset++] = (int8_t)diff[0];
            packet[offset++] = (int8_t)diff[1];
            packet[offset++] = (int8_t)diff[2];
            s++;
            packet[s_offset] = s; /* Update 's' byte for current block */
            last = current;
        }
    }
}

/* Define the consumer thread */
K_THREAD_DEFINE(consumer_tid, 1024, consumer_thread_fn, NULL, NULL, NULL, 7, 0, 0);

/* --- BLE Advertising Data --- */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_EEG_VAL),
};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static void adv_work_handler(struct k_work *work)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_2, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
    if (err) {
        printk("Advertising failed to start (err %d)\n", err);
        return;
    }
    printk("Advertising successfully started\n");
}

static void advertising_start(void)
{
    k_work_submit(&adv_work);
}

/* --- BLE Connection Callbacks --- */
static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        printk("Connection failed, err 0x%02x %s\n", err, bt_hci_err_to_str(err));
        return;
    }
    printk("Connected\n");
    app_connected = true;
    current_conn = bt_conn_ref(conn);

    struct bt_conn_le_data_len_param my_data_len = {
        .tx_max_len = 251,
        .tx_max_time = 5120,
    };
    bt_conn_le_data_len_update(conn, &my_data_len);

    const struct bt_conn_le_phy_param my_phy = {
        .options = BT_CONN_LE_PHY_OPT_NONE,
        .pref_tx_phy = BT_GAP_LE_PHY_2M,
        .pref_rx_phy = BT_GAP_LE_PHY_2M,
    };
    bt_conn_le_phy_update(conn, &my_phy);

    struct bt_le_conn_param *my_param = BT_LE_CONN_PARAM(6, 6, 0, 400);
    bt_conn_le_param_update(conn, my_param);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    printk("Disconnected, reason 0x%02x %s\n", reason, bt_hci_err_to_str(reason));
    app_connected = false;
    notify_enabled = false;
    
    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }
}

static void recycled_cb(void)
{
    printk("Connection object available. Disconnect is complete!\n");
    advertising_start();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected        = connected,
    .disconnected     = disconnected,
    .recycled         = recycled_cb,
};

/* --- Main Logic --- */
int main(void)
{
    int blink_status = 0;
    int err;

    printk("Starting Bluetooth Peripheral EEG sample\n");

    err = dk_leds_init();
    if (err) {
        printk("LEDs init failed (err %d)\n", err);
        return 0;
    }

    err = bt_enable(NULL);
    if (err) {
        printk("Bluetooth init failed (err %d)\n", err);
        return 0;
    }
    printk("Bluetooth initialized\n");

    if (IS_ENABLED(CONFIG_SETTINGS)) {
        settings_load();
    }

    /* Setup Timers and Work Queues */
    k_timer_init(&eeg_timer, eeg_timer_handler, NULL);
    k_timer_start(&eeg_timer, K_MSEC(4), K_MSEC(4)); /* 250Hz */

    k_work_init(&adv_work, adv_work_handler);
    advertising_start();

    /* Main visualizer loop */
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