/**
 * BLE HID Mouse Example
 *
 * The firmware advertises as a BLE HID mouse, accepts connections,
 * and sends alternating up/down movement reports every 500 ms while
 * notifications are enabled. Status information is printed to UART.
 * 
 * CRITICAL SECURITY REQUIREMENTS FOR HID DEVICES:
 * ================================================
 * This implementation includes proper security measures required by the
 * Bluetooth HID specification and for compatibility with Apple devices:
 * 
 * 1. ENCRYPTION REQUIREMENTS:
 *    - All HID characteristics (Report Map, HID Information, Report, 
 *      Control Point, Protocol Mode) MUST require encryption
 *    - This is enforced via ATT_SECURITY_ENCRYPTED on each characteristic
 *    - ATT handler returns error 0x05 (Insufficient Authentication) if
 *      reads/writes occur before link encryption
 * 
 * 2. PAIRING FLOW:
 *    - Device requests security with BONDING + MITM (0x05) on connection
 *    - Mac attempts to read Report Map → gets error 0x05
 *    - Mac initiates pairing/encryption
 *    - After encryption, Mac can successfully read HID attributes
 * 
 * 3. HID CONTROL POINT:
 *    - Control Point is Write Without Response ONLY (not readable)
 *    - This matches the HID specification requirements
 * 
 * Without these security measures, Mac OS will fail to pair with the device.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#if __has_include("nrf.h")
#include "nrf.h"
#else
#include "urf_lib/nrf_usdk52/device/nrf.h"
#endif

#if __has_include("ble_const.h")
#include "ble_const.h"
#else
#include "urf_lib/ble_const.h"
#endif

#include "leds.h"

#if __has_include("urf_ble_att_process.h")
#include "urf_ble_att_process.h"
#else
#include "urf_lib/urf_ble_att_process.h"
#endif

#if __has_include("urf_ble_peripheral.h")
#include "urf_ble_peripheral.h"
#else
#include "urf_lib/urf_ble_peripheral.h"
#endif

#if __has_include("urf_timer.h")
#include "urf_timer.h"
#else
#include "urf_lib/urf_timer.h"
#endif

#if __has_include("urf_uart.h")
#include "urf_uart.h"
#else
#include "urf_lib/urf_uart.h"
#endif

// Pin assignments (adjust TX/RX/LED pins if your hardware differs).
static const uint8_t PIN_SYSON = 4;
static const uint8_t LED_PIN_R = 6;
static const uint8_t LED_PIN_G = 7;
static const uint8_t LED_PIN_B = 8;
static const uint8_t LED_PIN_W = 26;
static const uint8_t UART_TX_PIN = 20;
static const uint8_t UART_RX_PIN = 19;

#define WATCHDOG_RELOAD_VALUE 0x6E524635
#define MOUSE_REPORT_INTERVAL_MS 500U
#define MOUSE_MOVE_STEP 2

// GAP Handles
#define HANDLE_GAP_SERVICE            0x0001
#define HANDLE_GAP_DEVICE_NAME_DECL   0x0002
#define HANDLE_GAP_DEVICE_NAME_VALUE  0x0003
#define HANDLE_GAP_APPEARANCE_DECL    0x0004
#define HANDLE_GAP_APPEARANCE_VALUE   0x0005
#define HANDLE_GAP_PPCP_DECL          0x0006
#define HANDLE_GAP_PPCP_VALUE         0x0007

// HID Handles
#define HANDLE_HID_SERVICE            0x0008
#define HANDLE_HID_INFO_DECL          0x0009
#define HANDLE_HID_INFO_VALUE         0x000A
#define HANDLE_HID_REPORT_MAP_DECL    0x000B
#define HANDLE_HID_REPORT_MAP_VALUE   0x000C
#define HANDLE_HID_CONTROL_DECL       0x000D
#define HANDLE_HID_CONTROL_VALUE      0x000E
#define HANDLE_HID_PROTOCOL_DECL      0x000F
#define HANDLE_HID_PROTOCOL_VALUE     0x0010
#define HANDLE_HID_REPORT_DECL        0x0011
#define HANDLE_HID_REPORT_VALUE       0x0012
#define HANDLE_HID_REPORT_CCC         0x0013
#define HANDLE_HID_REPORT_REF         0x0014

static sService gap_service;
static sCharacteristic gap_device_name_chr;
static sCharacteristic gap_appearance_chr;
static sCharacteristic gap_ppcp_chr;

static sService hid_service;
static sCharacteristic hid_info_chr;
static sCharacteristic hid_report_map_chr;
static sCharacteristic hid_control_point_chr;
static sCharacteristic hid_protocol_mode_chr;
static sCharacteristic hid_mouse_report_chr;

static uint8_t ble_mac[6];
static uint8_t adv_payload[40];
static int adv_payload_len = 0;
static uint8_t adv_pdu[40];

static const uint8_t hid_report_descriptor[] = {
    0x05, 0x01,       // Usage Page (Generic Desktop)
    0x09, 0x02,       // Usage (Mouse)
    0xA1, 0x01,       // Collection (Application)
    0x09, 0x01,       //   Usage (Pointer)
    0xA1, 0x00,       //   Collection (Physical)
    0x05, 0x09,       //     Usage Page (Buttons)
    0x19, 0x01,       //     Usage Minimum (1)
    0x29, 0x03,       //     Usage Maximum (3)
    0x15, 0x00,       //     Logical Minimum (0)
    0x25, 0x01,       //     Logical Maximum (1)
    0x95, 0x03,       //     Report Count (3 buttons)
    0x75, 0x01,       //     Report Size (1 bit)
    0x81, 0x02,       //     Input (Data,Var,Abs)
    0x95, 0x01,       //     Report Count (padding)
    0x75, 0x05,       //     Report Size (5 bits)
    0x81, 0x01,       //     Input (Const,Array,Abs)
    0x05, 0x01,       //     Usage Page (Generic Desktop)
    0x09, 0x30,       //     Usage (X)
    0x09, 0x31,       //     Usage (Y)
    0x09, 0x38,       //     Usage (Wheel)
    0x15, 0x81,       //     Logical Minimum (-127)
    0x25, 0x7F,       //     Logical Maximum (127)
    0x75, 0x08,       //     Report Size (8 bits)
    0x95, 0x03,       //     Report Count (3 axes)
    0x81, 0x06,       //     Input (Data,Var,Rel)
    0xC0,             //   End Collection
    0xC0              // End Collection
};

static void fast_clock_start(void)
{
    NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
    NRF_CLOCK->TASKS_HFCLKSTART = 1;
    while (NRF_CLOCK->EVENTS_HFCLKSTARTED == 0) {}
}

static void setup_gap_service(void)
{
    gap_service.type = UUID_PRIMARY_SERVICE;
    gap_service.handle = HANDLE_GAP_SERVICE;
    gap_service.group_end = HANDLE_GAP_PPCP_VALUE;
    gap_service.uuid_16 = 0x1800;
    gap_service.char_count = 0;
    ble_add_service(&gap_service);

    gap_device_name_chr.handle = HANDLE_GAP_DEVICE_NAME_DECL;
    gap_device_name_chr.value_handle = HANDLE_GAP_DEVICE_NAME_VALUE;
    gap_device_name_chr.uuid_16 = 0x2A00;
    gap_device_name_chr.properties = CHARACTERISTIC_READ;
    gap_device_name_chr.security_mode = ATT_SECURITY_NONE;  // GAP attributes don't need encryption
    gap_device_name_chr.val_type = VALUE_TYPE_UTF8;
    gap_device_name_chr.val_length = snprintf((char *)gap_device_name_chr.value,
                                              sizeof(gap_device_name_chr.value),
                                              "UpDown Mouse");
    ble_add_characteristic(&gap_device_name_chr);
    gap_service.char_idx[gap_service.char_count++] = gap_device_name_chr.mem_idx;

    gap_appearance_chr.handle = HANDLE_GAP_APPEARANCE_DECL;
    gap_appearance_chr.value_handle = HANDLE_GAP_APPEARANCE_VALUE;
    gap_appearance_chr.uuid_16 = 0x2A01;
    gap_appearance_chr.properties = CHARACTERISTIC_READ;
    gap_appearance_chr.security_mode = ATT_SECURITY_NONE;  // GAP attributes don't need encryption
    gap_appearance_chr.val_type = VALUE_TYPE_UINT16;
    gap_appearance_chr.val_length = 2;
    // Appearance 0x03C2 -> HID Mouse
    gap_appearance_chr.value[0] = 0xC2;
    gap_appearance_chr.value[1] = 0x03;
    ble_add_characteristic(&gap_appearance_chr);
    gap_service.char_idx[gap_service.char_count++] = gap_appearance_chr.mem_idx;

    gap_ppcp_chr.handle = HANDLE_GAP_PPCP_DECL;
    gap_ppcp_chr.value_handle = HANDLE_GAP_PPCP_VALUE;
    gap_ppcp_chr.uuid_16 = 0x2A04;
    gap_ppcp_chr.properties = CHARACTERISTIC_READ;
    gap_ppcp_chr.security_mode = ATT_SECURITY_NONE;  // GAP attributes don't need encryption
    gap_ppcp_chr.val_type = VALUE_TYPE_STRUCT;
    gap_ppcp_chr.val_length = 8;
    const uint16_t min_conn_interval = 0x0006;  // 7.5 ms
    const uint16_t max_conn_interval = 0x000C;  // 15 ms
    const uint16_t slave_latency = 0x0000;
    const uint16_t supervision_timeout = 0x00C8; // 2 s
    gap_ppcp_chr.value[0] = min_conn_interval & 0xFF;
    gap_ppcp_chr.value[1] = min_conn_interval >> 8;
    gap_ppcp_chr.value[2] = max_conn_interval & 0xFF;
    gap_ppcp_chr.value[3] = max_conn_interval >> 8;
    gap_ppcp_chr.value[4] = slave_latency & 0xFF;
    gap_ppcp_chr.value[5] = slave_latency >> 8;
    gap_ppcp_chr.value[6] = supervision_timeout & 0xFF;
    gap_ppcp_chr.value[7] = supervision_timeout >> 8;
    ble_add_characteristic(&gap_ppcp_chr);
    gap_service.char_idx[gap_service.char_count++] = gap_ppcp_chr.mem_idx;
}

static void setup_hid_service(void)
{
    hid_service.type = UUID_PRIMARY_SERVICE;
    hid_service.handle = HANDLE_HID_SERVICE;
    hid_service.group_end = HANDLE_HID_REPORT_REF;
    hid_service.uuid_16 = 0x1812;
    hid_service.char_count = 0;
    ble_add_service(&hid_service);

    // HID Information - CRITICAL: Must require encryption for Mac compatibility
    hid_info_chr.handle = HANDLE_HID_INFO_DECL;
    hid_info_chr.value_handle = HANDLE_HID_INFO_VALUE;
    hid_info_chr.uuid_16 = 0x2A4A;
    hid_info_chr.properties = CHARACTERISTIC_READ;
    hid_info_chr.security_mode = ATT_SECURITY_ENCRYPTED;  // REQUIRED for HID
    hid_info_chr.val_type = VALUE_TYPE_STRUCT;
    hid_info_chr.val_length = 4;
    hid_info_chr.value[0] = 0x11; // bcdHID 0x0111
    hid_info_chr.value[1] = 0x01;
    hid_info_chr.value[2] = 0x00; // Country code
    hid_info_chr.value[3] = 0x02; // Flags: normally connectable
    ble_add_characteristic(&hid_info_chr);
    hid_service.char_idx[hid_service.char_count++] = hid_info_chr.mem_idx;

    // HID Report Map - CRITICAL: Must require encryption for Mac compatibility
    hid_report_map_chr.handle = HANDLE_HID_REPORT_MAP_DECL;
    hid_report_map_chr.value_handle = HANDLE_HID_REPORT_MAP_VALUE;
    hid_report_map_chr.uuid_16 = 0x2A4B;
    hid_report_map_chr.properties = CHARACTERISTIC_READ;
    hid_report_map_chr.security_mode = ATT_SECURITY_ENCRYPTED;  // REQUIRED for HID
    hid_report_map_chr.val_type = VALUE_TYPE_STRUCT;
    hid_report_map_chr.val_length = sizeof(hid_report_descriptor);
    memcpy((void *)hid_report_map_chr.value, hid_report_descriptor,
           hid_report_map_chr.val_length);
    ble_add_characteristic(&hid_report_map_chr);
    hid_service.char_idx[hid_service.char_count++] = hid_report_map_chr.mem_idx;

    // HID Control Point - FIXED: Write Without Response only (not readable)
    hid_control_point_chr.handle = HANDLE_HID_CONTROL_DECL;
    hid_control_point_chr.value_handle = HANDLE_HID_CONTROL_VALUE;
    hid_control_point_chr.uuid_16 = 0x2A4C;
    hid_control_point_chr.properties = CHARACTERISTIC_WRITE_NO_RESP;  // FIXED: No READ
    hid_control_point_chr.security_mode = ATT_SECURITY_ENCRYPTED;  // REQUIRED for HID
    hid_control_point_chr.val_type = VALUE_TYPE_UINT8;
    hid_control_point_chr.val_length = 1;
    hid_control_point_chr.value[0] = 0x00;
    ble_add_characteristic(&hid_control_point_chr);
    hid_service.char_idx[hid_service.char_count++] = hid_control_point_chr.mem_idx;

    // HID Protocol Mode
    hid_protocol_mode_chr.handle = HANDLE_HID_PROTOCOL_DECL;
    hid_protocol_mode_chr.value_handle = HANDLE_HID_PROTOCOL_VALUE;
    hid_protocol_mode_chr.uuid_16 = 0x2A4E;
    hid_protocol_mode_chr.properties = CHARACTERISTIC_READ | CHARACTERISTIC_WRITE_NO_RESP;
    hid_protocol_mode_chr.security_mode = ATT_SECURITY_ENCRYPTED;  // REQUIRED for HID
    hid_protocol_mode_chr.val_type = VALUE_TYPE_UINT8;
    hid_protocol_mode_chr.val_length = 1;
    hid_protocol_mode_chr.value[0] = 0x01; // Report protocol by default
    ble_add_characteristic(&hid_protocol_mode_chr);
    hid_service.char_idx[hid_service.char_count++] = hid_protocol_mode_chr.mem_idx;

    // HID Mouse Report - CRITICAL: Must require encryption for Mac compatibility
    hid_mouse_report_chr.handle = HANDLE_HID_REPORT_DECL;
    hid_mouse_report_chr.value_handle = HANDLE_HID_REPORT_VALUE;
    hid_mouse_report_chr.uuid_16 = 0x2A4D;
    hid_mouse_report_chr.properties = CHARACTERISTIC_READ | CHARACTERISTIC_NOTIFY;
    hid_mouse_report_chr.security_mode = ATT_SECURITY_ENCRYPTED;  // REQUIRED for HID
    hid_mouse_report_chr.val_type = VALUE_TYPE_STRUCT;
    hid_mouse_report_chr.val_length = 4;
    hid_mouse_report_chr.descriptor_count = 2;
    hid_mouse_report_chr.descriptor_uuids[0] = 0x2902; // CCC
    hid_mouse_report_chr.descriptor_handles[0] = HANDLE_HID_REPORT_CCC;
    hid_mouse_report_chr.descriptor_values[0] = 0;
    hid_mouse_report_chr.descriptor_uuids[1] = 0x2908; // Report Reference
    hid_mouse_report_chr.descriptor_handles[1] = HANDLE_HID_REPORT_REF;
    hid_mouse_report_chr.descriptor_values[1] = 0x0101; // Report ID 1, Input report
    memset((void *)hid_mouse_report_chr.value, 0, hid_mouse_report_chr.val_length);
    ble_add_characteristic(&hid_mouse_report_chr);
    hid_service.char_idx[hid_service.char_count++] = hid_mouse_report_chr.mem_idx;
}

static void build_adv_payload(void)
{
    int pos = 0;
    for (int i = 0; i < 6; i++) {
        adv_payload[pos++] = ble_mac[i];
    }

    sBLE_flags flags;
    flags.value = 0;
    flags.f.general_discovery = 1;
    flags.f.BREDR_not_supported = 1;
    uint8_t flag_val = flags.value;
    pos = ble_add_field_to_pdu(adv_payload, pos, &flag_val, 1, PDU_FLAGS);

    const uint8_t hid_uuid[2] = { 0x12, 0x18 };
    pos = ble_add_field_to_pdu(adv_payload, pos, (uint8_t *)hid_uuid,
                               sizeof(hid_uuid), PDU_PARTIAL_UUID16);

    const uint8_t device_name[] = "UpDown Mouse";
    pos = ble_add_field_to_pdu(adv_payload, pos, (uint8_t *)device_name,
                               sizeof(device_name) - 1, PDU_SHORT_NAME);

    adv_payload_len = pos;
}

static void process_advertising(uint32_t now_ms)
{
    static uint32_t last_adv_ms = 0;
    static uint8_t adv_channel = 37;

    if (ble_get_conn_state()) {
        return;
    }

    if (now_ms - last_adv_ms < 100) {
        return;
    }
    last_adv_ms = now_ms;

    int len = ble_prepare_adv_pdu(adv_pdu, adv_payload_len, adv_payload,
                                  BLE_ADV_IND_TYPE, 0, 1);
    ble_send_advertisement_packet(len, adv_pdu, adv_channel);

    adv_channel++;
    if (adv_channel > 39) {
        adv_channel = 37;
    }
}

static void process_mouse_reports(uint32_t now_ms)
{
    static uint32_t last_report_ms = 0;
    static int8_t direction = 1;

    if (!ble_get_conn_state()) {
        last_report_ms = now_ms;
        return;
    }

    if ((hid_mouse_report_chr.descriptor_values[0] & 0x0001) == 0) {
        return;
    }

    if (now_ms - last_report_ms < MOUSE_REPORT_INTERVAL_MS) {
        return;
    }
    last_report_ms = now_ms;

    int8_t step = (direction > 0) ? MOUSE_MOVE_STEP : -MOUSE_MOVE_STEP;
    direction = -direction;

    hid_mouse_report_chr.value[0] = 0x00; // buttons
    hid_mouse_report_chr.value[1] = 0x00; // X movement
    hid_mouse_report_chr.value[2] = (uint8_t)step; // Y movement
    hid_mouse_report_chr.value[3] = 0x00; // wheel
    hid_mouse_report_chr.changed = 1;
}

static void process_hid_writes(void)
{
    if (hid_control_point_chr.had_write) {
        hid_control_point_chr.had_write = 0;
        uprintf("HID control point: %u\n", hid_control_point_chr.value[0]);
    }

    if (hid_protocol_mode_chr.had_write) {
        hid_protocol_mode_chr.had_write = 0;
        uprintf("Protocol mode set to: %u\n", hid_protocol_mode_chr.value[0]);
    }
}

static void log_notification_state(void)
{
    static uint16_t last_ccc_value = 0;
    uint16_t current = hid_mouse_report_chr.descriptor_values[0];
    if (current != last_ccc_value) {
        last_ccc_value = current;
        if (current & 0x0001) {
            uprintf("Mouse notifications enabled\n");
        } else {
            uprintf("Mouse notifications disabled\n");
        }
    }
}

static void log_periodic_status(uint32_t now_ms)
{
    static uint32_t last_status_ms = 0;
    if (now_ms - last_status_ms < 5000) {
        return;
    }
    last_status_ms = now_ms;

    uprintf("Status: %s, notifications %s\n",
            ble_get_conn_state() ? "connected" : "advertising",
            (hid_mouse_report_chr.descriptor_values[0] & 0x0001) ? "on" : "off");
}

int main(void)
{
    NRF_GPIO->DIRSET = 1U << PIN_SYSON;
    NRF_GPIO->OUTSET = 1U << PIN_SYSON;
    NRF_POWER->DCDCEN = 1;

    NRF_WDT->CRV = 2 * 32768; // 2 second timeout
    NRF_WDT->TASKS_START = 1;

    fast_clock_start();
    time_start();

    leds_init(LED_PIN_R, LED_PIN_G, LED_PIN_B, LED_PIN_W);
    for (int i = 0; i < 3; i++) {
        leds_pulse((i == 0) ? 255 : 0,
                   (i == 1) ? 255 : 0,
                   (i == 2) ? 255 : 0,
                   0,
                   200);
        NRF_WDT->RR[0] = WATCHDOG_RELOAD_VALUE;
        delay_ms(200);
    }

    uart_init(UART_TX_PIN, UART_RX_PIN, 115200);
    uprintf("Starting BLE HID mouse example\n");

    ble_update_our_mtu(64);
    ble_peripheral_generate_mac(ble_mac);
    ble_set_our_mac(ble_mac);

    setup_gap_service();
    setup_hid_service();
    build_adv_payload();

    ble_init_radio();
    ble_set_connection_mode(1);

    uprintf("Advertising as UpDown Mouse\n");

    uint8_t prev_conn_state = 0;

    while (1) {
        NRF_WDT->RR[0] = WATCHDOG_RELOAD_VALUE;
        uint32_t now_ms = millis();

        process_advertising(now_ms);
        process_hid_writes();
        log_notification_state();
        process_mouse_reports(now_ms);
        log_periodic_status(now_ms);

        uint8_t conn_state = ble_get_conn_state();
        if (conn_state != prev_conn_state) {
            if (conn_state) {
                // FIXED: Request bonding with MITM protection (0x05) for HID compatibility
                ble_peripheral_request_security(SMP_AUTHREQ_BONDING | SMP_AUTHREQ_MITM);
            }
            uprintf(conn_state ? "BLE connected\n" : "BLE disconnected\n");
            prev_conn_state = conn_state;
        }

        delay_ms(10);
    }
}