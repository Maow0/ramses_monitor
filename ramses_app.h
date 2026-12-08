/**
 * @file ramses_app.h
 * @brief Application state, views, device table, and configuration constants
 *        for the Flipper Zero RAMSES-II Monitor, Simulator & evofw3 USB Gateway (.fap).
 */

#pragma once

#include "cc1101_ramses.h"
#include "ramses_protocol.h"
#include "ramses_usb_bridge.h"

#include <furi.h>
#include <gui/gui.h>
#include <gui/modules/submenu.h>
#include <gui/modules/text_input.h>
#include <gui/modules/variable_item_list.h>
#include <gui/modules/widget.h>
#include <gui/view_dispatcher.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>
#include <storage/storage.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Persistent storage paths */
#define RAMSES_DATA_ROOT_DIR "/ext/apps_data"
#define RAMSES_DATA_DIR      "/ext/apps_data/ramses_monitor"
#define RAMSES_CONFIG_PATH   "/ext/apps_data/ramses_monitor/config.txt"
#define RAMSES_LOG_PATH      "/ext/apps_data/ramses_monitor/telemetry.log"

/* Monitor history & discovered device table limits */
#define RAMSES_HISTORY_CAP 16U
#define RAMSES_DEVICES_CAP 16U

/* Temperature slider bounds: 5.0 C to 35.0 C in 0.5 C increments (61 steps) */
#define RAMSES_TEMP_MIN_CENTIC      500
#define RAMSES_TEMP_STEP_CENTIC     50
#define RAMSES_TEMP_STEPS           61U
#define RAMSES_AMBIENT_DEFAULT_IDX  29U /* 19.5 C */
#define RAMSES_SETPOINT_DEFAULT_IDX 33U /* 21.5 C */

/* Frequency offset trim: -50 kHz to +50 kHz in 5 kHz steps (21 steps) */
#define RAMSES_FREQ_OFF_MIN_KHZ     (-50)
#define RAMSES_FREQ_OFF_STEP_KHZ    5
#define RAMSES_FREQ_OFF_STEPS       21U
#define RAMSES_FREQ_OFF_DEFAULT_IDX 10U /* 0 kHz */

/* TextInput buffer size for "XX:XXXXXX\0" */
#define RAMSES_ID_INPUT_BUF_SIZE 16U

/** ViewDispatcher view IDs */
typedef enum {
    RamsesViewMenu = 0,
    RamsesViewMonitor,
    RamsesViewInspector,
    RamsesViewDevices,
    RamsesViewDeviceDetail,
    RamsesViewSimulator,
    RamsesViewUsbGateway,
    RamsesViewSettings,
    RamsesViewTextInput,
} RamsesViewId;

/** Custom events dispatched to the GUI thread */
typedef enum {
    RamsesCustomEventRxPacket = 1,
    RamsesCustomEventUsbTx = 2,
} RamsesCustomEvent;

/** Target field being edited by TextInput */
typedef enum {
    RamsesEditNone = 0,
    RamsesEditLocalId,
    RamsesEditDestId,
} RamsesEditTarget;

/** Telemetry Monitor opcode filter modes */
typedef enum {
    RamsesFilterAll = 0,
    RamsesFilterAmbient,
    RamsesFilterSetpoint,
    RamsesFilterDemand,
    RamsesFilterPairing,
    RamsesFilterHvac,
    RamsesFilterBattery,
    RamsesFilterCount,
} RamsesFilterMode;

/** LED / vibration feedback modes */
typedef enum {
    RamsesAlertOff = 0,
    RamsesAlertLed,
    RamsesAlertLedVibro,
    RamsesAlertCount,
} RamsesAlertMode;

/** Periodic beacon interval modes */
typedef enum {
    RamsesBeaconOff = 0,
    RamsesBeacon15s,
    RamsesBeacon30s,
    RamsesBeacon60s,
    RamsesBeaconCount,
} RamsesBeaconMode;

/** Single decoded telemetry entry stored in the monitor ring buffer */
typedef struct {
    RamsesPacket pkt;
    RamsesTelemetry tel;
    uint32_t seq;
    uint32_t rx_tick;
} RamsesHistoryEntry;

/** Auto-discovered RAMSES-II device summary */
typedef struct {
    RamsesNodeId id;
    uint32_t packet_count;
    uint32_t last_seen_tick;
    int16_t last_rssi_dbm;
    uint16_t last_opcode;
    bool has_ambient;
    int16_t ambient_centic;
    bool has_setpoint;
    int16_t setpoint_centic;
    bool has_demand;
    uint8_t demand_pct;
    bool has_battery;
    uint8_t battery_pct;
    bool battery_low;
    char last_summary[RAMSES_SUMMARY_STR_LEN];
} RamsesDeviceEntry;

/** Persisted user configuration */
typedef struct {
    RamsesNodeId local_id;
    RamsesNodeId dest_id;
    uint8_t ambient_idx;
    uint8_t setpoint_idx;
    bool demand_high;
    uint8_t beacon_mode;
    bool log_enabled;
    bool prefer_external;
    uint8_t freq_offset_idx;
    uint8_t alert_mode;
    bool usb_bridge_enabled;
} RamsesConfig;

/** Main application context */
typedef struct {
    Gui* gui;
    Storage* storage;
    NotificationApp* notifications;
    ViewDispatcher* view_dispatcher;

    Submenu* submenu;
    Widget* monitor_widget;
    Widget* inspector_widget;
    Submenu* devices_submenu;
    Widget* device_detail_widget;
    VariableItemList* sim_list;
    Widget* usb_widget;
    VariableItemList* settings_list;
    TextInput* text_input;

    /* Simulator VariableItem handles */
    VariableItem* sim_item_local_id;
    VariableItem* sim_item_dest_id;
    VariableItem* sim_item_ambient;
    VariableItem* sim_item_setpoint;
    VariableItem* sim_item_demand;
    VariableItem* sim_item_pairing;
    VariableItem* sim_item_beacon;
    VariableItem* sim_item_status;

    /* Settings VariableItem handles */
    VariableItem* set_item_radio;
    VariableItem* set_item_freq_off;
    VariableItem* set_item_alerts;
    VariableItem* set_item_log;
    VariableItem* set_item_usb;
    VariableItem* set_item_freq;
    VariableItem* set_item_lock;
    VariableItem* set_item_rssi;
    VariableItem* set_item_stats;

    /* Radio controller, USB bridge & RX packet queue */
    Cc1101Ramses* radio;
    RamsesUsbBridge* usb_bridge;
    FuriMessageQueue* rx_queue;

    /* Monitor ring buffer & inspector state */
    RamsesHistoryEntry history[RAMSES_HISTORY_CAP];
    uint8_t history_head;
    uint8_t history_count;
    uint8_t inspector_offset; /* 0 = newest, history_count-1 = oldest */
    uint32_t rx_seq_counter;
    RamsesFilterMode filter_mode;

    /* Discovered device table */
    RamsesDeviceEntry devices[RAMSES_DEVICES_CAP];
    uint8_t device_count;
    uint8_t selected_device_idx;

    /* Reusable display buffers */
    FuriString* text_buf;
    char header_buf[40];

    /* Persistent settings & runtime UI state */
    RamsesConfig config;
    RamsesViewId current_view;
    RamsesEditTarget edit_target;
    char text_input_buf[RAMSES_ID_INPUT_BUF_SIZE];
    char last_tx_status[24];
    bool radio_ext_notice;
    uint32_t last_beacon_tick;
    bool beacon_phase_setpoint;
} RamsesApp;

/** Flipper Zero external application entry point */
int32_t ramses_monitor_app(void* p);

#ifdef __cplusplus
}
#endif
