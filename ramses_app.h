/**
 * @file ramses_app.h
 * @brief Application state, view definitions, and configuration constants
 *        for the Flipper Zero RAMSES-II Monitor & Simulator (.fap).
 */

#pragma once

#include "cc1101_ramses.h"
#include "ramses_protocol.h"

#include <furi.h>
#include <gui/gui.h>
#include <gui/modules/submenu.h>
#include <gui/modules/text_input.h>
#include <gui/modules/variable_item_list.h>
#include <gui/modules/widget.h>
#include <gui/view_dispatcher.h>
#include <storage/storage.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Persistent storage paths */
#define RAMSES_DATA_ROOT_DIR "/ext/apps_data"
#define RAMSES_DATA_DIR      "/ext/apps_data/ramses_monitor"
#define RAMSES_CONFIG_PATH   "/ext/apps_data/ramses_monitor/config.txt"
#define RAMSES_LOG_PATH      "/ext/apps_data/ramses_monitor/telemetry.log"

/* Monitor history ring buffer capacity */
#define RAMSES_HISTORY_CAP 12U

/* Setpoint slider bounds: 5.0 C to 35.0 C in 0.5 C increments (61 steps) */
#define RAMSES_SETPOINT_MIN_CENTIC  500
#define RAMSES_SETPOINT_STEP_CENTIC 50
#define RAMSES_SETPOINT_STEPS       61U
#define RAMSES_SETPOINT_DEFAULT_IDX 33U /* 21.5 C */

/* TextInput buffer size for "XX:XXXXXX\0" */
#define RAMSES_ID_INPUT_BUF_SIZE 16U

/** ViewDispatcher view IDs */
typedef enum {
    RamsesViewMenu = 0,
    RamsesViewMonitor,
    RamsesViewSimulator,
    RamsesViewSettings,
    RamsesViewTextInput,
} RamsesViewId;

/** Custom events dispatched to the GUI thread */
typedef enum {
    RamsesCustomEventRxPacket = 1,
} RamsesCustomEvent;

/** Target field being edited by TextInput */
typedef enum {
    RamsesEditNone = 0,
    RamsesEditLocalId,
    RamsesEditDestId,
} RamsesEditTarget;

/** Single decoded telemetry entry stored in the monitor ring buffer */
typedef struct {
    RamsesPacket pkt;
    RamsesTelemetry tel;
    uint32_t seq;
} RamsesHistoryEntry;

/** Persisted user configuration */
typedef struct {
    RamsesNodeId local_id;
    RamsesNodeId dest_id;
    uint8_t setpoint_idx;
    bool demand_high;
    bool log_enabled;
    bool prefer_external;
} RamsesConfig;

/** Main application context */
typedef struct {
    Gui* gui;
    Storage* storage;
    ViewDispatcher* view_dispatcher;

    Submenu* submenu;
    Widget* monitor_widget;
    VariableItemList* sim_list;
    VariableItemList* settings_list;
    TextInput* text_input;

    /* VariableItem handles for dynamic updates */
    VariableItem* sim_item_local_id;
    VariableItem* sim_item_dest_id;
    VariableItem* sim_item_setpoint;
    VariableItem* sim_item_demand;
    VariableItem* sim_item_pairing;
    VariableItem* sim_item_status;

    VariableItem* set_item_radio;
    VariableItem* set_item_log;
    VariableItem* set_item_freq;
    VariableItem* set_item_lock;
    VariableItem* set_item_rssi;
    VariableItem* set_item_stats;

    /* Radio controller & RX packet queue (worker -> GUI thread) */
    Cc1101Ramses* radio;
    FuriMessageQueue* rx_queue;

    /* Monitor ring buffer & text buffer */
    RamsesHistoryEntry history[RAMSES_HISTORY_CAP];
    uint8_t history_head;
    uint8_t history_count;
    uint32_t rx_seq_counter;
    FuriString* monitor_text;
    char monitor_header[36];

    /* Persistent settings & UI state */
    RamsesConfig config;
    RamsesViewId current_view;
    RamsesEditTarget edit_target;
    char text_input_buf[RAMSES_ID_INPUT_BUF_SIZE];
    char last_tx_status[24];
    bool radio_ext_notice;
} RamsesApp;

/** Flipper Zero external application entry point */
int32_t ramses_monitor_app(void* p);

#ifdef __cplusplus
}
#endif
