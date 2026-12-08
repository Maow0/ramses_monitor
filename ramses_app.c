/**
 * @file ramses_app.c
 * @brief Main application lifecycle, Flipper Zero GUI ViewDispatcher views,
 *        configuration storage, and telemetry logging for RAMSES-II Monitor.
 */

#include "ramses_app.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "RamsesApp"

/* Main menu indices */
enum {
    MenuIndexMonitor = 0,
    MenuIndexSimulator,
    MenuIndexSettings,
};

/* Simulator VariableItemList indices */
enum {
    SimIndexLocalId = 0,
    SimIndexDestId,
    SimIndexSetpoint,
    SimIndexDemand,
    SimIndexPairing,
    SimIndexStatus,
};

/* ---- Forward declarations ---- */
static void ramses_app_refresh_monitor_widget(RamsesApp* app);
static void ramses_app_refresh_simulator_items(RamsesApp* app);
static void ramses_app_refresh_settings_items(RamsesApp* app);

/* ---- Storage: config load/save & telemetry log ---- */

static void ramses_config_set_defaults(RamsesConfig* cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->local_id.type = 34U;
    cfg->local_id.id = 1UL;
    cfg->local_id.valid = true;

    cfg->dest_id.type = 1U;
    cfg->dest_id.id = 1UL;
    cfg->dest_id.valid = true;

    cfg->setpoint_idx = RAMSES_SETPOINT_DEFAULT_IDX;
    cfg->demand_high = true;
    cfg->log_enabled = false;
    cfg->prefer_external = false;
}

static void ramses_ensure_data_dir(Storage* storage) {
    if(!storage) {
        return;
    }
    storage_simply_mkdir(storage, RAMSES_DATA_ROOT_DIR);
    storage_simply_mkdir(storage, RAMSES_DATA_DIR);
}

static void ramses_config_save(RamsesApp* app) {
    if(!app || !app->storage) {
        return;
    }
    ramses_ensure_data_dir(app->storage);

    char local_str[RAMSES_NODE_ID_STR_LEN];
    char dest_str[RAMSES_NODE_ID_STR_LEN];
    ramses_node_id_format(&app->config.local_id, local_str, sizeof(local_str));
    ramses_node_id_format(&app->config.dest_id, dest_str, sizeof(dest_str));

    char buf[160];
    int len = snprintf(
        buf,
        sizeof(buf),
        "local_id=%s\n"
        "dest_id=%s\n"
        "setpoint_idx=%u\n"
        "demand_high=%u\n"
        "log_enabled=%u\n"
        "prefer_ext=%u\n",
        local_str,
        dest_str,
        (unsigned)app->config.setpoint_idx,
        app->config.demand_high ? 1U : 0U,
        app->config.log_enabled ? 1U : 0U,
        app->config.prefer_external ? 1U : 0U);
    if(len <= 0) {
        return;
    }

    File* file = storage_file_alloc(app->storage);
    if(storage_file_open(file, RAMSES_CONFIG_PATH, FSAM_WRITE, FSOM_CREATE_ALWAYS)) {
        storage_file_write(file, buf, (size_t)len);
    }
    storage_file_close(file);
    storage_file_free(file);
}

static void ramses_config_parse_line(RamsesConfig* cfg, const char* line) {
    if(strncmp(line, "local_id=", 9U) == 0) {
        RamsesNodeId parsed;
        if(ramses_node_id_parse(line + 9U, &parsed)) {
            cfg->local_id = parsed;
        }
    } else if(strncmp(line, "dest_id=", 8U) == 0) {
        const char* val = line + 8U;
        if(strcmp(val, "--:------") == 0) {
            cfg->dest_id.type = 0U;
            cfg->dest_id.id = 0UL;
            cfg->dest_id.valid = false;
        } else {
            RamsesNodeId parsed;
            if(ramses_node_id_parse(val, &parsed)) {
                cfg->dest_id = parsed;
            }
        }
    } else if(strncmp(line, "setpoint_idx=", 13U) == 0) {
        unsigned long v = strtoul(line + 13U, NULL, 10);
        if(v < RAMSES_SETPOINT_STEPS) {
            cfg->setpoint_idx = (uint8_t)v;
        }
    } else if(strncmp(line, "demand_high=", 12U) == 0) {
        cfg->demand_high = (strtoul(line + 12U, NULL, 10) != 0UL);
    } else if(strncmp(line, "log_enabled=", 12U) == 0) {
        cfg->log_enabled = (strtoul(line + 12U, NULL, 10) != 0UL);
    } else if(strncmp(line, "prefer_ext=", 11U) == 0) {
        cfg->prefer_external = (strtoul(line + 11U, NULL, 10) != 0UL);
    }
}

static void ramses_config_load(RamsesApp* app) {
    ramses_config_set_defaults(&app->config);
    if(!app || !app->storage) {
        return;
    }

    File* file = storage_file_alloc(app->storage);
    if(storage_file_open(file, RAMSES_CONFIG_PATH, FSAM_READ, FSOM_OPEN_EXISTING)) {
        char buf[256];
        size_t n = storage_file_read(file, buf, sizeof(buf) - 1U);
        buf[n] = '\0';

        char* cur = buf;
        while(*cur != '\0') {
            char* nl = strchr(cur, '\n');
            if(nl) {
                *nl = '\0';
            }
            size_t line_len = strlen(cur);
            if(line_len > 0U && cur[line_len - 1U] == '\r') {
                cur[line_len - 1U] = '\0';
            }
            ramses_config_parse_line(&app->config, cur);
            if(!nl) {
                break;
            }
            cur = nl + 1;
        }
    }
    storage_file_close(file);
    storage_file_free(file);
}

static void ramses_log_packet(RamsesApp* app, const RamsesPacket* pkt, const RamsesTelemetry* tel) {
    if(!app || !app->storage || !app->config.log_enabled || !pkt || !tel) {
        return;
    }
    ramses_ensure_data_dir(app->storage);

    char raw_line[RAMSES_LOG_LINE_LEN];
    ramses_format_log_line(pkt, raw_line, sizeof(raw_line));

    char full_line[256];
    int n = snprintf(full_line, sizeof(full_line), "%s # %s\n", raw_line, tel->value_str);
    if(n <= 0) {
        return;
    }

    File* file = storage_file_alloc(app->storage);
    if(storage_file_open(file, RAMSES_LOG_PATH, FSAM_WRITE, FSOM_OPEN_APPEND)) {
        storage_file_write(file, full_line, (size_t)n);
    }
    storage_file_close(file);
    storage_file_free(file);
}

/* ---- Radio RX Callback (called on radio worker thread!) ---- */

static void ramses_radio_rx_callback(const RamsesPacket* pkt, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || !pkt || !app->rx_queue || !app->view_dispatcher) {
        return;
    }
    if(furi_message_queue_put(app->rx_queue, pkt, 0U) == FuriStatusOk) {
        view_dispatcher_send_custom_event(app->view_dispatcher, RamsesCustomEventRxPacket);
    }
}

/* ---- View Switching Helper ---- */

static void ramses_switch_view(RamsesApp* app, RamsesViewId view_id) {
    app->current_view = view_id;
    if(view_id == RamsesViewMonitor) {
        ramses_app_refresh_monitor_widget(app);
    } else if(view_id == RamsesViewSimulator) {
        ramses_app_refresh_simulator_items(app);
    } else if(view_id == RamsesViewSettings) {
        ramses_app_refresh_settings_items(app);
    }
    view_dispatcher_switch_to_view(app->view_dispatcher, (uint32_t)view_id);
}

/* ---- View 1: Telemetry Monitor Widget ---- */

static void ramses_monitor_button_cb(GuiButtonType result, InputType type, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || type != InputTypeShort) {
        return;
    }

    if(result == GuiButtonTypeLeft) {
        app->history_head = 0U;
        app->history_count = 0U;
        ramses_app_refresh_monitor_widget(app);
    } else if(result == GuiButtonTypeRight) {
        app->config.log_enabled = !app->config.log_enabled;
        ramses_config_save(app);
        ramses_app_refresh_monitor_widget(app);
    }
}

static void ramses_app_refresh_monitor_widget(RamsesApp* app) {
    Cc1101RamsesStatus st;
    cc1101_ramses_get_status(app->radio, &st);

    snprintf(
        app->monitor_header,
        sizeof(app->monitor_header),
        "RX:%lu %ddBm %s",
        (unsigned long)st.rx_packets,
        (int)st.rssi_dbm,
        app->config.log_enabled ? "[LOG]" : "");

    furi_string_reset(app->monitor_text);

    if(app->history_count == 0U) {
        furi_string_printf(
            app->monitor_text,
            "Listening 868.300 MHz\n"
            "38.4k 2-GFSK (%s)\n"
            "Waiting for RAMSES-II\n"
            "telemetry frames...",
            st.active_radio == Cc1101RadioInternal ? "INT" : "EXT");
    } else {
        /* Display newest packet first */
        for(uint8_t i = 0U; i < app->history_count; i++) {
            uint8_t idx = (uint8_t)((app->history_head + RAMSES_HISTORY_CAP - 1U - i) %
                                    RAMSES_HISTORY_CAP);
            const RamsesHistoryEntry* e = &app->history[idx];
            RamsesNodeId src = ramses_packet_get_src(&e->pkt);
            char src_str[RAMSES_NODE_ID_STR_LEN];
            ramses_node_id_format(&src, src_str, sizeof(src_str));

            furi_string_cat_printf(
                app->monitor_text,
                "\x1b#%s %s %04X\n"
                "%s (%ddBm)\n",
                src_str,
                ramses_frame_type_str(e->pkt.type),
                (unsigned)e->pkt.opcode,
                e->tel.value_str,
                (int)e->pkt.rssi_dbm);
        }
    }

    widget_reset(app->monitor_widget);
    widget_add_string_element(
        app->monitor_widget, 0U, 0U, AlignLeft, AlignTop, FontPrimary, app->monitor_header);
    widget_add_text_scroll_element(
        app->monitor_widget, 0U, 11U, 128U, 40U, furi_string_get_cstr(app->monitor_text));
    widget_add_button_element(
        app->monitor_widget, GuiButtonTypeLeft, "Clear", ramses_monitor_button_cb, app);
    widget_add_button_element(
        app->monitor_widget,
        GuiButtonTypeRight,
        app->config.log_enabled ? "Log:ON" : "Log:OFF",
        ramses_monitor_button_cb,
        app);
}

/* ---- View 2: Node Simulator (VariableItemList + TextInput) ---- */

static int16_t ramses_setpoint_from_idx(uint8_t idx) {
    return (int16_t)(RAMSES_SETPOINT_MIN_CENTIC + (int16_t)idx * RAMSES_SETPOINT_STEP_CENTIC);
}

static void ramses_app_refresh_simulator_items(RamsesApp* app) {
    char buf[24];

    ramses_node_id_format(&app->config.local_id, buf, sizeof(buf));
    variable_item_set_current_value_text(app->sim_item_local_id, buf);

    if(app->config.dest_id.valid) {
        ramses_node_id_format(&app->config.dest_id, buf, sizeof(buf));
    } else {
        snprintf(buf, sizeof(buf), "BCAST");
    }
    variable_item_set_current_value_text(app->sim_item_dest_id, buf);

    int16_t sp = ramses_setpoint_from_idx(app->config.setpoint_idx);
    snprintf(buf, sizeof(buf), "%d.%01dC", (int)(sp / 100), (int)((sp % 100) / 10));
    variable_item_set_current_value_index(app->sim_item_setpoint, app->config.setpoint_idx);
    variable_item_set_current_value_text(app->sim_item_setpoint, buf);

    variable_item_set_current_value_index(app->sim_item_demand, app->config.demand_high ? 1U : 0U);
    variable_item_set_current_value_text(
        app->sim_item_demand, app->config.demand_high ? "100%" : "0%");

    variable_item_set_current_value_text(app->sim_item_pairing, "Press OK");
    variable_item_set_current_value_text(app->sim_item_status, app->last_tx_status);
}

static void ramses_sim_setpoint_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.setpoint_idx = variable_item_get_current_value_index(item);
    ramses_config_save(app);
    ramses_app_refresh_simulator_items(app);
}

static void ramses_sim_demand_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.demand_high = (variable_item_get_current_value_index(item) != 0U);
    ramses_config_save(app);
    ramses_app_refresh_simulator_items(app);
}

static bool ramses_id_validator_cb(const char* text, FuriString* error, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(app->edit_target == RamsesEditDestId && strcmp(text, "--:------") == 0) {
        return true;
    }
    RamsesNodeId parsed;
    if(ramses_node_id_parse(text, &parsed)) {
        return true;
    }
    furi_string_set_str(error, "Use XX:XXXXXX\nXX=00..63\nID<=262143");
    return false;
}

static void ramses_text_input_done_cb(void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(app->edit_target == RamsesEditLocalId) {
        RamsesNodeId parsed;
        if(ramses_node_id_parse(app->text_input_buf, &parsed)) {
            app->config.local_id = parsed;
            ramses_config_save(app);
        }
    } else if(app->edit_target == RamsesEditDestId) {
        if(strcmp(app->text_input_buf, "--:------") == 0) {
            app->config.dest_id.type = 0U;
            app->config.dest_id.id = 0UL;
            app->config.dest_id.valid = false;
            ramses_config_save(app);
        } else {
            RamsesNodeId parsed;
            if(ramses_node_id_parse(app->text_input_buf, &parsed)) {
                app->config.dest_id = parsed;
                ramses_config_save(app);
            }
        }
    }
    app->edit_target = RamsesEditNone;
    ramses_switch_view(app, RamsesViewSimulator);
}

static void ramses_open_id_editor(RamsesApp* app, RamsesEditTarget target) {
    app->edit_target = target;
    text_input_reset(app->text_input);

    if(target == RamsesEditLocalId) {
        ramses_node_id_format(&app->config.local_id, app->text_input_buf, sizeof(app->text_input_buf));
        text_input_set_header_text(app->text_input, "Local ID (XX:XXXXXX)");
    } else {
        ramses_node_id_format(&app->config.dest_id, app->text_input_buf, sizeof(app->text_input_buf));
        text_input_set_header_text(app->text_input, "Dest ID or --:------");
    }

    text_input_set_minimum_length(app->text_input, 9U);
    text_input_set_validator(app->text_input, ramses_id_validator_cb, app);
    text_input_set_result_callback(
        app->text_input,
        ramses_text_input_done_cb,
        app,
        app->text_input_buf,
        RAMSES_NODE_ID_STR_LEN,
        false);
    ramses_switch_view(app, RamsesViewTextInput);
}

static void ramses_report_tx_result(RamsesApp* app, uint16_t opcode, Cc1101TxResult res) {
    Cc1101RamsesStatus st;
    cc1101_ramses_get_status(app->radio, &st);

    switch(res) {
    case Cc1101TxOk:
        snprintf(
            app->last_tx_status,
            sizeof(app->last_tx_status),
            "OK %04X #%lu",
            (unsigned)opcode,
            (unsigned long)st.tx_packets);
        break;
    case Cc1101TxRegionBlocked:
        snprintf(app->last_tx_status, sizeof(app->last_tx_status), "Region Lock");
        break;
    case Cc1101TxNotReady:
        snprintf(app->last_tx_status, sizeof(app->last_tx_status), "No Radio");
        break;
    default:
        snprintf(app->last_tx_status, sizeof(app->last_tx_status), "TX Error");
        break;
    }
    ramses_app_refresh_simulator_items(app);
}

static void ramses_sim_enter_cb(void* context, uint32_t index) {
    RamsesApp* app = (RamsesApp*)context;
    RamsesPacket pkt;

    switch(index) {
    case SimIndexLocalId:
        ramses_open_id_editor(app, RamsesEditLocalId);
        break;

    case SimIndexDestId:
        ramses_open_id_editor(app, RamsesEditDestId);
        break;

    case SimIndexSetpoint: {
        int16_t sp = ramses_setpoint_from_idx(app->config.setpoint_idx);
        ramses_build_setpoint_frame(&pkt, &app->config.local_id, &app->config.dest_id, 0x00U, sp);
        Cc1101TxResult res = cc1101_ramses_transmit(app->radio, &pkt);
        ramses_report_tx_result(app, RAMSES_OPCODE_SETPOINT, res);
        break;
    }

    case SimIndexDemand: {
        uint8_t pct = app->config.demand_high ? 100U : 0U;
        ramses_build_demand_frame(&pkt, &app->config.local_id, &app->config.dest_id, 0x00U, pct);
        Cc1101TxResult res = cc1101_ramses_transmit(app->radio, &pkt);
        ramses_report_tx_result(app, RAMSES_OPCODE_HEAT_DEMAND, res);
        break;
    }

    case SimIndexPairing: {
        ramses_build_pairing_frame(&pkt, &app->config.local_id);
        Cc1101TxResult res = cc1101_ramses_transmit(app->radio, &pkt);
        ramses_report_tx_result(app, RAMSES_OPCODE_PAIRING, res);
        break;
    }

    default:
        break;
    }
}

/* ---- View 3: Radio Settings (VariableItemList) ---- */

static void ramses_app_refresh_settings_items(RamsesApp* app) {
    Cc1101RamsesStatus st;
    cc1101_ramses_get_status(app->radio, &st);

    uint8_t radio_idx = (st.active_radio == Cc1101RadioExternal) ? 1U : 0U;
    variable_item_set_current_value_index(app->set_item_radio, radio_idx);
    if(st.active_radio == Cc1101RadioExternal) {
        variable_item_set_current_value_text(app->set_item_radio, "External");
    } else if(app->radio_ext_notice) {
        variable_item_set_current_value_text(app->set_item_radio, "Int(NoExt)");
    } else {
        variable_item_set_current_value_text(app->set_item_radio, "Internal");
    }

    variable_item_set_current_value_index(app->set_item_log, app->config.log_enabled ? 1U : 0U);
    variable_item_set_current_value_text(
        app->set_item_log, app->config.log_enabled ? "ON" : "OFF");

    variable_item_set_current_value_text(app->set_item_freq, "868.300M");

    char buf[24];
    if(!st.radio_ready) {
        snprintf(buf, sizeof(buf), "OFFLINE");
    } else if(st.freq_locked) {
        snprintf(buf, sizeof(buf), "LOCKED v%02X", (unsigned)st.chip_version);
    } else {
        snprintf(buf, sizeof(buf), "IDLE (%02X)", (unsigned)st.marcstate);
    }
    variable_item_set_current_value_text(app->set_item_lock, buf);

    snprintf(buf, sizeof(buf), "%d dBm", (int)st.rssi_dbm);
    variable_item_set_current_value_text(app->set_item_rssi, buf);

    snprintf(
        buf,
        sizeof(buf),
        "R%lu T%lu E%lu",
        (unsigned long)st.rx_packets,
        (unsigned long)st.tx_packets,
        (unsigned long)st.rx_errors);
    variable_item_set_current_value_text(app->set_item_stats, buf);
}

static void ramses_settings_radio_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    uint8_t idx = variable_item_get_current_value_index(item);
    Cc1101RadioSource target = (idx == 1U) ? Cc1101RadioExternal : Cc1101RadioInternal;

    bool ok = cc1101_ramses_switch_radio(app->radio, target);
    if(target == Cc1101RadioExternal && !ok) {
        app->radio_ext_notice = true;
        app->config.prefer_external = false;
    } else {
        app->radio_ext_notice = false;
        app->config.prefer_external = (target == Cc1101RadioExternal);
    }
    ramses_config_save(app);
    ramses_app_refresh_settings_items(app);
}

static void ramses_settings_log_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.log_enabled = (variable_item_get_current_value_index(item) != 0U);
    ramses_config_save(app);
    ramses_app_refresh_settings_items(app);
}

/* ---- Main Menu & Dispatcher Callbacks ---- */

static void ramses_submenu_cb(void* context, uint32_t index) {
    RamsesApp* app = (RamsesApp*)context;
    switch(index) {
    case MenuIndexMonitor:
        ramses_switch_view(app, RamsesViewMonitor);
        break;
    case MenuIndexSimulator:
        ramses_switch_view(app, RamsesViewSimulator);
        break;
    case MenuIndexSettings:
        ramses_switch_view(app, RamsesViewSettings);
        break;
    default:
        break;
    }
}

static bool ramses_navigation_cb(void* context) {
    RamsesApp* app = (RamsesApp*)context;
    switch(app->current_view) {
    case RamsesViewMenu:
        return false; /* Exit application cleanly */
    case RamsesViewTextInput:
        app->edit_target = RamsesEditNone;
        ramses_switch_view(app, RamsesViewSimulator);
        return true;
    default:
        ramses_switch_view(app, RamsesViewMenu);
        return true;
    }
}

static bool ramses_custom_event_cb(void* context, uint32_t event) {
    RamsesApp* app = (RamsesApp*)context;
    if(event != RamsesCustomEventRxPacket) {
        return false;
    }

    RamsesPacket pkt;
    bool got_any = false;
    while(furi_message_queue_get(app->rx_queue, &pkt, 0U) == FuriStatusOk) {
        RamsesTelemetry tel;
        ramses_decode_telemetry(&pkt, &tel);

        /* Store validated packet into history ring buffer */
        RamsesHistoryEntry* slot = &app->history[app->history_head];
        slot->pkt = pkt;
        slot->tel = tel;
        slot->seq = ++app->rx_seq_counter;

        app->history_head = (uint8_t)((app->history_head + 1U) % RAMSES_HISTORY_CAP);
        if(app->history_count < RAMSES_HISTORY_CAP) {
            app->history_count++;
        }

        /* Append to SD card log if enabled */
        ramses_log_packet(app, &pkt, &tel);
        got_any = true;
    }

    if(got_any) {
        if(app->current_view == RamsesViewMonitor) {
            ramses_app_refresh_monitor_widget(app);
        } else if(app->current_view == RamsesViewSettings) {
            ramses_app_refresh_settings_items(app);
        }
    }
    return true;
}

static void ramses_tick_cb(void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(app->current_view == RamsesViewSettings) {
        ramses_app_refresh_settings_items(app);
    } else if(app->current_view == RamsesViewMonitor) {
        ramses_app_refresh_monitor_widget(app);
    }
}

/* ---- Allocation & Cleanup ---- */

static RamsesApp* ramses_app_alloc(void) {
    RamsesApp* app = (RamsesApp*)malloc(sizeof(RamsesApp));
    furi_check(app != NULL);
    memset(app, 0, sizeof(*app));

    app->gui = (Gui*)furi_record_open(RECORD_GUI);
    app->storage = (Storage*)furi_record_open(RECORD_STORAGE);
    app->monitor_text = furi_string_alloc();
    app->rx_queue = furi_message_queue_alloc(8U, sizeof(RamsesPacket));
    snprintf(app->last_tx_status, sizeof(app->last_tx_status), "Ready");

    ramses_config_load(app);

    /* Allocate ViewDispatcher */
    app->view_dispatcher = view_dispatcher_alloc();
    view_dispatcher_set_event_callback_context(app->view_dispatcher, app);
    view_dispatcher_set_custom_event_callback(app->view_dispatcher, ramses_custom_event_cb);
    view_dispatcher_set_navigation_event_callback(app->view_dispatcher, ramses_navigation_cb);
    view_dispatcher_set_tick_event_callback(app->view_dispatcher, ramses_tick_cb, 500U);
    view_dispatcher_attach_to_gui(app->view_dispatcher, app->gui, ViewDispatcherTypeFullscreen);

    /* View 0: Main Submenu */
    app->submenu = submenu_alloc();
    submenu_set_header(app->submenu, "RAMSES-II 868 MHz");
    submenu_add_item(
        app->submenu, "Telemetry Monitor", MenuIndexMonitor, ramses_submenu_cb, app);
    submenu_add_item(
        app->submenu, "Node Simulator", MenuIndexSimulator, ramses_submenu_cb, app);
    submenu_add_item(
        app->submenu, "Radio Settings", MenuIndexSettings, ramses_submenu_cb, app);
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewMenu, submenu_get_view(app->submenu));

    /* View 1: Telemetry Monitor Widget */
    app->monitor_widget = widget_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewMonitor, widget_get_view(app->monitor_widget));

    /* View 2: Protocol Loopback / Node Simulator VariableItemList */
    app->sim_list = variable_item_list_alloc();
    app->sim_item_local_id =
        variable_item_list_add(app->sim_list, "Local ID", 1U, NULL, app);
    app->sim_item_dest_id =
        variable_item_list_add(app->sim_list, "Dest ID", 1U, NULL, app);
    app->sim_item_setpoint = variable_item_list_add(
        app->sim_list,
        "TX Setpt 2309",
        RAMSES_SETPOINT_STEPS,
        ramses_sim_setpoint_changed_cb,
        app);
    app->sim_item_demand = variable_item_list_add(
        app->sim_list, "TX Demand 0008", 2U, ramses_sim_demand_changed_cb, app);
    app->sim_item_pairing =
        variable_item_list_add(app->sim_list, "TX Pair 1FC9", 1U, NULL, app);
    app->sim_item_status =
        variable_item_list_add(app->sim_list, "TX Status", 1U, NULL, app);
    variable_item_list_set_enter_callback(app->sim_list, ramses_sim_enter_cb, app);
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewSimulator, variable_item_list_get_view(app->sim_list));

    /* View 3: Radio Settings VariableItemList */
    app->settings_list = variable_item_list_alloc();
    app->set_item_radio = variable_item_list_add(
        app->settings_list, "CC1101 Radio", 2U, ramses_settings_radio_changed_cb, app);
    app->set_item_log = variable_item_list_add(
        app->settings_list, "SD Log File", 2U, ramses_settings_log_changed_cb, app);
    app->set_item_freq =
        variable_item_list_add(app->settings_list, "Center Freq", 1U, NULL, app);
    app->set_item_lock =
        variable_item_list_add(app->settings_list, "Synth Lock", 1U, NULL, app);
    app->set_item_rssi =
        variable_item_list_add(app->settings_list, "Noise Floor", 1U, NULL, app);
    app->set_item_stats =
        variable_item_list_add(app->settings_list, "Packet Stats", 1U, NULL, app);
    view_dispatcher_add_view(
        app->view_dispatcher,
        RamsesViewSettings,
        variable_item_list_get_view(app->settings_list));

    /* View 4: TextInput for Node ID Editing */
    app->text_input = text_input_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewTextInput, text_input_get_view(app->text_input));

    /* Initialize CC1101 radio controller and start RX worker */
    app->radio = cc1101_ramses_alloc();
    cc1101_ramses_set_rx_callback(app->radio, ramses_radio_rx_callback, app);

    Cc1101RadioSource initial_radio =
        app->config.prefer_external ? Cc1101RadioExternal : Cc1101RadioInternal;
    if(!cc1101_ramses_start(app->radio, initial_radio)) {
        if(initial_radio == Cc1101RadioExternal) {
            app->radio_ext_notice = true;
            cc1101_ramses_start(app->radio, Cc1101RadioInternal);
        }
    }

    ramses_app_refresh_simulator_items(app);
    ramses_app_refresh_settings_items(app);
    ramses_switch_view(app, RamsesViewMenu);

    return app;
}

static void ramses_app_free(RamsesApp* app) {
    if(!app) {
        return;
    }

    /* Stop radio worker and restore CC1101 / SPI / GPIO before freeing UI */
    if(app->radio) {
        cc1101_ramses_free(app->radio);
        app->radio = NULL;
    }

    /* Remove all views before freeing ViewDispatcher and modules */
    if(app->view_dispatcher) {
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewMenu);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewMonitor);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewSimulator);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewSettings);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewTextInput);
        view_dispatcher_free(app->view_dispatcher);
        app->view_dispatcher = NULL;
    }

    if(app->text_input) {
        text_input_free(app->text_input);
    }
    if(app->settings_list) {
        variable_item_list_free(app->settings_list);
    }
    if(app->sim_list) {
        variable_item_list_free(app->sim_list);
    }
    if(app->monitor_widget) {
        widget_free(app->monitor_widget);
    }
    if(app->submenu) {
        submenu_free(app->submenu);
    }
    if(app->rx_queue) {
        furi_message_queue_free(app->rx_queue);
    }
    if(app->monitor_text) {
        furi_string_free(app->monitor_text);
    }

    furi_record_close(RECORD_STORAGE);
    furi_record_close(RECORD_GUI);

    free(app);
}

int32_t ramses_monitor_app(void* p) {
    (void)p;
    RamsesApp* app = ramses_app_alloc();
    view_dispatcher_run(app->view_dispatcher);
    ramses_app_free(app);
    return 0;
}
