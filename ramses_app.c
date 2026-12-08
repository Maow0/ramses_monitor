/**
 * @file ramses_app.c
 * @brief Main application lifecycle, Flipper Zero GUI ViewDispatcher views,
 *        device discovery table, packet inspector, periodic beacon,
 *        evofw3 USB gateway UI, LED/vibro alerts, and persistent config/logging.
 */

#include "ramses_app.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "RamsesApp"

/* Main menu indices */
enum {
    MenuIndexMonitor = 0,
    MenuIndexDevices,
    MenuIndexSimulator,
    MenuIndexUsbGateway,
    MenuIndexSettings,
};

/* Simulator VariableItemList indices */
enum {
    SimIndexLocalId = 0,
    SimIndexDestId,
    SimIndexAmbient,
    SimIndexSetpoint,
    SimIndexDemand,
    SimIndexPairing,
    SimIndexBeacon,
    SimIndexStatus,
};

/* ---- Forward declarations ---- */
static void ramses_app_refresh_monitor(RamsesApp* app);
static void ramses_app_refresh_inspector(RamsesApp* app);
static void ramses_app_refresh_devices(RamsesApp* app);
static void ramses_app_refresh_device_detail(RamsesApp* app);
static void ramses_app_refresh_simulator(RamsesApp* app);
static void ramses_app_refresh_usb_view(RamsesApp* app);
static void ramses_app_refresh_settings(RamsesApp* app);

/* ---- Utility helpers ---- */

static int16_t ramses_temp_from_idx(uint8_t idx) {
    return (int16_t)(RAMSES_TEMP_MIN_CENTIC + (int16_t)idx * RAMSES_TEMP_STEP_CENTIC);
}

static int32_t ramses_freq_offset_hz_from_idx(uint8_t idx) {
    int32_t khz = (int32_t)RAMSES_FREQ_OFF_MIN_KHZ + (int32_t)idx * (int32_t)RAMSES_FREQ_OFF_STEP_KHZ;
    return khz * 1000L;
}

static uint32_t ramses_beacon_period_ms(uint8_t mode) {
    switch((RamsesBeaconMode)mode) {
    case RamsesBeacon15s:
        return 15000U;
    case RamsesBeacon30s:
        return 30000U;
    case RamsesBeacon60s:
        return 60000U;
    default:
        return 0U;
    }
}

static const char* ramses_beacon_mode_str(uint8_t mode) {
    switch((RamsesBeaconMode)mode) {
    case RamsesBeacon15s:
        return "15s";
    case RamsesBeacon30s:
        return "30s";
    case RamsesBeacon60s:
        return "60s";
    default:
        return "OFF";
    }
}

static const char* ramses_alert_mode_str(uint8_t mode) {
    switch((RamsesAlertMode)mode) {
    case RamsesAlertLed:
        return "LED";
    case RamsesAlertLedVibro:
        return "LED+Vib";
    default:
        return "OFF";
    }
}

static const char* ramses_filter_mode_str(RamsesFilterMode mode) {
    switch(mode) {
    case RamsesFilterAmbient:
        return "30C9";
    case RamsesFilterSetpoint:
        return "2309";
    case RamsesFilterDemand:
        return "DEM";
    case RamsesFilterPairing:
        return "1FC9";
    case RamsesFilterHvac:
        return "HVAC";
    case RamsesFilterBattery:
        return "BATT";
    default:
        return "ALL";
    }
}

static bool ramses_packet_matches_filter(const RamsesPacket* pkt, RamsesFilterMode mode) {
    switch(mode) {
    case RamsesFilterAll:
        return true;
    case RamsesFilterAmbient:
        return (pkt->opcode == RAMSES_OPCODE_AMBIENT_TEMP || pkt->opcode == RAMSES_OPCODE_DHW_TEMP);
    case RamsesFilterSetpoint:
        return (pkt->opcode == RAMSES_OPCODE_SETPOINT);
    case RamsesFilterDemand:
        return (
            pkt->opcode == RAMSES_OPCODE_HEAT_DEMAND || pkt->opcode == RAMSES_OPCODE_ZONE_DEMAND ||
            pkt->opcode == RAMSES_OPCODE_BOILER_STAT || pkt->opcode == RAMSES_OPCODE_ACTUATOR_MOD);
    case RamsesFilterPairing:
        return (pkt->opcode == RAMSES_OPCODE_PAIRING);
    case RamsesFilterHvac:
        return (pkt->opcode == RAMSES_OPCODE_FAN_SPEED || pkt->opcode == RAMSES_OPCODE_HVAC_STATUS);
    case RamsesFilterBattery:
        return (pkt->opcode == RAMSES_OPCODE_BATTERY);
    default:
        return true;
    }
}

static void ramses_notify_rx(RamsesApp* app) {
    if(!app || !app->notifications) {
        return;
    }
    if(app->config.alert_mode == RamsesAlertLed) {
        notification_message(app->notifications, &sequence_blink_blue_10);
    } else if(app->config.alert_mode == RamsesAlertLedVibro) {
        notification_message(app->notifications, &sequence_blink_blue_10);
        notification_message(app->notifications, &sequence_single_vibro);
    }
}

static void ramses_notify_tx(RamsesApp* app, bool ok) {
    if(!app || !app->notifications) {
        return;
    }
    if(app->config.alert_mode == RamsesAlertOff) {
        return;
    }
    notification_message(
        app->notifications, ok ? &sequence_blink_green_10 : &sequence_blink_red_10);
    if(app->config.alert_mode == RamsesAlertLedVibro && ok) {
        notification_message(app->notifications, &sequence_single_vibro);
    }
}

/* ---- Storage: config load/save & telemetry log ---- */

static void ramses_config_set_defaults(RamsesConfig* cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->local_id.type = 34U;
    cfg->local_id.id = 1UL;
    cfg->local_id.valid = true;

    cfg->dest_id.type = 1U;
    cfg->dest_id.id = 1UL;
    cfg->dest_id.valid = true;

    cfg->ambient_idx = RAMSES_AMBIENT_DEFAULT_IDX;
    cfg->setpoint_idx = RAMSES_SETPOINT_DEFAULT_IDX;
    cfg->demand_high = true;
    cfg->beacon_mode = RamsesBeaconOff;
    cfg->log_enabled = false;
    cfg->prefer_external = false;
    cfg->freq_offset_idx = RAMSES_FREQ_OFF_DEFAULT_IDX;
    cfg->alert_mode = RamsesAlertLed;
    cfg->usb_bridge_enabled = false;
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

    char buf[256];
    int len = snprintf(
        buf,
        sizeof(buf),
        "local_id=%s\n"
        "dest_id=%s\n"
        "ambient_idx=%u\n"
        "setpoint_idx=%u\n"
        "demand_high=%u\n"
        "beacon_mode=%u\n"
        "log_enabled=%u\n"
        "prefer_ext=%u\n"
        "freq_off_idx=%u\n"
        "alert_mode=%u\n"
        "usb_bridge=%u\n",
        local_str,
        dest_str,
        (unsigned)app->config.ambient_idx,
        (unsigned)app->config.setpoint_idx,
        app->config.demand_high ? 1U : 0U,
        (unsigned)app->config.beacon_mode,
        app->config.log_enabled ? 1U : 0U,
        app->config.prefer_external ? 1U : 0U,
        (unsigned)app->config.freq_offset_idx,
        (unsigned)app->config.alert_mode,
        app->config.usb_bridge_enabled ? 1U : 0U);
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
    } else if(strncmp(line, "ambient_idx=", 12U) == 0) {
        unsigned long v = strtoul(line + 12U, NULL, 10);
        if(v < RAMSES_TEMP_STEPS) cfg->ambient_idx = (uint8_t)v;
    } else if(strncmp(line, "setpoint_idx=", 13U) == 0) {
        unsigned long v = strtoul(line + 13U, NULL, 10);
        if(v < RAMSES_TEMP_STEPS) cfg->setpoint_idx = (uint8_t)v;
    } else if(strncmp(line, "demand_high=", 12U) == 0) {
        cfg->demand_high = (strtoul(line + 12U, NULL, 10) != 0UL);
    } else if(strncmp(line, "beacon_mode=", 12U) == 0) {
        unsigned long v = strtoul(line + 12U, NULL, 10);
        if(v < RamsesBeaconCount) cfg->beacon_mode = (uint8_t)v;
    } else if(strncmp(line, "log_enabled=", 12U) == 0) {
        cfg->log_enabled = (strtoul(line + 12U, NULL, 10) != 0UL);
    } else if(strncmp(line, "prefer_ext=", 11U) == 0) {
        cfg->prefer_external = (strtoul(line + 11U, NULL, 10) != 0UL);
    } else if(strncmp(line, "freq_off_idx=", 13U) == 0) {
        unsigned long v = strtoul(line + 13U, NULL, 10);
        if(v < RAMSES_FREQ_OFF_STEPS) cfg->freq_offset_idx = (uint8_t)v;
    } else if(strncmp(line, "alert_mode=", 11U) == 0) {
        unsigned long v = strtoul(line + 11U, NULL, 10);
        if(v < RamsesAlertCount) cfg->alert_mode = (uint8_t)v;
    } else if(strncmp(line, "usb_bridge=", 11U) == 0) {
        cfg->usb_bridge_enabled = (strtoul(line + 11U, NULL, 10) != 0UL);
    }
}

static void ramses_config_load(RamsesApp* app) {
    ramses_config_set_defaults(&app->config);
    if(!app || !app->storage) {
        return;
    }

    File* file = storage_file_alloc(app->storage);
    if(storage_file_open(file, RAMSES_CONFIG_PATH, FSAM_READ, FSOM_OPEN_EXISTING)) {
        char buf[320];
        size_t n = storage_file_read(file, buf, sizeof(buf) - 1U);
        buf[n] = '\0';

        char* cur = buf;
        while(*cur != '\0') {
            char* nl = strchr(cur, '\n');
            if(nl) *nl = '\0';
            size_t line_len = strlen(cur);
            if(line_len > 0U && cur[line_len - 1U] == '\r') {
                cur[line_len - 1U] = '\0';
            }
            ramses_config_parse_line(&app->config, cur);
            if(!nl) break;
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

/* ---- Device Discovery Table ---- */

static void ramses_devices_record(
    RamsesApp* app,
    const RamsesPacket* pkt,
    const RamsesTelemetry* tel,
    uint32_t now_tick) {
    RamsesNodeId src = ramses_packet_get_src(pkt);
    if(!src.valid) {
        return;
    }

    RamsesDeviceEntry* slot = NULL;
    for(uint8_t i = 0U; i < app->device_count; i++) {
        if(ramses_node_id_equal(&app->devices[i].id, &src)) {
            slot = &app->devices[i];
            break;
        }
    }

    if(!slot) {
        if(app->device_count < RAMSES_DEVICES_CAP) {
            slot = &app->devices[app->device_count++];
        } else {
            /* Evict oldest seen device */
            uint8_t oldest_idx = 0U;
            for(uint8_t i = 1U; i < RAMSES_DEVICES_CAP; i++) {
                if((int32_t)(app->devices[i].last_seen_tick -
                             app->devices[oldest_idx].last_seen_tick) < 0) {
                    oldest_idx = i;
                }
            }
            slot = &app->devices[oldest_idx];
        }
        memset(slot, 0, sizeof(*slot));
        slot->id = src;
    }

    slot->packet_count++;
    slot->last_seen_tick = now_tick;
    slot->last_rssi_dbm = pkt->rssi_dbm;
    slot->last_opcode = pkt->opcode;
    snprintf(slot->last_summary, sizeof(slot->last_summary), "%s", tel->value_str);

    if((pkt->opcode == RAMSES_OPCODE_AMBIENT_TEMP || pkt->opcode == RAMSES_OPCODE_DHW_TEMP) &&
       tel->temp_valid) {
        slot->has_ambient = true;
        slot->ambient_centic = tel->temp_centic;
    } else if(pkt->opcode == RAMSES_OPCODE_SETPOINT && tel->temp_valid) {
        slot->has_setpoint = true;
        slot->setpoint_centic = tel->temp_centic;
    } else if(
        (pkt->opcode == RAMSES_OPCODE_HEAT_DEMAND || pkt->opcode == RAMSES_OPCODE_ZONE_DEMAND) &&
        tel->demand_valid) {
        slot->has_demand = true;
        slot->demand_pct = tel->demand_pct;
    } else if(pkt->opcode == RAMSES_OPCODE_BATTERY && tel->battery_valid) {
        slot->has_battery = true;
        slot->battery_pct = tel->battery_pct;
        slot->battery_low = tel->battery_low;
    }
}

/* ---- Radio RX & USB Host TX Callbacks ---- */

static void ramses_radio_rx_callback(const RamsesPacket* pkt, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || !pkt || !app->rx_queue || !app->view_dispatcher) {
        return;
    }
    /* Stream straight to USB evofw3 host if enabled */
    if(app->usb_bridge) {
        ramses_usb_bridge_send_packet(app->usb_bridge, pkt);
    }
    if(furi_message_queue_put(app->rx_queue, pkt, 0U) == FuriStatusOk) {
        view_dispatcher_send_custom_event(app->view_dispatcher, RamsesCustomEventRxPacket);
    }
}

static void ramses_usb_host_tx_callback(const RamsesPacket* pkt, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || !pkt || !app->radio) {
        return;
    }
    Cc1101TxResult res = cc1101_ramses_transmit(app->radio, pkt);
    if(res == Cc1101TxOk && app->usb_bridge) {
        /* Echo transmitted packet back to ramses_rf just like evofw3 */
        ramses_usb_bridge_send_packet(app->usb_bridge, pkt);
    }
    if(app->view_dispatcher) {
        view_dispatcher_send_custom_event(app->view_dispatcher, RamsesCustomEventUsbTx);
    }
}

/* ---- View Switching Helper ---- */

static void ramses_switch_view(RamsesApp* app, RamsesViewId view_id) {
    app->current_view = view_id;
    switch(view_id) {
    case RamsesViewMonitor:
        ramses_app_refresh_monitor(app);
        break;
    case RamsesViewInspector:
        ramses_app_refresh_inspector(app);
        break;
    case RamsesViewDevices:
        ramses_app_refresh_devices(app);
        break;
    case RamsesViewDeviceDetail:
        ramses_app_refresh_device_detail(app);
        break;
    case RamsesViewSimulator:
        ramses_app_refresh_simulator(app);
        break;
    case RamsesViewUsbGateway:
        ramses_app_refresh_usb_view(app);
        break;
    case RamsesViewSettings:
        ramses_app_refresh_settings(app);
        break;
    default:
        break;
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
        app->inspector_offset = 0U;
        ramses_app_refresh_monitor(app);
    } else if(result == GuiButtonTypeCenter) {
        if(app->history_count > 0U) {
            app->inspector_offset = 0U;
            ramses_switch_view(app, RamsesViewInspector);
        }
    } else if(result == GuiButtonTypeRight) {
        app->filter_mode = (RamsesFilterMode)((app->filter_mode + 1U) % RamsesFilterCount);
        ramses_app_refresh_monitor(app);
    }
}

static void ramses_app_refresh_monitor(RamsesApp* app) {
    Cc1101RamsesStatus st;
    cc1101_ramses_get_status(app->radio, &st);

    RamsesUsbBridgeStatus ust;
    ramses_usb_bridge_get_status(app->usb_bridge, &ust);

    snprintf(
        app->header_buf,
        sizeof(app->header_buf),
        "R:%lu %ddB %s%s%s",
        (unsigned long)st.rx_packets,
        (int)st.rssi_dbm,
        ramses_filter_mode_str(app->filter_mode),
        app->config.log_enabled ? " L" : "",
        ust.enabled ? " U" : "");

    furi_string_reset(app->text_buf);

    uint8_t shown = 0U;
    for(uint8_t i = 0U; i < app->history_count; i++) {
        uint8_t idx =
            (uint8_t)((app->history_head + RAMSES_HISTORY_CAP - 1U - i) % RAMSES_HISTORY_CAP);
        const RamsesHistoryEntry* e = &app->history[idx];
        if(!ramses_packet_matches_filter(&e->pkt, app->filter_mode)) {
            continue;
        }
        RamsesNodeId src = ramses_packet_get_src(&e->pkt);
        char src_str[RAMSES_NODE_ID_STR_LEN];
        ramses_node_id_format(&src, src_str, sizeof(src_str));

        furi_string_cat_printf(
            app->text_buf,
            "\x1b#%s %s %04X\n"
            "%s (%ddB)\n",
            src_str,
            ramses_frame_type_str(e->pkt.type),
            (unsigned)e->pkt.opcode,
            e->tel.value_str,
            (int)e->pkt.rssi_dbm);
        shown++;
    }

    if(shown == 0U) {
        uint32_t mhz = st.frequency_hz / 1000000UL;
        uint32_t khz = (st.frequency_hz % 1000000UL) / 1000UL;
        furi_string_printf(
            app->text_buf,
            "Listening %lu.%03lu MHz\n"
            "38.4k 2-GFSK (%s)\n"
            "Filter: %s | Nodes: %u\n"
            "%s",
            (unsigned long)mhz,
            (unsigned long)khz,
            st.active_radio == Cc1101RadioInternal ? "INT" : "EXT",
            ramses_filter_mode_str(app->filter_mode),
            (unsigned)app->device_count,
            app->history_count == 0U ? "Waiting for packets..." : "No packets match filter");
    }

    widget_reset(app->monitor_widget);
    widget_add_string_element(
        app->monitor_widget, 0U, 0U, AlignLeft, AlignTop, FontPrimary, app->header_buf);
    widget_add_text_scroll_element(
        app->monitor_widget, 0U, 11U, 128U, 40U, furi_string_get_cstr(app->text_buf));
    widget_add_button_element(
        app->monitor_widget, GuiButtonTypeLeft, "Clear", ramses_monitor_button_cb, app);
    if(app->history_count > 0U) {
        widget_add_button_element(
            app->monitor_widget, GuiButtonTypeCenter, "Inspect", ramses_monitor_button_cb, app);
    }
    widget_add_button_element(
        app->monitor_widget, GuiButtonTypeRight, "Filter", ramses_monitor_button_cb, app);
}

/* ---- View 2: Packet Inspector Widget ---- */

static void ramses_inspector_button_cb(GuiButtonType result, InputType type, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || type != InputTypeShort || app->history_count == 0U) {
        return;
    }

    if(result == GuiButtonTypeLeft) {
        if((uint8_t)(app->inspector_offset + 1U) < app->history_count) {
            app->inspector_offset++;
            ramses_app_refresh_inspector(app);
        }
    } else if(result == GuiButtonTypeRight) {
        if(app->inspector_offset > 0U) {
            app->inspector_offset--;
            ramses_app_refresh_inspector(app);
        }
    }
}

static void ramses_app_refresh_inspector(RamsesApp* app) {
    widget_reset(app->inspector_widget);

    if(app->history_count == 0U) {
        widget_add_string_element(
            app->inspector_widget, 0U, 0U, AlignLeft, AlignTop, FontPrimary, "Packet Inspector");
        widget_add_string_element(
            app->inspector_widget, 0U, 16U, AlignLeft, AlignTop, FontSecondary, "No packets captured");
        return;
    }

    if(app->inspector_offset >= app->history_count) {
        app->inspector_offset = (uint8_t)(app->history_count - 1U);
    }

    uint8_t idx = (uint8_t)((app->history_head + RAMSES_HISTORY_CAP - 1U - app->inspector_offset) %
                            RAMSES_HISTORY_CAP);
    const RamsesHistoryEntry* e = &app->history[idx];

    char a0[RAMSES_NODE_ID_STR_LEN];
    char a1[RAMSES_NODE_ID_STR_LEN];
    char a2[RAMSES_NODE_ID_STR_LEN];
    ramses_node_id_format(&e->pkt.addr[0], a0, sizeof(a0));
    ramses_node_id_format(&e->pkt.addr[1], a1, sizeof(a1));
    ramses_node_id_format(&e->pkt.addr[2], a2, sizeof(a2));

    snprintf(
        app->header_buf,
        sizeof(app->header_buf),
        "#%lu (%u/%u) %s %04X",
        (unsigned long)e->seq,
        (unsigned)(app->inspector_offset + 1U),
        (unsigned)app->history_count,
        ramses_frame_type_str(e->pkt.type),
        (unsigned)e->pkt.opcode);

    furi_string_printf(
        app->text_buf,
        "\x1b#%s\n"
        "%s\n"
        "A0: %s (%s)\n"
        "A1: %s\n"
        "A2: %s\n"
        "RSSI:%ddBm Len:%u CS:%02X\n"
        "Hex: ",
        e->tel.label,
        e->tel.value_str,
        a0,
        e->pkt.addr[0].valid ? ramses_device_class_name(e->pkt.addr[0].type) : "---",
        a1,
        a2,
        (int)e->pkt.rssi_dbm,
        (unsigned)e->pkt.payload_len,
        (unsigned)e->pkt.checksum);

    for(uint8_t i = 0U; i < e->pkt.payload_len; i++) {
        furi_string_cat_printf(app->text_buf, "%02X", (unsigned)e->pkt.payload[i]);
    }

    widget_add_string_element(
        app->inspector_widget, 0U, 0U, AlignLeft, AlignTop, FontPrimary, app->header_buf);
    widget_add_text_scroll_element(
        app->inspector_widget, 0U, 11U, 128U, 40U, furi_string_get_cstr(app->text_buf));
    if((uint8_t)(app->inspector_offset + 1U) < app->history_count) {
        widget_add_button_element(
            app->inspector_widget, GuiButtonTypeLeft, "Older", ramses_inspector_button_cb, app);
    }
    if(app->inspector_offset > 0U) {
        widget_add_button_element(
            app->inspector_widget, GuiButtonTypeRight, "Newer", ramses_inspector_button_cb, app);
    }
}

/* ---- View 3: Discovered Devices Submenu & Detail Widget ---- */

static void ramses_device_item_cb(void* context, uint32_t index) {
    RamsesApp* app = (RamsesApp*)context;
    if(index == 0xFFFFU) {
        /* Clear list action */
        app->device_count = 0U;
        ramses_app_refresh_devices(app);
        return;
    }
    if(index < app->device_count) {
        app->selected_device_idx = (uint8_t)index;
        ramses_switch_view(app, RamsesViewDeviceDetail);
    }
}

static void ramses_app_refresh_devices(RamsesApp* app) {
    submenu_reset(app->devices_submenu);

    char hdr[32];
    snprintf(hdr, sizeof(hdr), "Nodes (%u/%u)", (unsigned)app->device_count, (unsigned)RAMSES_DEVICES_CAP);
    submenu_set_header(app->devices_submenu, hdr);

    if(app->device_count == 0U) {
        submenu_add_item(app->devices_submenu, "(No nodes heard yet)", 0xFFFEU, NULL, app);
        return;
    }

    for(uint8_t i = 0U; i < app->device_count; i++) {
        const RamsesDeviceEntry* d = &app->devices[i];
        char id_str[RAMSES_NODE_ID_STR_LEN];
        ramses_node_id_format(&d->id, id_str, sizeof(id_str));

        char label[36];
        if(d->has_ambient) {
            int16_t t = d->ambient_centic;
            int32_t abs_t = (t < 0) ? -(int32_t)t : (int32_t)t;
            snprintf(
                label,
                sizeof(label),
                "%s %s %s%ld.%01ldC",
                id_str,
                ramses_device_class_name(d->id.type),
                t < 0 ? "-" : "",
                (long)(abs_t / 100),
                (long)((abs_t % 100) / 10));
        } else {
            snprintf(
                label,
                sizeof(label),
                "%s %s %ddB",
                id_str,
                ramses_device_class_name(d->id.type),
                (int)d->last_rssi_dbm);
        }
        submenu_add_item(app->devices_submenu, label, i, ramses_device_item_cb, app);
    }

    submenu_add_item(app->devices_submenu, "[Clear Discovered Nodes]", 0xFFFFU, ramses_device_item_cb, app);
}

static void ramses_device_detail_button_cb(GuiButtonType result, InputType type, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || type != InputTypeShort || app->selected_device_idx >= app->device_count) {
        return;
    }
    if(result == GuiButtonTypeCenter) {
        app->config.dest_id = app->devices[app->selected_device_idx].id;
        ramses_config_save(app);
        snprintf(app->last_tx_status, sizeof(app->last_tx_status), "Dest Set");
        ramses_switch_view(app, RamsesViewSimulator);
    }
}

static void ramses_app_refresh_device_detail(RamsesApp* app) {
    widget_reset(app->device_detail_widget);
    if(app->selected_device_idx >= app->device_count) {
        return;
    }

    const RamsesDeviceEntry* d = &app->devices[app->selected_device_idx];
    char id_str[RAMSES_NODE_ID_STR_LEN];
    ramses_node_id_format(&d->id, id_str, sizeof(id_str));

    uint32_t age_s = (furi_get_tick() - d->last_seen_tick) / furi_ms_to_ticks(1000U);

    snprintf(
        app->header_buf,
        sizeof(app->header_buf),
        "%s [%s]",
        id_str,
        ramses_device_class_name(d->id.type));

    furi_string_printf(
        app->text_buf,
        "Pkts:%lu RSSI:%ddBm Age:%lus\n"
        "Last %04X: %s\n",
        (unsigned long)d->packet_count,
        (int)d->last_rssi_dbm,
        (unsigned long)age_s,
        (unsigned)d->last_opcode,
        d->last_summary);

    if(d->has_ambient) {
        int32_t a = (d->ambient_centic < 0) ? -(int32_t)d->ambient_centic : (int32_t)d->ambient_centic;
        furi_string_cat_printf(
            app->text_buf,
            "Temp: %s%ld.%02ldC\n",
            d->ambient_centic < 0 ? "-" : "",
            (long)(a / 100),
            (long)(a % 100));
    }
    if(d->has_setpoint) {
        int32_t s =
            (d->setpoint_centic < 0) ? -(int32_t)d->setpoint_centic : (int32_t)d->setpoint_centic;
        furi_string_cat_printf(
            app->text_buf,
            "Setpoint: %s%ld.%02ldC\n",
            d->setpoint_centic < 0 ? "-" : "",
            (long)(s / 100),
            (long)(s % 100));
    }
    if(d->has_demand) {
        furi_string_cat_printf(app->text_buf, "Demand: %u%%\n", (unsigned)d->demand_pct);
    }
    if(d->has_battery) {
        furi_string_cat_printf(
            app->text_buf,
            "Battery: %u%%%s\n",
            (unsigned)d->battery_pct,
            d->battery_low ? " LOW!" : "");
    }

    widget_add_string_element(
        app->device_detail_widget, 0U, 0U, AlignLeft, AlignTop, FontPrimary, app->header_buf);
    widget_add_text_scroll_element(
        app->device_detail_widget, 0U, 11U, 128U, 40U, furi_string_get_cstr(app->text_buf));
    widget_add_button_element(
        app->device_detail_widget,
        GuiButtonTypeCenter,
        "Set Dest",
        ramses_device_detail_button_cb,
        app);
}

/* ---- View 4: Node Simulator (VariableItemList + TextInput) ---- */

static void ramses_app_refresh_simulator(RamsesApp* app) {
    char buf[24];

    ramses_node_id_format(&app->config.local_id, buf, sizeof(buf));
    variable_item_set_current_value_text(app->sim_item_local_id, buf);

    if(app->config.dest_id.valid) {
        ramses_node_id_format(&app->config.dest_id, buf, sizeof(buf));
    } else {
        snprintf(buf, sizeof(buf), "BCAST");
    }
    variable_item_set_current_value_text(app->sim_item_dest_id, buf);

    int16_t amb = ramses_temp_from_idx(app->config.ambient_idx);
    snprintf(buf, sizeof(buf), "%d.%01dC", (int)(amb / 100), (int)((amb % 100) / 10));
    variable_item_set_current_value_index(app->sim_item_ambient, app->config.ambient_idx);
    variable_item_set_current_value_text(app->sim_item_ambient, buf);

    int16_t sp = ramses_temp_from_idx(app->config.setpoint_idx);
    snprintf(buf, sizeof(buf), "%d.%01dC", (int)(sp / 100), (int)((sp % 100) / 10));
    variable_item_set_current_value_index(app->sim_item_setpoint, app->config.setpoint_idx);
    variable_item_set_current_value_text(app->sim_item_setpoint, buf);

    variable_item_set_current_value_index(app->sim_item_demand, app->config.demand_high ? 1U : 0U);
    variable_item_set_current_value_text(
        app->sim_item_demand, app->config.demand_high ? "100%" : "0%");

    variable_item_set_current_value_text(app->sim_item_pairing, "Press OK");

    variable_item_set_current_value_index(app->sim_item_beacon, app->config.beacon_mode);
    variable_item_set_current_value_text(
        app->sim_item_beacon, ramses_beacon_mode_str(app->config.beacon_mode));

    variable_item_set_current_value_text(app->sim_item_status, app->last_tx_status);
}

static void ramses_sim_ambient_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.ambient_idx = variable_item_get_current_value_index(item);
    ramses_config_save(app);
    ramses_app_refresh_simulator(app);
}

static void ramses_sim_setpoint_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.setpoint_idx = variable_item_get_current_value_index(item);
    ramses_config_save(app);
    ramses_app_refresh_simulator(app);
}

static void ramses_sim_demand_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.demand_high = (variable_item_get_current_value_index(item) != 0U);
    ramses_config_save(app);
    ramses_app_refresh_simulator(app);
}

static void ramses_sim_beacon_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.beacon_mode = variable_item_get_current_value_index(item);
    app->last_beacon_tick = furi_get_tick();
    ramses_config_save(app);
    ramses_app_refresh_simulator(app);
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
        ramses_node_id_format(
            &app->config.local_id, app->text_input_buf, sizeof(app->text_input_buf));
        text_input_set_header_text(app->text_input, "Local ID (XX:XXXXXX)");
    } else {
        ramses_node_id_format(
            &app->config.dest_id, app->text_input_buf, sizeof(app->text_input_buf));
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
    ramses_notify_tx(app, res == Cc1101TxOk);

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
    if(app->current_view == RamsesViewSimulator) {
        ramses_app_refresh_simulator(app);
    }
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

    case SimIndexAmbient: {
        int16_t t = ramses_temp_from_idx(app->config.ambient_idx);
        ramses_build_ambient_frame(&pkt, &app->config.local_id, &app->config.dest_id, 0x00U, t);
        Cc1101TxResult res = cc1101_ramses_transmit(app->radio, &pkt);
        ramses_report_tx_result(app, RAMSES_OPCODE_AMBIENT_TEMP, res);
        break;
    }

    case SimIndexSetpoint: {
        int16_t sp = ramses_temp_from_idx(app->config.setpoint_idx);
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

/* ---- View 5: USB evofw3 Gateway Widget ---- */

static void ramses_toggle_usb_bridge(RamsesApp* app, bool enable) {
    if(enable) {
        if(ramses_usb_bridge_enable(app->usb_bridge)) {
            app->config.usb_bridge_enabled = true;
        } else {
            app->config.usb_bridge_enabled = false;
        }
    } else {
        ramses_usb_bridge_disable(app->usb_bridge);
        app->config.usb_bridge_enabled = false;
    }
    ramses_config_save(app);
}

static void ramses_usb_button_cb(GuiButtonType result, InputType type, void* context) {
    RamsesApp* app = (RamsesApp*)context;
    if(!app || type != InputTypeShort || result != GuiButtonTypeCenter) {
        return;
    }
    ramses_toggle_usb_bridge(app, !app->config.usb_bridge_enabled);
    ramses_app_refresh_usb_view(app);
}

static void ramses_app_refresh_usb_view(RamsesApp* app) {
    RamsesUsbBridgeStatus ust;
    ramses_usb_bridge_get_status(app->usb_bridge, &ust);

    snprintf(
        app->header_buf,
        sizeof(app->header_buf),
        "USB evofw3: %s",
        ust.enabled ? "ON" : "OFF");

    furi_string_printf(
        app->text_buf,
        "Port: Dual-CDC VCP1\n"
        "Host: %s\n"
        "RX->USB: %lu lines\n"
        "USB->TX: %lu cmds\n"
        "Use /dev/ttyACM1 with\n"
        "ramses_rf / HomeAssist",
        !ust.enabled ? "Disabled" : (ust.connected ? "Connected (DTR)" : "Waiting for host"),
        (unsigned long)ust.lines_to_host,
        (unsigned long)ust.tx_from_host);

    widget_reset(app->usb_widget);
    widget_add_string_element(
        app->usb_widget, 0U, 0U, AlignLeft, AlignTop, FontPrimary, app->header_buf);
    widget_add_text_scroll_element(
        app->usb_widget, 0U, 11U, 128U, 40U, furi_string_get_cstr(app->text_buf));
    widget_add_button_element(
        app->usb_widget,
        GuiButtonTypeCenter,
        ust.enabled ? "Disable" : "Enable",
        ramses_usb_button_cb,
        app);
}

/* ---- View 6: Radio Settings (VariableItemList) ---- */

static void ramses_app_refresh_settings(RamsesApp* app) {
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

    char buf[24];
    int32_t off_khz = ramses_freq_offset_hz_from_idx(app->config.freq_offset_idx) / 1000L;
    snprintf(buf, sizeof(buf), "%+ldkHz", (long)off_khz);
    variable_item_set_current_value_index(app->set_item_freq_off, app->config.freq_offset_idx);
    variable_item_set_current_value_text(app->set_item_freq_off, buf);

    variable_item_set_current_value_index(app->set_item_alerts, app->config.alert_mode);
    variable_item_set_current_value_text(
        app->set_item_alerts, ramses_alert_mode_str(app->config.alert_mode));

    variable_item_set_current_value_index(app->set_item_log, app->config.log_enabled ? 1U : 0U);
    variable_item_set_current_value_text(
        app->set_item_log, app->config.log_enabled ? "ON" : "OFF");

    variable_item_set_current_value_index(
        app->set_item_usb, app->config.usb_bridge_enabled ? 1U : 0U);
    variable_item_set_current_value_text(
        app->set_item_usb, app->config.usb_bridge_enabled ? "ON" : "OFF");

    uint32_t mhz = st.frequency_hz / 1000000UL;
    uint32_t khz = (st.frequency_hz % 1000000UL) / 1000UL;
    snprintf(buf, sizeof(buf), "%lu.%03luM", (unsigned long)mhz, (unsigned long)khz);
    variable_item_set_current_value_text(app->set_item_freq, buf);

    if(!st.radio_ready) {
        snprintf(buf, sizeof(buf), "OFFLINE");
    } else if(st.freq_locked) {
        snprintf(buf, sizeof(buf), "LOCK v%02X", (unsigned)st.chip_version);
    } else {
        snprintf(buf, sizeof(buf), "IDLE %02X", (unsigned)st.marcstate);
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
    ramses_app_refresh_settings(app);
}

static void ramses_settings_freq_off_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.freq_offset_idx = variable_item_get_current_value_index(item);
    cc1101_ramses_set_freq_offset(
        app->radio, ramses_freq_offset_hz_from_idx(app->config.freq_offset_idx));
    ramses_config_save(app);
    ramses_app_refresh_settings(app);
}

static void ramses_settings_alerts_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.alert_mode = variable_item_get_current_value_index(item);
    ramses_config_save(app);
    ramses_app_refresh_settings(app);
}

static void ramses_settings_log_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    app->config.log_enabled = (variable_item_get_current_value_index(item) != 0U);
    ramses_config_save(app);
    ramses_app_refresh_settings(app);
}

static void ramses_settings_usb_changed_cb(VariableItem* item) {
    RamsesApp* app = (RamsesApp*)variable_item_get_context(item);
    bool enable = (variable_item_get_current_value_index(item) != 0U);
    ramses_toggle_usb_bridge(app, enable);
    ramses_app_refresh_settings(app);
}

/* ---- Main Menu & Dispatcher Callbacks ---- */

static void ramses_submenu_cb(void* context, uint32_t index) {
    RamsesApp* app = (RamsesApp*)context;
    switch(index) {
    case MenuIndexMonitor:
        ramses_switch_view(app, RamsesViewMonitor);
        break;
    case MenuIndexDevices:
        ramses_switch_view(app, RamsesViewDevices);
        break;
    case MenuIndexSimulator:
        ramses_switch_view(app, RamsesViewSimulator);
        break;
    case MenuIndexUsbGateway:
        ramses_switch_view(app, RamsesViewUsbGateway);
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
        return false; /* Exit cleanly */
    case RamsesViewInspector:
        ramses_switch_view(app, RamsesViewMonitor);
        return true;
    case RamsesViewDeviceDetail:
        ramses_switch_view(app, RamsesViewDevices);
        return true;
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

    if(event == RamsesCustomEventUsbTx) {
        ramses_notify_tx(app, true);
        if(app->current_view == RamsesViewUsbGateway) {
            ramses_app_refresh_usb_view(app);
        } else if(app->current_view == RamsesViewSettings) {
            ramses_app_refresh_settings(app);
        }
        return true;
    }

    if(event != RamsesCustomEventRxPacket) {
        return false;
    }

    RamsesPacket pkt;
    bool got_any = false;
    uint32_t now = furi_get_tick();

    while(furi_message_queue_get(app->rx_queue, &pkt, 0U) == FuriStatusOk) {
        RamsesTelemetry tel;
        ramses_decode_telemetry(&pkt, &tel);

        RamsesHistoryEntry* slot = &app->history[app->history_head];
        slot->pkt = pkt;
        slot->tel = tel;
        slot->seq = ++app->rx_seq_counter;
        slot->rx_tick = now;

        app->history_head = (uint8_t)((app->history_head + 1U) % RAMSES_HISTORY_CAP);
        if(app->history_count < RAMSES_HISTORY_CAP) {
            app->history_count++;
        }

        ramses_devices_record(app, &pkt, &tel, now);
        ramses_log_packet(app, &pkt, &tel);
        got_any = true;
    }

    if(got_any) {
        ramses_notify_rx(app);
        if(app->current_view == RamsesViewMonitor) {
            ramses_app_refresh_monitor(app);
        } else if(app->current_view == RamsesViewDevices) {
            ramses_app_refresh_devices(app);
        } else if(app->current_view == RamsesViewDeviceDetail) {
            ramses_app_refresh_device_detail(app);
        } else if(app->current_view == RamsesViewUsbGateway) {
            ramses_app_refresh_usb_view(app);
        } else if(app->current_view == RamsesViewSettings) {
            ramses_app_refresh_settings(app);
        }
    }
    return true;
}

static void ramses_tick_cb(void* context) {
    RamsesApp* app = (RamsesApp*)context;

    /* Periodic virtual sensor beacon (alternates 0x30C9 ambient and 0x2309 setpoint) */
    uint32_t period_ms = ramses_beacon_period_ms(app->config.beacon_mode);
    if(period_ms > 0U) {
        uint32_t now = furi_get_tick();
        if((now - app->last_beacon_tick) >= furi_ms_to_ticks(period_ms)) {
            app->last_beacon_tick = now;
            RamsesPacket pkt;
            uint16_t op;
            if(!app->beacon_phase_setpoint) {
                int16_t t = ramses_temp_from_idx(app->config.ambient_idx);
                ramses_build_ambient_frame(
                    &pkt, &app->config.local_id, &app->config.dest_id, 0x00U, t);
                op = RAMSES_OPCODE_AMBIENT_TEMP;
            } else {
                int16_t sp = ramses_temp_from_idx(app->config.setpoint_idx);
                ramses_build_setpoint_frame(
                    &pkt, &app->config.local_id, &app->config.dest_id, 0x00U, sp);
                op = RAMSES_OPCODE_SETPOINT;
            }
            app->beacon_phase_setpoint = !app->beacon_phase_setpoint;
            Cc1101TxResult res = cc1101_ramses_transmit(app->radio, &pkt);
            ramses_report_tx_result(app, op, res);
        }
    }

    if(app->current_view == RamsesViewSettings) {
        ramses_app_refresh_settings(app);
    } else if(app->current_view == RamsesViewMonitor) {
        ramses_app_refresh_monitor(app);
    } else if(app->current_view == RamsesViewUsbGateway) {
        ramses_app_refresh_usb_view(app);
    } else if(app->current_view == RamsesViewDeviceDetail) {
        ramses_app_refresh_device_detail(app);
    }
}

/* ---- Allocation & Cleanup ---- */

static RamsesApp* ramses_app_alloc(void) {
    RamsesApp* app = (RamsesApp*)malloc(sizeof(RamsesApp));
    furi_check(app != NULL);
    memset(app, 0, sizeof(*app));

    app->gui = (Gui*)furi_record_open(RECORD_GUI);
    app->storage = (Storage*)furi_record_open(RECORD_STORAGE);
    app->notifications = (NotificationApp*)furi_record_open(RECORD_NOTIFICATION);
    app->text_buf = furi_string_alloc();
    app->rx_queue = furi_message_queue_alloc(8U, sizeof(RamsesPacket));
    app->last_beacon_tick = furi_get_tick();
    snprintf(app->last_tx_status, sizeof(app->last_tx_status), "Ready");

    ramses_config_load(app);

    /* ViewDispatcher */
    app->view_dispatcher = view_dispatcher_alloc();
    view_dispatcher_set_event_callback_context(app->view_dispatcher, app);
    view_dispatcher_set_custom_event_callback(app->view_dispatcher, ramses_custom_event_cb);
    view_dispatcher_set_navigation_event_callback(app->view_dispatcher, ramses_navigation_cb);
    view_dispatcher_set_tick_event_callback(app->view_dispatcher, ramses_tick_cb, 500U);
    view_dispatcher_attach_to_gui(app->view_dispatcher, app->gui, ViewDispatcherTypeFullscreen);

    /* Main Submenu */
    app->submenu = submenu_alloc();
    submenu_set_header(app->submenu, "RAMSES-II v2.0");
    submenu_add_item(app->submenu, "Telemetry Monitor", MenuIndexMonitor, ramses_submenu_cb, app);
    submenu_add_item(app->submenu, "Discovered Nodes", MenuIndexDevices, ramses_submenu_cb, app);
    submenu_add_item(app->submenu, "Node Simulator", MenuIndexSimulator, ramses_submenu_cb, app);
    submenu_add_item(app->submenu, "USB evofw3 Gateway", MenuIndexUsbGateway, ramses_submenu_cb, app);
    submenu_add_item(app->submenu, "Radio Settings", MenuIndexSettings, ramses_submenu_cb, app);
    view_dispatcher_add_view(app->view_dispatcher, RamsesViewMenu, submenu_get_view(app->submenu));

    /* Telemetry Monitor & Inspector */
    app->monitor_widget = widget_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewMonitor, widget_get_view(app->monitor_widget));

    app->inspector_widget = widget_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewInspector, widget_get_view(app->inspector_widget));

    /* Discovered Devices & Detail */
    app->devices_submenu = submenu_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewDevices, submenu_get_view(app->devices_submenu));

    app->device_detail_widget = widget_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewDeviceDetail, widget_get_view(app->device_detail_widget));

    /* Node Simulator */
    app->sim_list = variable_item_list_alloc();
    app->sim_item_local_id = variable_item_list_add(app->sim_list, "Local ID", 1U, NULL, app);
    app->sim_item_dest_id = variable_item_list_add(app->sim_list, "Dest ID", 1U, NULL, app);
    app->sim_item_ambient = variable_item_list_add(
        app->sim_list, "TX Amb 30C9", RAMSES_TEMP_STEPS, ramses_sim_ambient_changed_cb, app);
    app->sim_item_setpoint = variable_item_list_add(
        app->sim_list, "TX Setpt 2309", RAMSES_TEMP_STEPS, ramses_sim_setpoint_changed_cb, app);
    app->sim_item_demand = variable_item_list_add(
        app->sim_list, "TX Demand 0008", 2U, ramses_sim_demand_changed_cb, app);
    app->sim_item_pairing = variable_item_list_add(app->sim_list, "TX Pair 1FC9", 1U, NULL, app);
    app->sim_item_beacon = variable_item_list_add(
        app->sim_list, "Auto Beacon", RamsesBeaconCount, ramses_sim_beacon_changed_cb, app);
    app->sim_item_status = variable_item_list_add(app->sim_list, "TX Status", 1U, NULL, app);
    variable_item_list_set_enter_callback(app->sim_list, ramses_sim_enter_cb, app);
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewSimulator, variable_item_list_get_view(app->sim_list));

    /* USB Gateway Widget */
    app->usb_widget = widget_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewUsbGateway, widget_get_view(app->usb_widget));

    /* Radio Settings */
    app->settings_list = variable_item_list_alloc();
    app->set_item_radio = variable_item_list_add(
        app->settings_list, "CC1101 Radio", 2U, ramses_settings_radio_changed_cb, app);
    app->set_item_freq_off = variable_item_list_add(
        app->settings_list,
        "Freq Offset",
        RAMSES_FREQ_OFF_STEPS,
        ramses_settings_freq_off_changed_cb,
        app);
    app->set_item_alerts = variable_item_list_add(
        app->settings_list,
        "LED / Alerts",
        RamsesAlertCount,
        ramses_settings_alerts_changed_cb,
        app);
    app->set_item_log = variable_item_list_add(
        app->settings_list, "SD Log File", 2U, ramses_settings_log_changed_cb, app);
    app->set_item_usb = variable_item_list_add(
        app->settings_list, "USB evofw3", 2U, ramses_settings_usb_changed_cb, app);
    app->set_item_freq = variable_item_list_add(app->settings_list, "Tuned Freq", 1U, NULL, app);
    app->set_item_lock = variable_item_list_add(app->settings_list, "Synth Lock", 1U, NULL, app);
    app->set_item_rssi = variable_item_list_add(app->settings_list, "Noise Floor", 1U, NULL, app);
    app->set_item_stats = variable_item_list_add(app->settings_list, "Packet Stats", 1U, NULL, app);
    view_dispatcher_add_view(
        app->view_dispatcher,
        RamsesViewSettings,
        variable_item_list_get_view(app->settings_list));

    /* TextInput */
    app->text_input = text_input_alloc();
    view_dispatcher_add_view(
        app->view_dispatcher, RamsesViewTextInput, text_input_get_view(app->text_input));

    /* Initialize USB bridge & CC1101 radio controller */
    app->usb_bridge = ramses_usb_bridge_alloc();
    ramses_usb_bridge_set_tx_callback(app->usb_bridge, ramses_usb_host_tx_callback, app);
    if(app->config.usb_bridge_enabled) {
        if(!ramses_usb_bridge_enable(app->usb_bridge)) {
            app->config.usb_bridge_enabled = false;
        }
    }

    app->radio = cc1101_ramses_alloc();
    cc1101_ramses_set_rx_callback(app->radio, ramses_radio_rx_callback, app);
    cc1101_ramses_set_freq_offset(
        app->radio, ramses_freq_offset_hz_from_idx(app->config.freq_offset_idx));

    Cc1101RadioSource initial_radio =
        app->config.prefer_external ? Cc1101RadioExternal : Cc1101RadioInternal;
    if(!cc1101_ramses_start(app->radio, initial_radio)) {
        if(initial_radio == Cc1101RadioExternal) {
            app->radio_ext_notice = true;
            cc1101_ramses_start(app->radio, Cc1101RadioInternal);
        }
    }

    ramses_app_refresh_simulator(app);
    ramses_app_refresh_settings(app);
    ramses_switch_view(app, RamsesViewMenu);

    return app;
}

static void ramses_app_free(RamsesApp* app) {
    if(!app) {
        return;
    }

    /* Stop radio first so no callbacks fire during teardown */
    if(app->radio) {
        cc1101_ramses_free(app->radio);
        app->radio = NULL;
    }

    /* Restore USB CDC interface before freeing UI */
    if(app->usb_bridge) {
        ramses_usb_bridge_free(app->usb_bridge);
        app->usb_bridge = NULL;
    }

    if(app->view_dispatcher) {
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewMenu);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewMonitor);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewInspector);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewDevices);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewDeviceDetail);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewSimulator);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewUsbGateway);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewSettings);
        view_dispatcher_remove_view(app->view_dispatcher, RamsesViewTextInput);
        view_dispatcher_free(app->view_dispatcher);
        app->view_dispatcher = NULL;
    }

    if(app->text_input) text_input_free(app->text_input);
    if(app->settings_list) variable_item_list_free(app->settings_list);
    if(app->usb_widget) widget_free(app->usb_widget);
    if(app->sim_list) variable_item_list_free(app->sim_list);
    if(app->device_detail_widget) widget_free(app->device_detail_widget);
    if(app->devices_submenu) submenu_free(app->devices_submenu);
    if(app->inspector_widget) widget_free(app->inspector_widget);
    if(app->monitor_widget) widget_free(app->monitor_widget);
    if(app->submenu) submenu_free(app->submenu);
    if(app->rx_queue) furi_message_queue_free(app->rx_queue);
    if(app->text_buf) furi_string_free(app->text_buf);

    furi_record_close(RECORD_NOTIFICATION);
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
