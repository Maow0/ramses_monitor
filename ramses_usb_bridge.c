/**
 * @file ramses_usb_bridge.c
 * @brief Bidirectional evofw3 USB CDC gateway implementation on VCP channel 1.
 *
 * Uses Flipper Zero's usb_cdc_dual interface so Flipper CLI remains active on
 * channel 0 while ramses_rf / Home Assistant connects to channel 1 (/dev/ttyACM1).
 */

#include "ramses_usb_bridge.h"

#include <furi.h>
#include <furi_hal_usb.h>
#include <furi_hal_usb_cdc.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define USB_CDC_IF_NUM     1U
#define USB_FLAG_STOP      (1UL << 0)
#define USB_FLAG_RX_DATA   (1UL << 1)
#define USB_FLAG_TX_DONE   (1UL << 2)
#define USB_RX_LINE_MAX    192U
#define USB_TX_TIMEOUT_MS  30U

/* Standard evofw3 identification response expected by ramses_rf */
#define EVOFW3_VERSION_BANNER "# evofw3 0.7.1\r\n"

struct RamsesUsbBridge {
    FuriMutex* mutex;
    FuriSemaphore* tx_sem;
    FuriThread* worker;

    FuriHalUsbInterface* prev_usb_if;
    bool enabled;
    volatile bool connected;

    uint32_t lines_to_host;
    uint32_t tx_from_host;

    RamsesUsbTxCallback tx_cb;
    void* tx_cb_ctx;
};

/* ---- USB CDC ISR Callbacks ---- */

static void usb_cdc_tx_complete_cb(void* ctx) {
    RamsesUsbBridge* bridge = (RamsesUsbBridge*)ctx;
    if(bridge && bridge->tx_sem) {
        furi_semaphore_release(bridge->tx_sem);
    }
}

static void usb_cdc_rx_cb(void* ctx) {
    RamsesUsbBridge* bridge = (RamsesUsbBridge*)ctx;
    if(bridge && bridge->worker) {
        FuriThreadId tid = furi_thread_get_id(bridge->worker);
        if(tid) {
            furi_thread_flags_set(tid, USB_FLAG_RX_DATA);
        }
    }
}

static void usb_cdc_state_cb(void* ctx, CdcState state) {
    RamsesUsbBridge* bridge = (RamsesUsbBridge*)ctx;
    if(bridge) {
        bridge->connected = (state == CdcStateConnected);
    }
}

static void usb_cdc_ctrl_line_cb(void* ctx, CdcCtrlLine ctrl_lines) {
    RamsesUsbBridge* bridge = (RamsesUsbBridge*)ctx;
    if(bridge) {
        bridge->connected = ((ctrl_lines & CdcCtrlLineDTR) != 0);
    }
}

static void usb_cdc_config_cb(void* ctx, struct usb_cdc_line_coding* config) {
    (void)ctx;
    (void)config;
}

static CdcCallbacks k_cdc_callbacks = {
    .tx_ep_callback = usb_cdc_tx_complete_cb,
    .rx_ep_callback = usb_cdc_rx_cb,
    .state_callback = usb_cdc_state_cb,
    .ctrl_line_callback = usb_cdc_ctrl_line_cb,
    .config_callback = usb_cdc_config_cb,
};

/* ---- Safe chunked CDC writer (never stalls if host isn't reading) ---- */

static void usb_send_raw_locked(RamsesUsbBridge* bridge, const char* data, size_t len) {
    if(!bridge->enabled || !bridge->connected || len == 0U) {
        return;
    }

    size_t pos = 0U;
    while(pos < len) {
        size_t chunk = len - pos;
        if(chunk > CDC_DATA_SZ) {
            chunk = CDC_DATA_SZ;
        }
        /* Acquire previous TX permit or bail out if host stopped reading */
        if(furi_semaphore_acquire(bridge->tx_sem, furi_ms_to_ticks(USB_TX_TIMEOUT_MS)) !=
           FuriStatusOk) {
            return;
        }
        uint8_t tmp[CDC_DATA_SZ];
        memcpy(tmp, &data[pos], chunk);
        furi_hal_cdc_send(USB_CDC_IF_NUM, tmp, (uint16_t)chunk);
        pos += chunk;
    }

    /* Send ZLP if total length was an exact multiple of 64 bytes */
    if((len % CDC_DATA_SZ) == 0U) {
        if(furi_semaphore_acquire(bridge->tx_sem, furi_ms_to_ticks(USB_TX_TIMEOUT_MS)) ==
           FuriStatusOk) {
            furi_hal_cdc_send(USB_CDC_IF_NUM, NULL, 0U);
        }
    }
}

/* ---- USB RX Line Worker Thread ---- */

static void usb_handle_host_line(RamsesUsbBridge* bridge, const char* line) {
    while(*line == ' ' || *line == '\t') {
        line++;
    }
    if(*line == '\0') {
        return;
    }

    /* evofw3 version handshake: "!V" -> "# evofw3 0.7.1\r\n" */
    if(strncmp(line, "!V", 2U) == 0) {
        furi_mutex_acquire(bridge->mutex, FuriWaitForever);
        usb_send_raw_locked(bridge, EVOFW3_VERSION_BANNER, sizeof(EVOFW3_VERSION_BANNER) - 1U);
        furi_mutex_release(bridge->mutex);
        return;
    }

    /* Parse evofw3 / ramses_rf TX command line */
    RamsesPacket pkt;
    if(ramses_parse_evofw3_tx_line(line, &pkt)) {
        RamsesUsbTxCallback cb = NULL;
        void* cb_ctx = NULL;

        furi_mutex_acquire(bridge->mutex, FuriWaitForever);
        bridge->tx_from_host++;
        cb = bridge->tx_cb;
        cb_ctx = bridge->tx_cb_ctx;
        furi_mutex_release(bridge->mutex);

        if(cb) {
            cb(&pkt, cb_ctx);
        }
    }
}

static int32_t ramses_usb_worker(void* ctx) {
    RamsesUsbBridge* bridge = (RamsesUsbBridge*)ctx;
    char line_buf[USB_RX_LINE_MAX];
    size_t line_len = 0U;
    uint8_t rx_chunk[CDC_DATA_SZ];

    while(true) {
        uint32_t flags = furi_thread_flags_wait(
            USB_FLAG_STOP | USB_FLAG_RX_DATA, FuriFlagWaitAny, furi_ms_to_ticks(100U));

        if((flags & FuriFlagError) == 0U && (flags & USB_FLAG_STOP) != 0U) {
            break;
        }

        if(!bridge->enabled) {
            continue;
        }

        int32_t n = furi_hal_cdc_receive(USB_CDC_IF_NUM, rx_chunk, sizeof(rx_chunk));
        while(n > 0) {
            bridge->connected = true;
            for(int32_t i = 0; i < n; i++) {
                char c = (char)rx_chunk[i];
                if(c == '\r' || c == '\n') {
                    if(line_len > 0U) {
                        line_buf[line_len] = '\0';
                        usb_handle_host_line(bridge, line_buf);
                        line_len = 0U;
                    }
                } else if(line_len + 1U < sizeof(line_buf)) {
                    line_buf[line_len++] = c;
                }
            }
            n = furi_hal_cdc_receive(USB_CDC_IF_NUM, rx_chunk, sizeof(rx_chunk));
        }
    }

    return 0;
}

/* ---- Public API ---- */

RamsesUsbBridge* ramses_usb_bridge_alloc(void) {
    RamsesUsbBridge* bridge = (RamsesUsbBridge*)malloc(sizeof(RamsesUsbBridge));
    furi_check(bridge != NULL);
    memset(bridge, 0, sizeof(*bridge));

    bridge->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    furi_check(bridge->mutex != NULL);
    bridge->tx_sem = furi_semaphore_alloc(1U, 1U);
    furi_check(bridge->tx_sem != NULL);

    return bridge;
}

void ramses_usb_bridge_free(RamsesUsbBridge* bridge) {
    if(!bridge) {
        return;
    }
    ramses_usb_bridge_disable(bridge);
    if(bridge->tx_sem) {
        furi_semaphore_free(bridge->tx_sem);
        bridge->tx_sem = NULL;
    }
    if(bridge->mutex) {
        furi_mutex_free(bridge->mutex);
        bridge->mutex = NULL;
    }
    free(bridge);
}

void ramses_usb_bridge_set_tx_callback(
    RamsesUsbBridge* bridge,
    RamsesUsbTxCallback cb,
    void* context) {
    if(!bridge) {
        return;
    }
    furi_mutex_acquire(bridge->mutex, FuriWaitForever);
    bridge->tx_cb = cb;
    bridge->tx_cb_ctx = context;
    furi_mutex_release(bridge->mutex);
}

bool ramses_usb_bridge_enable(RamsesUsbBridge* bridge) {
    if(!bridge) {
        return false;
    }

    furi_mutex_acquire(bridge->mutex, FuriWaitForever);
    if(bridge->enabled) {
        furi_mutex_release(bridge->mutex);
        return true;
    }

    bridge->prev_usb_if = furi_hal_usb_get_config();
    furi_hal_usb_unlock();
    if(!furi_hal_usb_set_config(&usb_cdc_dual, NULL)) {
        furi_mutex_release(bridge->mutex);
        return false;
    }

    /* Reset TX semaphore to 1 (ready to send) */
    while(furi_semaphore_acquire(bridge->tx_sem, 0U) == FuriStatusOk) {
    }
    furi_semaphore_release(bridge->tx_sem);

    bridge->enabled = true;
    bridge->connected =
        ((furi_hal_cdc_get_ctrl_line_state(USB_CDC_IF_NUM) & CdcCtrlLineDTR) != 0U);

    bridge->worker =
        furi_thread_alloc_ex("RamsesUsbBridge", 2048U, ramses_usb_worker, bridge);
    furi_thread_start(bridge->worker);
    furi_hal_cdc_set_callbacks(USB_CDC_IF_NUM, &k_cdc_callbacks, bridge);

    furi_mutex_release(bridge->mutex);
    return true;
}

void ramses_usb_bridge_disable(RamsesUsbBridge* bridge) {
    if(!bridge) {
        return;
    }

    FuriThread* worker_to_join = NULL;
    furi_mutex_acquire(bridge->mutex, FuriWaitForever);
    if(bridge->enabled) {
        bridge->enabled = false;
        bridge->connected = false;
        furi_hal_cdc_set_callbacks(USB_CDC_IF_NUM, NULL, NULL);

        worker_to_join = bridge->worker;
        bridge->worker = NULL;
        if(worker_to_join) {
            FuriThreadId tid = furi_thread_get_id(worker_to_join);
            if(tid) {
                furi_thread_flags_set(tid, USB_FLAG_STOP);
            }
        }
    }
    furi_mutex_release(bridge->mutex);

    if(worker_to_join) {
        furi_thread_join(worker_to_join);
        furi_thread_free(worker_to_join);
    }

    furi_mutex_acquire(bridge->mutex, FuriWaitForever);
    if(bridge->prev_usb_if) {
        furi_hal_usb_unlock();
        furi_hal_usb_set_config(bridge->prev_usb_if, NULL);
        bridge->prev_usb_if = NULL;
    }
    furi_mutex_release(bridge->mutex);
}

void ramses_usb_bridge_send_packet(RamsesUsbBridge* bridge, const RamsesPacket* pkt) {
    if(!bridge || !pkt) {
        return;
    }

    char line[RAMSES_LOG_LINE_LEN + 4U];
    size_t n = ramses_format_log_line(pkt, line, RAMSES_LOG_LINE_LEN);
    if(n == 0U || n + 2U >= sizeof(line)) {
        return;
    }
    line[n++] = '\r';
    line[n++] = '\n';
    line[n] = '\0';

    furi_mutex_acquire(bridge->mutex, FuriWaitForever);
    if(bridge->enabled && bridge->connected) {
        usb_send_raw_locked(bridge, line, n);
        bridge->lines_to_host++;
    }
    furi_mutex_release(bridge->mutex);
}

void ramses_usb_bridge_get_status(RamsesUsbBridge* bridge, RamsesUsbBridgeStatus* out_status) {
    if(!bridge || !out_status) {
        return;
    }
    memset(out_status, 0, sizeof(*out_status));

    furi_mutex_acquire(bridge->mutex, FuriWaitForever);
    out_status->enabled = bridge->enabled;
    out_status->connected = bridge->connected;
    out_status->lines_to_host = bridge->lines_to_host;
    out_status->tx_from_host = bridge->tx_from_host;
    furi_mutex_release(bridge->mutex);
}
