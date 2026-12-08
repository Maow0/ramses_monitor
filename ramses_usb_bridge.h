/**
 * @file ramses_usb_bridge.h
 * @brief Bidirectional evofw3-compatible USB CDC serial gateway (VCP channel 1)
 *        for streaming RAMSES-II packets directly to/from ramses_rf / Home Assistant.
 */

#pragma once

#include "ramses_protocol.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Callback invoked when the USB host sends a valid evofw3 TX packet line */
typedef void (*RamsesUsbTxCallback)(const RamsesPacket* pkt, void* context);

/** Snapshot of USB gateway state */
typedef struct {
    bool enabled;
    bool connected;
    uint32_t lines_to_host;
    uint32_t tx_from_host;
} RamsesUsbBridgeStatus;

typedef struct RamsesUsbBridge RamsesUsbBridge;

/** Allocate USB bridge controller (disabled until ramses_usb_bridge_enable) */
RamsesUsbBridge* ramses_usb_bridge_alloc(void);

/** Disable bridge, restore USB CDC configuration, and free */
void ramses_usb_bridge_free(RamsesUsbBridge* bridge);

/** Set callback invoked when host sends an evofw3 TX command line */
void ramses_usb_bridge_set_tx_callback(
    RamsesUsbBridge* bridge,
    RamsesUsbTxCallback cb,
    void* context);

/** Switch Flipper USB to dual-CDC and start evofw3 gateway on VCP channel 1 */
bool ramses_usb_bridge_enable(RamsesUsbBridge* bridge);

/** Stop VCP channel 1 gateway and restore prior USB CDC mode */
void ramses_usb_bridge_disable(RamsesUsbBridge* bridge);

/** Stream a decoded RAMSES-II packet to the USB host in evofw3 wire format */
void ramses_usb_bridge_send_packet(RamsesUsbBridge* bridge, const RamsesPacket* pkt);

/** Read current USB gateway status and counters */
void ramses_usb_bridge_get_status(RamsesUsbBridge* bridge, RamsesUsbBridgeStatus* out_status);

#ifdef __cplusplus
}
#endif
