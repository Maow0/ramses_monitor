/**
 * @file cc1101_ramses.h
 * @brief Low-level CC1101 Sub-GHz SPI driver and hardware packet-engine
 *        RX/TX FIFO worker for RAMSES-II (868.300 MHz +-50 kHz, 38.4 kbaud 2-GFSK).
 */

#pragma once

#include "ramses_protocol.h"

#include <furi.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Center frequency matching evofw3 / RAMSES-II (868.300 MHz) */
#define CC1101_RAMSES_FREQ_HZ            868300000UL
#define CC1101_RAMSES_FREQ_OFFSET_MAX_HZ 50000L

/** Radio hardware backend selection */
typedef enum {
    Cc1101RadioInternal = 0, /**< Flipper Zero onboard CC1101 */
    Cc1101RadioExternal = 1, /**< External CC1101 on GPIO SPI header (CS=PA4, GDO0=PB2) */
} Cc1101RadioSource;

/** Result of a packet transmission attempt */
typedef enum {
    Cc1101TxOk = 0,        /**< Transmitted successfully */
    Cc1101TxRegionBlocked, /**< Blocked by Flipper Zero regional RF policy */
    Cc1101TxNotReady,      /**< Radio not initialized or disconnected */
    Cc1101TxError,         /**< Serialization or FIFO/SPI timeout error */
} Cc1101TxResult;

/** Live radio diagnostic snapshot for the Radio Settings view */
typedef struct {
    Cc1101RadioSource active_radio;
    bool radio_ready;
    bool ext_detected;
    bool freq_locked;
    bool tx_allowed;
    uint32_t frequency_hz;
    int32_t freq_offset_hz;
    uint8_t chip_partnum;
    uint8_t chip_version;
    uint8_t marcstate;
    int16_t rssi_dbm;
    uint32_t rx_packets;
    uint32_t rx_errors;
    uint32_t tx_packets;
} Cc1101RamsesStatus;

/** Callback invoked from the radio worker thread whenever a valid packet is decoded */
typedef void (*Cc1101RamsesRxCallback)(const RamsesPacket* pkt, void* context);

typedef struct Cc1101Ramses Cc1101Ramses;

/** Allocate a CC1101 RAMSES-II radio controller instance */
Cc1101Ramses* cc1101_ramses_alloc(void);

/** Stop worker, release SPI/GPIO cleanly, restore radio to sleep, and free */
void cc1101_ramses_free(Cc1101Ramses* radio);

/** Register callback invoked on each validated RAMSES-II RX packet */
void cc1101_ramses_set_rx_callback(
    Cc1101Ramses* radio,
    Cc1101RamsesRxCallback callback,
    void* context);

/**
 * Initialize the selected CC1101 radio for RAMSES-II and start the RX worker thread.
 * If External is requested but not detected, returns false without corrupting Internal.
 */
bool cc1101_ramses_start(Cc1101Ramses* radio, Cc1101RadioSource source);

/** Stop RX worker thread and cleanly shut down / restore the active CC1101 */
void cc1101_ramses_stop(Cc1101Ramses* radio);

/**
 * Switch between Internal and External CC1101 at runtime.
 * If External is not detected, automatically falls back to Internal and returns false.
 */
bool cc1101_ramses_switch_radio(Cc1101Ramses* radio, Cc1101RadioSource target);

/**
 * Apply frequency fine-tuning offset in Hz (clamped to +-50 kHz) and re-calibrate PLL.
 */
bool cc1101_ramses_set_freq_offset(Cc1101Ramses* radio, int32_t offset_hz);

/**
 * Transmit a RAMSES-II packet via the CC1101 hardware TX FIFO, then re-arm RX.
 * Safe to call from GUI / main thread or USB bridge thread.
 */
Cc1101TxResult cc1101_ramses_transmit(Cc1101Ramses* radio, const RamsesPacket* pkt);

/** Read current frequency lock, noise-floor RSSI, and packet counters */
void cc1101_ramses_get_status(Cc1101Ramses* radio, Cc1101RamsesStatus* out_status);

#ifdef __cplusplus
}
#endif
