/**
 * @file cc1101_ramses.c
 * @brief Low-level CC1101 SPI register configuration and hardware packet-engine
 *        RX/TX FIFO driver for RAMSES-II on Flipper Zero.
 *
 * Uses Flipper Zero's public furi_hal_spi / furi_hal_subghz / furi_hal_gpio APIs
 * and lib/drivers/cc1101_regs.h so the .fap builds cleanly with standard ufbt/fbt.
 *
 * Important hardware note:
 * On Flipper Zero's internal CC1101, GDO2 (CC1101_IOCFG2) drives the onboard RF
 * antenna band switch. We call furi_hal_subghz_set_frequency_and_path(868300000)
 * to lock the 868 MHz RF path and never overwrite IOCFG2 on the internal radio.
 * On external CC1101 modules (CS=PA4, GDO0=PB2), IOCFG2 is configured as a
 * sync-word indicator (0x06) for bench diagnostics.
 */

#include "cc1101_ramses.h"

#include <furi_hal_cortex.h>
#include <furi_hal_gpio.h>
#include <furi_hal_region.h>
#include <furi_hal_resources.h>
#include <furi_hal_spi.h>
#include <furi_hal_spi_config.h>
#include <furi_hal_subghz.h>
#include <lib/drivers/cc1101_regs.h>

#include <string.h>

#define TAG "Cc1101Ramses"

/* Worker thread wakeup flags */
#define WORKER_FLAG_STOP (1UL << 0)
#define WORKER_FLAG_GDO0 (1UL << 1)

/* CC1101 MARCSTATE values */
#define MARCSTATE_IDLE             0x01U
#define MARCSTATE_RX               0x0DU
#define MARCSTATE_RXFIFO_OVERFLOW  0x11U
#define MARCSTATE_TX               0x13U
#define MARCSTATE_TXFIFO_UNDERFLOW 0x16U

/* FIFO parameters */
#define CC1101_FIFO_SIZE         64U
#define CC1101_RX_FIFOTHR_REG    0x01U /* RX FIFO threshold = 8 bytes */
#define CC1101_TX_FIFOTHR_REG    0x07U /* TX FIFO threshold = 33 bytes */
#define CC1101_SPI_TIMEOUT_MS    250U
#define CC1101_MISO_TIMEOUT_US   10000U
#define CC1101_STATE_TIMEOUT_US  20000U
#define CC1101_FRAME_TIMEOUT_MS  80U /* Max duration of a RAMSES-II frame at 38.4 kbaud */

/*
 * RAMSES-II CC1101 register profile (26 MHz crystal, evofw3 compatible):
 * - Center freq: 868.299866 MHz (FREQ2=0x21, FREQ1=0x65, FREQ0=0x6A)
 * - Modulation:  2-GFSK (MDMCFG2.MOD_FORMAT=001), 16/16 sync word in RX (0x12)
 * - Deviation:   50.78 kHz (DEVIATN=0x50: E=5, M=0)
 * - RX filter:   203.1 kHz (MDMCFG4=0x8A: CHANBW_E=2, CHANBW_M=0, DRATE_E=10)
 * - Symbol rate: 38,383.5 baud (MDMCFG4[3:0]=0xA, MDMCFG3=0x83)
 * - Sync word:   0xFF 0x00 (matches 8N1 UART-framed RAMSES-II sync sequence)
 * - Packet mode: Normal FIFO, CRC off, infinite length (PKTCTRL0=0x02)
 */
typedef struct {
    uint8_t reg;
    uint8_t val;
} Cc1101RegPair;

static const Cc1101RegPair k_ramses_regs[] = {
    {CC1101_FIFOTHR, CC1101_RX_FIFOTHR_REG},
    {CC1101_SYNC1, RAMSES_SYNC_HI}, /* 0xFF */
    {CC1101_SYNC0, RAMSES_SYNC_LO}, /* 0x00 */
    {CC1101_PKTLEN, 0xFFU},
    {CC1101_PKTCTRL1, 0x00U},       /* No addr check, no appended status bytes */
    {CC1101_PKTCTRL0, 0x02U},       /* Hardware FIFO mode, infinite length, no CRC */
    {CC1101_ADDR, 0x00U},
    {CC1101_CHANNR, 0x00U},
    {CC1101_FSCTRL1, 0x06U},        /* IF = 152.3 kHz for ~203 kHz RX BW */
    {CC1101_FSCTRL0, 0x00U},
    {CC1101_FREQ2, 0x21U},          /* 868.300 MHz (26 MHz XOSC) */
    {CC1101_FREQ1, 0x65U},
    {CC1101_FREQ0, 0x6AU},
    {CC1101_MDMCFG4, 0x8AU},        /* BW = 203.1 kHz, DRATE_E = 10 */
    {CC1101_MDMCFG3, 0x83U},        /* DRATE_M = 131 -> 38,383.5 baud */
    {CC1101_MDMCFG2, 0x12U},        /* 2-GFSK, DC filter on, 16/16 sync word */
    {CC1101_MDMCFG1, 0x22U},        /* 4 preamble bytes, CHANSPC_E = 2 */
    {CC1101_MDMCFG0, 0xF8U},        /* Channel spacing ~199.95 kHz */
    {CC1101_DEVIATN, 0x50U},        /* ~50.78 kHz deviation (evofw3 spec) */
    {CC1101_MCSM2, 0x07U},
    {CC1101_MCSM1, 0x30U},          /* CCA always, return to IDLE after RX/TX */
    {CC1101_MCSM0, 0x18U},          /* Auto-calibrate IDLE->RX/TX, PO_TIMEOUT=64 */
    {CC1101_FOCCFG, 0x16U},         /* FOC loop gain 3K/K, limit +-BW/8 */
    {CC1101_BSCFG, 0x6CU},          /* Bit sync recovery */
    {CC1101_AGCCTRL2, 0x43U},       /* SmartRF / evofw3 AGC settings */
    {CC1101_AGCCTRL1, 0x40U},
    {CC1101_AGCCTRL0, 0x91U},
    {CC1101_FREND1, 0x56U},
    {CC1101_FREND0, 0x10U},         /* PA_POWER index 0 */
    {CC1101_FSCAL3, 0xE9U},
    {CC1101_FSCAL2, 0x2AU},
    {CC1101_FSCAL1, 0x00U},
    {CC1101_FSCAL0, 0x1FU},
    {CC1101_TEST2, 0x81U},
    {CC1101_TEST1, 0x35U},
    {CC1101_TEST0, 0x09U},
};

/* +10 dBm 868 MHz PA table matching evofw3 (0xC3) */
static const uint8_t k_ramses_patable[8] = {0xC3U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};

struct Cc1101Ramses {
    FuriMutex* mutex;
    FuriThread* worker;

    const FuriHalSpiBusHandle* spi_handle;
    const GpioPin* gdo0_pin;
    Cc1101RadioSource active_radio;

    bool running;
    bool radio_ready;
    bool ext_handle_inited;
    bool ext_detected;
    bool int_registered;

    uint8_t chip_partnum;
    uint8_t chip_version;
    volatile int16_t last_rssi_dbm;
    volatile uint8_t last_marcstate;
    volatile bool freq_locked;

    uint32_t rx_packets;
    uint32_t rx_errors;
    uint32_t tx_packets;

    Cc1101RamsesRxCallback rx_cb;
    void* rx_cb_ctx;

    RamsesRxStream rx_stream;
};

/* ---- Low-level SPI helpers (caller MUST hold spi_acquire) ---- */

static bool spi_wait_miso_low(const FuriHalSpiBusHandle* handle) {
    FuriHalCortexTimer timer = furi_hal_cortex_timer_get(CC1101_MISO_TIMEOUT_US);
    while(furi_hal_gpio_read(handle->miso)) {
        if(furi_hal_cortex_timer_is_expired(timer)) {
            return false;
        }
    }
    return true;
}

static bool spi_trx(
    const FuriHalSpiBusHandle* handle,
    const uint8_t* tx,
    uint8_t* rx,
    size_t len) {
    if(!spi_wait_miso_low(handle)) {
        return false;
    }
    return furi_hal_spi_bus_trx(handle, tx, rx, len, CC1101_SPI_TIMEOUT_MS);
}

static bool cc_strobe_locked(const FuriHalSpiBusHandle* handle, uint8_t strobe, uint8_t* status) {
    uint8_t tx[1] = {strobe};
    uint8_t rx[1] = {0xFFU};
    if(!spi_trx(handle, tx, rx, 1U)) {
        return false;
    }
    if(status) {
        *status = rx[0];
    }
    return ((rx[0] & 0x80U) == 0U);
}

static bool cc_write_reg_locked(const FuriHalSpiBusHandle* handle, uint8_t reg, uint8_t val) {
    uint8_t tx[2] = {reg, val};
    uint8_t rx[2] = {0xFFU, 0xFFU};
    if(!spi_trx(handle, tx, rx, 2U)) {
        return false;
    }
    return (((rx[0] | rx[1]) & 0x80U) == 0U);
}

static bool cc_read_reg_locked(const FuriHalSpiBusHandle* handle, uint8_t reg, uint8_t* out_val) {
    uint8_t tx[2] = {(uint8_t)(reg | CC1101_READ), 0x00U};
    uint8_t rx[2] = {0xFFU, 0x00U};
    if(!spi_trx(handle, tx, rx, 2U)) {
        return false;
    }
    if((rx[0] & 0x80U) != 0U) {
        return false;
    }
    *out_val = rx[1];
    return true;
}

/* Safe double-read for CC1101 status registers per TI errata SWRS061 */
static bool cc_read_status_locked(const FuriHalSpiBusHandle* handle, uint8_t status_reg, uint8_t* out) {
    uint8_t addr = (uint8_t)(status_reg | CC1101_BURST);
    uint8_t v1 = 0U;
    uint8_t v2 = 0U;
    if(!cc_read_reg_locked(handle, addr, &v1)) {
        return false;
    }
    for(uint8_t attempt = 0U; attempt < 4U; attempt++) {
        if(!cc_read_reg_locked(handle, addr, &v2)) {
            return false;
        }
        if(v1 == v2) {
            *out = v2;
            return true;
        }
        v1 = v2;
    }
    *out = v2;
    return true;
}

static bool cc_write_patable_locked(const FuriHalSpiBusHandle* handle, const uint8_t pa[8]) {
    uint8_t tx[9];
    uint8_t rx[9];
    tx[0] = (uint8_t)(CC1101_PATABLE | CC1101_BURST);
    memcpy(&tx[1], pa, 8U);
    memset(rx, 0xFFU, sizeof(rx));
    if(!spi_trx(handle, tx, rx, sizeof(tx))) {
        return false;
    }
    return ((rx[0] & 0x80U) == 0U);
}

static bool cc_read_fifo_locked(const FuriHalSpiBusHandle* handle, uint8_t* dst, uint8_t len) {
    if(len == 0U || len > CC1101_FIFO_SIZE) {
        return false;
    }
    uint8_t tx[CC1101_FIFO_SIZE + 1U];
    uint8_t rx[CC1101_FIFO_SIZE + 1U];
    memset(tx, 0x00U, (size_t)len + 1U);
    tx[0] = (uint8_t)(CC1101_FIFO | CC1101_READ | CC1101_BURST);
    if(!spi_trx(handle, tx, rx, (size_t)len + 1U)) {
        return false;
    }
    memcpy(dst, &rx[1], len);
    return true;
}

static bool cc_write_fifo_locked(const FuriHalSpiBusHandle* handle, const uint8_t* src, uint8_t len) {
    if(len == 0U || len > CC1101_FIFO_SIZE) {
        return false;
    }
    uint8_t tx[CC1101_FIFO_SIZE + 1U];
    uint8_t rx[CC1101_FIFO_SIZE + 1U];
    tx[0] = (uint8_t)(CC1101_FIFO | CC1101_BURST);
    memcpy(&tx[1], src, len);
    return spi_trx(handle, tx, rx, (size_t)len + 1U);
}

static bool cc_wait_marcstate_locked(
    const FuriHalSpiBusHandle* handle,
    uint8_t expected,
    uint32_t timeout_us) {
    FuriHalCortexTimer timer = furi_hal_cortex_timer_get(timeout_us);
    while(!furi_hal_cortex_timer_is_expired(timer)) {
        uint8_t ms = 0U;
        if(cc_read_status_locked(handle, CC1101_STATUS_MARCSTATE, &ms)) {
            if((ms & 0x1FU) == expected) {
                return true;
            }
        }
    }
    return false;
}

static int16_t cc_rssi_raw_to_dbm(uint8_t raw) {
    if(raw >= 128U) {
        return (int16_t)(((int16_t)raw - 256) / 2 - 74);
    }
    return (int16_t)((int16_t)raw / 2 - 74);
}

/* ---- GDO0 EXTI callback (runs in ISR context: never touch SPI here!) ---- */

static void cc1101_gdo0_isr(void* ctx) {
    Cc1101Ramses* radio = (Cc1101Ramses*)ctx;
    if(radio && radio->worker) {
        FuriThreadId tid = furi_thread_get_id(radio->worker);
        if(tid) {
            furi_thread_flags_set(tid, WORKER_FLAG_GDO0);
        }
    }
}

/* ---- Internal radio configuration / teardown helpers ---- */

static void cc1101_detach_gdo0(Cc1101Ramses* radio) {
    if(radio->int_registered && radio->gdo0_pin) {
        furi_hal_gpio_disable_int_callback(radio->gdo0_pin);
        furi_hal_gpio_remove_int_callback(radio->gdo0_pin);
        furi_hal_gpio_init(radio->gdo0_pin, GpioModeAnalog, GpioPullNo, GpioSpeedLow);
        radio->int_registered = false;
    }
}

static void cc1101_attach_gdo0(Cc1101Ramses* radio) {
    if(!radio->gdo0_pin || radio->int_registered) {
        return;
    }
    furi_hal_gpio_init(radio->gdo0_pin, GpioModeInterruptRiseFall, GpioPullNo, GpioSpeedHigh);
    furi_hal_gpio_add_int_callback(radio->gdo0_pin, cc1101_gdo0_isr, radio);
    radio->int_registered = true;
}

static bool cc1101_enter_rx_locked(Cc1101Ramses* radio) {
    const FuriHalSpiBusHandle* h = radio->spi_handle;
    furi_hal_spi_acquire(h);

    bool ok = cc_strobe_locked(h, CC1101_STROBE_SIDLE, NULL);
    if(ok) {
        ok = cc_wait_marcstate_locked(h, MARCSTATE_IDLE, CC1101_STATE_TIMEOUT_US);
    }
    if(ok) {
        ok = cc_strobe_locked(h, CC1101_STROBE_SFRX, NULL);
    }
    if(ok) {
        /* RX mode: 2-GFSK + 16/16 sync word (0xFF 0x00), GDO0 = RX FIFO threshold */
        ok = cc_write_reg_locked(h, CC1101_MDMCFG2, 0x12U) &&
             cc_write_reg_locked(h, CC1101_FIFOTHR, CC1101_RX_FIFOTHR_REG) &&
             cc_write_reg_locked(h, CC1101_IOCFG0, CC1101IocfgRxFifoThreshold) &&
             cc_strobe_locked(h, CC1101_STROBE_SRX, NULL) &&
             cc_wait_marcstate_locked(h, MARCSTATE_RX, CC1101_STATE_TIMEOUT_US);
    }

    uint8_t ms = 0U;
    if(ok && cc_read_status_locked(h, CC1101_STATUS_MARCSTATE, &ms)) {
        radio->last_marcstate = ms & 0x1FU;
        radio->freq_locked = (radio->last_marcstate == MARCSTATE_RX);
    } else {
        radio->freq_locked = false;
    }

    furi_hal_spi_release(h);
    ramses_rx_stream_reset(&radio->rx_stream);
    return ok;
}

static bool cc1101_configure_hardware(Cc1101Ramses* radio, Cc1101RadioSource source) {
    if(source == Cc1101RadioInternal) {
        radio->spi_handle = &furi_hal_spi_bus_handle_subghz;
        radio->gdo0_pin = furi_hal_subghz_get_data_gpio();

        /* Reset internal radio and lock onboard 868 MHz RF switch path (sets IOCFG2!) */
        furi_hal_subghz_reset();
        furi_hal_subghz_set_frequency_and_path(CC1101_RAMSES_FREQ_HZ);
    } else {
        radio->spi_handle = &furi_hal_spi_bus_handle_external;
        radio->gdo0_pin = &gpio_ext_pb2;

        if(!radio->ext_handle_inited) {
            furi_hal_spi_bus_handle_init(radio->spi_handle);
            radio->ext_handle_inited = true;
        }
    }

    const FuriHalSpiBusHandle* h = radio->spi_handle;
    furi_hal_spi_acquire(h);

    bool ok = true;
    if(source == Cc1101RadioExternal) {
        ok = cc_strobe_locked(h, CC1101_STROBE_SRES, NULL);
    }

    uint8_t part = 0U;
    uint8_t ver = 0U;
    if(ok) {
        ok = cc_read_status_locked(h, CC1101_STATUS_PARTNUM, &part) &&
             cc_read_status_locked(h, CC1101_STATUS_VERSION, &ver);
    }

    /* Validate CC1101 silicon signature (VERSION is 0x04 or 0x14; never 0x00 or 0xFF) */
    if(ok && (ver == 0x00U || ver == 0xFFU)) {
        ok = false;
    }

    if(ok) {
        radio->chip_partnum = part;
        radio->chip_version = ver;
        if(source == Cc1101RadioExternal) {
            radio->ext_detected = true;
        }

        /* Write RAMSES-II register table (note: IOCFG2 is intentionally omitted!) */
        for(size_t i = 0U; i < (sizeof(k_ramses_regs) / sizeof(k_ramses_regs[0])) && ok; i++) {
            ok = cc_write_reg_locked(h, k_ramses_regs[i].reg, k_ramses_regs[i].val);
        }

        /* On external CC1101 only, expose Sync Word detect on GDO2 for bench probing */
        if(ok && source == Cc1101RadioExternal) {
            ok = cc_write_reg_locked(h, CC1101_IOCFG2, CC1101IocfgSyncWord);
        }

        if(ok) {
            ok = cc_write_patable_locked(h, k_ramses_patable);
        }

        /* Verify frequency registers & run synthesizer calibration */
        uint8_t f2 = 0U;
        uint8_t f1 = 0U;
        uint8_t f0 = 0U;
        if(ok) {
            ok = cc_read_reg_locked(h, CC1101_FREQ2, &f2) &&
                 cc_read_reg_locked(h, CC1101_FREQ1, &f1) &&
                 cc_read_reg_locked(h, CC1101_FREQ0, &f0) &&
                 (f2 == 0x21U && f1 == 0x65U && f0 == 0x6AU);
        }
        if(ok) {
            ok = cc_strobe_locked(h, CC1101_STROBE_SCAL, NULL) &&
                 cc_wait_marcstate_locked(h, MARCSTATE_IDLE, CC1101_STATE_TIMEOUT_US);
        }
    }

    furi_hal_spi_release(h);

    if(!ok) {
        if(source == Cc1101RadioExternal) {
            radio->ext_detected = false;
            if(radio->ext_handle_inited) {
                furi_hal_spi_bus_handle_deinit(&furi_hal_spi_bus_handle_external);
                radio->ext_handle_inited = false;
            }
        }
        return false;
    }

    radio->active_radio = source;
    cc1101_attach_gdo0(radio);

    if(!cc1101_enter_rx_locked(radio)) {
        cc1101_detach_gdo0(radio);
        return false;
    }

    radio->radio_ready = true;
    FURI_LOG_I(
        TAG,
        "CC1101 (%s) ready: part=0x%02X ver=0x%02X freq=868.300MHz",
        source == Cc1101RadioInternal ? "INT" : "EXT",
        (unsigned)part,
        (unsigned)ver);
    return true;
}

static void cc1101_shutdown_hardware(Cc1101Ramses* radio) {
    if(!radio->radio_ready && !radio->ext_handle_inited) {
        return;
    }

    cc1101_detach_gdo0(radio);

    if(radio->radio_ready && radio->spi_handle) {
        if(radio->active_radio == Cc1101RadioInternal) {
            /* Cleanly restore Flipper's internal CC1101 to isolated sleep state */
            furi_hal_spi_acquire(radio->spi_handle);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SIDLE, NULL);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SFRX, NULL);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SFTX, NULL);
            cc_write_reg_locked(radio->spi_handle, CC1101_IOCFG0, CC1101IocfgHighImpedance);
            furi_hal_spi_release(radio->spi_handle);

            furi_hal_subghz_set_path(FuriHalSubGhzPathIsolate);
            furi_hal_subghz_sleep();
        } else {
            furi_hal_spi_acquire(radio->spi_handle);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SIDLE, NULL);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SFRX, NULL);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SFTX, NULL);
            cc_write_reg_locked(radio->spi_handle, CC1101_IOCFG0, CC1101IocfgHighImpedance);
            cc_strobe_locked(radio->spi_handle, CC1101_STROBE_SPWD, NULL);
            furi_hal_spi_release(radio->spi_handle);
        }
    }

    if(radio->ext_handle_inited) {
        furi_hal_spi_bus_handle_deinit(&furi_hal_spi_bus_handle_external);
        radio->ext_handle_inited = false;
    }

    radio->radio_ready = false;
    radio->freq_locked = false;
    radio->last_marcstate = MARCSTATE_IDLE;
}

/* ---- RX Worker Thread ---- */

static int32_t cc1101_ramses_worker(void* ctx) {
    Cc1101Ramses* radio = (Cc1101Ramses*)ctx;
    bool in_frame = false;
    uint32_t frame_start_tick = 0U;
    uint32_t last_rssi_tick = 0U;
    int16_t frame_rssi_dbm = -100;

    while(true) {
        /* Poll quickly while actively draining a frame; otherwise sleep on GDO0 EXTI */
        uint32_t wait_ticks = in_frame ? furi_ms_to_ticks(2U) : furi_ms_to_ticks(50U);
        uint32_t flags = furi_thread_flags_wait(
            WORKER_FLAG_STOP | WORKER_FLAG_GDO0, FuriFlagWaitAny, wait_ticks);

        if((flags & FuriFlagError) == 0U && (flags & WORKER_FLAG_STOP) != 0U) {
            break;
        }

        if(furi_mutex_acquire(radio->mutex, furi_ms_to_ticks(20U)) != FuriStatusOk) {
            continue;
        }

        if(!radio->running || !radio->radio_ready || !radio->spi_handle) {
            furi_mutex_release(radio->mutex);
            continue;
        }

        const FuriHalSpiBusHandle* h = radio->spi_handle;
        uint8_t rx_buf[CC1101_FIFO_SIZE];
        uint8_t rx_count = 0U;
        bool overflow = false;
        uint8_t marc = 0U;
        uint8_t rssi_raw = 0U;

        furi_hal_spi_acquire(h);
        uint8_t rxbytes_reg = 0U;
        if(cc_read_status_locked(h, CC1101_STATUS_RXBYTES, &rxbytes_reg)) {
            overflow = ((rxbytes_reg & 0x80U) != 0U);
            rx_count = rxbytes_reg & 0x7FU;
            if(rx_count > CC1101_FIFO_SIZE) {
                rx_count = CC1101_FIFO_SIZE;
            }
        }

        if(rx_count > 0U && !overflow) {
            /* Capture live RSSI when frame bytes first appear */
            if(!in_frame && cc_read_status_locked(h, CC1101_STATUS_RSSI, &rssi_raw)) {
                frame_rssi_dbm = cc_rssi_raw_to_dbm(rssi_raw);
                radio->last_rssi_dbm = frame_rssi_dbm;
            }
            if(!cc_read_fifo_locked(h, rx_buf, rx_count)) {
                rx_count = 0U;
                overflow = true;
            }
        }

        /* Periodically sample noise-floor RSSI & MARCSTATE when idle */
        uint32_t now = furi_get_tick();
        if(!in_frame && (now - last_rssi_tick) >= furi_ms_to_ticks(250U)) {
            last_rssi_tick = now;
            if(cc_read_status_locked(h, CC1101_STATUS_RSSI, &rssi_raw)) {
                radio->last_rssi_dbm = cc_rssi_raw_to_dbm(rssi_raw);
            }
            if(cc_read_status_locked(h, CC1101_STATUS_MARCSTATE, &marc)) {
                radio->last_marcstate = marc & 0x1FU;
                radio->freq_locked = (radio->last_marcstate == MARCSTATE_RX);
            }
        }
        furi_hal_spi_release(h);

        bool need_rearm = false;
        RamsesPacket decoded_pkt;
        bool pkt_ready = false;

        if(overflow) {
            radio->rx_errors++;
            need_rearm = true;
        } else if(rx_count > 0U) {
            if(!in_frame) {
                in_frame = true;
                frame_start_tick = now;
            }
            RamsesStreamStatus st = ramses_rx_stream_feed(
                &radio->rx_stream, rx_buf, rx_count, frame_rssi_dbm, &decoded_pkt);
            if(st == RamsesStreamPacketReady) {
                radio->rx_packets++;
                pkt_ready = true;
                need_rearm = true;
            } else if(st == RamsesStreamError) {
                radio->rx_errors++;
                need_rearm = true;
            }
        } else if(in_frame && (now - frame_start_tick) >= furi_ms_to_ticks(CC1101_FRAME_TIMEOUT_MS)) {
            radio->rx_errors++;
            need_rearm = true;
        }

        if(need_rearm || radio->last_marcstate == MARCSTATE_RXFIFO_OVERFLOW ||
           radio->last_marcstate == MARCSTATE_IDLE) {
            in_frame = false;
            cc1101_enter_rx_locked(radio);
        }

        Cc1101RamsesRxCallback cb = radio->rx_cb;
        void* cb_ctx = radio->rx_cb_ctx;
        furi_mutex_release(radio->mutex);

        /* Deliver validated packet outside radio mutex so GUI/storage never blocks RX */
        if(pkt_ready && cb) {
            cb(&decoded_pkt, cb_ctx);
        }
    }

    return 0;
}

/* ---- Public API ---- */

Cc1101Ramses* cc1101_ramses_alloc(void) {
    Cc1101Ramses* radio = (Cc1101Ramses*)malloc(sizeof(Cc1101Ramses));
    furi_check(radio != NULL);
    memset(radio, 0, sizeof(*radio));

    radio->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    furi_check(radio->mutex != NULL);
    radio->last_rssi_dbm = -110;
    ramses_rx_stream_reset(&radio->rx_stream);

    return radio;
}

void cc1101_ramses_free(Cc1101Ramses* radio) {
    if(!radio) {
        return;
    }
    cc1101_ramses_stop(radio);
    if(radio->mutex) {
        furi_mutex_free(radio->mutex);
        radio->mutex = NULL;
    }
    free(radio);
}

void cc1101_ramses_set_rx_callback(
    Cc1101Ramses* radio,
    Cc1101RamsesRxCallback callback,
    void* context) {
    if(!radio) {
        return;
    }
    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    radio->rx_cb = callback;
    radio->rx_cb_ctx = context;
    furi_mutex_release(radio->mutex);
}

bool cc1101_ramses_start(Cc1101Ramses* radio, Cc1101RadioSource source) {
    if(!radio) {
        return false;
    }

    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    if(radio->running) {
        furi_mutex_release(radio->mutex);
        return true;
    }

    bool ok = cc1101_configure_hardware(radio, source);
    if(ok) {
        radio->running = true;
        radio->worker = furi_thread_alloc_ex(
            "RamsesRadioWorker", 2048U, cc1101_ramses_worker, radio);
        furi_thread_set_priority(radio->worker, FuriThreadPriorityHigh);
        furi_thread_start(radio->worker);
    }
    furi_mutex_release(radio->mutex);
    return ok;
}

void cc1101_ramses_stop(Cc1101Ramses* radio) {
    if(!radio) {
        return;
    }

    FuriThread* worker_to_join = NULL;
    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    if(radio->running) {
        radio->running = false;
        worker_to_join = radio->worker;
        radio->worker = NULL;
        if(worker_to_join) {
            FuriThreadId tid = furi_thread_get_id(worker_to_join);
            if(tid) {
                furi_thread_flags_set(tid, WORKER_FLAG_STOP);
            }
        }
    }
    furi_mutex_release(radio->mutex);

    if(worker_to_join) {
        furi_thread_join(worker_to_join);
        furi_thread_free(worker_to_join);
    }

    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    cc1101_shutdown_hardware(radio);
    furi_mutex_release(radio->mutex);
}

bool cc1101_ramses_switch_radio(Cc1101Ramses* radio, Cc1101RadioSource target) {
    if(!radio) {
        return false;
    }

    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    if(radio->radio_ready && radio->active_radio == target) {
        furi_mutex_release(radio->mutex);
        return true;
    }

    cc1101_shutdown_hardware(radio);
    bool ok = cc1101_configure_hardware(radio, target);
    if(!ok && target == Cc1101RadioExternal) {
        /* Fallback cleanly to internal CC1101 so monitoring remains operational */
        cc1101_configure_hardware(radio, Cc1101RadioInternal);
    }
    furi_mutex_release(radio->mutex);
    return ok;
}

Cc1101TxResult cc1101_ramses_transmit(Cc1101Ramses* radio, const RamsesPacket* pkt) {
    if(!radio || !pkt) {
        return Cc1101TxError;
    }

    /* Enforce regional RF policy before keying transmitter */
    if(!furi_hal_region_is_frequency_allowed(CC1101_RAMSES_FREQ_HZ)) {
        return Cc1101TxRegionBlocked;
    }

    uint8_t ota_buf[RAMSES_MAX_OTA_BYTES];
    size_t ota_len = ramses_packet_serialize_ota(pkt, ota_buf, sizeof(ota_buf));
    if(ota_len == 0U) {
        return Cc1101TxError;
    }

    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    if(!radio->radio_ready || !radio->spi_handle) {
        furi_mutex_release(radio->mutex);
        return Cc1101TxNotReady;
    }

    const FuriHalSpiBusHandle* h = radio->spi_handle;
    bool ok = true;

    /* Pause GDO0 RX interrupts while we stream the TX FIFO deterministically */
    if(radio->int_registered && radio->gdo0_pin) {
        furi_hal_gpio_disable_int_callback(radio->gdo0_pin);
    }

    furi_hal_spi_acquire(h);
    ok = cc_strobe_locked(h, CC1101_STROBE_SIDLE, NULL) &&
         cc_wait_marcstate_locked(h, MARCSTATE_IDLE, CC1101_STATE_TIMEOUT_US) &&
         cc_strobe_locked(h, CC1101_STROBE_SFTX, NULL);

    if(ok) {
        /*
         * TX mode: 2-GFSK without hardware preamble/sync (MDMCFG2=0x10) because
         * ota_buf already carries exact 8N1-packed evofw3 preamble + 0xFF 0x00 +
         * 0x33 0x55 0x53 header. Use fixed length if <= 255 bytes so CC1101 exits
         * TX automatically on the exact final byte without TXFIFO_UNDERFLOW.
         */
        bool use_fixed = (ota_len <= 255U);
        ok = cc_write_reg_locked(h, CC1101_MDMCFG2, 0x10U) &&
             cc_write_reg_locked(h, CC1101_FIFOTHR, CC1101_TX_FIFOTHR_REG) &&
             cc_write_reg_locked(h, CC1101_IOCFG0, CC1101IocfgTxFifoThreshold) &&
             cc_write_reg_locked(h, CC1101_PKTCTRL0, use_fixed ? 0x00U : 0x02U) &&
             cc_write_reg_locked(h, CC1101_PKTLEN, use_fixed ? (uint8_t)ota_len : 0xFFU);
    }

    size_t sent = 0U;
    if(ok) {
        /* Prime TX FIFO with up to 60 bytes before strobing STX */
        uint8_t chunk = (ota_len > 60U) ? 60U : (uint8_t)ota_len;
        ok = cc_write_fifo_locked(h, ota_buf, chunk);
        if(ok) {
            sent = chunk;
            ok = cc_strobe_locked(h, CC1101_STROBE_STX, NULL);
        }
    }

    /* Stream remaining bytes as TX FIFO drains below threshold */
    FuriHalCortexTimer tx_deadline = furi_hal_cortex_timer_get(150000U); /* 150 ms max */
    while(ok && sent < ota_len) {
        if(furi_hal_cortex_timer_is_expired(tx_deadline)) {
            ok = false;
            break;
        }
        uint8_t txbytes_reg = 0U;
        if(!cc_read_status_locked(h, CC1101_STATUS_TXBYTES, &txbytes_reg)) {
            ok = false;
            break;
        }
        if((txbytes_reg & 0x80U) != 0U) {
            /* TXFIFO underflow */
            ok = false;
            break;
        }
        uint8_t in_fifo = txbytes_reg & 0x7FU;
        if(in_fifo < 32U) {
            uint8_t space = (uint8_t)(60U - in_fifo);
            size_t rem = ota_len - sent;
            uint8_t chunk = (rem < (size_t)space) ? (uint8_t)rem : space;
            if(!cc_write_fifo_locked(h, &ota_buf[sent], chunk)) {
                ok = false;
                break;
            }
            sent += chunk;
        } else {
            furi_hal_cortex_delay_us(200U);
        }
    }

    /* Wait for final byte to leave PA and return to IDLE */
    if(ok) {
        if(ota_len <= 255U) {
            ok = cc_wait_marcstate_locked(h, MARCSTATE_IDLE, 100000U);
        } else {
            while(!furi_hal_cortex_timer_is_expired(tx_deadline)) {
                uint8_t txbytes_reg = 0U;
                if(cc_read_status_locked(h, CC1101_STATUS_TXBYTES, &txbytes_reg) &&
                   (txbytes_reg & 0x7FU) == 0U) {
                    break;
                }
                furi_hal_cortex_delay_us(200U);
            }
            cc_strobe_locked(h, CC1101_STROBE_SIDLE, NULL);
        }
    }

    /* Restore infinite packet mode register for RX */
    cc_write_reg_locked(h, CC1101_PKTCTRL0, 0x02U);
    cc_write_reg_locked(h, CC1101_PKTLEN, 0xFFU);
    cc_strobe_locked(h, CC1101_STROBE_SFTX, NULL);
    furi_hal_spi_release(h);

    if(ok) {
        radio->tx_packets++;
    }

    /* Re-arm hardware sync-word RX and re-enable GDO0 EXTI */
    cc1101_enter_rx_locked(radio);
    if(radio->int_registered && radio->gdo0_pin) {
        furi_hal_gpio_enable_int_callback(radio->gdo0_pin);
    }

    furi_mutex_release(radio->mutex);
    return ok ? Cc1101TxOk : Cc1101TxError;
}

void cc1101_ramses_get_status(Cc1101Ramses* radio, Cc1101RamsesStatus* out_status) {
    if(!radio || !out_status) {
        return;
    }
    memset(out_status, 0, sizeof(*out_status));

    furi_mutex_acquire(radio->mutex, FuriWaitForever);
    out_status->active_radio = radio->active_radio;
    out_status->radio_ready = radio->radio_ready;
    out_status->ext_detected = radio->ext_detected;
    out_status->freq_locked = radio->freq_locked;
    out_status->tx_allowed = furi_hal_region_is_frequency_allowed(CC1101_RAMSES_FREQ_HZ);
    out_status->frequency_hz = CC1101_RAMSES_FREQ_HZ;
    out_status->chip_partnum = radio->chip_partnum;
    out_status->chip_version = radio->chip_version;
    out_status->marcstate = radio->last_marcstate;
    out_status->rssi_dbm = radio->last_rssi_dbm;
    out_status->rx_packets = radio->rx_packets;
    out_status->rx_errors = radio->rx_errors;
    out_status->tx_packets = radio->tx_packets;
    furi_mutex_release(radio->mutex);
}
