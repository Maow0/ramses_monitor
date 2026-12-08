/**
 * @file ramses_protocol.h
 * @brief RAMSES-II 868 MHz telemetry protocol codec, Manchester LUTs,
 *        8N1 UART-over-FIFO framing, checksum validation, expanded opcode
 *        decoders, and evofw3 ASCII TX/RX formatting.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* RAMSES-II frame delimiters (after 8N1 UART deframing, per evofw3) */
#define RAMSES_PREAMBLE_BYTE 0x55U
#define RAMSES_SYNC_HI       0xFFU
#define RAMSES_SYNC_LO       0x00U
#define RAMSES_HDR_BYTE_0    0x33U
#define RAMSES_HDR_BYTE_1    0x55U
#define RAMSES_HDR_BYTE_2    0x53U
#define RAMSES_TRAILER_BYTE  0x35U

/* Protocol bounds */
#define RAMSES_MAX_PAYLOAD_LEN 64U
#define RAMSES_MAX_RAW_MSG_LEN 96U
#define RAMSES_MAX_MAN_BYTES   (RAMSES_MAX_RAW_MSG_LEN * 2U)
#define RAMSES_MAX_OTA_BYTES   300U /* Packed 8N1 FIFO stream upper bound */
#define RAMSES_NODE_ID_STR_LEN 10U  /* "XX:XXXXXX\0" */
#define RAMSES_SUMMARY_STR_LEN 64U
#define RAMSES_LOG_LINE_LEN    192U

/* Core & expanded RAMSES-II telemetry opcodes */
#define RAMSES_OPCODE_ZONE_NAME    0x0004U /* Zone ASCII name */
#define RAMSES_OPCODE_HEAT_DEMAND  0x0008U /* Relay / boiler heat demand */
#define RAMSES_OPCODE_BATTERY      0x1060U /* Device battery level */
#define RAMSES_OPCODE_DHW_TEMP     0x1260U /* Domestic hot water temp */
#define RAMSES_OPCODE_SYNC_CYCLE   0x1F09U /* Controller sync cycle */
#define RAMSES_OPCODE_PAIRING      0x1FC9U /* Node discovery / pairing */
#define RAMSES_OPCODE_FAN_SPEED    0x22F1U /* HVAC ventilation fan speed */
#define RAMSES_OPCODE_SETPOINT     0x2309U /* Zone target setpoint */
#define RAMSES_OPCODE_AMBIENT_TEMP 0x30C9U /* Zone ambient temperature */
#define RAMSES_OPCODE_ZONE_DEMAND  0x3150U /* Zone heat demand */
#define RAMSES_OPCODE_HVAC_STATUS  0x31DAU /* HVAC air quality / humidity / CO2 */
#define RAMSES_OPCODE_BOILER_STAT  0x3EF0U /* Boiler / actuator status */
#define RAMSES_OPCODE_ACTUATOR_MOD 0x3EF1U /* Actuator modulation cycle */

/* Sentinel for unavailable / faulted temperature sensor */
#define RAMSES_TEMP_UNAVAILABLE 0x7FFF

/* Header address/parameter presence bitflags (matching evofw3 message.c) */
#define RAMSES_FLAG_ADDR0  (1U << 0)
#define RAMSES_FLAG_ADDR1  (1U << 1)
#define RAMSES_FLAG_ADDR2  (1U << 2)
#define RAMSES_FLAG_PARAM0 (1U << 3)
#define RAMSES_FLAG_PARAM1 (1U << 4)

/** RAMSES-II frame verb / type (Header bits 5:4) */
typedef enum {
    RamsesFrameTypeRQ = 0x00, /**< Request */
    RamsesFrameTypeI = 0x01,  /**< Information / Telemetry */
    RamsesFrameTypeW = 0x02,  /**< Write */
    RamsesFrameTypeRP = 0x03, /**< Response */
} RamsesFrameType;

/** 24-bit RAMSES-II device address (6-bit class + 18-bit serial ID) */
typedef struct {
    uint8_t type; /**< Device class: 0..63 */
    uint32_t id;  /**< Serial number: 0..262143 */
    bool valid;   /**< True if address slot was present in frame */
} RamsesNodeId;

/** Decoded RAMSES-II packet */
typedef struct {
    RamsesFrameType type;
    uint8_t flags; /**< Combination of RAMSES_FLAG_* */
    RamsesNodeId addr[3];
    uint8_t param[2];
    uint16_t opcode;
    uint8_t payload_len;
    uint8_t payload[RAMSES_MAX_PAYLOAD_LEN];
    uint8_t checksum;
    int16_t rssi_dbm; /**< Measured RSSI in dBm */
    bool checksum_valid;
} RamsesPacket;

/** Decoded high-level telemetry values for supported opcodes */
typedef struct {
    uint16_t opcode;
    bool decoded;
    uint8_t zone_idx;
    uint8_t zone_count;
    int16_t temp_centic;   /**< 0.01 degC units (e.g., 1950 = 19.50 C) */
    bool temp_valid;
    uint8_t demand_raw;    /**< 0x00..0xC8 (0..200) */
    uint8_t demand_pct;    /**< 0..100% */
    bool demand_valid;
    uint8_t battery_pct;   /**< 0..100% */
    bool battery_low;
    bool battery_valid;
    uint16_t bind_opcode;  /**< First offered opcode in 0x1FC9 */
    RamsesNodeId bind_node;
    char label[20];
    char value_str[RAMSES_SUMMARY_STR_LEN];
} RamsesTelemetry;

/** Result of feeding raw CC1101 RX FIFO bytes into the incremental stream parser */
typedef enum {
    RamsesStreamContinue = 0, /**< Waiting for more FIFO bytes */
    RamsesStreamPacketReady,  /**< Complete, validated packet ready */
    RamsesStreamError,        /**< Framing, Manchester, or checksum error (re-arm RX) */
} RamsesStreamStatus;

/** Incremental RX stream decoder (8N1 bit deframer + header sync + Manchester + packet) */
typedef struct {
    /* 8N1 UART bit deframer state */
    uint8_t uart_state;
    uint8_t uart_bit_idx;
    uint8_t uart_byte;
    uint8_t sync_search_bytes;

    /* RAMSES frame state */
    uint8_t frame_state;
    uint32_t hdr_shift;
    uint8_t man_nibble_count;
    uint8_t current_byte;

    /* Decoded raw packet bytes (Header .. Checksum) */
    uint8_t raw_buf[RAMSES_MAX_RAW_MSG_LEN];
    uint8_t raw_len;
    uint8_t expected_total_len;
} RamsesRxStream;

/* ---- Node ID helpers ---- */

/** Encode a RamsesNodeId into 3 big-endian wire bytes */
void ramses_node_id_encode(const RamsesNodeId* node, uint8_t out[3]);

/** Decode 3 big-endian wire bytes into a RamsesNodeId */
void ramses_node_id_decode(const uint8_t in[3], RamsesNodeId* node);

/** Format a RamsesNodeId as "XX:XXXXXX" (or "--:------" if invalid) */
void ramses_node_id_format(const RamsesNodeId* node, char* out, size_t out_size);

/** Parse a "XX:XXXXXX" string into a RamsesNodeId. Returns true on success. */
bool ramses_node_id_parse(const char* str, RamsesNodeId* node);

/** Compare two RamsesNodeId values for equality */
bool ramses_node_id_equal(const RamsesNodeId* a, const RamsesNodeId* b);

/** Return short device class tag for a RAMSES-II 6-bit device type (e.g., "CTL", "TRV") */
const char* ramses_device_class_name(uint8_t dev_type);

/** Return the primary source address (ADDR0, falling back to ADDR2) */
RamsesNodeId ramses_packet_get_src(const RamsesPacket* pkt);

/** Return the primary destination address (ADDR1, falling back to ADDR2) */
RamsesNodeId ramses_packet_get_dst(const RamsesPacket* pkt);

/* ---- Manchester encoding / decoding (evofw3 compatible) ---- */

/** Encode 4-bit big-endian nibble into 8-bit little-endian Manchester symbol */
uint8_t ramses_manchester_encode_nibble(uint8_t nibble);

/** Check whether an 8-bit symbol is a valid RAMSES-II Manchester byte */
bool ramses_manchester_is_valid(uint8_t symbol);

/** Decode an 8-bit Manchester symbol into a 4-bit nibble (0xFF if invalid) */
uint8_t ramses_manchester_decode_byte(uint8_t symbol);

/* ---- Packet checksum, parsing, and serialization ---- */

/** Compute 8-bit two's-complement checksum over data[0..len-1] */
uint8_t ramses_compute_checksum(const uint8_t* data, size_t len);

/** Verify checksum over complete packet bytes data[0..len-1] (including trailing csum) */
bool ramses_verify_checksum(const uint8_t* data, size_t len);

/** Parse a Manchester-decoded raw RAMSES-II packet buffer into RamsesPacket */
bool ramses_packet_parse(const uint8_t* raw, size_t raw_len, int16_t rssi_dbm, RamsesPacket* out);

/**
 * Serialize a RamsesPacket into raw (pre-Manchester) message bytes including checksum.
 * Returns number of bytes written, or 0 on error.
 */
size_t ramses_packet_serialize_raw(const RamsesPacket* pkt, uint8_t* out, size_t out_cap);

/**
 * Serialize a RamsesPacket into a complete over-the-air 8N1-packed CC1101 TX FIFO
 * byte stream: preamble (0x55 x5) + sync (0xFF 0x00) + header (0x33 0x55 0x53) +
 * Manchester payload + trailer (0x35 0x55).
 * Returns number of packed FIFO bytes written, or 0 on error.
 */
size_t ramses_packet_serialize_ota(const RamsesPacket* pkt, uint8_t* out_fifo, size_t out_cap);

/* ---- Incremental RX FIFO stream parser ---- */

/** Reset incremental RX stream state (call when arming CC1101 RX after sync) */
void ramses_rx_stream_reset(RamsesRxStream* stream);

/**
 * Feed raw bytes drained from the CC1101 RX FIFO (captured after 0xFF 0x00 sync word).
 * If RamsesStreamPacketReady is returned, `out_pkt` is populated and validated.
 */
RamsesStreamStatus ramses_rx_stream_feed(
    RamsesRxStream* stream,
    const uint8_t* fifo_bytes,
    size_t count,
    int16_t rssi_dbm,
    RamsesPacket* out_pkt);

/* ---- Telemetry opcode decoding, evofw3 ASCII codec & builders ---- */

/** Return short human-readable string for frame type ("RQ", "I", "W", "RP") */
const char* ramses_frame_type_str(RamsesFrameType type);

/** Return short human-readable label for a RAMSES-II opcode */
const char* ramses_opcode_name(uint16_t opcode);

/** Decode telemetry fields and human-readable value string for a parsed packet */
void ramses_decode_telemetry(const RamsesPacket* pkt, RamsesTelemetry* out);

/** Format an evofw3 / ramses_rf compatible log / USB serial line */
size_t ramses_format_log_line(const RamsesPacket* pkt, char* out, size_t out_size);

/**
 * Parse an evofw3 / ramses_rf ASCII TX command line into a RamsesPacket:
 *   "I --- 34:000001 01:145038 --:------ 30C9 003 00079E"
 * (also accepts an optional leading "--- " or RSSI token).
 * Returns true if parsed into a valid transmittable packet.
 */
bool ramses_parse_evofw3_tx_line(const char* line, RamsesPacket* out_pkt);

/** Build a standard RAMSES-II 'I' ambient temperature frame (opcode 0x30C9) */
void ramses_build_ambient_frame(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint8_t zone_idx,
    int16_t temp_centic);

/** Build a standard RAMSES-II 'I' target setpoint frame (opcode 0x2309) */
void ramses_build_setpoint_frame(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint8_t zone_idx,
    int16_t setpoint_centic);

/** Build a standard RAMSES-II 'I' heat demand frame (opcode 0x0008) */
void ramses_build_demand_frame(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint8_t domain_id,
    uint8_t demand_pct);

/** Build a standard RAMSES-II 'I' node discovery / pairing announcement (opcode 0x1FC9) */
void ramses_build_pairing_frame(RamsesPacket* pkt, const RamsesNodeId* src);

#ifdef __cplusplus
}
#endif
