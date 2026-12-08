/**
 * @file ramses_protocol.c
 * @brief RAMSES-II 868 MHz telemetry protocol implementation.
 */

#include "ramses_protocol.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ---- Header bitfield constants (per evofw3 message.c) ---- */
#define HDR_TYPE_MASK  0x30U
#define HDR_TYPE_SHIFT 4U
#define HDR_ADDR_MASK  0x0CU
#define HDR_ADDR_SHIFT 2U
#define HDR_PARAM0_BIT 0x02U
#define HDR_PARAM1_BIT 0x01U

/* Maximum pre-header bytes tolerated after CC1101 0xFF 0x00 sync word */
#define RX_MAX_PRE_HDR_BYTES 24U

/* Internal 8N1 UART bit-deframer states */
enum {
    UartStateWaitMark = 0,  /* Wait for idle/stop '1' bit after 0xFF 0x00 sync */
    UartStateWaitStart = 1, /* Wait for '0' start bit */
    UartStateDataBits = 2,  /* Shift in 8 LSB-first data bits */
    UartStateStopBit = 3,   /* Validate '1' stop bit */
};

/* Internal RAMSES frame parser states */
enum {
    FrameStateHeader = 0,  /* Scanning for 0x33 0x55 0x53 */
    FrameStateMessage = 1, /* Decoding Manchester body until 0x35 */
};

/* Address-presence lookup table indexed by (header >> 2) & 0x03 */
static const uint8_t k_addr_flags_lut[4] = {
    RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR1 | RAMSES_FLAG_ADDR2, /* 0: all 3 */
    RAMSES_FLAG_ADDR2,                                         /* 1: ADDR2 only */
    RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR2,                     /* 2: ADDR0 + ADDR2 */
    RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR1,                     /* 3: ADDR0 + ADDR1 */
};

/*
 * Exact evofw3 Manchester lookup tables:
 * - Encode: 4-bit big-endian nibble -> 8-bit little-endian wire byte
 * - Decode: 4-bit little-endian half-byte -> 2-bit big-endian value (0xF = invalid)
 */
static const uint8_t k_man_encode_lut[16] = {
    0xAAU, 0xA9U, 0xA6U, 0xA5U, 0x9AU, 0x99U, 0x96U, 0x95U,
    0x6AU, 0x69U, 0x66U, 0x65U, 0x5AU, 0x59U, 0x56U, 0x55U,
};

static const uint8_t k_man_decode_lut[16] = {
    0xFU, 0xFU, 0xFU, 0xFU, 0xFU, 0x3U, 0x2U, 0xFU,
    0xFU, 0x1U, 0x0U, 0xFU, 0xFU, 0xFU, 0xFU, 0xFU,
};

/* ---- Static helpers ---- */

static uint8_t header_to_flags(uint8_t header) {
    uint8_t flags = k_addr_flags_lut[(header & HDR_ADDR_MASK) >> HDR_ADDR_SHIFT];
    if((header & HDR_PARAM0_BIT) != 0U) {
        flags |= RAMSES_FLAG_PARAM0;
    }
    if((header & HDR_PARAM1_BIT) != 0U) {
        flags |= RAMSES_FLAG_PARAM1;
    }
    return flags;
}

static bool flags_to_header(RamsesFrameType type, uint8_t flags, uint8_t* out_header) {
    uint8_t addr_bits = flags & (RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR1 | RAMSES_FLAG_ADDR2);
    for(uint8_t i = 0U; i < 4U; i++) {
        if(k_addr_flags_lut[i] == addr_bits) {
            uint8_t hdr = (uint8_t)(((unsigned)type << HDR_TYPE_SHIFT) & HDR_TYPE_MASK);
            hdr |= (uint8_t)(((unsigned)i << HDR_ADDR_SHIFT) & HDR_ADDR_MASK);
            if((flags & RAMSES_FLAG_PARAM0) != 0U) {
                hdr |= HDR_PARAM0_BIT;
            }
            if((flags & RAMSES_FLAG_PARAM1) != 0U) {
                hdr |= HDR_PARAM1_BIT;
            }
            *out_header = hdr;
            return true;
        }
    }
    return false;
}

static uint8_t count_fixed_prefix_len(uint8_t header) {
    uint8_t flags = header_to_flags(header);
    uint8_t n = 1U;
    if((flags & RAMSES_FLAG_ADDR0) != 0U) n = (uint8_t)(n + 3U);
    if((flags & RAMSES_FLAG_ADDR1) != 0U) n = (uint8_t)(n + 3U);
    if((flags & RAMSES_FLAG_ADDR2) != 0U) n = (uint8_t)(n + 3U);
    if((flags & RAMSES_FLAG_PARAM0) != 0U) n = (uint8_t)(n + 1U);
    if((flags & RAMSES_FLAG_PARAM1) != 0U) n = (uint8_t)(n + 1U);
    n = (uint8_t)(n + 3U); /* 2-byte opcode + 1-byte length */
    return n;
}

typedef struct {
    uint8_t* buf;
    size_t cap;
    size_t byte_pos;
    uint8_t cur_byte;
    uint8_t bit_count;
    bool overflow;
} OtaBitPacker;

static void ota_packer_push_bit(OtaBitPacker* p, uint8_t bit) {
    if(p->overflow) {
        return;
    }
    p->cur_byte = (uint8_t)(((unsigned)p->cur_byte << 1U) | ((unsigned)bit & 1U));
    p->bit_count++;
    if(p->bit_count == 8U) {
        if(p->byte_pos >= p->cap) {
            p->overflow = true;
            return;
        }
        p->buf[p->byte_pos++] = p->cur_byte;
        p->cur_byte = 0U;
        p->bit_count = 0U;
    }
}

/* Pack one byte as standard 8N1 UART on the wire: start(0) + b0..b7 (LSB-first) + stop(1) */
static void ota_packer_push_uart_byte(OtaBitPacker* p, uint8_t byte) {
    ota_packer_push_bit(p, 0U); /* Start bit */
    for(uint8_t i = 0U; i < 8U; i++) {
        ota_packer_push_bit(p, (uint8_t)((byte >> i) & 1U));
    }
    ota_packer_push_bit(p, 1U); /* Stop bit */
}

static void ota_packer_flush(OtaBitPacker* p) {
    while(p->bit_count != 0U && !p->overflow) {
        ota_packer_push_bit(p, 1U); /* Pad trailing bits with idle mark (1) */
    }
}

static void format_temp_centic(int16_t centic, char* out, size_t out_size) {
    if(centic == RAMSES_TEMP_UNAVAILABLE) {
        snprintf(out, out_size, "N/A");
        return;
    }
    bool neg = (centic < 0);
    int32_t abs_val = neg ? -(int32_t)centic : (int32_t)centic;
    int32_t whole = abs_val / 100;
    int32_t frac = abs_val % 100;
    snprintf(out, out_size, "%s%ld.%02ldC", neg ? "-" : "", (long)whole, (long)frac);
}

static int hex_nibble(char c) {
    if(c >= '0' && c <= '9') return c - '0';
    if(c >= 'A' && c <= 'F') return c - 'A' + 10;
    if(c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool parse_hex_u16(const char* s, uint16_t* out) {
    if(!s || strlen(s) != 4U) {
        return false;
    }
    uint16_t v = 0U;
    for(size_t i = 0U; i < 4U; i++) {
        int n = hex_nibble(s[i]);
        if(n < 0) return false;
        v = (uint16_t)((v << 4U) | (uint16_t)n);
    }
    *out = v;
    return true;
}

/* ---- Public Node ID API ---- */

void ramses_node_id_encode(const RamsesNodeId* node, uint8_t out[3]) {
    if(!node || !out) {
        return;
    }
    uint8_t type = node->type & 0x3FU;
    uint32_t id = node->id & 0x3FFFFUL;
    out[0] = (uint8_t)(((unsigned)type << 2U) | (unsigned)((id >> 16U) & 0x03UL));
    out[1] = (uint8_t)((id >> 8U) & 0xFFU);
    out[2] = (uint8_t)(id & 0xFFU);
}

void ramses_node_id_decode(const uint8_t in[3], RamsesNodeId* node) {
    if(!in || !node) {
        return;
    }
    node->type = (uint8_t)((in[0] & 0xFCU) >> 2U);
    node->id = ((uint32_t)(in[0] & 0x03U) << 16U) | ((uint32_t)in[1] << 8U) | (uint32_t)in[2];
    node->valid = true;
}

void ramses_node_id_format(const RamsesNodeId* node, char* out, size_t out_size) {
    if(!out || out_size == 0U) {
        return;
    }
    if(!node || !node->valid) {
        snprintf(out, out_size, "--:------");
        return;
    }
    snprintf(
        out,
        out_size,
        "%02u:%06lu",
        (unsigned)(node->type & 0x3FU),
        (unsigned long)(node->id & 0x3FFFFUL));
}

bool ramses_node_id_parse(const char* str, RamsesNodeId* node) {
    if(!str || !node) {
        return false;
    }
    if(strlen(str) != 9U || str[2] != ':') {
        return false;
    }
    uint32_t type = 0U;
    for(size_t i = 0U; i < 2U; i++) {
        if(str[i] < '0' || str[i] > '9') {
            return false;
        }
        type = type * 10U + (uint32_t)(str[i] - '0');
    }
    uint32_t id = 0U;
    for(size_t i = 3U; i < 9U; i++) {
        if(str[i] < '0' || str[i] > '9') {
            return false;
        }
        id = id * 10U + (uint32_t)(str[i] - '0');
    }
    if(type > 63U || id > 262143UL) {
        return false;
    }
    node->type = (uint8_t)type;
    node->id = id;
    node->valid = true;
    return true;
}

bool ramses_node_id_equal(const RamsesNodeId* a, const RamsesNodeId* b) {
    if(!a || !b || !a->valid || !b->valid) {
        return false;
    }
    return (a->type == b->type) && (a->id == b->id);
}

const char* ramses_device_class_name(uint8_t dev_type) {
    switch(dev_type) {
    case 1U:
        return "CTL";
    case 2U:
        return "UFC";
    case 3U:
        return "STG";
    case 4U:
        return "TRV";
    case 7U:
        return "DHW";
    case 10U:
        return "OTB";
    case 12U:
        return "DTS";
    case 13U:
        return "BDR";
    case 18U:
        return "HGI";
    case 22U:
        return "THM";
    case 23U:
        return "PRG";
    case 29U:
        return "FAN";
    case 30U:
        return "RFG";
    case 32U:
        return "REM";
    case 34U:
        return "STA";
    case 37U:
        return "VNT";
    case 63U:
        return "NUL";
    default:
        return "DEV";
    }
}

RamsesNodeId ramses_packet_get_src(const RamsesPacket* pkt) {
    RamsesNodeId empty = {0, 0, false};
    if(!pkt) {
        return empty;
    }
    if(pkt->addr[0].valid) {
        return pkt->addr[0];
    }
    if(pkt->addr[2].valid) {
        return pkt->addr[2];
    }
    return empty;
}

RamsesNodeId ramses_packet_get_dst(const RamsesPacket* pkt) {
    RamsesNodeId empty = {0, 0, false};
    if(!pkt) {
        return empty;
    }
    if(pkt->addr[1].valid) {
        return pkt->addr[1];
    }
    if(pkt->addr[2].valid) {
        return pkt->addr[2];
    }
    return empty;
}

/* ---- Manchester Codec ---- */

uint8_t ramses_manchester_encode_nibble(uint8_t nibble) {
    return k_man_encode_lut[nibble & 0x0FU];
}

bool ramses_manchester_is_valid(uint8_t symbol) {
    return (k_man_decode_lut[(symbol >> 4U) & 0x0FU] != 0xFU) &&
           (k_man_decode_lut[symbol & 0x0FU] != 0xFU);
}

uint8_t ramses_manchester_decode_byte(uint8_t symbol) {
    uint8_t hi = k_man_decode_lut[(symbol >> 4U) & 0x0FU];
    uint8_t lo = k_man_decode_lut[symbol & 0x0FU];
    if(hi == 0xFU || lo == 0xFU) {
        return 0xFFU;
    }
    return (uint8_t)((hi << 2U) | lo);
}

/* ---- Checksum & Packet Parsing ---- */

uint8_t ramses_compute_checksum(const uint8_t* data, size_t len) {
    uint8_t sum = 0U;
    for(size_t i = 0U; i < len; i++) {
        sum = (uint8_t)(sum + data[i]);
    }
    return (uint8_t)(0U - sum);
}

bool ramses_verify_checksum(const uint8_t* data, size_t len) {
    if(!data || len < 2U) {
        return false;
    }
    uint8_t sum = 0U;
    for(size_t i = 0U; i < len; i++) {
        sum = (uint8_t)(sum + data[i]);
    }
    return (sum == 0U);
}

bool ramses_packet_parse(const uint8_t* raw, size_t raw_len, int16_t rssi_dbm, RamsesPacket* out) {
    if(!raw || !out || raw_len < 8U || raw_len > RAMSES_MAX_RAW_MSG_LEN) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    out->rssi_dbm = rssi_dbm;

    uint8_t header = raw[0];
    if((header & 0xC0U) != 0U) {
        return false;
    }

    out->type = (RamsesFrameType)((header & HDR_TYPE_MASK) >> HDR_TYPE_SHIFT);
    out->flags = header_to_flags(header);

    size_t pos = 1U;
    for(uint8_t i = 0U; i < 3U; i++) {
        if((out->flags & (uint8_t)(RAMSES_FLAG_ADDR0 << i)) != 0U) {
            if(pos + 3U > raw_len) {
                return false;
            }
            ramses_node_id_decode(&raw[pos], &out->addr[i]);
            pos += 3U;
        }
    }

    if((out->flags & RAMSES_FLAG_PARAM0) != 0U) {
        if(pos + 1U > raw_len) {
            return false;
        }
        out->param[0] = raw[pos++];
    }
    if((out->flags & RAMSES_FLAG_PARAM1) != 0U) {
        if(pos + 1U > raw_len) {
            return false;
        }
        out->param[1] = raw[pos++];
    }

    if(pos + 4U > raw_len) {
        return false;
    }

    out->opcode = (uint16_t)(((uint16_t)raw[pos] << 8U) | (uint16_t)raw[pos + 1U]);
    pos += 2U;

    out->payload_len = raw[pos++];
    if(out->payload_len > RAMSES_MAX_PAYLOAD_LEN) {
        return false;
    }

    if(pos + (size_t)out->payload_len + 1U != raw_len) {
        return false;
    }

    if(out->payload_len > 0U) {
        memcpy(out->payload, &raw[pos], out->payload_len);
        pos += out->payload_len;
    }

    out->checksum = raw[pos];
    out->checksum_valid = ramses_verify_checksum(raw, raw_len);
    return out->checksum_valid;
}

size_t ramses_packet_serialize_raw(const RamsesPacket* pkt, uint8_t* out, size_t out_cap) {
    if(!pkt || !out || pkt->payload_len > RAMSES_MAX_PAYLOAD_LEN) {
        return 0U;
    }

    uint8_t header = 0U;
    if(!flags_to_header(pkt->type, pkt->flags, &header)) {
        return 0U;
    }

    size_t pos = 0U;
    if(pos >= out_cap) {
        return 0U;
    }
    out[pos++] = header;

    for(uint8_t i = 0U; i < 3U; i++) {
        if((pkt->flags & (uint8_t)(RAMSES_FLAG_ADDR0 << i)) != 0U) {
            if(pos + 3U > out_cap) {
                return 0U;
            }
            ramses_node_id_encode(&pkt->addr[i], &out[pos]);
            pos += 3U;
        }
    }

    if((pkt->flags & RAMSES_FLAG_PARAM0) != 0U) {
        if(pos + 1U > out_cap) {
            return 0U;
        }
        out[pos++] = pkt->param[0];
    }
    if((pkt->flags & RAMSES_FLAG_PARAM1) != 0U) {
        if(pos + 1U > out_cap) {
            return 0U;
        }
        out[pos++] = pkt->param[1];
    }

    if(pos + 3U + (size_t)pkt->payload_len + 1U > out_cap) {
        return 0U;
    }

    out[pos++] = (uint8_t)((pkt->opcode >> 8U) & 0xFFU);
    out[pos++] = (uint8_t)(pkt->opcode & 0xFFU);
    out[pos++] = pkt->payload_len;

    if(pkt->payload_len > 0U) {
        memcpy(&out[pos], pkt->payload, pkt->payload_len);
        pos += pkt->payload_len;
    }

    out[pos] = ramses_compute_checksum(out, pos);
    pos++;

    return pos;
}

size_t ramses_packet_serialize_ota(const RamsesPacket* pkt, uint8_t* out_fifo, size_t out_cap) {
    uint8_t raw[RAMSES_MAX_RAW_MSG_LEN];
    size_t raw_len = ramses_packet_serialize_raw(pkt, raw, sizeof(raw));
    if(raw_len == 0U || !out_fifo || out_cap == 0U) {
        return 0U;
    }

    OtaBitPacker packer = {
        .buf = out_fifo,
        .cap = out_cap,
        .byte_pos = 0U,
        .cur_byte = 0U,
        .bit_count = 0U,
        .overflow = false,
    };

    ota_packer_push_bit(&packer, 1U);

    static const uint8_t k_prefix[] = {
        RAMSES_PREAMBLE_BYTE,
        RAMSES_PREAMBLE_BYTE,
        RAMSES_PREAMBLE_BYTE,
        RAMSES_PREAMBLE_BYTE,
        RAMSES_PREAMBLE_BYTE,
        RAMSES_SYNC_HI,
        RAMSES_SYNC_LO,
        RAMSES_HDR_BYTE_0,
        RAMSES_HDR_BYTE_1,
        RAMSES_HDR_BYTE_2,
    };
    for(size_t i = 0U; i < sizeof(k_prefix); i++) {
        ota_packer_push_uart_byte(&packer, k_prefix[i]);
    }

    for(size_t i = 0U; i < raw_len; i++) {
        uint8_t hi_sym = ramses_manchester_encode_nibble((uint8_t)(raw[i] >> 4U));
        uint8_t lo_sym = ramses_manchester_encode_nibble((uint8_t)(raw[i] & 0x0FU));
        ota_packer_push_uart_byte(&packer, hi_sym);
        ota_packer_push_uart_byte(&packer, lo_sym);
    }

    ota_packer_push_uart_byte(&packer, RAMSES_TRAILER_BYTE);
    ota_packer_push_uart_byte(&packer, RAMSES_PREAMBLE_BYTE);

    ota_packer_flush(&packer);

    if(!packer.overflow && packer.byte_pos < packer.cap) {
        packer.buf[packer.byte_pos++] = 0xFFU;
    }

    return packer.overflow ? 0U : packer.byte_pos;
}

/* ---- Incremental RX Stream Decoder ---- */

void ramses_rx_stream_reset(RamsesRxStream* stream) {
    if(!stream) {
        return;
    }
    memset(stream, 0, sizeof(*stream));
    stream->uart_state = UartStateWaitMark;
    stream->frame_state = FrameStateHeader;
}

static RamsesStreamStatus rx_stream_on_uart_byte(
    RamsesRxStream* s,
    uint8_t byte,
    int16_t rssi_dbm,
    RamsesPacket* out_pkt) {
    if(s->frame_state == FrameStateHeader) {
        s->sync_search_bytes++;
        s->hdr_shift = ((s->hdr_shift << 8U) | (uint32_t)byte) & 0x00FFFFFFUL;
        const uint32_t target_hdr = ((uint32_t)RAMSES_HDR_BYTE_0 << 16U) |
                                    ((uint32_t)RAMSES_HDR_BYTE_1 << 8U) |
                                    (uint32_t)RAMSES_HDR_BYTE_2;
        if(s->hdr_shift == target_hdr) {
            s->frame_state = FrameStateMessage;
            s->man_nibble_count = 0U;
            s->current_byte = 0U;
            s->raw_len = 0U;
            s->expected_total_len = 0U;
            return RamsesStreamContinue;
        }
        if(s->sync_search_bytes >= RX_MAX_PRE_HDR_BYTES) {
            return RamsesStreamError;
        }
        return RamsesStreamContinue;
    }

    if(byte == RAMSES_TRAILER_BYTE) {
        if(s->man_nibble_count != 0U || s->raw_len < 8U) {
            return RamsesStreamError;
        }
        if(ramses_packet_parse(s->raw_buf, s->raw_len, rssi_dbm, out_pkt)) {
            return RamsesStreamPacketReady;
        }
        return RamsesStreamError;
    }

    uint8_t nibble = ramses_manchester_decode_byte(byte);
    if(nibble == 0xFFU) {
        return RamsesStreamError;
    }

    if(s->man_nibble_count == 0U) {
        s->current_byte = (uint8_t)(nibble << 4U);
        s->man_nibble_count = 1U;
    } else {
        s->current_byte |= nibble;
        s->man_nibble_count = 0U;

        if(s->raw_len >= RAMSES_MAX_RAW_MSG_LEN) {
            return RamsesStreamError;
        }
        s->raw_buf[s->raw_len++] = s->current_byte;

        if(s->raw_len == 1U) {
            if((s->raw_buf[0] & 0xC0U) != 0U) {
                return RamsesStreamError;
            }
        } else {
            uint8_t prefix_len = count_fixed_prefix_len(s->raw_buf[0]);
            if(s->raw_len == prefix_len) {
                uint8_t payload_len = s->raw_buf[prefix_len - 1U];
                if(payload_len > RAMSES_MAX_PAYLOAD_LEN) {
                    return RamsesStreamError;
                }
                s->expected_total_len = (uint8_t)(prefix_len + payload_len + 1U);
                if(s->expected_total_len > RAMSES_MAX_RAW_MSG_LEN) {
                    return RamsesStreamError;
                }
            } else if(s->expected_total_len > 0U && s->raw_len > s->expected_total_len) {
                return RamsesStreamError;
            }
        }
    }

    return RamsesStreamContinue;
}

RamsesStreamStatus ramses_rx_stream_feed(
    RamsesRxStream* stream,
    const uint8_t* fifo_bytes,
    size_t count,
    int16_t rssi_dbm,
    RamsesPacket* out_pkt) {
    if(!stream || !fifo_bytes || !out_pkt) {
        return RamsesStreamError;
    }

    for(size_t i = 0U; i < count; i++) {
        uint8_t octet = fifo_bytes[i];
        for(int bit_pos = 7; bit_pos >= 0; bit_pos--) {
            uint8_t bit = (uint8_t)((octet >> (uint8_t)bit_pos) & 1U);

            switch(stream->uart_state) {
            case UartStateWaitMark:
                if(bit == 1U) {
                    stream->uart_state = UartStateWaitStart;
                }
                break;

            case UartStateWaitStart:
                if(bit == 0U) {
                    stream->uart_state = UartStateDataBits;
                    stream->uart_bit_idx = 0U;
                    stream->uart_byte = 0U;
                }
                break;

            case UartStateDataBits:
                if(bit != 0U) {
                    stream->uart_byte |= (uint8_t)(1U << stream->uart_bit_idx);
                }
                stream->uart_bit_idx++;
                if(stream->uart_bit_idx == 8U) {
                    stream->uart_state = UartStateStopBit;
                }
                break;

            case UartStateStopBit:
                if(bit == 1U) {
                    stream->uart_state = UartStateWaitStart;
                    RamsesStreamStatus st =
                        rx_stream_on_uart_byte(stream, stream->uart_byte, rssi_dbm, out_pkt);
                    if(st != RamsesStreamContinue) {
                        return st;
                    }
                } else {
                    if(stream->frame_state == FrameStateMessage) {
                        return RamsesStreamError;
                    }
                    stream->uart_state = UartStateWaitMark;
                    stream->hdr_shift = 0U;
                }
                break;

            default:
                stream->uart_state = UartStateWaitMark;
                break;
            }
        }
    }

    return RamsesStreamContinue;
}

/* ---- Telemetry Opcode Decoding ---- */

const char* ramses_frame_type_str(RamsesFrameType type) {
    switch(type) {
    case RamsesFrameTypeRQ:
        return "RQ";
    case RamsesFrameTypeI:
        return "I";
    case RamsesFrameTypeW:
        return "W";
    case RamsesFrameTypeRP:
        return "RP";
    default:
        return "??";
    }
}

const char* ramses_opcode_name(uint16_t opcode) {
    switch(opcode) {
    case RAMSES_OPCODE_ZONE_NAME:
        return "Zone Name";
    case RAMSES_OPCODE_HEAT_DEMAND:
        return "Heat Demand";
    case RAMSES_OPCODE_BATTERY:
        return "Battery";
    case RAMSES_OPCODE_DHW_TEMP:
        return "DHW Temp";
    case RAMSES_OPCODE_SYNC_CYCLE:
        return "Sync Cycle";
    case RAMSES_OPCODE_PAIRING:
        return "Node Pairing";
    case RAMSES_OPCODE_FAN_SPEED:
        return "HVAC Fan";
    case RAMSES_OPCODE_SETPOINT:
        return "Target Setpt";
    case RAMSES_OPCODE_AMBIENT_TEMP:
        return "Ambient Temp";
    case RAMSES_OPCODE_ZONE_DEMAND:
        return "Zone Demand";
    case RAMSES_OPCODE_HVAC_STATUS:
        return "HVAC Status";
    case RAMSES_OPCODE_BOILER_STAT:
        return "Boiler Stat";
    case RAMSES_OPCODE_ACTUATOR_MOD:
        return "Actuator Mod";
    default:
        return "Raw Opcode";
    }
}

void ramses_decode_telemetry(const RamsesPacket* pkt, RamsesTelemetry* out) {
    if(!pkt || !out) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->opcode = pkt->opcode;
    snprintf(out->label, sizeof(out->label), "%s", ramses_opcode_name(pkt->opcode));

    switch(pkt->opcode) {
    case RAMSES_OPCODE_AMBIENT_TEMP:
        if(pkt->payload_len >= 3U && (pkt->payload_len % 3U) == 0U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            out->zone_count = (uint8_t)(pkt->payload_len / 3U);
            out->temp_centic =
                (int16_t)(((uint16_t)pkt->payload[1] << 8U) | (uint16_t)pkt->payload[2]);
            out->temp_valid = (out->temp_centic != RAMSES_TEMP_UNAVAILABLE);
            char tbuf[16];
            format_temp_centic(out->temp_centic, tbuf, sizeof(tbuf));
            if(out->zone_count > 1U) {
                snprintf(
                    out->value_str,
                    sizeof(out->value_str),
                    "Ambient Z%u: %s (+%u)",
                    (unsigned)out->zone_idx,
                    tbuf,
                    (unsigned)(out->zone_count - 1U));
            } else {
                snprintf(out->value_str, sizeof(out->value_str), "Ambient: %s", tbuf);
            }
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Ambient: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_SETPOINT:
        if(pkt->payload_len >= 3U && (pkt->payload_len % 3U) == 0U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            out->zone_count = (uint8_t)(pkt->payload_len / 3U);
            out->temp_centic =
                (int16_t)(((uint16_t)pkt->payload[1] << 8U) | (uint16_t)pkt->payload[2]);
            out->temp_valid = (out->temp_centic != RAMSES_TEMP_UNAVAILABLE);
            char tbuf[16];
            format_temp_centic(out->temp_centic, tbuf, sizeof(tbuf));
            if(out->zone_count > 1U) {
                snprintf(
                    out->value_str,
                    sizeof(out->value_str),
                    "Target Z%u: %s (+%u)",
                    (unsigned)out->zone_idx,
                    tbuf,
                    (unsigned)(out->zone_count - 1U));
            } else {
                snprintf(out->value_str, sizeof(out->value_str), "Target: %s", tbuf);
            }
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Target: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_DHW_TEMP:
        if(pkt->payload_len >= 3U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            out->temp_centic =
                (int16_t)(((uint16_t)pkt->payload[1] << 8U) | (uint16_t)pkt->payload[2]);
            out->temp_valid = (out->temp_centic != RAMSES_TEMP_UNAVAILABLE);
            char tbuf[16];
            format_temp_centic(out->temp_centic, tbuf, sizeof(tbuf));
            snprintf(out->value_str, sizeof(out->value_str), "DHW: %s", tbuf);
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "DHW: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_HEAT_DEMAND:
    case RAMSES_OPCODE_ZONE_DEMAND:
        if(pkt->payload_len >= 2U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            out->demand_raw = pkt->payload[1];
            const char* pfx = (pkt->opcode == RAMSES_OPCODE_ZONE_DEMAND) ? "ZDem" : "Demand";
            if(out->demand_raw <= 0xC8U) {
                out->demand_valid = true;
                out->demand_pct = (uint8_t)(((uint16_t)out->demand_raw * 100U + 100U) / 200U);
                snprintf(
                    out->value_str,
                    sizeof(out->value_str),
                    "%s: %u%% (%02X)",
                    pfx,
                    (unsigned)out->demand_pct,
                    (unsigned)out->zone_idx);
            } else {
                snprintf(
                    out->value_str,
                    sizeof(out->value_str),
                    "%s: N/A (%02X)",
                    pfx,
                    (unsigned)out->demand_raw);
            }
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Demand: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_BATTERY:
        if(pkt->payload_len >= 3U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            uint8_t raw_bat = pkt->payload[1];
            out->battery_low = (pkt->payload[2] == 0x00U);
            out->battery_valid = true;
            if(raw_bat == 0xFFU) {
                out->battery_pct = 100U;
            } else if(raw_bat <= 0xC8U) {
                out->battery_pct = (uint8_t)(((uint16_t)raw_bat * 100U + 100U) / 200U);
            } else {
                out->battery_pct = 100U;
            }
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "Batt: %u%%%s",
                (unsigned)out->battery_pct,
                out->battery_low ? " LOW!" : "");
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Batt: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_SYNC_CYCLE:
        if(pkt->payload_len >= 3U) {
            out->decoded = true;
            uint16_t tenths =
                (uint16_t)(((uint16_t)pkt->payload[1] << 8U) | (uint16_t)pkt->payload[2]);
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "Sync: %u.%us",
                (unsigned)(tenths / 10U),
                (unsigned)(tenths % 10U));
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Sync: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_ZONE_NAME:
        if(pkt->payload_len >= 3U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            char name[21];
            size_t j = 0U;
            for(size_t i = 2U; i < pkt->payload_len && j < 20U; i++) {
                uint8_t c = pkt->payload[i];
                if(c == 0x00U || c == 0x7FU) {
                    break;
                }
                if(c >= 0x20U && c <= 0x7EU) {
                    name[j++] = (char)c;
                }
            }
            name[j] = '\0';
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "Z%u: %s",
                (unsigned)out->zone_idx,
                j > 0U ? name : "(unnamed)");
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "ZoneName len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_BOILER_STAT:
    case RAMSES_OPCODE_ACTUATOR_MOD:
        if(pkt->payload_len >= 3U) {
            out->decoded = true;
            uint8_t mod_raw = pkt->payload[2];
            uint8_t mod_pct =
                (mod_raw <= 0xC8U) ? (uint8_t)(((uint16_t)mod_raw * 100U + 100U) / 200U) : 0U;
            bool active = (pkt->payload[1] != 0x00U);
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "%s: %s %u%%",
                (pkt->opcode == RAMSES_OPCODE_BOILER_STAT) ? "Boiler" : "Act",
                active ? "ON" : "OFF",
                (unsigned)mod_pct);
        } else {
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "ActStat len=%u",
                (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_FAN_SPEED:
        if(pkt->payload_len >= 2U) {
            out->decoded = true;
            uint8_t spd = pkt->payload[1];
            uint8_t max_spd = (pkt->payload_len >= 3U) ? pkt->payload[2] : 3U;
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "Fan: spd %u/%u",
                (unsigned)spd,
                (unsigned)max_spd);
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Fan: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_HVAC_STATUS:
        if(pkt->payload_len >= 12U) {
            out->decoded = true;
            uint8_t rh = pkt->payload[6];
            uint16_t co2 =
                (uint16_t)(((uint16_t)pkt->payload[4] << 8U) | (uint16_t)pkt->payload[5]);
            int16_t t_in =
                (int16_t)(((uint16_t)pkt->payload[8] << 8U) | (uint16_t)pkt->payload[9]);
            char tbuf[16];
            format_temp_centic(t_in, tbuf, sizeof(tbuf));
            if(co2 != 0x7FFFU && co2 != 0xFFFFU && co2 > 0U) {
                snprintf(
                    out->value_str,
                    sizeof(out->value_str),
                    "HVAC %s %u%% %uppm",
                    tbuf,
                    (unsigned)(rh <= 100U ? rh : 0U),
                    (unsigned)co2);
            } else {
                snprintf(
                    out->value_str,
                    sizeof(out->value_str),
                    "HVAC %s RH:%u%%",
                    tbuf,
                    (unsigned)(rh <= 100U ? rh : 0U));
            }
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "HVAC: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    case RAMSES_OPCODE_PAIRING:
        if(pkt->payload_len >= 6U && (pkt->payload_len % 6U) == 0U) {
            out->decoded = true;
            out->zone_idx = pkt->payload[0];
            out->zone_count = (uint8_t)(pkt->payload_len / 6U);
            out->bind_opcode =
                (uint16_t)(((uint16_t)pkt->payload[1] << 8U) | (uint16_t)pkt->payload[2]);
            ramses_node_id_decode(&pkt->payload[3], &out->bind_node);
            char nbuf[RAMSES_NODE_ID_STR_LEN];
            ramses_node_id_format(&out->bind_node, nbuf, sizeof(nbuf));
            snprintf(
                out->value_str,
                sizeof(out->value_str),
                "Bind %04X %s (%u)",
                (unsigned)out->bind_opcode,
                nbuf,
                (unsigned)out->zone_count);
        } else {
            snprintf(
                out->value_str, sizeof(out->value_str), "Pairing: len=%u", (unsigned)pkt->payload_len);
        }
        break;

    default: {
        size_t pos = (size_t)snprintf(
            out->value_str,
            sizeof(out->value_str),
            "%04X [%u]: ",
            (unsigned)pkt->opcode,
            (unsigned)pkt->payload_len);
        size_t preview = pkt->payload_len < 6U ? pkt->payload_len : 6U;
        for(size_t i = 0U; i < preview && pos + 2U < sizeof(out->value_str); i++) {
            int written = snprintf(
                &out->value_str[pos],
                sizeof(out->value_str) - pos,
                "%02X",
                (unsigned)pkt->payload[i]);
            if(written > 0) {
                pos += (size_t)written;
            }
        }
        break;
    }
    }
}

size_t ramses_format_log_line(const RamsesPacket* pkt, char* out, size_t out_size) {
    if(!pkt || !out || out_size == 0U) {
        return 0U;
    }

    char a0[RAMSES_NODE_ID_STR_LEN];
    char a1[RAMSES_NODE_ID_STR_LEN];
    char a2[RAMSES_NODE_ID_STR_LEN];
    ramses_node_id_format(&pkt->addr[0], a0, sizeof(a0));
    ramses_node_id_format(&pkt->addr[1], a1, sizeof(a1));
    ramses_node_id_format(&pkt->addr[2], a2, sizeof(a2));

    int rssi_att = (pkt->rssi_dbm < 0) ? -pkt->rssi_dbm : pkt->rssi_dbm;
    if(rssi_att > 199) rssi_att = 199;

    char p0_str[4] = "---";
    if((pkt->flags & RAMSES_FLAG_PARAM0) != 0U) {
        snprintf(p0_str, sizeof(p0_str), "%03u", (unsigned)pkt->param[0]);
    }

    int n = snprintf(
        out,
        out_size,
        "%03d %2s %s %s %s %s %04X %03u ",
        rssi_att,
        ramses_frame_type_str(pkt->type),
        p0_str,
        a0,
        a1,
        a2,
        (unsigned)pkt->opcode,
        (unsigned)pkt->payload_len);
    if(n < 0) {
        return 0U;
    }
    size_t pos = (size_t)n;
    if(pos >= out_size) {
        return out_size - 1U;
    }

    for(uint8_t i = 0U; i < pkt->payload_len && pos + 2U < out_size; i++) {
        int w = snprintf(&out[pos], out_size - pos, "%02X", (unsigned)pkt->payload[i]);
        if(w > 0) {
            pos += (size_t)w;
        }
    }

    return pos;
}

bool ramses_parse_evofw3_tx_line(const char* line, RamsesPacket* out_pkt) {
    if(!line || !out_pkt) {
        return false;
    }

    char copy[RAMSES_LOG_LINE_LEN];
    snprintf(copy, sizeof(copy), "%s", line);

    /* Strip comments and trailing CR/LF */
    char* hash = strchr(copy, '#');
    if(hash) *hash = '\0';

    char* tokens[10];
    size_t ntok = 0U;
    char* p = copy;
    while(*p != '\0' && ntok < 10U) {
        while(*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        if(*p == '\0') break;
        tokens[ntok++] = p;
        while(*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') p++;
        if(*p != '\0') *p++ = '\0';
    }

    /*
     * Expected tokens:
     *   [optional RSSI/"---"] <VERB> <SEQ> <ADDR0> <ADDR1> <ADDR2> <OPCODE> <LEN> [PAYLOAD_HEX]
     */
    size_t idx = 0U;
    if(ntok < 7U) {
        return false;
    }

    RamsesFrameType verb;
    if(strcmp(tokens[0], "RQ") == 0) {
        verb = RamsesFrameTypeRQ;
    } else if(strcmp(tokens[0], "I") == 0) {
        verb = RamsesFrameTypeI;
    } else if(strcmp(tokens[0], "W") == 0) {
        verb = RamsesFrameTypeW;
    } else if(strcmp(tokens[0], "RP") == 0) {
        verb = RamsesFrameTypeRP;
    } else {
        /* Try skipping leading RSSI / "---" token */
        if(ntok < 8U) return false;
        idx = 1U;
        if(strcmp(tokens[1], "RQ") == 0) {
            verb = RamsesFrameTypeRQ;
        } else if(strcmp(tokens[1], "I") == 0) {
            verb = RamsesFrameTypeI;
        } else if(strcmp(tokens[1], "W") == 0) {
            verb = RamsesFrameTypeW;
        } else if(strcmp(tokens[1], "RP") == 0) {
            verb = RamsesFrameTypeRP;
        } else {
            return false;
        }
    }

    if(ntok < idx + 7U) {
        return false;
    }

    memset(out_pkt, 0, sizeof(*out_pkt));
    out_pkt->type = verb;

    /* Param0 (sequence) */
    const char* seq_tok = tokens[idx + 1U];
    if(strcmp(seq_tok, "---") != 0) {
        unsigned long seq_v = strtoul(seq_tok, NULL, 10);
        if(seq_v > 255UL) return false;
        out_pkt->flags |= RAMSES_FLAG_PARAM0;
        out_pkt->param[0] = (uint8_t)seq_v;
    }

    /* Addresses 0..2 */
    for(uint8_t a = 0U; a < 3U; a++) {
        const char* atok = tokens[idx + 2U + a];
        if(strcmp(atok, "--:------") != 0) {
            if(!ramses_node_id_parse(atok, &out_pkt->addr[a])) {
                return false;
            }
            out_pkt->flags |= (uint8_t)(RAMSES_FLAG_ADDR0 << a);
        }
    }

    /* Verify address combination is representable in RAMSES-II header */
    uint8_t hdr_check = 0U;
    if(!flags_to_header(out_pkt->type, out_pkt->flags, &hdr_check)) {
        return false;
    }

    /* Opcode */
    if(!parse_hex_u16(tokens[idx + 5U], &out_pkt->opcode)) {
        return false;
    }

    /* Length */
    unsigned long plen = strtoul(tokens[idx + 6U], NULL, 10);
    if(plen > RAMSES_MAX_PAYLOAD_LEN) {
        return false;
    }
    out_pkt->payload_len = (uint8_t)plen;

    /* Payload hex */
    if(out_pkt->payload_len > 0U) {
        if(ntok < idx + 8U) {
            return false;
        }
        const char* hex = tokens[idx + 7U];
        if(strlen(hex) != (size_t)out_pkt->payload_len * 2U) {
            return false;
        }
        for(size_t i = 0U; i < out_pkt->payload_len; i++) {
            int hi = hex_nibble(hex[i * 2U]);
            int lo = hex_nibble(hex[i * 2U + 1U]);
            if(hi < 0 || lo < 0) return false;
            out_pkt->payload[i] = (uint8_t)(((unsigned)hi << 4U) | (unsigned)lo);
        }
    }

    out_pkt->checksum_valid = true;
    return true;
}

/* ---- Standard Telemetry Frame Builders ---- */

static void build_common_header(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint16_t opcode) {
    memset(pkt, 0, sizeof(*pkt));
    pkt->type = RamsesFrameTypeI;
    pkt->addr[0] = *src;
    pkt->addr[0].valid = true;

    if(dst && dst->valid) {
        pkt->flags = RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR1;
        pkt->addr[1] = *dst;
        pkt->addr[1].valid = true;
    } else {
        pkt->flags = RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR2;
        pkt->addr[2] = *src;
        pkt->addr[2].valid = true;
    }
    pkt->opcode = opcode;
}

void ramses_build_ambient_frame(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint8_t zone_idx,
    int16_t temp_centic) {
    if(!pkt || !src) {
        return;
    }
    build_common_header(pkt, src, dst, RAMSES_OPCODE_AMBIENT_TEMP);
    pkt->payload_len = 3U;
    pkt->payload[0] = zone_idx;
    pkt->payload[1] = (uint8_t)(((uint16_t)temp_centic >> 8U) & 0xFFU);
    pkt->payload[2] = (uint8_t)((uint16_t)temp_centic & 0xFFU);
}

void ramses_build_setpoint_frame(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint8_t zone_idx,
    int16_t setpoint_centic) {
    if(!pkt || !src) {
        return;
    }
    build_common_header(pkt, src, dst, RAMSES_OPCODE_SETPOINT);
    pkt->payload_len = 3U;
    pkt->payload[0] = zone_idx;
    pkt->payload[1] = (uint8_t)(((uint16_t)setpoint_centic >> 8U) & 0xFFU);
    pkt->payload[2] = (uint8_t)((uint16_t)setpoint_centic & 0xFFU);
}

void ramses_build_demand_frame(
    RamsesPacket* pkt,
    const RamsesNodeId* src,
    const RamsesNodeId* dst,
    uint8_t domain_id,
    uint8_t demand_pct) {
    if(!pkt || !src) {
        return;
    }
    build_common_header(pkt, src, dst, RAMSES_OPCODE_HEAT_DEMAND);
    if(demand_pct > 100U) {
        demand_pct = 100U;
    }
    pkt->payload_len = 2U;
    pkt->payload[0] = domain_id;
    pkt->payload[1] = (uint8_t)(demand_pct * 2U);
}

void ramses_build_pairing_frame(RamsesPacket* pkt, const RamsesNodeId* src) {
    if(!pkt || !src) {
        return;
    }
    memset(pkt, 0, sizeof(*pkt));
    pkt->type = RamsesFrameTypeI;
    pkt->flags = RAMSES_FLAG_ADDR0 | RAMSES_FLAG_ADDR2;
    pkt->addr[0] = *src;
    pkt->addr[0].valid = true;
    pkt->addr[2] = *src;
    pkt->addr[2].valid = true;
    pkt->opcode = RAMSES_OPCODE_PAIRING;

    uint8_t addr_bytes[3];
    ramses_node_id_encode(src, addr_bytes);

    static const uint16_t k_offer_opcodes[3] = {
        RAMSES_OPCODE_AMBIENT_TEMP,
        RAMSES_OPCODE_SETPOINT,
        RAMSES_OPCODE_PAIRING,
    };

    pkt->payload_len = 18U;
    for(size_t i = 0U; i < 3U; i++) {
        size_t off = i * 6U;
        pkt->payload[off + 0U] = 0x00U;
        pkt->payload[off + 1U] = (uint8_t)((k_offer_opcodes[i] >> 8U) & 0xFFU);
        pkt->payload[off + 2U] = (uint8_t)(k_offer_opcodes[i] & 0xFFU);
        pkt->payload[off + 3U] = addr_bytes[0];
        pkt->payload[off + 4U] = addr_bytes[1];
        pkt->payload[off + 5U] = addr_bytes[2];
    }
}
