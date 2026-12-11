#include "ir_framing.h"
#include <string.h>

/* 16エントリ・ニブルテーブルによる省ROM IEEE 802.3 CRC32 */
static const uint32_t k_crc32_nibble[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
};

static uint32_t crc32_update(uint32_t crc, const uint8_t *data, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        crc = (crc >> 4) ^ k_crc32_nibble[crc & 0x0Fu];
        crc = (crc >> 4) ^ k_crc32_nibble[crc & 0x0Fu];
    }
    return crc;
}

uint32_t ir_crc32(const uint8_t *data, size_t len) {
    if (!data && len > 0) return 0u;
    return ~crc32_update(0xFFFFFFFFu, data, len);
}

/* 公理6: ヘッダ（crc32 欄 = 0）とペイロードを一括保護。pkt_type/flags/payload_len の
 * 1ビット破損で別種パケットとして受理される事故を防ぐ（tests/test_properties.c P3）。 */
static uint32_t packet_crc32(const ir_packet_header_t *hdr, const uint8_t *payload, size_t payload_len) {
    ir_packet_header_t h = *hdr;
    h.crc32 = 0u;
    uint32_t crc = crc32_update(0xFFFFFFFFu, (const uint8_t *)&h, sizeof(h));
    if (payload_len > 0) crc = crc32_update(crc, payload, payload_len);
    return ~crc;
}

size_t ir_packet_pack(
    uint8_t *out_buf,
    size_t out_cap,
    ir_packet_type_t pkt_type,
    uint16_t flags,
    const uint8_t *payload,
    size_t payload_len
) {
    if (!out_buf) return 0;
    if (payload_len > IR_MAX_BUFFER_BYTES) return 0;
    if (payload_len > 0 && !payload) return 0;
    size_t total = sizeof(ir_packet_header_t) + payload_len;
    if (out_cap < total) return 0;

    ir_packet_header_t hdr;
    hdr.magic       = IR_MAGIC;
    hdr.version     = IR_PROTOCOL_VERSION;
    hdr.pkt_type    = (uint8_t)pkt_type;
    hdr.flags       = flags;
    hdr.payload_len = (uint32_t)payload_len;
    hdr.crc32       = packet_crc32(&hdr, payload, payload_len);

    memcpy(out_buf, &hdr, sizeof(hdr));
    if (payload_len > 0) {
        memcpy(out_buf + sizeof(hdr), payload, payload_len);
    }
    return total;
}

bool ir_packet_validate(
    const uint8_t *pkt_buf,
    size_t pkt_len,
    ir_packet_header_t *out_hdr,
    const uint8_t **out_payload
) {
    if (!pkt_buf || pkt_len < sizeof(ir_packet_header_t)) {
        return false;
    }
    ir_packet_header_t hdr;
    memcpy(&hdr, pkt_buf, sizeof(hdr));
    if (hdr.magic != IR_MAGIC || hdr.version != IR_PROTOCOL_VERSION) {
        return false;
    }
    if (hdr.payload_len > IR_MAX_BUFFER_BYTES) {
        return false;
    }
    if (pkt_len < sizeof(hdr) + (size_t)hdr.payload_len) {
        return false;
    }
    const uint8_t *payload = pkt_buf + sizeof(hdr);
    uint32_t computed = packet_crc32(&hdr, payload, hdr.payload_len);
    if (computed != hdr.crc32) {
        return false;
    }
    if (out_hdr) *out_hdr = hdr;
    if (out_payload) *out_payload = payload;
    return true;
}

size_t ir_cobs_encode(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap) {
    if (!out || out_cap < 2) return 0;
    if (in_len > 0 && !in) return 0;

    size_t read_idx = 0;
    size_t write_idx = 1;
    size_t code_idx = 0;
    uint8_t code = 1;

    while (read_idx < in_len) {
        if (write_idx >= out_cap) return 0;
        if (in[read_idx] == 0u) {
            out[code_idx] = code;
            code = 1;
            code_idx = write_idx++;
            read_idx++;
        } else {
            out[write_idx++] = in[read_idx++];
            code++;
            if (code == 0xFFu) {
                out[code_idx] = code;
                code = 1;
                code_idx = write_idx++;
            }
        }
    }
    if (code_idx >= out_cap || write_idx >= out_cap) return 0;
    out[code_idx] = code;
    out[write_idx++] = 0x00u; /* フレーム終端デリミタ */
    return write_idx;
}

size_t ir_cobs_decode(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap) {
    if (!in || !out || in_len == 0) return 0;

    /* 末尾の 0x00 デリミタがあれば除く */
    size_t effective_len = in_len;
    if (in[effective_len - 1] == 0x00u) {
        effective_len--;
    }
    if (effective_len == 0) return 0;

    size_t read_idx = 0;
    size_t write_idx = 0;

    while (read_idx < effective_len) {
        uint8_t code = in[read_idx];
        if (code == 0u) {
            return 0; /* フレーム途中の 0x00 は不正 */
        }
        if (read_idx + (size_t)code > effective_len + 1u) {
            return 0; /* 境界超過 */
        }
        read_idx++;
        for (uint8_t i = 1; i < code; ++i) {
            if (read_idx >= effective_len || write_idx >= out_cap) return 0;
            uint8_t b = in[read_idx++];
            if (b == 0u) return 0;
            out[write_idx++] = b;
        }
        if (code < 0xFFu && read_idx < effective_len) {
            if (write_idx >= out_cap) return 0;
            out[write_idx++] = 0x00u;
        }
    }
    return write_idx;
}

void ir_cobs_rx_init(ir_cobs_rx_t *rx, uint8_t *buf, size_t cap) {
    if (!rx) return;
    rx->buf = buf;
    rx->cap = cap;
    rx->len = 0;
    rx->overflowing = false;
    rx->frames_received = 0;
    rx->overflow_drops = 0;
}

void ir_cobs_rx_reset(ir_cobs_rx_t *rx) {
    if (!rx) return;
    rx->len = 0;
    rx->overflowing = false;
}

size_t ir_cobs_rx_feed(
    ir_cobs_rx_t *rx,
    const uint8_t *chunk,
    size_t chunk_len,
    ir_cobs_frame_cb_t on_frame,
    void *user_arg
) {
    if (!rx || !rx->buf || rx->cap == 0 || (!chunk && chunk_len > 0)) {
        return 0;
    }

    size_t completed = 0;
    for (size_t i = 0; i < chunk_len; ++i) {
        uint8_t b = chunk[i];
        if (b == 0x00u) {
            if (rx->overflowing) {
                /* 溢れフレームを破棄し、次のフレーム先頭へ再同期 */
                rx->overflowing = false;
                rx->len = 0;
            } else if (rx->len > 0) {
                rx->frames_received++;
                completed++;
                if (on_frame) {
                    on_frame(rx->buf, rx->len, user_arg);
                }
                rx->len = 0;
            }
            /* 空デリミタ (0x00 連続) はアイドル同期として無視 */
        } else if (!rx->overflowing) {
            if (rx->len < rx->cap) {
                rx->buf[rx->len++] = b;
            } else {
                rx->overflowing = true;
                rx->len = 0;
                rx->overflow_drops++;
            }
        }
    }
    return completed;
}
