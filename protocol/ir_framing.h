#ifndef ESP32_SVG_IR_FRAMING_H
#define ESP32_SVG_IR_FRAMING_H

#include "ir_spec.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * IEEE 802.3 CRC32 (多項式 0xEDB88320) を計算する。ゼロヒープ・省ROM。
 */
uint32_t ir_crc32(const uint8_t *data, size_t len);

/**
 * パケット（ヘッダ + ペイロード）を組み立て、ヘッダ＋ペイロード全体の CRC32 を付与する。
 * 成功時は総バイト数、バッファ不足時は 0 を返す。
 */
size_t ir_packet_pack(
    uint8_t *out_buf,
    size_t out_cap,
    ir_packet_type_t pkt_type,
    uint16_t flags,
    const uint8_t *payload,
    size_t payload_len
);

/**
 * パケットヘッダ・長さ・CRC32 を検証し、ペイロード先頭ポインタとヘッダを取り出す。
 */
bool ir_packet_validate(
    const uint8_t *pkt_buf,
    size_t pkt_len,
    ir_packet_header_t *out_hdr,
    const uint8_t **out_payload
);

/**
 * COBS エンコード（UART/シリアル転送用、終端 0x00 デリミタ付き）。
 * out_cap は最低 in_len + (in_len / 254) + 2 バイト必要。
 */
size_t ir_cobs_encode(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap);

/**
 * COBS デコード（終端 0x00 は含めても含めなくても可）。
 * 破損フレーム時は 0 を返す。
 */
size_t ir_cobs_decode(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* ESP32_SVG_IR_FRAMING_H */
