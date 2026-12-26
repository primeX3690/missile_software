#include "hal_comms.h"
#include <string.h>

static uint8_t calc_odd_parity32(uint32_t v) {
    uint32_t ones = 0U;
    while (v != 0U) {
        ones += (v & 1U);
        v >>= 1U;
    }
    return (ones & 1U) ? 0U : 1U;
}

uint16_t hal_crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFU;
    if (!data) {
        return crc;
    }
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (uint8_t b = 0; b < 8U; ++b) {
            if (crc & 0x8000U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

uint32_t hal_crc32_ieee(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFU;
    if (!data) {
        return crc;
    }
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (uint8_t b = 0; b < 8U; ++b) {
            if (crc & 1U) {
                crc = (crc >> 1U) ^ 0xEDB88320U;
            } else {
                crc >>= 1U;
            }
        }
    }
    return ~crc;
}

void hal_link_tracker_init(HalLinkTracker_t* tr, uint64_t timeout_us) {
    if (!tr) {
        return;
    }
    memset(tr, 0, sizeof(*tr));
    tr->timeout_us = (timeout_us > 0U) ? timeout_us : 50000U;
}

HalStatus_t hal_link_check_timeout(HalLinkTracker_t* tr, uint64_t now_us) {
    if (!tr) {
        return HAL_ERR_BAD_ARG;
    }
    if (tr->rx_ok_count > 0U && (now_us > tr->last_rx_us) && ((now_us - tr->last_rx_us) > tr->timeout_us)) {
        tr->timeout_count++;
        return HAL_ERR_TIMEOUT;
    }
    return HAL_OK;
}

size_t hal_uart_encode(uint8_t msg_id,
                       uint8_t seq,
                       const uint8_t* payload,
                       uint8_t payload_len,
                       uint8_t* out_buf,
                       size_t out_cap) {
    if (!out_buf || payload_len > HAL_MAX_PAYLOAD_LEN) {
        return 0U;
    }
    const size_t total = HAL_UART_HEADER_LEN + (size_t)payload_len + HAL_UART_CRC_LEN;
    if (out_cap < total) {
        return 0U;
    }
    out_buf[0] = HAL_SYNC_BYTE_0;
    out_buf[1] = HAL_SYNC_BYTE_1;
    out_buf[2] = msg_id;
    out_buf[3] = seq;
    out_buf[4] = payload_len;
    out_buf[5] = 0x00U;
    if (payload_len > 0U && payload) {
        memcpy(&out_buf[HAL_UART_HEADER_LEN], payload, payload_len);
    }
    const uint16_t crc = hal_crc16_ccitt(out_buf, HAL_UART_HEADER_LEN + (size_t)payload_len);
    out_buf[HAL_UART_HEADER_LEN + payload_len] = (uint8_t)(crc & 0xFFU);
    out_buf[HAL_UART_HEADER_LEN + payload_len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    return total;
}

HalStatus_t hal_uart_decode(const uint8_t* frame,
                            size_t frame_len,
                            uint8_t* out_msg_id,
                            uint8_t* out_seq,
                            uint8_t* out_payload,
                            uint8_t* out_payload_len,
                            HalLinkTracker_t* tracker,
                            uint64_t now_us) {
    if (!frame || !out_msg_id || !out_seq || !out_payload_len) {
        return HAL_ERR_BAD_ARG;
    }
    if (frame_len < (HAL_UART_HEADER_LEN + HAL_UART_CRC_LEN)) {
        return HAL_ERR_LEN_OVERFLOW;
    }
    if (frame[0] != HAL_SYNC_BYTE_0 || frame[1] != HAL_SYNC_BYTE_1) {
        return HAL_ERR_BAD_SYNC;
    }
    const uint8_t plen = frame[4];
    if (plen > HAL_MAX_PAYLOAD_LEN || frame_len < (HAL_UART_HEADER_LEN + (size_t)plen + HAL_UART_CRC_LEN)) {
        return HAL_ERR_LEN_OVERFLOW;
    }
    const uint16_t rx_crc = (uint16_t)frame[HAL_UART_HEADER_LEN + plen] |
                            (uint16_t)((uint16_t)frame[HAL_UART_HEADER_LEN + plen + 1U] << 8U);
    const uint16_t calc_crc = hal_crc16_ccitt(frame, HAL_UART_HEADER_LEN + (size_t)plen);
    if (rx_crc != calc_crc) {
        if (tracker) {
            tracker->crc_err_count++;
        }
        return HAL_ERR_CRC_MISMATCH;
    }

    *out_msg_id = frame[2];
    *out_seq = frame[3];
    *out_payload_len = plen;
    if (plen > 0U && out_payload) {
        memcpy(out_payload, &frame[HAL_UART_HEADER_LEN], plen);
    }
    if (tracker) {
        if (tracker->rx_ok_count > 0U && frame[3] != tracker->expected_seq) {
            tracker->seq_drop_count++;
        }
        tracker->expected_seq = (uint8_t)(frame[3] + 1U);
        tracker->last_rx_us = now_us;
        tracker->rx_ok_count++;
    }
    return HAL_OK;
}

size_t hal_canfd_encode(uint32_t can_id,
                        uint8_t seq,
                        const uint8_t* payload,
                        uint8_t payload_len,
                        uint8_t* out_buf,
                        size_t out_cap) {
    if (!out_buf || payload_len > HAL_MAX_PAYLOAD_LEN) {
        return 0U;
    }
    const size_t total = HAL_CANFD_HEADER_LEN + (size_t)payload_len + HAL_CANFD_CRC_LEN;
    if (out_cap < total) {
        return 0U;
    }
    out_buf[0] = (uint8_t)(can_id & 0xFFU);
    out_buf[1] = (uint8_t)((can_id >> 8U) & 0xFFU);
    out_buf[2] = (uint8_t)((can_id >> 16U) & 0xFFU);
    out_buf[3] = (uint8_t)((can_id >> 24U) & 0xFFU);
    out_buf[4] = seq;
    out_buf[5] = payload_len;
    out_buf[6] = 0xFDU;
    out_buf[7] = 0x00U;
    if (payload_len > 0U && payload) {
        memcpy(&out_buf[HAL_CANFD_HEADER_LEN], payload, payload_len);
    }
    const uint32_t crc = hal_crc32_ieee(out_buf, HAL_CANFD_HEADER_LEN + (size_t)payload_len);
    out_buf[HAL_CANFD_HEADER_LEN + payload_len + 0U] = (uint8_t)(crc & 0xFFU);
    out_buf[HAL_CANFD_HEADER_LEN + payload_len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    out_buf[HAL_CANFD_HEADER_LEN + payload_len + 2U] = (uint8_t)((crc >> 16U) & 0xFFU);
    out_buf[HAL_CANFD_HEADER_LEN + payload_len + 3U] = (uint8_t)((crc >> 24U) & 0xFFU);
    return total;
}

HalStatus_t hal_canfd_decode(const uint8_t* frame,
                             size_t frame_len,
                             uint32_t* out_can_id,
                             uint8_t* out_seq,
                             uint8_t* out_payload,
                             uint8_t* out_payload_len,
                             HalLinkTracker_t* tracker,
                             uint64_t now_us) {
    if (!frame || !out_can_id || !out_seq || !out_payload_len) {
        return HAL_ERR_BAD_ARG;
    }
    if (frame_len < (HAL_CANFD_HEADER_LEN + HAL_CANFD_CRC_LEN) || frame[6] != 0xFDU) {
        return HAL_ERR_BAD_SYNC;
    }
    const uint8_t plen = frame[5];
    if (plen > HAL_MAX_PAYLOAD_LEN || frame_len < (HAL_CANFD_HEADER_LEN + (size_t)plen + HAL_CANFD_CRC_LEN)) {
        return HAL_ERR_LEN_OVERFLOW;
    }
    const size_t crc_off = HAL_CANFD_HEADER_LEN + (size_t)plen;
    const uint32_t rx_crc = (uint32_t)frame[crc_off] |
                            ((uint32_t)frame[crc_off + 1U] << 8U) |
                            ((uint32_t)frame[crc_off + 2U] << 16U) |
                            ((uint32_t)frame[crc_off + 3U] << 24U);
    const uint32_t calc_crc = hal_crc32_ieee(frame, crc_off);
    if (rx_crc != calc_crc) {
        if (tracker) {
            tracker->crc_err_count++;
        }
        return HAL_ERR_CRC_MISMATCH;
    }

    *out_can_id = (uint32_t)frame[0] |
                  ((uint32_t)frame[1] << 8U) |
                  ((uint32_t)frame[2] << 16U) |
                  ((uint32_t)frame[3] << 24U);
    *out_seq = frame[4];
    *out_payload_len = plen;
    if (plen > 0U && out_payload) {
        memcpy(out_payload, &frame[HAL_CANFD_HEADER_LEN], plen);
    }
    if (tracker) {
        if (tracker->rx_ok_count > 0U && frame[4] != tracker->expected_seq) {
            tracker->seq_drop_count++;
        }
        tracker->expected_seq = (uint8_t)(frame[4] + 1U);
        tracker->last_rx_us = now_us;
        tracker->rx_ok_count++;
    }
    return HAL_OK;
}

uint32_t hal_mil1553_encode_word(uint16_t payload16, uint8_t is_cmd_status) {
    const uint32_t sync = is_cmd_status ? 0x20000U : 0x10000U;
    const uint32_t body = (uint32_t)payload16 << 1U;
    const uint32_t parity = (uint32_t)calc_odd_parity32(body);
    return sync | body | parity;
}

HalStatus_t hal_mil1553_decode_word(uint32_t word, uint16_t* out_payload16, uint8_t* out_is_cmd_status) {
    if (!out_payload16 || !out_is_cmd_status) {
        return HAL_ERR_BAD_ARG;
    }
    const uint32_t body = word & 0x1FFFEU;
    const uint8_t rx_parity = (uint8_t)(word & 1U);
    if (rx_parity != calc_odd_parity32(body)) {
        return HAL_ERR_PARITY;
    }
    *out_is_cmd_status = ((word & 0x20000U) != 0U) ? 1U : 0U;
    *out_payload16 = (uint16_t)(body >> 1U);
    return HAL_OK;
}

uint32_t hal_arinc429_encode(uint8_t label, uint8_t sdi, uint32_t data19, uint8_t ssm) {
    uint32_t w = (uint32_t)label |
                 (((uint32_t)(sdi & 0x03U)) << 8U) |
                 ((data19 & 0x7FFFFU) << 10U) |
                 (((uint32_t)(ssm & 0x03U)) << 29U);
    const uint32_t parity = (uint32_t)calc_odd_parity32(w & 0x7FFFFFFFU);
    w |= (parity << 31U);
    return w;
}

HalStatus_t hal_arinc429_decode(uint32_t word, uint8_t* out_label, uint8_t* out_sdi, uint32_t* out_data19, uint8_t* out_ssm) {
    if (!out_label || !out_sdi || !out_data19 || !out_ssm) {
        return HAL_ERR_BAD_ARG;
    }
    const uint8_t rx_parity = (uint8_t)((word >> 31U) & 1U);
    if (rx_parity != calc_odd_parity32(word & 0x7FFFFFFFU)) {
        return HAL_ERR_PARITY;
    }
    *out_label = (uint8_t)(word & 0xFFU);
    *out_sdi = (uint8_t)((word >> 8U) & 0x03U);
    *out_data19 = (word >> 10U) & 0x7FFFFU;
    *out_ssm = (uint8_t)((word >> 29U) & 0x03U);
    return HAL_OK;
}

size_t hal_mavlink2_encode(uint8_t seq,
                           uint8_t sys_id,
                           uint8_t comp_id,
                           uint32_t msg_id,
                           const uint8_t* payload,
                           uint8_t payload_len,
                           uint8_t* out_buf,
                           size_t out_cap) {
    if (!out_buf || payload_len > HAL_MAX_PAYLOAD_LEN) {
        return 0U;
    }
    const size_t total = 10U + (size_t)payload_len + 2U;
    if (out_cap < total) {
        return 0U;
    }
    out_buf[0] = 0xFDU; /* MAVLink v2 STX */
    out_buf[1] = payload_len;
    out_buf[2] = 0x00U; /* incompat flags */
    out_buf[3] = 0x00U; /* compat flags */
    out_buf[4] = seq;
    out_buf[5] = sys_id;
    out_buf[6] = comp_id;
    out_buf[7] = (uint8_t)(msg_id & 0xFFU);
    out_buf[8] = (uint8_t)((msg_id >> 8U) & 0xFFU);
    out_buf[9] = (uint8_t)((msg_id >> 16U) & 0xFFU);
    if (payload_len > 0U && payload) {
        memcpy(&out_buf[10], payload, payload_len);
    }
    const uint16_t crc = hal_crc16_ccitt(&out_buf[1], 9U + (size_t)payload_len);
    out_buf[10U + payload_len] = (uint8_t)(crc & 0xFFU);
    out_buf[11U + payload_len] = (uint8_t)((crc >> 8U) & 0xFFU);
    return total;
}

HalStatus_t hal_mavlink2_decode(const uint8_t* frame,
                                size_t frame_len,
                                uint32_t* out_msg_id,
                                uint8_t* out_seq,
                                uint8_t* out_payload,
                                uint8_t* out_payload_len) {
    if (!frame || !out_msg_id || !out_seq || !out_payload_len) {
        return HAL_ERR_BAD_ARG;
    }
    if (frame_len < 12U || frame[0] != 0xFDU) {
        return HAL_ERR_BAD_SYNC;
    }
    const uint8_t plen = frame[1];
    if (plen > HAL_MAX_PAYLOAD_LEN || frame_len < (12U + (size_t)plen)) {
        return HAL_ERR_LEN_OVERFLOW;
    }
    const uint16_t rx_crc = (uint16_t)frame[10U + plen] |
                            (uint16_t)((uint16_t)frame[11U + plen] << 8U);
    const uint16_t calc_crc = hal_crc16_ccitt(&frame[1], 9U + (size_t)plen);
    if (rx_crc != calc_crc) {
        return HAL_ERR_CRC_MISMATCH;
    }
    *out_seq = frame[4];
    *out_msg_id = (uint32_t)frame[7] | ((uint32_t)frame[8] << 8U) | ((uint32_t)frame[9] << 16U);
    *out_payload_len = plen;
    if (plen > 0U && out_payload) {
        memcpy(out_payload, &frame[10], plen);
    }
    return HAL_OK;
}

size_t hal_ccsds_encode(uint16_t apid,
                        uint16_t seq_count,
                        const uint8_t* payload,
                        uint16_t payload_len,
                        uint8_t* out_buf,
                        size_t out_cap) {
    if (!out_buf || payload_len == 0U || payload_len > HAL_MAX_PAYLOAD_LEN) {
        return 0U;
    }
    const size_t total = 6U + (size_t)payload_len;
    if (out_cap < total) {
        return 0U;
    }
    const uint16_t id = (uint16_t)(apid & 0x07FFU);
    const uint16_t seq = (uint16_t)(0xC000U | (seq_count & 0x3FFFU));
    const uint16_t pkt_len = (uint16_t)(payload_len - 1U);
    out_buf[0] = (uint8_t)((id >> 8U) & 0xFFU);
    out_buf[1] = (uint8_t)(id & 0xFFU);
    out_buf[2] = (uint8_t)((seq >> 8U) & 0xFFU);
    out_buf[3] = (uint8_t)(seq & 0xFFU);
    out_buf[4] = (uint8_t)((pkt_len >> 8U) & 0xFFU);
    out_buf[5] = (uint8_t)(pkt_len & 0xFFU);
    if (payload) {
        memcpy(&out_buf[6], payload, payload_len);
    }
    return total;
}

HalStatus_t hal_ccsds_decode(const uint8_t* frame,
                             size_t frame_len,
                             uint16_t* out_apid,
                             uint16_t* out_seq_count,
                             uint8_t* out_payload,
                             uint16_t* out_payload_len) {
    if (!frame || !out_apid || !out_seq_count || !out_payload_len) {
        return HAL_ERR_BAD_ARG;
    }
    if (frame_len < 7U) {
        return HAL_ERR_LEN_OVERFLOW;
    }
    const uint16_t id = (uint16_t)(((uint16_t)frame[0] << 8U) | frame[1]);
    const uint16_t seq = (uint16_t)(((uint16_t)frame[2] << 8U) | frame[3]);
    const uint16_t pkt_len = (uint16_t)(((uint16_t)frame[4] << 8U) | frame[5]);
    const uint16_t plen = (uint16_t)(pkt_len + 1U);
    if (plen > HAL_MAX_PAYLOAD_LEN || frame_len < (6U + (size_t)plen)) {
        return HAL_ERR_LEN_OVERFLOW;
    }
    *out_apid = (uint16_t)(id & 0x07FFU);
    *out_seq_count = (uint16_t)(seq & 0x3FFFU);
    *out_payload_len = plen;
    if (out_payload) {
        memcpy(out_payload, &frame[6], plen);
    }
    return HAL_OK;
}
