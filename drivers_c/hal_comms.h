#ifndef HAL_COMMS_H
#define HAL_COMMS_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Zero-Allocation Hardware Abstraction Layer (HAL)
 * Supports UART (RS-422/TTL), CAN-FD, MIL-STD-1553, ARINC 429, MAVLink v2, CCSDS
 * ============================================================================ */

#define HAL_SYNC_BYTE_0      0xA5U
#define HAL_SYNC_BYTE_1      0x5AU
#define HAL_MAX_PAYLOAD_LEN  64U
#define HAL_UART_HEADER_LEN  6U   /* sync(2) + msg_id(1) + seq(1) + len(1) + flags(1) */
#define HAL_UART_CRC_LEN     2U   /* CRC-16-CCITT */
#define HAL_CANFD_HEADER_LEN 8U   /* id(4) + seq(1) + len(1) + flags(2) */
#define HAL_CANFD_CRC_LEN    4U   /* CRC-32 */

typedef enum {
    HAL_OK = 0,
    HAL_ERR_BAD_ARG = -1,
    HAL_ERR_BAD_SYNC = -2,
    HAL_ERR_CRC_MISMATCH = -3,
    HAL_ERR_LEN_OVERFLOW = -4,
    HAL_ERR_TIMEOUT = -5,
    HAL_ERR_PARITY = -6
} HalStatus_t;

typedef enum {
    HAL_MSG_IMU = 0x01,
    HAL_MSG_GPS_INS = 0x02,
    HAL_MSG_BARO = 0x03,
    HAL_MSG_ACTUATOR_CMD = 0x04
} HalMsgId_t;

#pragma pack(push, 1)
typedef struct {
    float ax_mps2, ay_mps2, az_mps2;
    float gx_rads, gy_rads, gz_rads;
    uint32_t timestamp_us;
} HalImuSample_t;

typedef struct {
    double pos_n_m, pos_e_m, pos_d_m;
    float vel_n_mps, vel_e_mps, vel_d_mps;
    uint8_t fix_valid;
    uint8_t num_sats;
} HalGpsInsSample_t;

typedef struct {
    float altitude_m;
    float pressure_pa;
    float temperature_k;
} HalBaroSample_t;

typedef struct {
    float delta_pitch_rad;
    float delta_yaw_rad;
    float delta_roll_rad;
    uint8_t mode_flag;
} HalActuatorCmd_t;
#pragma pack(pop)

typedef struct {
    uint8_t expected_seq;
    uint64_t last_rx_us;
    uint64_t timeout_us;
    uint32_t rx_ok_count;
    uint32_t crc_err_count;
    uint32_t seq_drop_count;
    uint32_t timeout_count;
} HalLinkTracker_t;

/* CRC Utilities */
uint16_t hal_crc16_ccitt(const uint8_t* data, size_t len);
uint32_t hal_crc32_ieee(const uint8_t* data, size_t len);

void hal_link_tracker_init(HalLinkTracker_t* tr, uint64_t timeout_us);
HalStatus_t hal_link_check_timeout(HalLinkTracker_t* tr, uint64_t now_us);

/* UART (RS-422/TTL) Binary Framing (zero allocation) */
size_t hal_uart_encode(uint8_t msg_id,
                       uint8_t seq,
                       const uint8_t* payload,
                       uint8_t payload_len,
                       uint8_t* out_buf,
                       size_t out_cap);

HalStatus_t hal_uart_decode(const uint8_t* frame,
                            size_t frame_len,
                            uint8_t* out_msg_id,
                            uint8_t* out_seq,
                            uint8_t* out_payload,
                            uint8_t* out_payload_len,
                            HalLinkTracker_t* tracker,
                            uint64_t now_us);

/* CAN-FD Binary Framing with CRC-32 (zero allocation) */
size_t hal_canfd_encode(uint32_t can_id,
                        uint8_t seq,
                        const uint8_t* payload,
                        uint8_t payload_len,
                        uint8_t* out_buf,
                        size_t out_cap);

HalStatus_t hal_canfd_decode(const uint8_t* frame,
                             size_t frame_len,
                             uint32_t* out_can_id,
                             uint8_t* out_seq,
                             uint8_t* out_payload,
                             uint8_t* out_payload_len,
                             HalLinkTracker_t* tracker,
                             uint64_t now_us);

/* MIL-STD-1553 20-bit Word (16-bit data + odd parity packed in uint32_t) */
uint32_t hal_mil1553_encode_word(uint16_t payload16, uint8_t is_cmd_status);
HalStatus_t hal_mil1553_decode_word(uint32_t word, uint16_t* out_payload16, uint8_t* out_is_cmd_status);

/* ARINC 429 32-bit Word Codec (Label[8], SDI[2], Data[19], SSM[2], OddParity[1]) */
uint32_t hal_arinc429_encode(uint8_t label, uint8_t sdi, uint32_t data19, uint8_t ssm);
HalStatus_t hal_arinc429_decode(uint32_t word, uint8_t* out_label, uint8_t* out_sdi, uint32_t* out_data19, uint8_t* out_ssm);

/* MAVLink v2 Packet Codec */
size_t hal_mavlink2_encode(uint8_t seq,
                           uint8_t sys_id,
                           uint8_t comp_id,
                           uint32_t msg_id,
                           const uint8_t* payload,
                           uint8_t payload_len,
                           uint8_t* out_buf,
                           size_t out_cap);

HalStatus_t hal_mavlink2_decode(const uint8_t* frame,
                                size_t frame_len,
                                uint32_t* out_msg_id,
                                uint8_t* out_seq,
                                uint8_t* out_payload,
                                uint8_t* out_payload_len);

/* CCSDS Space Packet Primary Header + Payload Codec */
size_t hal_ccsds_encode(uint16_t apid,
                        uint16_t seq_count,
                        const uint8_t* payload,
                        uint16_t payload_len,
                        uint8_t* out_buf,
                        size_t out_cap);

HalStatus_t hal_ccsds_decode(const uint8_t* frame,
                             size_t frame_len,
                             uint16_t* out_apid,
                             uint16_t* out_seq_count,
                             uint8_t* out_payload,
                             uint16_t* out_payload_len);

#ifdef __cplusplus
}
#endif

#endif // HAL_COMMS_H
