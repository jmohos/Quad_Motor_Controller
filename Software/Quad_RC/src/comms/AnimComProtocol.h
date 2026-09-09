#pragma once
/*
 * AnimComProtocol.h -- AnimCom RS485 wire format (unchanged from the
 * pre-rewrite firmware; the animation controller already speaks it).
 *
 * Frame layout:
 *   byte 0   sync0        0x55
 *   byte 1   sync1        0xAA
 *   byte 2   station_id   0x00 master, 0x01-0xFE endpoint, 0xFF broadcast
 *   byte 3   seq          rolling sender sequence
 *   byte 4   msg_type     ANIMCOM_MSG_*
 *   byte 5   payload_len  0-32
 *   byte 6+  payload      message-specific bytes
 *   final 2  crc16        CRC-16/CCITT over bytes 2 through payload end
 *
 * Physical layer:
 *   RS485 half duplex, 115200 baud, 8N1, master to endpoints.
 *   Today the link is one-way; msg type 0x05 is reserved so station status
 *   reporting can be added later without renumbering (design notes).
 */

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>

#define ANIMCOM_SYNC0            0x55u
#define ANIMCOM_SYNC1            0xAAu
#define ANIMCOM_STATION_MASTER   0x00u
#define ANIMCOM_STATION_BCAST    0xFFu
#define ANIMCOM_MAX_PAYLOAD      32u
#define ANIMCOM_FRAME_OVERHEAD   8u
#define ANIMCOM_MAX_FRAME        (ANIMCOM_FRAME_OVERHEAD + ANIMCOM_MAX_PAYLOAD)

#define ANIMCOM_MSG_CONTROL_STATE   0x01u
#define ANIMCOM_MSG_TRIGGER_EFFECT  0x02u
#define ANIMCOM_MSG_MANUAL_SINGLE   0x03u
#define ANIMCOM_MSG_MANUAL_BULK     0x04u
#define ANIMCOM_MSG_STATUS_REPORT   0x05u   /* reserved: station -> master */

/*
 * CONTROL_STATE payload (0x01) -- 3 bytes
 *   [0] state       0=STOP, 1=RUN_AUTO, 2=MANUAL
 *   [1] pattern     animation pattern number, used in RUN_AUTO
 *   [2] show_intensity 0-200 percent, used in RUN_AUTO
 */
#define ANIMCOM_STATE_STOP      0u
#define ANIMCOM_STATE_RUN_AUTO  1u
#define ANIMCOM_STATE_MANUAL    2u

/*
 * MANUAL_SINGLE payload (0x03) -- 6 bytes
 *   [0] channel_index   0..1 = motors 1/2, 2..3 = servos 3/4
 *   [1] cmd_type
 *   [2..5] value int32 little-endian
 */
#define ANIMCOM_CMD_SPEED_PERCENT      0x01u
#define ANIMCOM_CMD_SPEED_DEG_PER_SEC  0x02u
#define ANIMCOM_CMD_POSITION_DEG       0x03u

#define ANIMCOM_EFFECT_AUDIO_PLAY   0x01u
#define ANIMCOM_EFFECT_MOTION_SPEC  0x02u

typedef struct {
    uint8_t station_id;
    uint8_t seq;
    uint8_t msg_type;
    uint8_t payload_len;
    uint8_t payload[ANIMCOM_MAX_PAYLOAD];
} AnimComFrame;

static inline uint16_t animcom_crc16(const uint8_t *data, uint8_t len)
{
    uint16_t crc = 0xFFFFu;
    while (len--) {
        crc ^= ((uint16_t)(*data++) << 8u);
        uint8_t i;
        for (i = 0u; i < 8u; i++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1u) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }
    return crc;
}

#ifdef __cplusplus
}
#endif
