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
 *   Show control is one-way. A station transmits only to answer a request
 *   addressed to it alone (never a broadcast), so the bus never has two
 *   talkers.
 *
 * Replies (station -> master): station_id is the REPLYING station's own ID
 * and msg_type is the request's type | ANIMCOM_REPLY. Every other station
 * drops the frame on its station_id, exactly as for traffic to a neighbour.
 *
 * Only one master may drive the bus at a time. Each station has its own
 * RS485 run back to the animation controller's splitter; for maintenance
 * the station's cable is moved to a laptop's USB-RS485 adapter, and the
 * laptop tools stand in for the controller. Of the requests below, the
 * controller itself sends only EVENTS and (tablet, DIAGNOSTICS page)
 * UPDATE_STATUS.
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
#define ANIMCOM_MSG_CONSOLE_IN      0x06u   /* typed text for the console */
#define ANIMCOM_MSG_CONSOLE_POLL    0x07u   /* ask for buffered console output */

#define ANIMCOM_REPLY               0x80u   /* msg_type flag on station replies */

/*
 * EVENTS (0x05) -- how a controller learns that a figure reached a point in
 * its cycle, e.g. to play a sound. Sent by the controller while the show runs,
 * to one station, no payload. Not show-link activity.
 *   Reply 0x85, 4 bytes:
 *   [0] events since power-up: 0 = none yet, then 1..255, 1..255, ...
 *   [1] id of the latest event. Ids are per station; see ANIMCOM_EVENT_*
 *   [2..3] its age in ms, uint16 little-endian, 65535 = that or older
 * A new event is a changed [0], so a lost reply costs nothing: the next one
 * still shows it. Two events between two requests: only the later is seen.
 */
#define ANIMCOM_MSG_EVENTS          0x05u
#define ANIMCOM_EVENTS_REPLY_LEN    4u
#define ANIMCOM_EVENT_LION_LIFT     1u   /* station 8: coil at the top, the lion starts to tilt up */
#define ANIMCOM_EVENT_LION_END      2u   /* station 8: the coil starts down */
#define ANIMCOM_EVENT_HALTED        255u /* any station: its program stopped part-way */

/*
 * Remote console. These frames are maintenance traffic: they do not count
 * as show-link activity, so a laptop polling a station leaves it in local
 * mode rather than handing its show to a "master" that sends no show state.
 *
 * CONSOLE_IN (0x06) -- 1..32 bytes of text, fed to the console as if typed.
 *   Lines end in '\r'. Reply 0x86, payload [0] = the request's seq, so the
 *   sender can retry a lost frame. A retry must reuse the seq and be the
 *   very next frame sent; it is then acked again but not re-applied.
 *
 * CONSOLE_POLL (0x07) -- no payload. Reply: a burst of one or more 0x87
 *   frames, each [0] flags, [1..] text. ANIMCOM_CONSOLE_END marks the
 *   burst's last frame; ANIMCOM_CONSOLE_MORE on it means output is still
 *   buffered, so poll again straight away. An idle station answers one
 *   frame with no text.
 */
#define ANIMCOM_CONSOLE_MORE        0x01u
#define ANIMCOM_CONSOLE_END         0x02u

/*
 * Remote program load (maintenance traffic, addressed to one station only).
 * The image - the build's firmware.bin, optionally gzipped - is staged in
 * LittleFS and installed at the next boot by the framework's OTA loader, so
 * a power cut at any point leaves the station runnable.
 *
 *   UPDATE_BEGIN  0x10  [0..3] size, [4..7] CRC-32 of the image (zlib),
 *                       [8..11] ANIMCOM_UPDATE_KEY.  Reply 0x90 [status].
 *                       Refused while the show runs or the axes home; once
 *                       accepted every motor coasts until reboot or abort.
 *   UPDATE_DATA   0x11  [0..3] offset, [4..] 1..28 image bytes. No reply:
 *                       bytes at the expected offset are taken, anything
 *                       else is ignored, so a lost frame costs a resend.
 *   UPDATE_STATUS 0x12  Reply 0x92 [status][1..4] next expected offset.
 *   UPDATE_END    0x13  Check length, CRC and image type, then stage.
 *                       Reply 0x93 [status].
 *   UPDATE_COMMIT 0x14  [0..3] ANIMCOM_UPDATE_KEY. Reply 0x94 [status],
 *                       then the station reboots into the new program.
 *   UPDATE_ABORT  0x15  Reply 0x95 [status]; discards the image and
 *                       releases the motors.
 *
 * All multi-byte fields little-endian. A session with no update frame for
 * ANIMCOM_UPDATE_IDLE_MS is abandoned as if aborted.
 */
#define ANIMCOM_MSG_UPDATE_BEGIN    0x10u
#define ANIMCOM_MSG_UPDATE_DATA     0x11u
#define ANIMCOM_MSG_UPDATE_STATUS   0x12u
#define ANIMCOM_MSG_UPDATE_END      0x13u
#define ANIMCOM_MSG_UPDATE_COMMIT   0x14u
#define ANIMCOM_MSG_UPDATE_ABORT    0x15u

#define ANIMCOM_UPDATE_KEY          0x21434D51u   /* "QMC!" on the wire */
#define ANIMCOM_UPDATE_DATA_MAX     28u
#define ANIMCOM_UPDATE_IDLE_MS      30000u

#define ANIMCOM_UPD_OK              0u
#define ANIMCOM_UPD_BUSY            1u   /* show running or homing */
#define ANIMCOM_UPD_BAD_KEY         2u
#define ANIMCOM_UPD_BAD_SIZE        3u
#define ANIMCOM_UPD_FS_ERROR        4u   /* could not stage the image */
#define ANIMCOM_UPD_NOT_ACTIVE      5u   /* no session (never begun, aborted, timed out) */
#define ANIMCOM_UPD_INCOMPLETE      6u
#define ANIMCOM_UPD_BAD_CRC         7u
#define ANIMCOM_UPD_BAD_IMAGE       8u   /* not this firmware, or not gzip */
#define ANIMCOM_UPD_NOT_STAGED      9u   /* COMMIT before a good END */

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
