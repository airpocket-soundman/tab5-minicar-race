/* link_proto.h - inter-Tab5 state sync over Port A (Grove HY2.0-4P).
 *
 * Port A pinout (verified from M5Stack docs / pinout references):
 *   yellow = GPIO53 (normally I2C SDA), white = GPIO54 (I2C SCL),
 *   red = 5V, black = GND.
 * We repurpose the two signal lines as UART TX/RX with a straight
 * Grove cable by assigning opposite directions per unit:
 *   FLAT  unit: TX=GPIO53 (yellow), RX=GPIO54 (white)
 *   FRONT unit: TX=GPIO54 (white),  RX=GPIO53 (yellow)
 * Straight cable then connects TX->RX both ways. See docs/design.md.
 * WARNING: do not connect the red 5V wire between two powered units
 * (two 5V outputs facing each other); use a 3-wire cable (GND+2 signal)
 * or remove the red wire. Each unit runs on its own power.
 *
 * Only game state is sent, never image data. Flat unit simulates and
 * streams a 36-byte state packet at 60 Hz; front unit renders locally
 * and extrapolates between packets.
 */
#ifndef LINK_PROTO_H
#define LINK_PROTO_H

#include <stdint.h>
#include <stdbool.h>
#include "race_core.h"

#define LINK_MAGIC0 0x54 /* 'T' */
#define LINK_MAGIC1 0x35 /* '5' */
#define LINK_VERSION 1
#define LINK_BAUD_DEFAULT 2000000 /* 2 Mbps; configurable up to 5 Mbps */

typedef enum {
    LINK_MSG_HELLO = 1,  /* role negotiation at boot */
    LINK_MSG_STATE = 2,  /* 60 Hz game state, flat -> front */
    LINK_MSG_ACK = 3     /* front -> flat: role accepted / heartbeat */
} link_msg_type_t;

typedef enum { ROLE_UNDECIDED = 0, ROLE_FLAT = 1, ROLE_FRONT = 2 } unit_role_t;

/* Wire format, 36 bytes, little-endian, CRC16-CCITT over bytes [0..33].
 *  0 magic0, 1 magic1, 2 version, 3 type
 *  4 seq u16, 6 tick u32
 * 10 px i32 [cm], 14 py i32 [cm]
 * 18 yaw i16 [millirad], 20 v i16 [cm/s]
 * 22 steer i8 [-100..100], 23 lat_g i8 [centi-g], 24 long_g i8
 * 25 roll i8 [0.1 deg], 26 pitch i8 [0.1 deg]
 * 27 phase u8, 28 lap u8, 29 flags u8 (bit0 wrong_way, bit1 autopilot)
 * 30 lap_time_ms u32
 * 34 crc16 u16
 */
#define LINK_PACKET_SIZE 36

typedef struct {
    uint16_t seq;
    uint32_t tick;
    float px, py, yaw, v, steer;
    float lat_g, long_g, roll_deg, pitch_deg;
    race_phase_t phase;
    int lap;
    float lap_time;
    bool wrong_way;
    bool autopilot;
} link_state_t;

uint16_t link_crc16(const uint8_t *data, int len);

/* Encode state packet; returns LINK_PACKET_SIZE. */
int link_encode_state(uint8_t out[LINK_PACKET_SIZE], const race_state_t *st,
                      uint16_t seq, bool autopilot);
/* Decode; returns false on magic/version/CRC mismatch. */
bool link_decode_state(const uint8_t in[LINK_PACKET_SIZE], link_state_t *out);

/* HELLO packet reuses the same 36-byte frame: type=HELLO, tick=boot_id,
 * lap field = preferred role (0=undecided,1=flat,2=front). */
int link_encode_hello(uint8_t out[LINK_PACKET_SIZE], uint32_t boot_id,
                      unit_role_t preferred);
bool link_decode_hello(const uint8_t in[LINK_PACKET_SIZE],
                       uint32_t *boot_id, unit_role_t *preferred);

/* Role negotiation: given my preference/boot_id and the peer's, decide
 * my role. Deterministic on both sides (lower boot_id wins FLAT when
 * preferences conflict or both are undecided). Returns ROLE_UNDECIDED
 * only if peer not yet heard from (peer_boot_id == 0). */
unit_role_t link_negotiate_role(unit_role_t my_pref, uint32_t my_boot_id,
                                unit_role_t peer_pref, uint32_t peer_boot_id);

/* Apply received state to a local race_state for rendering, with
 * extrapolation by age_s seconds (capped by caller, e.g. 0.1 s). */
void link_apply_state(race_state_t *st, const link_state_t *ls, float age_s);

#endif /* LINK_PROTO_H */
