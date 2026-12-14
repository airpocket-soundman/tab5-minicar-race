/* link_proto.c - see link_proto.h. Platform independent. */
#include "link_proto.h"
#include <math.h>
#include <string.h>

uint16_t link_crc16(const uint8_t *data, int len) {
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }
static void put_u32(uint8_t *p, uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}
static uint16_t get_u16(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t get_u32(const uint8_t *p) {
    return p[0] | (p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int8_t clamp_i8(float v) {
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)lroundf(v);
}

static void frame_header(uint8_t *out, link_msg_type_t type, uint16_t seq) {
    memset(out, 0, LINK_PACKET_SIZE);
    out[0] = LINK_MAGIC0; out[1] = LINK_MAGIC1;
    out[2] = LINK_VERSION; out[3] = (uint8_t)type;
    put_u16(out + 4, seq);
}
static void frame_finish(uint8_t *out) {
    put_u16(out + 34, link_crc16(out, 34));
}
static bool frame_valid(const uint8_t *in, link_msg_type_t type) {
    return in[0] == LINK_MAGIC0 && in[1] == LINK_MAGIC1 &&
           in[2] == LINK_VERSION && in[3] == (uint8_t)type &&
           get_u16(in + 34) == link_crc16(in, 34);
}

int link_encode_state(uint8_t out[LINK_PACKET_SIZE], const race_state_t *st,
                      uint16_t seq, bool autopilot) {
    frame_header(out, LINK_MSG_STATE, seq);
    put_u32(out + 6, st->tick);
    put_u32(out + 10, (uint32_t)(int32_t)lroundf(st->px * 100.0f));
    put_u32(out + 14, (uint32_t)(int32_t)lroundf(st->py * 100.0f));
    put_u16(out + 18, (uint16_t)(int16_t)lroundf(st->yaw * 1000.0f));
    put_u16(out + 20, (uint16_t)(int16_t)lroundf(st->v * 100.0f));
    out[22] = (uint8_t)clamp_i8(st->steer * 100.0f);
    out[23] = (uint8_t)clamp_i8(st->lat_g * 100.0f);
    out[24] = (uint8_t)clamp_i8(st->long_g * 100.0f);
    out[25] = (uint8_t)clamp_i8(st->roll_deg * 10.0f);
    out[26] = (uint8_t)clamp_i8(st->pitch_deg * 10.0f);
    out[27] = (uint8_t)st->phase;
    out[28] = (uint8_t)st->lap;
    out[29] = (st->wrong_way ? 1 : 0) | (autopilot ? 2 : 0);
    /* lap_time_ms; during countdown, send remaining ms instead and let
     * phase disambiguate (front unit shows the countdown number). */
    float t = st->phase == RACE_COUNTDOWN ? st->countdown : st->lap_time;
    put_u32(out + 30, (uint32_t)lroundf(t * 1000.0f));
    frame_finish(out);
    return LINK_PACKET_SIZE;
}

bool link_decode_state(const uint8_t in[LINK_PACKET_SIZE], link_state_t *out) {
    if (!frame_valid(in, LINK_MSG_STATE)) return false;
    memset(out, 0, sizeof(*out));
    out->seq = get_u16(in + 4);
    out->tick = get_u32(in + 6);
    out->px = (int32_t)get_u32(in + 10) / 100.0f;
    out->py = (int32_t)get_u32(in + 14) / 100.0f;
    out->yaw = (int16_t)get_u16(in + 18) / 1000.0f;
    out->v = (int16_t)get_u16(in + 20) / 100.0f;
    out->steer = (int8_t)in[22] / 100.0f;
    out->lat_g = (int8_t)in[23] / 100.0f;
    out->long_g = (int8_t)in[24] / 100.0f;
    out->roll_deg = (int8_t)in[25] / 10.0f;
    out->pitch_deg = (int8_t)in[26] / 10.0f;
    out->phase = (race_phase_t)in[27];
    out->lap = in[28];
    out->wrong_way = (in[29] & 1) != 0;
    out->autopilot = (in[29] & 2) != 0;
    out->lap_time = get_u32(in + 30) / 1000.0f;
    return true;
}

int link_encode_hello(uint8_t out[LINK_PACKET_SIZE], uint32_t boot_id,
                      unit_role_t preferred) {
    frame_header(out, LINK_MSG_HELLO, 0);
    put_u32(out + 6, boot_id);
    out[28] = (uint8_t)preferred;
    frame_finish(out);
    return LINK_PACKET_SIZE;
}

bool link_decode_hello(const uint8_t in[LINK_PACKET_SIZE],
                       uint32_t *boot_id, unit_role_t *preferred) {
    if (!frame_valid(in, LINK_MSG_HELLO)) return false;
    *boot_id = get_u32(in + 6);
    *preferred = (unit_role_t)in[28];
    return true;
}

unit_role_t link_negotiate_role(unit_role_t my_pref, uint32_t my_boot_id,
                                unit_role_t peer_pref, uint32_t peer_boot_id) {
    if (peer_boot_id == 0) return ROLE_UNDECIDED;
    if (my_pref != ROLE_UNDECIDED && peer_pref != ROLE_UNDECIDED &&
        my_pref != peer_pref)
        return my_pref;                     /* complementary wishes */
    if (my_pref != ROLE_UNDECIDED && peer_pref == ROLE_UNDECIDED)
        return my_pref;
    if (my_pref == ROLE_UNDECIDED && peer_pref != ROLE_UNDECIDED)
        return peer_pref == ROLE_FLAT ? ROLE_FRONT : ROLE_FLAT;
    /* Both undecided or both want the same role: lower boot_id is FLAT.
     * Both sides compute the same winner from the same inputs. */
    return my_boot_id < peer_boot_id ? ROLE_FLAT : ROLE_FRONT;
}

void link_apply_state(race_state_t *st, const link_state_t *ls, float age_s) {
    if (age_s < 0) age_s = 0;
    if (age_s > 0.1f) age_s = 0.1f;         /* extrapolation cap */
    st->px = ls->px + cosf(ls->yaw) * ls->v * age_s;
    st->py = ls->py + sinf(ls->yaw) * ls->v * age_s;
    st->yaw = ls->yaw;
    st->v = ls->v;
    st->steer = ls->steer;
    st->lat_g = ls->lat_g;
    st->long_g = ls->long_g;
    st->roll_deg = ls->roll_deg;
    st->pitch_deg = ls->pitch_deg;
    st->phase = ls->phase;
    st->lap = ls->lap;
    st->wrong_way = ls->wrong_way;
    st->tick = ls->tick;
    if (ls->phase == RACE_COUNTDOWN) st->countdown = ls->lap_time;
    else st->lap_time = ls->lap_time;
}
