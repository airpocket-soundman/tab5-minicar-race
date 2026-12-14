/* race_core.h - platform-independent simulation for Tab5 x2 minicar race.
 *
 * Ported from prototype/index.html (web prototype, 2026-12-12).
 * World coordinates are metres on a ground plane: x east, y south.
 * Heading yaw = atan2(dy,dx): 0=east, +90deg=south. Turning right
 * (clockwise from above) increases yaw.
 *
 * Essential requirements (user, 2026-12-12):
 *  1. Road edges match at the seam between the two screens (render.c).
 *  2. The real minicar is FIXED relative to the flat Tab5; world moves.
 *     => simulation state is the car pose in the world; rendering is
 *        always in car coordinates, so the car marker never moves.
 *  3. Roll leans OPPOSITE the steering (outward). Software visual only.
 *  4. Spatial simulation, not rail-based: car is a free body (x,y,yaw);
 *     the course is geometry in the world and can be left entirely.
 */
#ifndef RACE_CORE_H
#define RACE_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define COURSE_DS        2.0f    /* centreline sample spacing [m] */
#define COURSE_MAX_PTS   1024
#define ROAD_HALF        6.5f    /* road half width [m] */
#define MAX_COLLIDERS    512

typedef struct { float x, y, h, k; } course_pt_t; /* pos, heading, curvature */

typedef struct {
    course_pt_t pts[COURSE_MAX_PTS];
    int   n;
    float length;                /* total centreline length [m] */
} course_t;

typedef struct { float x, y, r; } collider_t;

typedef enum {
    SURF_ASPHALT = 0, SURF_PAVEMENT, SURF_GRAVEL, SURF_GRASS
} surface_id_t;

typedef struct {
    surface_id_t id;
    float mu;                    /* grip coefficient */
    float roll;                  /* rolling resistance [m/s^2] */
    float cap;                   /* soft speed cap [m/s] */
} surface_t;

typedef struct {
    float s;                     /* arc length of nearest sample [m] */
    float dist;                  /* distance to centreline [m] */
    float signed_lat;            /* signed lateral offset, + = right */
    float h, k;                  /* heading / curvature at nearest sample */
} nearest_t;

/* Analog driver input. steer: -1 (full left) .. +1 (full right). */
typedef struct {
    float steer;
    float throttle;              /* 0..1 */
    float brake;                 /* 0..1 */
    bool  autopilot;
} driver_input_t;

typedef enum {
    RACE_COUNTDOWN = 0,          /* 3-2-1, car held */
    RACE_RACING,
    RACE_FINISHED
} race_phase_t;

typedef struct {
    /* car free-body state */
    float px, py, yaw;           /* position [m], heading [rad] */
    float v;                     /* speed [m/s], negative = reverse */
    float steer;                 /* smoothed steer -1..1 */
    float yaw_rate;              /* [rad/s] */
    /* derived G / visual tilt (software only, no actuators) */
    float lat_g, long_g;         /* lat + = centripetal accel to right */
    float roll_deg;              /* + = right side down; right turn -> negative (outward) */
    float pitch_deg;             /* + = nose up (accel squat), - = brake dive */
    /* race flow */
    race_phase_t phase;
    float countdown;             /* seconds remaining in countdown */
    int   lap;                   /* current lap, 1-based */
    int   total_laps;
    float lap_time, race_time, best_lap; /* best_lap < 0 = none yet */
    bool  checkpoint;
    bool  wrong_way;
    nearest_t near;
    surface_t surface;
    uint32_t tick;               /* simulation tick index (60 Hz nominal) */
} race_state_t;

/* Build course centreline + colliders. Call once. */
void course_init(course_t *c, collider_t *colliders, int *n_colliders);

course_pt_t course_at(const course_t *c, float s);
float course_kappa_at(const course_t *c, float s);
nearest_t course_nearest(const course_t *c, float x, float y);
surface_t surface_at(float x, float y, const nearest_t *near);

/* Parking lot / access lane rectangles (world metres), from prototype. */
#define PARK_X0 29.0f
#define PARK_X1 151.0f
#define PARK_Y0 (-204.0f)
#define PARK_Y1 (-140.0f)
#define LANE_X0 84.0f
#define LANE_X1 95.0f
#define LANE_Y0 (-254.0f)
#define LANE_Y1 (-198.0f)

void race_reset(race_state_t *st, const course_t *c, int total_laps);
void race_start_countdown(race_state_t *st);
/* Advance simulation by dt seconds (fixed-step 1/60 recommended). */
void race_step(race_state_t *st, const course_t *c,
               const collider_t *colliders, int n_colliders,
               const driver_input_t *in, float dt);

/* Autopilot (pure pursuit), used for demo mode and host tests. */
driver_input_t race_autopilot(const race_state_t *st, const course_t *c);

float race_clampf(float v, float a, float b);
float race_ang_diff(float a, float b);

#endif /* RACE_CORE_H */
