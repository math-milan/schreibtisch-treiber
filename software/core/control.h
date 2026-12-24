/* Encoder unwrapping, motion profile and the two controllers of one leg. */
#ifndef CONTROL_H
#define CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "params.h"

/* ---- AS5600: 12 bit angle -> continuous position --------------------- */
typedef struct {
    bool started;
    uint16_t raw;
    int32_t counts;             /* continuous, sign already applied */
    float vel;                  /* counts/s, low-pass filtered */
} encoder_t;

/* Shortest signed difference of two raw angles, -2048..2047 */
int32_t encoder_diff(uint16_t now, uint16_t before);
void encoder_update(encoder_t *e, uint16_t raw, bool invert, float dt);

/* ---- trapezoidal profile towards a target (units: counts) ------------ */
typedef struct {
    double pos;                 /* double: float loses counts far from 0 */
    float vel;
    double target;
} traj_t;

void traj_reset(traj_t *t, double pos);
/* Come to a halt as fast as accel allows. */
void traj_stop(traj_t *t, float accel);
/* scale < 1 slows time down so that the profile waits for a lagging leg. */
void traj_step(traj_t *t, float vmax, float accel, float dt, float scale);
bool traj_done(const traj_t *t);

/* ---- position and velocity loop (1 kHz) ------------------------------ */
typedef struct {
    float integ;                /* A */
} velctrl_t;

/* Returns the current set point in A. err in counts, velocities in counts/s. */
float velctrl_step(velctrl_t *c, const params_t *p, float pos_err, float vel_ref,
                   float vel, float i_limit, float dt);

/* ---- current loop (4 kHz) -------------------------------------------- */
typedef struct {
    float integ;                /* V */
    float duty;                 /* last output, -1..1, positive = up */
    float i_meas;               /* reconstructed motor current, A */
} curctrl_t;

void curctrl_reset(curctrl_t *c);
/*
 * v_shunt: filtered amplifier output in V (1 V = 1 A at the shunt).
 * omega:   motor speed in rev/s, positive = up.
 * Returns the duty cycle for the next period.
 */
float curctrl_step(curctrl_t *c, const params_t *p, float i_ref, float i_limit,
                   float v_shunt, float vbus, float omega, float dt);

#endif
