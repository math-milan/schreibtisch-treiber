#include "control.h"

#include <math.h>
#include "project_config.h"

#define VEL_FILTER_TAU      0.005f
#define DUTY_MAX            0.95f
#define DUTY_MIN_MEASURE    0.08f   /* below this I = v/duty is mostly noise */

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

int32_t encoder_diff(uint16_t now, uint16_t before)
{
    int32_t d = ((int32_t)now - (int32_t)before) & 0x0FFF;
    return d >= 2048 ? d - 4096 : d;
}

void encoder_update(encoder_t *e, uint16_t raw, bool invert, float dt)
{
    if (!e->started) {
        e->started = true;
        e->raw = raw;
        e->vel = 0.0f;
        return;
    }
    int32_t d = encoder_diff(raw, e->raw);
    if (invert)
        d = -d;
    e->raw = raw;
    e->counts += d;
    e->vel += ((float)d / dt - e->vel) * (dt / (VEL_FILTER_TAU + dt));
}

void traj_reset(traj_t *t, double pos)
{
    t->pos = t->target = pos;
    t->vel = 0.0f;
}

void traj_stop(traj_t *t, float accel)
{
    t->target = t->pos + (double)(t->vel * fabsf(t->vel) / (2.0f * accel));
}

void traj_step(traj_t *t, float vmax, float accel, float dt, float scale)
{
    float dist = (float)(t->target - t->pos);
    float v_brake = sqrtf(2.0f * accel * fabsf(dist));
    float v_des = v_brake < vmax ? v_brake : vmax;
    if (dist < 0.0f)
        v_des = -v_des;
    float dv = accel * dt * scale;
    t->vel += clampf(v_des - t->vel, -dv, dv);

    float step = t->vel * dt * scale;
    if (dist * step >= 0.0f && fabsf(step) >= fabsf(dist) &&
        fabsf(t->vel) <= 2.0f * accel * 0.02f) {
        t->pos = t->target;
        t->vel = 0.0f;
    } else {
        t->pos += (double)step;
    }
}

bool traj_done(const traj_t *t)
{
    return fabs(t->target - t->pos) < 1.0 && fabsf(t->vel) < 1.0f;
}

float velctrl_step(velctrl_t *c, const params_t *p, float pos_err, float vel_ref,
                   float vel, float i_limit, float dt)
{
    /* counts -> motor revolutions, so that gains do not depend on the gearbox */
    float v_err = (vel_ref + p->pos_kp * pos_err - vel) / 4096.0f;
    c->integ = clampf(c->integ + p->vel_ki * v_err * dt, -i_limit, i_limit);
    return clampf(p->vel_kp * v_err + c->integ, -i_limit, i_limit);
}

void curctrl_reset(curctrl_t *c)
{
    c->integ = 0.0f;
    c->duty = 0.0f;
    c->i_meas = 0.0f;
}

float curctrl_step(curctrl_t *c, const params_t *p, float i_ref, float i_limit,
                   float v_shunt, float vbus, float omega, float dt)
{
    if (vbus < 1.0f) {
        curctrl_reset(c);
        return 0.0f;
    }

    /*
     * The shunt carries the motor current only during the drive part of the
     * PWM period; the RC filter averages that, so I = v / (R * gain * duty).
     * A current flowing against the duty sign (braking) reads as zero.
     */
    float d = fabsf(c->duty);
    bool measurable = d >= DUTY_MIN_MEASURE && i_ref * c->duty > 0.0f;
    if (d >= DUTY_MIN_MEASURE) {
        float i = v_shunt / (ISENSE_SHUNT_OHM * ISENSE_GAIN) / d;
        c->i_meas = c->duty > 0.0f ? i : -i;
    } else {
        c->i_meas = 0.0f;
    }

    float bemf = p->motor_ke * omega;
    float err = measurable ? i_ref - c->i_meas : 0.0f;
    c->integ += p->cur_ki * err * dt;
    if (!measurable)
        c->integ *= 0.99f;

    float v = bemf + p->motor_r_ohm * i_ref + p->cur_kp * err + c->integ;

    /* model based limit, also covers the quadrants that cannot be measured */
    float v_lo = bemf - p->motor_r_ohm * i_limit;
    float v_hi = bemf + p->motor_r_ohm * i_limit;
    /* measured overcurrent pulls the limit in, whatever the model says */
    float over = fabsf(c->i_meas) - i_limit;
    if (over > 0.0f) {
        if (c->i_meas > 0.0f)
            v_hi = c->duty * vbus - p->motor_r_ohm * over * 0.25f;
        else
            v_lo = c->duty * vbus + p->motor_r_ohm * over * 0.25f;
    }
    v_lo = clampf(v_lo, -DUTY_MAX * vbus, DUTY_MAX * vbus);
    v_hi = clampf(v_hi, -DUTY_MAX * vbus, DUTY_MAX * vbus);

    float v_sat = clampf(v, v_lo, v_hi);
    if (v_sat != v)
        c->integ += v_sat - v; /* anti windup */
    c->duty = v_sat / vbus;
    return c->duty;
}
