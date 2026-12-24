/* All tunable values. Stored in flash, readable/writable over the bus. */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdbool.h>
#include "flash_layout.h"

/*     name             default    min      max     (names: max. 15 chars) */
#define PARAM_LIST(X)                                                        \
    X(node_addr,        1,         1,       2)     /* 1 leader, 2 follower */\
    X(dual,             1,         0,       1)     /* 0: one board only    */\
    X(motor_invert,     0,         0,       1)                               \
    X(enc_invert,       0,         0,       1)                               \
    X(counts_per_mm,    8192,      10,      1000000) /* 4096 = 1 motor rev */\
    X(max_height_mm,    500,       10,      1500)                            \
    X(vmax_mm_s,        10,        1,       60)                              \
    X(accel_mm_s2,      20,        1,       500)                             \
    X(home_mm_s,        5,         1,       20)                              \
    X(home_current_a,   1.5,       0.2,     3.0)                             \
    X(home_backoff_mm,  3,         0,       30)                              \
    X(current_max_a,    3.0,       0.2,     3.0)                             \
    X(collision_a,      2.8,       0.2,     3.2)                             \
    X(collision_ms,     150,       10,      2000)                            \
    X(stall_ms,         250,       50,      2000)                            \
    X(reverse_mm,       20,        0,       100)                             \
    X(skew_max_mm,      5,         0.5,     30)                              \
    X(lead_max_mm,      2,         0.2,     20)                              \
    X(motor_r_ohm,      6.0,       0.2,     50)                              \
    X(motor_ke,         0.35,      0.01,    10)    /* V per motor rev/s    */\
    X(cur_kp,           1.0,       0,       50)    /* V/A                  */\
    X(cur_ki,           500,       0,       20000) /* V/(A*s)              */\
    X(vel_kp,           0.15,      0,       20)    /* A per rev/s          */\
    X(vel_ki,           1.5,       0,       200)   /* A per rev            */\
    X(pos_kp,           20,        0,       200)   /* 1/s                  */\
    X(vbus_min_v,       18,        10,      24)                              \
    X(vbus_max_v,       28,        25,      30)                              \
    X(temp_max_c,       85,        40,      110)

typedef struct {
#define PARAM_FIELD(name, def, lo, hi) float name;
    PARAM_LIST(PARAM_FIELD)
#undef PARAM_FIELD
} params_t;

#define PARAM_COUNT (sizeof(params_t) / sizeof(float))

void params_defaults(params_t *p);
const char *params_name(unsigned idx);
float params_get(const params_t *p, unsigned idx);
bool params_set(params_t *p, unsigned idx, float value); /* false: out of range */
/* Newest valid copy from flash, otherwise defaults. */
void params_load(params_t *p, const flash_ops_t *fl);
bool params_save(const params_t *p, const flash_ops_t *fl);

#endif
