#include "autonomy.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#if LINE_SENSOR_COUNT < 2
#error "line tracking needs at least 2 sensors"
#endif

// ---------- line tracking ----------
//
// 1. error = average position of the sensors that see the line, -1 (leftmost) .. +1 (rightmost)
// 2. PID on the error gives a correction
// 3. left = base + correction, right = base - correction (line on the right -> turn right)
// 4. line lost: short gap -> go straight, otherwise turn in place to the side where
//    the line was last seen, after a timeout -> stop

#define LOST_BRIDGE_S      0.4f   // gap in the line: keep going straight this long
#define LOST_BRIDGE_ERR    0.5f   // ...but only if we were nearly centered when it vanished
#define LOST_TIMEOUT_S     1.5f   // lost for longer than this -> stop
#define LOST_TURN_FACTOR   0.8f   // turn in place at base_speed * this
#define DIR_MIN_ERR        0.05f  // smaller errors dont update the "last side"
#define D_FILTER_ALPHA     0.3f   // 0..1, smaller = smoother D term
#define I_TERM_LIMIT       0.3f   // max size of the I term (motor units)
#define DEFAULT_DT_S       0.01f

static float integral;
static float prev_error;
static float d_filt;
static float last_error;
static float lost_s;
static int last_dir;      // -1 = line was on the left, +1 = right, 0 = unknown
static bool have_prev;

static float clampf(
    float v,
    float lo,
    float hi
)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// returns false if no sensor sees the line
static bool line_error(
    const uint8_t line[LINE_SENSOR_COUNT],
    float *err
)
{
    const float half = (LINE_SENSOR_COUNT - 1) / 2.0f;
    float sum = 0.0f;
    int n = 0;

    for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
        if (line[i]) {
            sum += ((float)i - half) / half;
            n++;
        }
    }
    if (n == 0) {
        return false;
    }
    *err = sum / (float)n;
    return true;
}

static motor_cmd_t line_step(
    const sensor_data_t *s,
    const autonomy_params_t *p,
    float dt_s
)
{
    motor_cmd_t cmd = {0};
    const float base = clampf(p->line_base_speed, 0.0f, 1.0f);
    float e;

    if (!(dt_s > 0.0f)) {
        dt_s = DEFAULT_DT_S;
    }

    if (!line_error(s->line, &e)) {
        // ---- line lost ----
        lost_s += dt_s;
        have_prev = false;  // no D spike when the line comes back

        if (lost_s > LOST_TIMEOUT_S) {
            return cmd;  // stop
        }
        if (fabsf(last_error) < LOST_BRIDGE_ERR && lost_s < LOST_BRIDGE_S) {
            cmd.left = base;
            cmd.right = base;
            return cmd;
        }
        if (last_dir == 0) {
            return cmd;  // never saw the line, dont know where to turn
        }
        cmd.left = (float)last_dir * base * LOST_TURN_FACTOR;
        cmd.right = -(float)last_dir * base * LOST_TURN_FACTOR;
        return cmd;
    }

    // ---- line seen ----
    lost_s = 0.0f;
    last_error = e;
    if (fabsf(e) > DIR_MIN_ERR) {
        last_dir = e > 0.0f ? 1 : -1;
    }

    float d = 0.0f;
    if (have_prev) {
        d = (e - prev_error) / dt_s;
        d_filt += D_FILTER_ALPHA * (d - d_filt);
    } else {
        d_filt = 0.0f;
    }
    prev_error = e;
    have_prev = true;

    // I term with anti-windup (clamp)
    if (p->line_ki > 1e-6f) {
        const float i_max = I_TERM_LIMIT / p->line_ki;
        integral = clampf(integral + e * dt_s, -i_max, i_max);
    } else {
        integral = 0.0f;
    }

    const float corr = p->line_kp * e + p->line_ki * integral + p->line_kd * d_filt;

    cmd.left = clampf(base + corr, -1.0f, 1.0f);
    cmd.right = clampf(base - corr, -1.0f, 1.0f);
    return cmd;
}

// ---------- public ----------

void autonomy_reset(
    void
)
{
    integral = 0.0f;
    prev_error = 0.0f;
    d_filt = 0.0f;
    last_error = 0.0f;
    lost_s = 0.0f;
    last_dir = 0;
    have_prev = false;
}

motor_cmd_t autonomy_step(
    robot_mode_t mode,
    const sensor_data_t *s,
    const autonomy_params_t *p,
    float dt_s
)
{
    motor_cmd_t cmd = {0};

    if (s == NULL || p == NULL) {
        return cmd;
    }

    switch (mode) {
    case MODE_LINE:
        return line_step(s, p, dt_s);

    // TODO Robert: MODE_FOLLOW, MODE_AVOID
    default:
        return cmd;  // stand still
    }
}

autonomy_params_t autonomy_default_params(
    void
)
{
    autonomy_params_t p = {0};

    p.line_kp = 0.5f;
    p.line_ki = 0.0f;
    p.line_kd = 0.04f;
    p.line_base_speed = 0.5f;

    p.follow_target_cm = 20.0f;  // from the charter, rest is TODO
    return p;
}

float autonomy_line_error(
    void
)
{
    return last_error;
}
