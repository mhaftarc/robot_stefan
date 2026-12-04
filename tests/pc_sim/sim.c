// PC simulator + tests for line tracking (components/autonomy/autonomy.c)
// No ESP32 needed. Build and run: see README.md in this folder.
//
// Robot numbers below are ASSUMPTIONS, replace with measured values later.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "autonomy.h"

// ---------- assumed robot ----------
#define V_MAX_MS       0.40   // wheel speed at motor command 1.0 (m/s)
#define WHEEL_BASE_M   0.13   // distance between wheels
#define SENSOR_FWD_M   0.07   // sensor bar in front of the wheel axle
#define SENSOR_GAP_M   0.011  // between neighbour sensors (from Kuba)
#define LINE_WIDTH_M   0.019  // black tape
#define MOTOR_TAU_S    0.08   // motor speed reacts with this time constant
#define DEADZONE       0.15   // motor command below this does not move the wheel
#define OFFTRACK_M     0.05   // sensor bar centre further than this from the line = lost the line

#define DT_CTRL        0.01   // autonomy_step period
#define SUBSTEPS       10     // physics steps per control step

// ---------- track ----------
#define MAXP 4096

typedef struct {
    double x[MAXP], y[MAXP], cum[MAXP];
    int n;
    double th;           // heading while building
    double gap0, gap1;   // no line between these arc lengths (gap0 < 0 = no gap)
    int closed;
} track_t;

static void tr_add(track_t *t, double x, double y)
{
    if (t->n >= MAXP) { fprintf(stderr, "track too long\n"); exit(2); }
    t->cum[t->n] = t->n ? t->cum[t->n - 1] + hypot(x - t->x[t->n - 1], y - t->y[t->n - 1]) : 0.0;
    t->x[t->n] = x;
    t->y[t->n] = y;
    t->n++;
}

static void tr_start(track_t *t, double th)
{
    memset(t, 0, sizeof(*t));
    t->th = th;
    t->gap0 = t->gap1 = -1.0;
    tr_add(t, 0.0, 0.0);
}

static void tr_line(track_t *t, double len)
{
    int last = t->n - 1;
    tr_add(t, t->x[last] + len * cos(t->th), t->y[last] + len * sin(t->th));
}

static void tr_corner(track_t *t, double deg)  // sharp turn, + = left
{
    t->th += deg * M_PI / 180.0;
}

static void tr_arc(track_t *t, double r, double deg, int left)
{
    const double sgn = left ? 1.0 : -1.0;
    const double dth = M_PI / 180.0;
    for (int k = 0; k < (int)(deg + 0.5); k++) {
        int last = t->n - 1;
        double mid = t->th + sgn * dth / 2.0;
        double chord = 2.0 * r * sin(dth / 2.0);
        tr_add(t, t->x[last] + chord * cos(mid), t->y[last] + chord * sin(mid));
        t->th += sgn * dth;
    }
}

// nearest point on the track: distance and arc length of that point
static double tr_nearest(const track_t *t, double px, double py, double *s_out)
{
    double best = 1e9, best_s = 0.0;
    for (int i = 0; i + 1 < t->n; i++) {
        double dx = t->x[i + 1] - t->x[i], dy = t->y[i + 1] - t->y[i];
        double len2 = dx * dx + dy * dy;
        double u = len2 > 0 ? ((px - t->x[i]) * dx + (py - t->y[i]) * dy) / len2 : 0.0;
        u = u < 0 ? 0 : (u > 1 ? 1 : u);
        double d = hypot(px - (t->x[i] + u * dx), py - (t->y[i] + u * dy));
        if (d < best) {
            best = d;
            best_s = t->cum[i] + u * sqrt(len2);
        }
    }
    if (s_out) *s_out = best_s;
    return best;
}

// ---------- one run ----------
typedef struct {
    const char *name;
    track_t tr;
    double lat_m;        // start offset from the line (+ = left)
    double head_deg;     // start heading error
    double noise;        // chance that one sensor reading is flipped
    double laps;         // closed track: laps to drive
    double max_time_s;
    int expect_complete; // 1 = must reach the end
} test_t;

typedef struct {
    int complete, offtrack;
    double max_err_cm, time_s, progress_m;
} result_t;

static double frand(void) { return rand() / (double)RAND_MAX; }

static result_t run(const test_t *tc, const autonomy_params_t *p, int write_csv)
{
    const track_t *t = &tc->tr;
    result_t r = {0};
    char fn[128];
    FILE *f = NULL;

    if (write_csv) {
        snprintf(fn, sizeof fn, "out/%s_track.csv", tc->name);
        FILE *ft = fopen(fn, "w");
        if (ft) {
            fprintf(ft, "x,y\n");
            for (int i = 0; i < t->n; i++) fprintf(ft, "%.4f,%.4f\n", t->x[i], t->y[i]);
            fclose(ft);
        }
        snprintf(fn, sizeof fn, "out/%s_path.csv", tc->name);
        f = fopen(fn, "w");
        if (f) fprintf(f, "t,x,y,theta,err,left,right,sensors\n");
    }

    const double th0 = atan2(t->y[1] - t->y[0], t->x[1] - t->x[0]);
    double th = th0 + tc->head_deg * M_PI / 180.0;
    double x = t->x[0] - tc->lat_m * sin(th0);
    double y = t->y[0] + tc->lat_m * cos(th0);
    double vl = 0, vr = 0;
    const double total = t->cum[t->n - 1];
    double prev_s = 0, unwrapped = 0;
    int first = 1;

    autonomy_reset();

    const int steps = (int)(tc->max_time_s / DT_CTRL);
    for (int k = 0; k < steps; k++) {
        // sensors
        sensor_data_t s = {0};
        double ax = x + SENSOR_FWD_M * cos(th), ay = y + SENSOR_FWD_M * sin(th);
        unsigned bits = 0;
        for (int i = 0; i < LINE_SENSOR_COUNT; i++) {
            double lat = ((LINE_SENSOR_COUNT - 1) / 2.0 - i) * SENSOR_GAP_M;  // index 0 = leftmost
            double sx = ax - lat * sin(th), sy = ay + lat * cos(th), sc;
            double d = tr_nearest(t, sx, sy, &sc);
            int hit = d <= LINE_WIDTH_M / 2.0;
            if (hit && t->gap0 >= 0 && sc >= t->gap0 && sc <= t->gap1) hit = 0;
            if (tc->noise > 0 && frand() < tc->noise) hit = !hit;
            s.line[i] = (uint8_t)hit;
            bits |= (unsigned)hit << i;
        }

        motor_cmd_t c = autonomy_step(MODE_LINE, &s, p, (float)DT_CTRL);

        // physics
        double tl = 0, tr_ = 0;
        double cl = c.left, cr = c.right;
        tl = fabs(cl) < DEADZONE ? 0 : copysign((fabs(cl) - DEADZONE) / (1 - DEADZONE), cl) * V_MAX_MS;
        tr_ = fabs(cr) < DEADZONE ? 0 : copysign((fabs(cr) - DEADZONE) / (1 - DEADZONE), cr) * V_MAX_MS;
        const double h = DT_CTRL / SUBSTEPS;
        for (int j = 0; j < SUBSTEPS; j++) {
            vl += (tl - vl) * h / MOTOR_TAU_S;
            vr += (tr_ - vr) * h / MOTOR_TAU_S;
            double v = (vl + vr) / 2.0, w = (vr - vl) / WHEEL_BASE_M;
            x += v * cos(th) * h;
            y += v * sin(th) * h;
            th += w * h;
        }

        // bookkeeping
        double sc, dctr = tr_nearest(t, ax, ay, &sc);
        // past the end of an open line there is nothing to follow, dont count that
        int past_end = !t->closed && sc >= total - 0.001;
        if (!past_end && dctr * 100.0 > r.max_err_cm) r.max_err_cm = dctr * 100.0;
        double s_ax;
        tr_nearest(t, x, y, &s_ax);
        if (first) { prev_s = s_ax; first = 0; }
        double ds = s_ax - prev_s;
        if (t->closed) {
            if (ds < -total / 2) ds += total;
            if (ds > total / 2) ds -= total;
        }
        unwrapped += ds;
        prev_s = s_ax;
        r.time_s = (k + 1) * DT_CTRL;
        r.progress_m = unwrapped;

        if (f) fprintf(f, "%.3f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%u\n", r.time_s, x, y, th,
                       autonomy_line_error(), c.left, c.right, bits);

        if (!past_end && dctr > OFFTRACK_M) { r.offtrack = 1; break; }
        double target = t->closed ? tc->laps * total : total - 0.03;
        if (unwrapped >= target) { r.complete = 1; break; }
    }
    if (f) fclose(f);
    return r;
}

// ---------- tracks ----------
static void make_tests(test_t *T, int *n)
{
    int i = 0;
    memset(T, 0, 8 * sizeof(test_t));

    // 1. straight, start 1 cm beside the line and 5 degrees off
    // (the sensor bar is only +-2.2 cm wide, the line must start under it)
    T[i].name = "straight_offset";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 1.2);
    T[i].lat_m = 0.01; T[i].head_deg = 5; T[i].max_time_s = 20; i++;

    // 2. S curve, radius 0.4 m
    T[i].name = "s_curve";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 0.3);
    tr_arc(&T[i].tr, 0.4, 70, 1); tr_arc(&T[i].tr, 0.4, 70, 0); tr_line(&T[i].tr, 0.3);
    T[i].max_time_s = 30; i++;

    // 3. sharp 90 degree corner (worst case, tape is usually rounded)
    T[i].name = "corner_90";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 0.6); tr_corner(&T[i].tr, 90); tr_line(&T[i].tr, 0.6);
    T[i].max_time_s = 30; i++;

    // 4. gap in the line (4 cm)
    T[i].name = "gap_4cm";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 1.2);
    T[i].tr.gap0 = 0.55; T[i].tr.gap1 = 0.59;
    T[i].max_time_s = 20; i++;

    // 5. oval, 3 laps (like SC1)
    T[i].name = "oval_3laps";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 1.0); tr_arc(&T[i].tr, 0.3, 180, 1);
    tr_line(&T[i].tr, 1.0); tr_arc(&T[i].tr, 0.3, 180, 1);
    T[i].tr.closed = 1; T[i].laps = 3; T[i].max_time_s = 90; i++;

    // 6. oval with noisy sensors (1% of readings flipped)
    T[i].name = "oval_noise";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 1.0); tr_arc(&T[i].tr, 0.3, 180, 1);
    tr_line(&T[i].tr, 1.0); tr_arc(&T[i].tr, 0.3, 180, 1);
    T[i].tr.closed = 1; T[i].laps = 3; T[i].max_time_s = 90; T[i].noise = 0.01; i++;

    // 7. tight oval, radius 0.15 m
    T[i].name = "oval_tight";
    tr_start(&T[i].tr, 0); tr_line(&T[i].tr, 0.8); tr_arc(&T[i].tr, 0.15, 180, 1);
    tr_line(&T[i].tr, 0.8); tr_arc(&T[i].tr, 0.15, 180, 1);
    T[i].tr.closed = 1; T[i].laps = 3; T[i].max_time_s = 90; i++;

    *n = i;
}

int main(int argc, char **argv)
{
    autonomy_params_t p = autonomy_default_params();
    int csv = 1;

    // optional: sim kp ki kd base_speed
    if (argc >= 5) {
        p.line_kp = (float)atof(argv[1]);
        p.line_ki = (float)atof(argv[2]);
        p.line_kd = (float)atof(argv[3]);
        p.line_base_speed = (float)atof(argv[4]);
    }
    if (argc >= 6) csv = atoi(argv[5]);

    static test_t T[8];
    int n;
    srand(1);
    make_tests(T, &n);

    printf("params: kp=%.3f ki=%.3f kd=%.3f base=%.2f\n\n", p.line_kp, p.line_ki, p.line_kd, p.line_base_speed);
    printf("%-16s %-6s %12s %8s %s\n", "test", "result", "max off (cm)", "time (s)", "note");

    int fails = 0;
    for (int i = 0; i < n; i++) {
        result_t r = run(&T[i], &p, csv);
        const char *note = r.offtrack ? "lost the line" : (r.complete ? "" : "timeout");
        if (T[i].tr.closed && r.complete) {
            static char buf[32];
            snprintf(buf, sizeof buf, "%.0f laps", T[i].laps);
            note = buf;
        }
        printf("%-16s %-6s %12.2f %8.1f %s\n", T[i].name, r.complete ? "PASS" : "FAIL",
               r.max_err_cm, r.time_s, note);
        if (!r.complete) fails++;
    }
    printf("\n%s (%d of %d passed)\n", fails ? "SOME TESTS FAILED" : "ALL TESTS PASSED", n - fails, n);
    return fails ? 1 : 0;
}
