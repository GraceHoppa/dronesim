/*
 * dronesim — симулятор FPV-квадрика, где вся электроника считается формулами по цепочке:
 *
 *   батарея (Тевенин: R0 + R1||C1, SOC-кривая, нагрев)
 *     -> провод + XT60 (R, L)
 *       -> шина ESC с конденсатором (LC-контур: звон и выбросы при сбросе газа/рекуперации)
 *         -> ESC: MOSFET (Rds_on(T), потери проводимости, переключения, dead time, затвор), нагрев,
 *                 выброс Vds = Vbus + L_loop*I/t_f
 *           -> мотор: R(T) меди, L, противо-ЭДС, потери в железе (гистерезис + вихревые), нагрев,
 *                     пульсации тока от ШИМ
 *             -> проп: Ct/Cp, входящий поток, эффект земли/потолка/стены, вихревое кольцо (VRS)
 *               -> рама: 6 степеней свободы, гироскопический момент пропов, дисбаланс пропов
 *   полётник: гироскоп (шум, смещение, вибрации), RPM-фильтр, LPF, PID в стиле Betaflight,
 *             mixer с airmode, DShot (квантование и задержка), CRSF-приёмник (пакеты, бодрейт)
 *   питание полётника: BEC 5 В и 9 В (КПД, нагрузка)
 *   шины: время SPI гиро, кадр DShot против периода PID, загрузка UART CRSF
 *
 * На выходе: CSV с каждой величиной во времени + отчёт «где нагрузка и где перегруз».
 *
 *   gcc -O2 -o dronesim dronesim.c -lm
 *   ./dronesim klaudewerk.ini              полёт по сценарию из ini
 *   ./dronesim klaudewerk.ini --bench      стенд тяги: газ -> обороты, тяга, токи, потери
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>

#define PI 3.14159265358979323846
#define G0 9.80665
#define MAXEV 64
#define NM 4

/* ───────────────────────────── конфиг ───────────────────────────── */
enum { EV_GOTO, EV_STICK };
typedef struct { double t, dur; int type; double a[5]; } Event;

typedef struct {
    /* рама */
    double mass, arm, rotor_z, leg_h, Ixx, Iyy, Izz, cda_xy, cda_z, rotor_drag_k, rot_damp;
    /* батарея */
    double cells, cap_mah, c_rating, r0_mohm, r1_mohm, tau1, soc0, batt_mass_g, batt_rth;
    /* проводка */
    double lead_len_m, lead_mohm_per_m, xt60_mohm, lead_nh_per_m;
    /* конденсатор шины */
    double cap_uf, cap_esr_mohm, cap_ripple_a, cap_v_rating, cap_share;
    /* ESC */
    double esc_rds_mohm, esc_rds_tc, esc_fet_v, esc_tr_ns, esc_tf_ns, esc_dead_ns, esc_vf, esc_qg_nc,
           esc_vgs, esc_pwm_khz, esc_cont_a, esc_burst_a, esc_loop_nh, esc_heat_cap, esc_rth_still,
           esc_rth_flow, esc_tmax, esc_lat_us, dshot, bidir, esc_slew, esc_slew_down, esc_ilim;
    /* мотор */
    double kv, rm_mohm, lm_uh, i0, i0_v, motor_heat_cap, motor_rth_still, motor_rth_spin, motor_tmax,
           motor_imax, poles;
    /* проп */
    double prop_d_in, ct0, cp0, j0, prop_j, imb_gmm;
    /* полётник */
    double gyro_hz, pid_denom, gyro_noise, gyro_bias, gyro_lpf, dterm_lpf, rpm_harm, rpm_q, spi_mhz,
           gyro_bytes, P[3], I[3], D[3], F[3], rc_center[3], rc_max[3], rc_expo[3], pidsum_lim,
           iterm_lim, idle, airmode, rc_smooth;
    /* приёмник */
    double rx_hz, rx_baud, rx_bytes, rx_air_ms;
    /* питание электроники */
    double bec5_a_max, bec5_eff, load5_a, bec9_a_max, bec9_eff, load9_a;
    /* среда */
    double t_amb, rho, wind[3], turb, wall_x, ceil_z;
    /* симуляция */
    double duration, dt_us, log_hz, seed;
    /* пилот-автомат */
    double pk_pos, pk_vel, pk_posz, pk_velz, pk_iz, p_vmax_xy, p_vmax_up, p_vmax_down, p_att, p_yaw, p_tilt;
    Event ev[MAXEV]; int nev;
    char log_path[512];
} Cfg;

typedef struct { const char *k; int n; double *p; } Key;

static void defaults(Cfg *c) {
    memset(c, 0, sizeof *c);
    c->mass = 0.68; c->arm = 0.113; c->rotor_z = 0.015; c->leg_h = 0.025;
    c->Ixx = 1.4e-3; c->Iyy = 1.6e-3; c->Izz = 2.7e-3; c->cda_xy = 0.010; c->cda_z = 0.025;
    c->rotor_drag_k = 1.5e-5; c->rot_damp = 2e-5;
    c->cells = 6; c->cap_mah = 1100; c->c_rating = 120; c->r0_mohm = 4.0; c->r1_mohm = 2.5;
    c->tau1 = 8; c->soc0 = 1.0; c->batt_mass_g = 185; c->batt_rth = 4.0;
    c->lead_len_m = 0.12; c->lead_mohm_per_m = 5.2; c->xt60_mohm = 0.8; c->lead_nh_per_m = 700;
    c->cap_uf = 1000; c->cap_esr_mohm = 18; c->cap_ripple_a = 2.6; c->cap_v_rating = 35; c->cap_share = 0.5;
    c->esc_rds_mohm = 1.6; c->esc_rds_tc = 0.005; c->esc_fet_v = 40; c->esc_tr_ns = 60; c->esc_tf_ns = 60;
    c->esc_dead_ns = 300; c->esc_vf = 0.8; c->esc_qg_nc = 40; c->esc_vgs = 10; c->esc_pwm_khz = 48;
    c->esc_cont_a = 55; c->esc_burst_a = 65; c->esc_loop_nh = 5; c->esc_heat_cap = 6; c->esc_rth_still = 18;
    c->esc_rth_flow = 4; c->esc_tmax = 110; c->esc_lat_us = 15; c->dshot = 600; c->bidir = 1; c->esc_slew = 0.04; c->esc_slew_down = 0.08; c->esc_ilim = 0;
    c->kv = 1950; c->rm_mohm = 62; c->lm_uh = 14; c->i0 = 1.4; c->i0_v = 10; c->motor_heat_cap = 16;
    c->motor_rth_still = 12; c->motor_rth_spin = 2.5; c->motor_tmax = 120; c->motor_imax = 48; c->poles = 14;
    c->prop_d_in = 5.1; c->ct0 = 0.13; c->cp0 = 0.075; c->j0 = 0.85; c->prop_j = 6e-6; c->imb_gmm = 0.3;
    c->gyro_hz = 8000; c->pid_denom = 2; c->gyro_noise = 0.2; c->gyro_bias = 0.5; c->gyro_lpf = 500;
    c->dterm_lpf = 100; c->rpm_harm = 3; c->rpm_q = 5; c->spi_mhz = 10; c->gyro_bytes = 15;
    double P[3] = {45, 47, 45}, I[3] = {80, 84, 80}, D[3] = {40, 46, 0}, F[3] = {120, 125, 120};
    for (int a = 0; a < 3; a++) {
        c->P[a] = P[a]; c->I[a] = I[a]; c->D[a] = D[a]; c->F[a] = F[a];
        c->rc_center[a] = 70; c->rc_max[a] = 670; c->rc_expo[a] = 0.54;
    }
    c->pidsum_lim = 500; c->iterm_lim = 400; c->idle = 0.055; c->airmode = 1; c->rc_smooth = 60;
    c->rx_hz = 500; c->rx_baud = 420000; c->rx_bytes = 26; c->rx_air_ms = 1.0;
    c->bec5_a_max = 2.0; c->bec5_eff = 0.85; c->load5_a = 0.45; c->bec9_a_max = 2.0; c->bec9_eff = 0.88;
    c->load9_a = 0.55;
    c->t_amb = 10; c->rho = 1.25; c->turb = 0.6; c->wall_x = 5.0; c->ceil_z = 0;
    c->duration = 21; c->dt_us = 5; c->log_hz = 1000; c->seed = 1;
    c->pk_pos = 1.2; c->pk_vel = 3.0; c->pk_posz = 2.0; c->pk_velz = 4.0; c->pk_iz = 1.0;
    c->p_vmax_xy = 6; c->p_vmax_up = 8; c->p_vmax_down = 6; c->p_att = 12; c->p_yaw = 3; c->p_tilt = 50;
    strcpy(c->log_path, "flight.csv");
}

static int keys(Cfg *c, Key *k) {
    int n = 0;
#define K1(name, f) k[n++] = (Key){name, 1, &c->f}
#define K3(name, f) k[n++] = (Key){name, 3, c->f}
    K1("mass", mass); K1("arm", arm); K1("rotor_z", rotor_z); K1("leg_h", leg_h); K1("Ixx", Ixx);
    K1("Iyy", Iyy); K1("Izz", Izz); K1("cda_xy", cda_xy); K1("cda_z", cda_z);
    K1("rotor_drag_k", rotor_drag_k); K1("rot_damp", rot_damp);
    K1("cells", cells); K1("cap_mah", cap_mah); K1("c_rating", c_rating); K1("r0_mohm", r0_mohm);
    K1("r1_mohm", r1_mohm); K1("tau1", tau1); K1("soc0", soc0); K1("batt_mass_g", batt_mass_g);
    K1("batt_rth", batt_rth);
    K1("lead_len_m", lead_len_m); K1("lead_mohm_per_m", lead_mohm_per_m); K1("xt60_mohm", xt60_mohm);
    K1("lead_nh_per_m", lead_nh_per_m);
    K1("cap_uf", cap_uf); K1("cap_esr_mohm", cap_esr_mohm); K1("cap_ripple_a", cap_ripple_a);
    K1("cap_v_rating", cap_v_rating); K1("cap_share", cap_share);
    K1("esc_rds_mohm", esc_rds_mohm); K1("esc_rds_tc", esc_rds_tc); K1("esc_fet_v", esc_fet_v);
    K1("esc_tr_ns", esc_tr_ns); K1("esc_tf_ns", esc_tf_ns); K1("esc_dead_ns", esc_dead_ns);
    K1("esc_vf", esc_vf); K1("esc_qg_nc", esc_qg_nc); K1("esc_vgs", esc_vgs); K1("esc_pwm_khz", esc_pwm_khz);
    K1("esc_cont_a", esc_cont_a); K1("esc_burst_a", esc_burst_a); K1("esc_loop_nh", esc_loop_nh);
    K1("esc_heat_cap", esc_heat_cap); K1("esc_rth_still", esc_rth_still); K1("esc_rth_flow", esc_rth_flow);
    K1("esc_tmax", esc_tmax); K1("esc_lat_us", esc_lat_us); K1("dshot", dshot); K1("bidir", bidir); K1("esc_slew", esc_slew); K1("esc_slew_down", esc_slew_down); K1("esc_ilim", esc_ilim);
    K1("kv", kv); K1("rm_mohm", rm_mohm); K1("lm_uh", lm_uh); K1("i0", i0); K1("i0_v", i0_v);
    K1("motor_heat_cap", motor_heat_cap); K1("motor_rth_still", motor_rth_still);
    K1("motor_rth_spin", motor_rth_spin); K1("motor_tmax", motor_tmax); K1("motor_imax", motor_imax);
    K1("poles", poles);
    K1("prop_d_in", prop_d_in); K1("ct0", ct0); K1("cp0", cp0); K1("j0", j0); K1("prop_j", prop_j);
    K1("imb_gmm", imb_gmm);
    K1("gyro_hz", gyro_hz); K1("pid_denom", pid_denom); K1("gyro_noise", gyro_noise);
    K1("gyro_bias", gyro_bias); K1("gyro_lpf", gyro_lpf); K1("dterm_lpf", dterm_lpf);
    K1("rpm_harm", rpm_harm); K1("rpm_q", rpm_q); K1("spi_mhz", spi_mhz); K1("gyro_bytes", gyro_bytes);
    K3("P", P); K3("I", I); K3("D", D); K3("F", F); K3("rc_center", rc_center); K3("rc_max", rc_max);
    K3("rc_expo", rc_expo); K1("pidsum_lim", pidsum_lim); K1("iterm_lim", iterm_lim); K1("idle", idle);
    K1("airmode", airmode); K1("rc_smooth", rc_smooth);
    K1("rx_hz", rx_hz); K1("rx_baud", rx_baud); K1("rx_bytes", rx_bytes); K1("rx_air_ms", rx_air_ms);
    K1("bec5_a_max", bec5_a_max); K1("bec5_eff", bec5_eff); K1("load5_a", load5_a);
    K1("bec9_a_max", bec9_a_max); K1("bec9_eff", bec9_eff); K1("load9_a", load9_a);
    K1("t_amb", t_amb); K1("rho", rho); K3("wind", wind); K1("turb", turb); K1("wall_x", wall_x);
    K1("ceil_z", ceil_z);
    K1("duration", duration); K1("dt_us", dt_us); K1("log_hz", log_hz); K1("seed", seed);
    K1("pilot_kp_pos", pk_pos); K1("pilot_kv", pk_vel); K1("pilot_kp_z", pk_posz); K1("pilot_kv_z", pk_velz);
    K1("pilot_ki_z", pk_iz); K1("pilot_vmax_xy", p_vmax_xy); K1("pilot_vmax_up", p_vmax_up);
    K1("pilot_vmax_down", p_vmax_down); K1("pilot_att_kp", p_att); K1("pilot_yaw_kp", p_yaw);
    K1("pilot_max_tilt", p_tilt);
    return n;
}

static char *trim(char *s) {
    while (isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = 0;
    return s;
}

static void load(Cfg *c, const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) { perror(path); exit(1); }
    Key k[200]; int nk = keys(c, k);
    char line[1024]; int ln = 0; int got_events = 0;
    while (fgets(line, sizeof line, f)) {
        ln++;
        char *h = strchr(line, '#'); if (h) *h = 0;
        char *eq = strchr(line, '='); if (!eq) continue;
        *eq = 0;
        char *key = trim(line), *val = trim(eq + 1);
        if (!*key) continue;
        if (!strcmp(key, "log")) { snprintf(c->log_path, sizeof c->log_path, "%s", val); continue; }
        if (!strcmp(key, "event")) {
            if (!got_events) { c->nev = 0; got_events = 1; }
            if (c->nev >= MAXEV) continue;
            Event *e = &c->ev[c->nev]; char kind[16];
            memset(e, 0, sizeof *e);
            if (sscanf(val, "%lf %15s", &e->t, kind) != 2) goto bad;
            char *rest = strstr(val, kind) + strlen(kind);
            if (!strcmp(kind, "goto")) {
                e->type = EV_GOTO;
                if (sscanf(rest, "%lf %lf %lf", &e->a[0], &e->a[1], &e->a[2]) != 3) goto bad;
            } else if (!strcmp(kind, "stick")) {
                e->type = EV_STICK;
                if (sscanf(rest, "%lf %lf %lf %lf %lf", &e->dur, &e->a[0], &e->a[1], &e->a[2], &e->a[3]) != 5) goto bad;
            } else goto bad;
            c->nev++;
            continue;
        bad:
            fprintf(stderr, "%s:%d: не понял событие: %s\n", path, ln, val);
            continue;
        }
        int found = 0;
        for (int i = 0; i < nk; i++) if (!strcmp(k[i].k, key)) {
            found = 1;
            if (k[i].n == 1) k[i].p[0] = atof(val);
            else if (sscanf(val, "%lf %lf %lf", &k[i].p[0], &k[i].p[1], &k[i].p[2]) != 3)
                fprintf(stderr, "%s:%d: %s ждёт 3 числа\n", path, ln, key);
        }
        if (!found) fprintf(stderr, "%s:%d: неизвестный ключ «%s» (пропускаю)\n", path, ln, key);
    }
    fclose(f);
}

/* ───────────────────────────── мелочи ───────────────────────────── */
static unsigned long long rs = 88172645463325252ULL;
static double urand(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (rs >> 11) * (1.0 / 9007199254740992.0); }
static double grand(void) { double u = urand(); if (u < 1e-300) u = 1e-300; return sqrt(-2 * log(u)) * cos(2 * PI * urand()); }
static double clampd(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }
static double sgn(double x) { return x > 0 ? 1 : x < 0 ? -1 : 0; }

typedef struct { double k, y; } Pt1;
static void pt1_init(Pt1 *f, double fc, double dt) { f->y = 0; f->k = fc <= 0 ? 1.0 : dt / (dt + 1.0 / (2 * PI * fc)); }
static double pt1(Pt1 *f, double x) { f->y += f->k * (x - f->y); return f->y; }

typedef struct { double b0, b1, b2, a1, a2, x1, x2, y1, y2; } Bq;
static void notch_set(Bq *f, double fc, double q, double fs) {
    double w = 2 * PI * fc / fs, al = sin(w) / (2 * q), c = cos(w), a0 = 1 + al;
    f->b0 = 1 / a0; f->b1 = -2 * c / a0; f->b2 = 1 / a0; f->a1 = -2 * c / a0; f->a2 = (1 - al) / a0;
}
static double bq(Bq *f, double x) {
    double y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1; f->x1 = x; f->y2 = f->y1; f->y1 = y; return y;
}

static void cross(const double a[3], const double b[3], double o[3]) {
    o[0] = a[1] * b[2] - a[2] * b[1]; o[1] = a[2] * b[0] - a[0] * b[2]; o[2] = a[0] * b[1] - a[1] * b[0];
}
static double dot(const double a[3], const double b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static void q2R(const double q[4], double R[3][3]) {
    double w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z); R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z); R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y); R[2][1] = 2 * (y * z + w * x); R[2][2] = 1 - 2 * (x * x + y * y);
}
static void mulR(double R[3][3], const double v[3], double o[3]) { for (int i = 0; i < 3; i++) o[i] = R[i][0] * v[0] + R[i][1] * v[1] + R[i][2] * v[2]; }
static void mulRT(double R[3][3], const double v[3], double o[3]) { for (int i = 0; i < 3; i++) o[i] = R[0][i] * v[0] + R[1][i] * v[1] + R[2][i] * v[2]; }

/* Напряжение разомкнутой ячейки LiPo от заряда */
static double ocv(double soc) {
    static const double s[] = {0, .05, .10, .20, .30, .40, .50, .60, .70, .80, .90, 1.0};
    static const double v[] = {3.30, 3.55, 3.64, 3.70, 3.74, 3.78, 3.82, 3.87, 3.93, 4.00, 4.08, 4.20};
    soc = clampd(soc, 0, 1);
    for (int i = 1; i < 12; i++) if (soc <= s[i]) return v[i - 1] + (v[i] - v[i - 1]) * (soc - s[i - 1]) / (s[i] - s[i - 1]);
    return 4.2;
}

/* Кривая рейтов Betaflight «Actual»: стик [-1..1] -> град/с */
static double rate_curve(double x, double c, double m, double e) {
    double ax = fabs(x);
    return x * c + (m - c) * ax * (pow(x, 5) * e + x * (1 - e));
}
static double rate_inv(double r, double c, double m, double e) {
    double lo = -1, hi = 1;
    if (r >= rate_curve(1, c, m, e)) return 1;
    if (r <= rate_curve(-1, c, m, e)) return -1;
    for (int i = 0; i < 40; i++) { double mid = (lo + hi) / 2; if (rate_curve(mid, c, m, e) < r) lo = mid; else hi = mid; }
    return (lo + hi) / 2;
}

/* ───────────────────────────── производные константы ───────────────────────────── */
typedef struct {
    double ke, D, Rp, A, Rlead, Llead, Cbus, ESR, th_hyst, k_eddy, pid_hz, r0p, r1p, cap_as;
    double mx[NM], my[NM], spin[NM];
} Der;

static void derive(const Cfg *c, Der *d) {
    d->ke = 60.0 / (2 * PI * c->kv);
    d->D = c->prop_d_in * 0.0254; d->Rp = d->D / 2; d->A = PI * d->Rp * d->Rp;
    d->Rlead = 2 * c->lead_len_m * c->lead_mohm_per_m * 1e-3 + c->xt60_mohm * 1e-3;
    d->Llead = c->lead_len_m * c->lead_nh_per_m * 1e-9;
    d->Cbus = c->cap_uf * 1e-6; d->ESR = c->cap_esr_mohm * 1e-3;
    /* потери на холостом: P0 = i0*U0 при w0, пополам гистерезис (момент const) и вихревые (момент ~ w) */
    double w0 = c->kv * c->i0_v * 2 * PI / 60, P0 = c->i0 * c->i0_v;
    d->th_hyst = 0.5 * P0 / w0; d->k_eddy = 0.5 * P0 / (w0 * w0);
    d->pid_hz = c->gyro_hz / c->pid_denom;
    d->r0p = c->cells * c->r0_mohm * 1e-3; d->r1p = c->cells * c->r1_mohm * 1e-3;
    d->cap_as = c->cap_mah * 3.6;
    double a = c->arm / sqrt(2.0);
    /* Betaflight Quad X, пропы внутрь: 1 зад-право CW, 2 перед-право CCW, 3 зад-лево CCW, 4 перед-лево CW */
    double X[NM] = {-a, a, -a, a}, Y[NM] = {-a, -a, a, a}, S[NM] = {-1, 1, 1, -1};
    for (int i = 0; i < NM; i++) { d->mx[i] = X[i]; d->my[i] = Y[i]; d->spin[i] = S[i]; }
}

/* ───────────────────────── статика: установившийся режим мотора ───────────────────────── */
typedef struct { double w, i, T, Q, pin_motor, p_cu, p_fe, p_esc, i_batt_share; } Steady;

static Steady steady(const Cfg *c, const Der *d, double duty, double vbus, double tmot, double tesc) {
    Steady s = {0};
    double rds = c->esc_rds_mohm * 1e-3 * (1 + c->esc_rds_tc * (tesc - 25));
    double rm = c->rm_mohm * 1e-3 * (1 + 0.00393 * (tmot - 25));
    double R = rm + 2 * rds, lo = 0, hi = duty * vbus / d->ke;
    for (int k = 0; k < 80; k++) {
        double w = (lo + hi) / 2, i = (duty * vbus - d->ke * w) / R, n = w / (2 * PI);
        double Q = c->cp0 / (2 * PI) * c->rho * n * n * pow(d->D, 5);
        double net = d->ke * i - (d->th_hyst + d->k_eddy * w) - Q;
        if (net > 0) lo = w; else hi = w;
    }
    s.w = lo; s.i = (duty * vbus - d->ke * s.w) / R;
    double n = s.w / (2 * PI);
    s.T = c->ct0 * c->rho * n * n * pow(d->D, 4);
    s.Q = c->cp0 / (2 * PI) * c->rho * n * n * pow(d->D, 5);
    s.p_cu = s.i * s.i * rm; s.p_fe = (d->th_hyst + d->k_eddy * s.w) * s.w;
    double f = c->esc_pwm_khz * 1e3;
    s.p_esc = 2 * s.i * s.i * rds + 0.5 * vbus * fabs(s.i) * (c->esc_tr_ns + c->esc_tf_ns) * 1e-9 * f
            + c->esc_vf * fabs(s.i) * 2 * c->esc_dead_ns * 1e-9 * f + 6 * c->esc_qg_nc * 1e-9 * c->esc_vgs * f;
    s.i_batt_share = duty * s.i + s.p_esc / vbus * 0;   /* потери ESC уже внутри duty*i через R */
    s.pin_motor = duty * vbus * s.i;
    return s;
}

static double aux_current(const Cfg *c, double v) {
    return (5.0 * c->load5_a / c->bec5_eff + 9.0 * c->load9_a / c->bec9_eff) / v;
}

/* duty для нужной тяги на мотор при свежей батарее (с учётом просадки от всех 4 моторов) */
static double duty_for_thrust(const Cfg *c, const Der *d, double T, double tm, double te) {
    double lo = 0, hi = 1;
    for (int k = 0; k < 50; k++) {
        double duty = (lo + hi) / 2, v = c->cells * ocv(c->soc0);
        Steady s = {0};
        for (int it = 0; it < 15; it++) {
            s = steady(c, d, duty, v, tm, te);
            double ib = NM * duty * s.i + aux_current(c, v);
            v = c->cells * ocv(c->soc0) - ib * (d->r0p + d->Rlead);
        }
        if (s.T < T) lo = duty; else hi = duty;
    }
    return (lo + hi) / 2;
}

static void bench(const Cfg *c, const Der *d) {
    printf("Стенд тяги: %d моторов, батарея %.0fS %.0f мА·ч заряжена на %.0f%%, мотор %.0fKv, проп %.1f\"\n",
           NM, c->cells, c->cap_mah, c->soc0 * 100, c->kv, c->prop_d_in);
    printf("(все 4 мотора на одном газе, просадка батареи и провода учтены, нагрев 25 °C)\n\n");
    printf(" газ%%   об/мин   тяга,г  I_мот,А  I_бат,А  V_шины  P_вход,Вт  г/Вт   медь,Вт  железо,Вт  ESC,Вт  C-нагр\n");
    for (int pct = 10; pct <= 100; pct += 10) {
        double out = c->idle + (1 - c->idle) * pct / 100.0, v = c->cells * ocv(c->soc0);
        Steady s = {0}; double ib = 0;
        for (int it = 0; it < 30; it++) {
            s = steady(c, d, out, v, 25, 25);
            ib = NM * out * s.i + aux_current(c, v);
            v = c->cells * ocv(c->soc0) - ib * (d->r0p + d->Rlead);
        }
        double pin = out * v * s.i;
        printf(" %3d  %7.0f  %7.0f  %7.1f  %7.1f  %6.2f  %8.0f  %5.2f  %7.1f  %8.1f  %6.1f  %5.1fC\n",
               pct, s.w * 60 / (2 * PI), s.T / G0 * 1000, s.i, ib, v, pin, s.T / G0 * 1000 / fmax(pin, 1e-9),
               s.p_cu, s.p_fe, s.p_esc, ib / (c->cap_mah / 1000));
    }
    double dh = duty_for_thrust(c, d, c->mass * G0 / NM, 25, 25);
    double vf = c->cells * ocv(c->soc0); Steady sm = steady(c, d, 1.0, vf * 0.9, 25, 25);
    printf("\nВес %.0f г. Висение: газ %.1f%% (выход на мотор %.1f%%). Тяговооружённость ~%.1f:1\n",
           c->mass * 1000, (dh - c->idle) / (1 - c->idle) * 100, dh * 100, NM * sm.T / (c->mass * G0));
}

/* ───────────────────────────── симуляция ───────────────────────────── */
typedef struct {
    double i, w, ph, temp, tesc, imb, duty, cmd, T, Qa, tau, p_cu, p_fe, p_esc, i_rip, vds_pk;
    double vrs_n, ge, ce, wl, vrs;
} Motor;

typedef struct {
    /* статистика «нагрузка/перегруз» */
    double i_mot_max, i_esc_avg_max, t_mot_max, t_esc_max, vds_max, vbus_max, vbus_min, i_batt_max,
           i_batt_min, cell_min, t_batt_max, cap_rip_max, cap_vrip_max, rpm_max, mah, p_lead_max,
           p_esc_max, p_mot_max, ge_max, wall_f_max, vrs_max, ceil_max, sat_time, alt_max, speed_max;
    double burst_t[NM], burst_max, i_mot_f[NM], i_mot_fmax, ib_f, ib_fmax, ib_fmin, vc_f, vc_fmin, icap2_f, icap_fmax, ib_f5, ib_f5max;
    double gn_raw, gn_filt, gn_n, mo_noise, mo_n;
    double hov_i, hov_thr, hov_n;
    int crash; double crash_t; char crash_why[128];
} Stats;

static Cfg C; static Der Dv;

static void sim(void) {
    const Cfg *c = &C; const Der *d = &Dv;
    double dt = c->dt_us * 1e-6;
    int n_steps = (int)(c->duration / dt);
    int gyro_every = (int)fmax(1, round(1.0 / (c->gyro_hz * dt)));
    int rx_every = (int)fmax(1, round(1.0 / (c->rx_hz * dt)));
    int log_every = (int)fmax(1, round(1.0 / (c->log_hz * dt)));
    int slow_every = gyro_every;
    double dt_g = gyro_every * dt, dt_pid = dt_g * c->pid_denom, dt_rx = rx_every * dt;

    FILE *lg = fopen(c->log_path, "w");
    if (!lg) { perror(c->log_path); exit(1); }
    fprintf(lg, "t,x,y,z,vx,vy,vz,roll,pitch,yaw,p,q,r,sp_p,sp_q,sp_r,gy_p,gy_q,gy_r,thr");
    for (int i = 1; i <= NM; i++) fprintf(lg, ",out%d", i);
    for (int i = 1; i <= NM; i++) fprintf(lg, ",rpm%d", i);
    for (int i = 1; i <= NM; i++) fprintf(lg, ",i%d", i);
    for (int i = 1; i <= NM; i++) fprintf(lg, ",T%d", i);
    for (int i = 1; i <= NM; i++) fprintf(lg, ",tmot%d", i);
    for (int i = 1; i <= NM; i++) fprintf(lg, ",tesc%d", i);
    fprintf(lg, ",vbus,vbatt,ibatt,vcell,soc,mah,tbatt,vds_pk,p_esc,p_mot,p_cu,p_fe,p_lead,ge,vrs,wall\n");

    /* состояние */
    double pos[3] = {0, 0, c->leg_h}, vel[3] = {0}, q[4] = {1, 0, 0, 0}, w[3] = {0};
    Motor m[NM]; memset(m, 0, sizeof m);
    for (int i = 0; i < NM; i++) {
        m[i].temp = m[i].tesc = c->t_amb; m[i].ph = urand() * 2 * PI; m[i].imb = 0.5 + urand();
        m[i].ge = m[i].ce = m[i].wl = m[i].vrs = 1;
    }
    double soc = c->soc0, v1 = 0, tbatt = c->t_amb;
    double vb0 = c->cells * ocv(soc);
    double i_wire = 0, v_cap = vb0, i_load_prev = 0;
    double turb[3] = {0};
    double gbias[3]; for (int a = 0; a < 3; a++) gbias[a] = c->gyro_bias * (2 * urand() - 1);

    /* полётник */
    Pt1 glpf[3], dlpf[3], rcs[4], mo_lp[NM]; Bq notch[3][NM][3], notch_t[3][NM][3]; memset(notch, 0, sizeof notch); memset(notch_t, 0, sizeof notch_t); Pt1 glpf_t[3];
    for (int a = 0; a < 3; a++) { pt1_init(&glpf[a], c->gyro_lpf, dt_g); pt1_init(&glpf_t[a], c->gyro_lpf, dt_g); pt1_init(&dlpf[a], c->dterm_lpf, dt_pid); }
    for (int a = 0; a < 4; a++) pt1_init(&rcs[a], c->rc_smooth, dt_pid);
    for (int i = 0; i < NM; i++) pt1_init(&mo_lp[i], 30, dt_pid);
    int nh = (int)clampd(c->rpm_harm, 0, 3);
    double gf[3] = {0}, gf_prev[3] = {0}, iterm[3] = {0}, sp[3] = {0}, sp_prev[3] = {0}, out[NM] = {0};
    double pend_duty[NM] = {0}; double pend_t = -1; int latched = 0;
    int gcount = 0;
    double bitrate = c->dshot * 1000.0;
    double dshot_lat = 16 / bitrate + c->esc_lat_us * 1e-6;
    /* приёмник */
    double stick[4] = {0, 0, 0, 0}, pend_stick[4] = {0}; double pend_stick_t = -1;
    double rx_lat = c->rx_bytes * 10 / c->rx_baud + c->rx_air_ms * 1e-3;
    /* пилот */
    double z_int = 0;
    double duty_h = duty_for_thrust(c, d, c->mass * G0 / NM, 40, 40);
    double thr_h = (duty_h - c->idle) / (1 - c->idle);

    Stats st; memset(&st, 0, sizeof st);
    st.vbus_min = 1e9; st.cell_min = 1e9; st.i_batt_min = 1e9; st.vc_f = ocv(soc); st.vc_fmin = 1e9;
    double kf = dt / 0.1, kf1 = dt / 10.0, kf5 = dt / 5.0;   /* усреднение: 0.1 с пачка, 5 с длительно, 10 с нагрев конденсатора */
    double ibatt = 0, vbatt = vb0, vbus = vb0;
    double p_esc_tot = 0, p_mot_tot = 0, p_cu_tot = 0, p_fe_tot = 0, p_lead = 0, wall_f = 0;

    for (int k = 0; k < n_steps && !st.crash; k++) {
        double t = k * dt;
        double R[3][3]; q2R(q, R);

        /* ── пилот: смотрит на дрон и двигает стики (как человек, только идеальный) ── */
        if (k % rx_every == 0) {
            const Event *goto_ev = NULL, *stick_ev = NULL;
            for (int e = 0; e < c->nev; e++) {
                const Event *E = &c->ev[e];
                if (E->t > t) continue;
                if (E->type == EV_GOTO) goto_ev = E;
                if (E->type == EV_STICK && t < E->t + E->dur) stick_ev = E;
            }
            double s[4] = {0, 0, 0, 0};
            if (stick_ev) {
                for (int a = 0; a < 4; a++) s[a] = stick_ev->a[a];
                z_int = 0;
            } else {
                double tgt[3] = {0, 0, c->leg_h};
                if (goto_ev) for (int a = 0; a < 3; a++) tgt[a] = goto_ev->a[a];
                double vd[3], ad[3];
                for (int a = 0; a < 2; a++) vd[a] = c->pk_pos * (tgt[a] - pos[a]);
                double vn = hypot(vd[0], vd[1]);
                if (vn > c->p_vmax_xy) { vd[0] *= c->p_vmax_xy / vn; vd[1] *= c->p_vmax_xy / vn; }
                vd[2] = clampd(c->pk_posz * (tgt[2] - pos[2]), -c->p_vmax_down, c->p_vmax_up);
                for (int a = 0; a < 2; a++) ad[a] = c->pk_vel * (vd[a] - vel[a]);
                double amax = G0 * tan(c->p_tilt * PI / 180), an = hypot(ad[0], ad[1]);
                if (an > amax) { ad[0] *= amax / an; ad[1] *= amax / an; }
                z_int = clampd(z_int + c->pk_iz * (vd[2] - vel[2]) * dt_rx, -3, 3);
                ad[2] = clampd(c->pk_velz * (vd[2] - vel[2]) + z_int, -0.7 * G0, 2 * G0);
                double F[3] = {ad[0], ad[1], ad[2] + G0}, fn = sqrt(dot(F, F));
                double zd[3] = {F[0] / fn, F[1] / fn, F[2] / fn}, zb[3] = {R[0][2], R[1][2], R[2][2]};
                double ax_w[3]; cross(zb, zd, ax_w);
                double sn = sqrt(dot(ax_w, ax_w)), ang = atan2(sn, dot(zb, zd)), ax_b[3];
                if (sn < 1e-9) { ax_w[0] = 1; ax_w[1] = 0; ax_w[2] = 0; sn = 1; }
                for (int a = 0; a < 3; a++) ax_w[a] /= sn;
                mulRT(R, ax_w, ax_b);
                double yaw = atan2(R[1][0], R[0][0]);
                double rc[3];
                for (int a = 0; a < 3; a++) rc[a] = c->p_att * ang * ax_b[a] * 180 / PI;
                rc[2] += -c->p_yaw * yaw * 180 / PI;
                s[0] = rate_inv(rc[0], c->rc_center[0], c->rc_max[0], c->rc_expo[0]);
                s[1] = rate_inv(rc[1], c->rc_center[1], c->rc_max[1], c->rc_expo[1]);
                s[2] = rate_inv(-rc[2], c->rc_center[2], c->rc_max[2], c->rc_expo[2]);
                double Tz = fmax(0, dot(F, zb));
                s[3] = clampd(thr_h * sqrt(Tz / G0) + (thr_h > 0 ? 0 : 0), 0, 1);
                if (goto_ev && goto_ev->a[2] < 0 && pos[2] < c->leg_h + 0.01) s[3] = 0;
            }
            /* CRSF: 11 бит на канал */
            for (int a = 0; a < 3; a++) pend_stick[a] = round(clampd(s[a], -1, 1) * 819) / 819;
            pend_stick[3] = round(clampd(s[3], 0, 1) * 1638) / 1638;
            pend_stick_t = t + rx_lat;
        }
        if (pend_stick_t >= 0 && t >= pend_stick_t) { memcpy(stick, pend_stick, sizeof stick); pend_stick_t = -1; }

        /* ── полётник: гироскоп и PID ── */
        if (k % gyro_every == 0) {
            for (int a = 0; a < 3; a++) {
                double tru = w[a] * 180 / PI;
                double raw = tru + gbias[a] + c->gyro_noise * grand();
                double g = raw, gt = tru;   /* gt: тот же фильтр по «чистому» сигналу, чтобы мерить именно шум */
                for (int i = 0; i < NM; i++) for (int h = 0; h < nh; h++) {
                    double f = m[i].w / (2 * PI) * (h + 1);
                    if (f > 80 && f < 0.45 * c->gyro_hz) {
                        notch_set(&notch[a][i][h], f, c->rpm_q, c->gyro_hz); g = bq(&notch[a][i][h], g);
                        notch_t[a][i][h] = (Bq){notch[a][i][h].b0, notch[a][i][h].b1, notch[a][i][h].b2, notch[a][i][h].a1, notch[a][i][h].a2,
                                                notch_t[a][i][h].x1, notch_t[a][i][h].x2, notch_t[a][i][h].y1, notch_t[a][i][h].y2};
                        gt = bq(&notch_t[a][i][h], gt);
                    }
                }
                gf[a] = pt1(&glpf[a], g);
                gt = pt1(&glpf_t[a], gt);
                if (t > 0.5) { st.gn_raw += (raw - tru) * (raw - tru); st.gn_filt += (gf[a] - gt) * (gf[a] - gt); st.gn_n += 1; }
            }
            if (++gcount % (int)c->pid_denom == 0) {
                double rcv[4];
                for (int a = 0; a < 4; a++) rcv[a] = pt1(&rcs[a], stick[a]);
                sp[0] = rate_curve(rcv[0], c->rc_center[0], c->rc_max[0], c->rc_expo[0]);
                sp[1] = rate_curve(rcv[1], c->rc_center[1], c->rc_max[1], c->rc_expo[1]);
                sp[2] = -rate_curve(rcv[2], c->rc_center[2], c->rc_max[2], c->rc_expo[2]);
                double thr = clampd(rcv[3], 0, 1);
                if (thr > 0.25) latched = 1;
                double pid[3];
                for (int a = 0; a < 3; a++) {
                    double err = sp[a] - gf[a];
                    double P = c->P[a] * 0.032029 * err;
                    if (!latched && thr < 0.1) iterm[a] = 0;
                    else iterm[a] = clampd(iterm[a] + c->I[a] * 0.244381 * err * dt_pid, -c->iterm_lim, c->iterm_lim);
                    double dd = pt1(&dlpf[a], -(gf[a] - gf_prev[a]) / dt_pid);
                    double D = c->D[a] * 0.000529 * dd;
                    double F = 0.013754 * c->F[a] / 100.0 * (sp[a] - sp_prev[a]) / dt_pid;
                    pid[a] = clampd(P + iterm[a] + D + F, -c->pidsum_lim, c->pidsum_lim);
                    gf_prev[a] = gf[a]; sp_prev[a] = sp[a];
                }
                double mix[NM], mn = 1e9, mxv = -1e9;
                for (int i = 0; i < NM; i++) {
                    mix[i] = (pid[0] * sgn(d->my[i]) + pid[1] * sgn(-d->mx[i]) + pid[2] * (-d->spin[i])) / 1000.0;
                    mn = fmin(mn, mix[i]); mxv = fmax(mxv, mix[i]);
                }
                double range = mxv - mn, th = thr;
                if (c->airmode && latched) {
                    if (range > 1) { for (int i = 0; i < NM; i++) mix[i] /= range; mn /= range; mxv /= range; st.sat_time += dt_pid; }
                    th = clampd(thr, -mn, 1 - mxv);
                }
                for (int i = 0; i < NM; i++) {
                    double mo = clampd(th + mix[i], 0, 1);
                    out[i] = c->idle + (1 - c->idle) * mo;
                    double val = round(48 + out[i] * 1999);           /* DShot: 2000 шагов */
                    pend_duty[i] = (val - 48) / 1999.0;
                    double hf = out[i] - pt1(&mo_lp[i], out[i]);
                    if (t > 0.5) { st.mo_noise += hf * hf; st.mo_n += 1; }
                }
                pend_t = t + dshot_lat;
            }
        }
        if (pend_t >= 0 && t >= pend_t) { for (int i = 0; i < NM; i++) m[i].cmd = pend_duty[i]; pend_t = -1; }
        /* ESC не прыгает скважностью мгновенно: ограничение скорости роста (как rampup в прошивках ESC)
           и, если задано, ограничение тока */
        for (int i = 0; i < NM; i++) {
            double up = c->esc_slew > 0 ? c->esc_slew * 1000 * dt : 1;
            double down = c->esc_slew_down > 0 ? c->esc_slew_down * 1000 * dt : 1;
            double target = m[i].cmd;
            if (c->esc_ilim > 0 && fabs(m[i].i) > c->esc_ilim) target = fmin(target, m[i].duty - up);
            if (target > m[i].duty + up) m[i].duty += up;
            else if (target < m[i].duty - down) m[i].duty -= down;
            else m[i].duty = fmax(0, target);
        }

        /* ── силовая электроника: батарея -> провод -> конденсатор шины ── */
        double i_load = aux_current(c, fmax(vbus, 1));
        for (int i = 0; i < NM; i++) i_load += m[i].duty * m[i].i;
        double vb_oc = c->cells * (ocv(soc) - v1 / c->cells);
        /* провод (R, L) и батарея R0 в одной ветке, конденсатор с ESR на шине */
        double di_w = (vb_oc - i_wire * (d->r0p + d->Rlead) - v_cap) / d->Llead;
        i_wire += di_w * dt;
        v_cap += (i_wire - i_load) / d->Cbus * dt;
        vbus = v_cap + d->ESR * (i_wire - i_load);
        ibatt = i_wire;
        vbatt = vb_oc - ibatt * d->r0p;
        p_lead = ibatt * ibatt * d->Rlead;
        double didt = (i_load - i_load_prev) / dt; i_load_prev = i_load; (void)didt;

        /* ── ESC + моторы + пропы ── */
        double Fb[3] = {0, 0, 0}, Tb[3] = {0, 0, 0}, hsum = 0, wsum = 0;
        double vair_w[3] = {vel[0] - c->wind[0] - turb[0], vel[1] - c->wind[1] - turb[1], vel[2] - c->wind[2] - turb[2]};
        double vair_b[3]; mulRT(R, vair_w, vair_b);
        double fpwm = c->esc_pwm_khz * 1e3;
        p_esc_tot = p_mot_tot = p_cu_tot = p_fe_tot = 0; wall_f = 0;
        for (int i = 0; i < NM; i++) {
            Motor *M = &m[i];
            double rds = c->esc_rds_mohm * 1e-3 * (1 + c->esc_rds_tc * (M->tesc - 25));
            double rm = c->rm_mohm * 1e-3 * (1 + 0.00393 * (M->temp - 25));
            double deff = clampd(M->duty - sgn(M->i) * c->esc_dead_ns * 1e-9 * fpwm, 0, 1);
            double vt = deff * vbus;
            double di = (vt - (rm + 2 * rds) * M->i - d->ke * M->w) / (c->lm_uh * 1e-6);

            double r[3] = {d->mx[i], d->my[i], c->rotor_z}, wr[3], vr[3];
            cross(w, r, wr);
            for (int a = 0; a < 3; a++) vr[a] = vair_b[a] + wr[a];
            double n = M->w / (2 * PI), J = n > 2 ? vr[2] / (n * d->D) : 0;
            double ct = clampd(c->ct0 * (1 - J / c->j0), 0, 1.3 * c->ct0);
            double cp = clampd(c->cp0 * (1 - 0.5 * J / c->j0), 0.3 * c->cp0, 1.5 * c->cp0);
            double T0 = ct * c->rho * n * n * pow(d->D, 4);
            /* эффекты рядом с поверхностями */
            double rw[3]; mulR(R, r, rw);
            double h = pos[2] + rw[2], ge = 1, ce = 1, wl = 1, vrs = 1;
            if (h > 0.4 * d->Rp && h < 5 * d->Rp) { double x = d->Rp / (4 * h); ge = clampd(1 / (1 - x * x), 1, 1.5); }
            else if (h <= 0.4 * d->Rp) ge = 1.5;
            if (c->ceil_z > 0) {
                double dc = (c->ceil_z - h) / d->Rp;
                if (dc > 0 && dc < 6) { double x = 1 / (dc + 0.0378); ce = clampd(1 / (1 - x * x / 6.924), 1, 2); }
            }
            if (c->wall_x > 0) {
                double dw = c->wall_x - (pos[0] + rw[0]);
                if (dw > d->Rp * 0.5 && dw < 6 * d->Rp) {
                    double x = d->Rp / dw; wl = clampd(1 + 0.03 * x * x, 1, 1.1);
                    double fwall = clampd(0.06 * x * x, 0, 0.15) * T0; wall_f += fwall;
                }
            }
            double vh = sqrt(fmax(T0, 0) / (2 * c->rho * d->A));
            if (vh > 0.5) {
                double ratio = -vr[2] / vh;
                if (ratio > 0.3 && ratio < 1.6) {
                    double sv = sin(PI * (ratio - 0.3) / 1.3);
                    vrs = 1 - 0.25 * sv * (0.6 + 0.4 * clampd(M->vrs_n, -1, 1));
                }
            }
            M->ge = ge; M->ce = ce; M->wl = wl; M->vrs = vrs;
            M->T = T0 * ge * ce * wl * vrs;
            M->Qa = cp / (2 * PI) * c->rho * n * n * pow(d->D, 5) * vrs;
            double tau_m = d->ke * M->i;
            double fric = M->w > 0 ? d->th_hyst + d->k_eddy * M->w : 0;
            if (M->w <= 0 && fabs(tau_m) < d->th_hyst) fric = tau_m;
            M->tau = tau_m - fric;
            double dw = (tau_m - fric - M->Qa) / c->prop_j;
            M->i += di * dt;
            M->w += dw * dt;
            if (M->w < 0) { M->w = 0; if (M->i < 0) M->i = 0; }
            M->ph += d->spin[i] * M->w * dt;

            /* потери и нагрев */
            double irip = vbus * deff * (1 - deff) / (c->lm_uh * 1e-6 * fpwm);   /* размах пульсаций тока от ШИМ */
            double irms2 = M->i * M->i + irip * irip / 12;
            M->i_rip = irip;
            M->p_cu = irms2 * rm;
            M->p_fe = fric * M->w;
            M->p_esc = 2 * irms2 * rds + 0.5 * vbus * fabs(M->i) * (c->esc_tr_ns + c->esc_tf_ns) * 1e-9 * fpwm
                     + c->esc_vf * fabs(M->i) * 2 * c->esc_dead_ns * 1e-9 * fpwm
                     + 6 * c->esc_qg_nc * 1e-9 * c->esc_vgs * fpwm;
            M->vds_pk = vbus + c->esc_loop_nh * 1e-9 * fabs(M->i + irip / 2) / (c->esc_tf_ns * 1e-9);
            double flow = clampd(M->w / 3000, 0, 1);
            double rthm = c->motor_rth_still + (c->motor_rth_spin - c->motor_rth_still) * flow;
            M->temp += ((M->p_cu + M->p_fe) - (M->temp - c->t_amb) / rthm) / c->motor_heat_cap * dt;
            p_esc_tot += M->p_esc; p_cu_tot += M->p_cu; p_fe_tot += M->p_fe; p_mot_tot += M->p_cu + M->p_fe;
            wsum += M->w;

            /* силы и моменты на раму */
            double me = c->imb_gmm * 1e-6 * M->imb, fi = me * M->w * M->w;
            double f[3] = {fi * cos(M->ph), fi * sin(M->ph), M->T}, tq[3];
            cross(r, f, tq);
            for (int a = 0; a < 3; a++) { Fb[a] += f[a]; Tb[a] += tq[a]; }
            Tb[2] += -d->spin[i] * M->tau;
            hsum += d->spin[i] * c->prop_j * M->w;
        }
        /* нагрев ESC: 4-в-1 на общей плате, обдув от пропов */
        {
            double flow = clampd(wsum / NM / 3000, 0, 1);
            double rthe = c->esc_rth_still + (c->esc_rth_flow - c->esc_rth_still) * flow;
            double tavg = 0; for (int i = 0; i < NM; i++) tavg += m[i].tesc / NM;
            for (int i = 0; i < NM; i++)
                m[i].tesc += (m[i].p_esc - (m[i].tesc - c->t_amb) / rthe - 0.5 * (m[i].tesc - tavg)) / c->esc_heat_cap * dt;
        }
        for (int a = 0; a < 2; a++) Fb[a] += -c->rotor_drag_k * wsum * vair_b[a];
        Fb[0] += -0.5 * c->rho * c->cda_xy * vair_b[0] * fabs(vair_b[0]);
        Fb[1] += -0.5 * c->rho * c->cda_xy * vair_b[1] * fabs(vair_b[1]);
        Fb[2] += -0.5 * c->rho * c->cda_z * vair_b[2] * fabs(vair_b[2]);
        double hv[3] = {0, 0, hsum}, gy[3]; cross(w, hv, gy);
        for (int a = 0; a < 3; a++) Tb[a] += -gy[a] - c->rot_damp * w[a];

        double Fw[3]; mulR(R, Fb, Fw);
        Fw[2] -= c->mass * G0;
        Fw[0] += wall_f;
        /* земля */
        double pen = c->leg_h - pos[2];
        if (pen > 0) {
            double vz = vel[2];
            if (vz < -3.5 && !st.crash) { st.crash = 1; st.crash_t = t; snprintf(st.crash_why, sizeof st.crash_why, "удар о землю на %.1f м/с", -vz); }
            if (R[2][2] < 0.3 && !st.crash) { st.crash = 1; st.crash_t = t; snprintf(st.crash_why, sizeof st.crash_why, "лёг на бок/крышу на земле"); }
            Fw[2] += fmax(0, 3000 * pen - 60 * vz);
            Fw[0] -= 3 * vel[0]; Fw[1] -= 3 * vel[1];
            double zw_b[3] = {R[2][0], R[2][1], R[2][2]}, ez[3] = {0, 0, 1}, rt[3];
            cross(ez, zw_b, rt);
            for (int a = 0; a < 3; a++) Tb[a] += 2.0 * rt[a] - 0.05 * w[a];
        }
        if (c->wall_x > 0 && pos[0] + c->arm / sqrt(2.0) + d->Rp > c->wall_x && !st.crash) {
            st.crash = 1; st.crash_t = t; snprintf(st.crash_why, sizeof st.crash_why, "пропы в стену");
        }
        if (c->ceil_z > 0 && pos[2] + c->rotor_z + 0.02 > c->ceil_z && !st.crash) {
            st.crash = 1; st.crash_t = t; snprintf(st.crash_why, sizeof st.crash_why, "удар о потолок");
        }

        /* интегрирование тела */
        for (int a = 0; a < 3; a++) { vel[a] += Fw[a] / c->mass * dt; pos[a] += vel[a] * dt; }
        double Iv[3] = {c->Ixx * w[0], c->Iyy * w[1], c->Izz * w[2]}, wxI[3]; cross(w, Iv, wxI);
        w[0] += (Tb[0] - wxI[0]) / c->Ixx * dt; w[1] += (Tb[1] - wxI[1]) / c->Iyy * dt; w[2] += (Tb[2] - wxI[2]) / c->Izz * dt;
        double dq[4] = {
            0.5 * (-q[1] * w[0] - q[2] * w[1] - q[3] * w[2]), 0.5 * (q[0] * w[0] + q[2] * w[2] - q[3] * w[1]),
            0.5 * (q[0] * w[1] - q[1] * w[2] + q[3] * w[0]), 0.5 * (q[0] * w[2] + q[1] * w[1] - q[2] * w[0])};
        double qn = 0;
        for (int a = 0; a < 4; a++) { q[a] += dq[a] * dt; qn += q[a] * q[a]; }
        qn = sqrt(qn); for (int a = 0; a < 4; a++) q[a] /= qn;

        /* батарея: заряд, поляризация, нагрев */
        soc -= ibatt / d->cap_as * dt;
        double v1p = v1;
        v1 += (ibatt * d->r1p - v1) / c->tau1 * dt;
        double pb = ibatt * ibatt * d->r0p + v1p * ibatt;
        tbatt += (pb - (tbatt - c->t_amb) / c->batt_rth) / (c->batt_mass_g * 1.0) * dt;
        st.mah += ibatt * dt / 3.6;

        /* медленные шумы: турбулентность и VRS */
        if (k % slow_every == 0) {
            double tau = 0.5, s = c->turb * sqrt(2 * dt_g / tau);
            for (int a = 0; a < 3; a++) turb[a] += -turb[a] / tau * dt_g + s * grand();
            for (int i = 0; i < NM; i++) m[i].vrs_n += -m[i].vrs_n / 0.05 * dt_g + sqrt(2 * dt_g / 0.05) * grand();
        }

        /* ── статистика ── */
        double vcell = vbatt / c->cells, ge_mx = 0, vrs_mn = 1;
        for (int i = 0; i < NM; i++) {
            Motor *M = &m[i];
            st.i_mot_max = fmax(st.i_mot_max, fabs(M->i));
            st.t_mot_max = fmax(st.t_mot_max, M->temp);
            st.t_esc_max = fmax(st.t_esc_max, M->tesc);
            st.vds_max = fmax(st.vds_max, M->vds_pk);
            st.rpm_max = fmax(st.rpm_max, M->w * 60 / (2 * PI));
            double iesc = M->duty * fabs(M->i);   /* ток на входе канала ESC (средний) */
            /* «пачка» выше продолжительного: сколько подряд секунд */
            st.i_mot_f[i] += kf * (fabs(M->i) - st.i_mot_f[i]);
            st.i_mot_fmax = fmax(st.i_mot_fmax, st.i_mot_f[i]);
            if (st.i_mot_f[i] > c->esc_cont_a) { st.burst_t[i] += dt; st.burst_max = fmax(st.burst_max, st.burst_t[i]); }
            else st.burst_t[i] = 0;
            st.i_esc_avg_max = fmax(st.i_esc_avg_max, iesc);
            ge_mx = fmax(ge_mx, M->ge); vrs_mn = fmin(vrs_mn, M->vrs);
            st.ceil_max = fmax(st.ceil_max, M->ce);
        }
        st.ge_max = fmax(st.ge_max, ge_mx); st.vrs_max = fmax(st.vrs_max, 1 - vrs_mn);
        st.wall_f_max = fmax(st.wall_f_max, wall_f);
        if (t > 0.05) {
            st.vbus_max = fmax(st.vbus_max, vbus); st.vbus_min = fmin(st.vbus_min, vbus);
            st.cell_min = fmin(st.cell_min, vcell);
        }
        st.i_batt_max = fmax(st.i_batt_max, ibatt); st.i_batt_min = fmin(st.i_batt_min, ibatt);
        st.ib_f5 += kf5 * (ibatt - st.ib_f5); st.ib_f5max = fmax(st.ib_f5max, st.ib_f5);
        st.ib_f += kf * (ibatt - st.ib_f); st.ib_fmax = fmax(st.ib_fmax, st.ib_f); st.ib_fmin = fmin(st.ib_fmin, st.ib_f);
        st.vc_f += kf * (vcell - st.vc_f); if (t > 0.2) st.vc_fmin = fmin(st.vc_fmin, st.vc_f);
        st.t_batt_max = fmax(st.t_batt_max, tbatt);
        st.p_lead_max = fmax(st.p_lead_max, p_lead);
        st.p_esc_max = fmax(st.p_esc_max, p_esc_tot); st.p_mot_max = fmax(st.p_mot_max, p_mot_tot);
        st.alt_max = fmax(st.alt_max, pos[2]); st.speed_max = fmax(st.speed_max, sqrt(dot(vel, vel)));
        {
            /* пульсации на конденсаторе от 4 каналов (независимые фазы ШИМ, складываются квадратами) */
            double s2 = 0;
            for (int i = 0; i < NM; i++) { double dd = m[i].duty; s2 += m[i].i * m[i].i * dd * (1 - dd); }
            double icap = sqrt(s2) * c->cap_share;
            st.cap_rip_max = fmax(st.cap_rip_max, icap);
            st.icap2_f += kf1 * (icap * icap - st.icap2_f); st.icap_fmax = fmax(st.icap_fmax, sqrt(st.icap2_f));
            double vr = 0;
            for (int i = 0; i < NM; i++) { double dd = m[i].duty; vr = fmax(vr, fabs(m[i].i) * dd * (1 - dd) / (fpwm * d->Cbus) + d->ESR * fabs(m[i].i) * c->cap_share); }
            st.cap_vrip_max = fmax(st.cap_vrip_max, vr);
        }
        if (pos[2] > 0.5 && sqrt(dot(vel, vel)) < 0.3 && t > 1) {
            double th = 0; for (int i = 0; i < NM; i++) th += out[i] / NM;
            st.hov_i += ibatt; st.hov_thr += th; st.hov_n += 1;
        }

        if (k % log_every == 0) {
            double roll = atan2(R[2][1], R[2][2]) * 180 / PI, pitch = -asin(clampd(R[2][0], -1, 1)) * 180 / PI;
            double yaw = atan2(R[1][0], R[0][0]) * 180 / PI;
            fprintf(lg, "%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.4f",
                    t, pos[0], pos[1], pos[2], vel[0], vel[1], vel[2], roll, pitch, yaw,
                    w[0] * 180 / PI, w[1] * 180 / PI, w[2] * 180 / PI, sp[0], sp[1], sp[2], gf[0], gf[1], gf[2], stick[3]);
            for (int i = 0; i < NM; i++) fprintf(lg, ",%.4f", out[i]);
            for (int i = 0; i < NM; i++) fprintf(lg, ",%.0f", m[i].w * 60 / (2 * PI));
            for (int i = 0; i < NM; i++) fprintf(lg, ",%.2f", m[i].i);
            for (int i = 0; i < NM; i++) fprintf(lg, ",%.3f", m[i].T);
            for (int i = 0; i < NM; i++) fprintf(lg, ",%.2f", m[i].temp);
            for (int i = 0; i < NM; i++) fprintf(lg, ",%.2f", m[i].tesc);
            double vds = 0; for (int i = 0; i < NM; i++) vds = fmax(vds, m[i].vds_pk);
            fprintf(lg, ",%.3f,%.3f,%.2f,%.3f,%.4f,%.1f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%.3f,%.3f,%.3f\n",
                    vbus, vbatt, ibatt, vcell, soc, st.mah, tbatt, vds, p_esc_tot, p_mot_tot, p_cu_tot, p_fe_tot,
                    p_lead, ge_mx, 1 - vrs_mn, wall_f);
        }
    }
    fclose(lg);

    /* ───────────────────────────── отчёт ───────────────────────────── */
    printf("\n══════ dronesim: отчёт о нагрузках ══════\n");
    if (st.crash) printf("!!! КРАШ на %.2f с: %s\n", st.crash_t, st.crash_why);
    else printf("Полёт %.1f с без краша. Макс. высота %.1f м, макс. скорость %.1f м/с\n", c->duration, st.alt_max, st.speed_max);

#define ROW(name, val, unit, warn, lim, hib) do { \
        double _v = (val); const char *_s; \
        if (hib) _s = _v >= (lim) ? "ПЕРЕГРУЗ" : _v >= (warn) ? "ВНИМАНИЕ" : "OK"; \
        else _s = _v <= (lim) ? "ПЕРЕГРУЗ" : _v <= (warn) ? "ВНИМАНИЕ" : "OK"; \
        printf("  %-44s %9.2f %-6s предел %-8.1f [%s]\n", name, _v, unit, (double)(lim), _s); } while (0)

    printf("\nБатарея %.0fS %.0f мА·ч %.0fC\n", c->cells, c->cap_mah, c->c_rating);
    double c_real = c->c_rating / 3;   /* реальная C у LiPo обычно втрое ниже написанной */
    printf("  мгновенно: ток до %.0f А, ячейка проседала до %.2f В, обратный ток до %.0f А (миллисекунды)\n",
           st.i_batt_max, st.cell_min, -fmin(0, st.i_batt_min));
    ROW("пачка: ток, среднее за 0.1 с (предел = C с наклейки)", st.ib_fmax / (c->cap_mah / 1000), "C", c_real, c->c_rating, 1);
    ROW("длительно: ток, среднее за 5 с (реально ~C/3)", st.ib_f5max / (c->cap_mah / 1000), "C", 0.8 * c_real, c_real, 1);
    ROW("мин. напряжение ячейки, среднее за 0.1 с", st.vc_fmin, "В", 3.3, 3.0, 0);
    ROW("рекуперация в батарею, среднее за 0.1 с", fmax(0, -st.ib_fmin), "А", 15, 30, 1);
    ROW("температура батареи", st.t_batt_max, "°C", 55, 65, 1);
    ROW("съедено ёмкости", st.mah / c->cap_mah * 100, "%", 70, 80, 1);
    printf("  потери в проводе+XT60 пиковые: %.1f Вт (R=%.2f мОм, L=%.0f нГн)\n", st.p_lead_max, Dv.Rlead * 1e3, Dv.Llead * 1e9);

    printf("\nШина ESC и конденсатор %.0f мкФ %.0f В\n", c->cap_uf, c->cap_v_rating);
    ROW("макс. напряжение шины (звон LC/рекуперация)", st.vbus_max, "В", 0.8 * c->cap_v_rating, c->cap_v_rating, 1);
    printf("  мин. напряжение шины (мгновенно): %.2f В\n", st.vbus_min);
    ROW("пульсации тока через конденсатор, RMS за 10 с", st.icap_fmax, "А", 0.8 * c->cap_ripple_a, c->cap_ripple_a, 1);
    printf("  пульсации напряжения на шине от ШИМ: до %.2f В размах\n", st.cap_vrip_max);

    printf("\nESC (канал) %.0f А / %.0f А пачка, MOSFET %.0f В, %.1f мОм\n", c->esc_cont_a, c->esc_burst_a, c->esc_fet_v, c->esc_rds_mohm);
    printf("  мгновенный пик фазного тока: %.0f А (на резких сменах газа, миллисекунды)\n", st.i_mot_max);
    ROW("фазный ток, среднее за 0.1 с", st.i_mot_fmax, "А", c->esc_cont_a, c->esc_burst_a, 1);
    ROW("дольше всего выше продолжительного", st.burst_max, "с", 5, 10, 1);
    ROW("выброс Vds при выключении FET", st.vds_max, "В", 0.8 * c->esc_fet_v, c->esc_fet_v, 1);
    ROW("температура MOSFET", st.t_esc_max, "°C", 0.8 * c->esc_tmax, c->esc_tmax, 1);

    printf("\nМоторы %.0fKv, R=%.0f мОм, L=%.0f мкГн\n", c->kv, c->rm_mohm, c->lm_uh);
    ROW("ток мотора, среднее за 0.1 с", st.i_mot_fmax, "А", 0.85 * c->motor_imax, c->motor_imax, 1);
    ROW("температура обмоток", st.t_mot_max, "°C", 0.8 * c->motor_tmax, c->motor_tmax, 1);
    printf("  макс. обороты: %.0f об/мин, eRPM %.0f\n", st.rpm_max, st.rpm_max * c->poles / 2);

    printf("\nПитание полётника\n");
    ROW("BEC 5 В нагрузка", c->load5_a / c->bec5_a_max * 100, "%", 70, 100, 1);
    ROW("BEC 9 В нагрузка", c->load9_a / c->bec9_a_max * 100, "%", 70, 100, 1);
    printf("  электроника ест с батареи: %.2f А (%.1f Вт)\n", aux_current(c, c->cells * 3.8),
           5 * c->load5_a / c->bec5_eff + 9 * c->load9_a / c->bec9_eff);

    printf("\nШины данных\n");
    double t_spi = c->gyro_bytes * 8 / (c->spi_mhz * 1e6) + 2e-6;
    ROW("SPI гиро: занятость", t_spi * c->gyro_hz * 100, "%", 50, 90, 1);
    double t_ds = 16 / bitrate + 2e-6 + (c->bidir > 0 ? 30e-6 + 21 / (bitrate * 5 / 4) : 0);
    ROW("DShot: кадр от периода PID", t_ds / (1 / Dv.pid_hz) * 100, "%", 70, 100, 1);
    ROW("CRSF UART: занятость", c->rx_bytes * 10 / c->rx_baud * c->rx_hz * 100, "%", 60, 90, 1);
    printf("  задержка стик->мотор: ~%.2f мс (CRSF %.2f + ожидание PID %.2f + DShot %.3f)\n",
           (rx_lat + dt_pid / 2 + dshot_lat) * 1e3, rx_lat * 1e3, dt_pid / 2 * 1e3, dshot_lat * 1e3);

    printf("\nПолётник\n");
    if (st.gn_n > 0) printf("  шум гиро (вибрации дисбаланса + шум датчика): сырой %.2f °/с RMS -> после RPM-фильтра и LPF %.2f °/с\n",
                            sqrt(st.gn_raw / st.gn_n), sqrt(st.gn_filt / st.gn_n));
    if (st.mo_n > 0) printf("  дрожь моторов (ВЧ на выходе PID): %.2f%% RMS — греет моторы просто так\n", 100 * sqrt(st.mo_noise / st.mo_n));
    printf("  насыщение миксера (airmode урезал PID): %.2f с\n", st.sat_time);
    if (st.hov_n > 0) {
        double hi = st.hov_i / st.hov_n;
        printf("  висение: газ на моторах %.1f%%, ток %.1f А -> висеть ~%.1f мин до 80%% ёмкости\n",
               st.hov_thr / st.hov_n * 100, hi, c->cap_mah * 0.8 / 1000 / hi * 60);
    }
    printf("\nАэродинамика рядом с поверхностями\n");
    printf("  эффект земли: тяга до x%.2f   стена: тянет до %.2f Н   потолок: до x%.2f   вихревое кольцо: тяга -%.0f%%\n",
           st.ge_max, st.wall_f_max, st.ceil_max > 0 ? st.ceil_max : 1.0, st.vrs_max * 100);
    printf("\nВсё по времени: %s  (графики: python3 plot.py %s)\n", c->log_path, c->log_path);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s config.ini [--bench] [--out flight.csv]\n", argv[0]);
        return 1;
    }
    defaults(&C);
    /* сценарий по умолчанию, если в ini нет событий */
    load(&C, argv[1]);
    int do_bench = 0;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--bench")) do_bench = 1;
        else if (!strcmp(argv[i], "--out") && i + 1 < argc) snprintf(C.log_path, sizeof C.log_path, "%s", argv[++i]);
    }
    rs ^= (unsigned long long)(C.seed * 2654435761.0) + 1;
    derive(&C, &Dv);
    if (do_bench) { bench(&C, &Dv); return 0; }
    sim();
    return 0;
}
