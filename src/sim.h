/* dronesim core: config, step-by-step simulation, load report, thrust bench.
 * Used by the command line program (cli.c) and later by the GUI. Plain C99, libm only. */
#ifndef DRONESIM_SIM_H
#define DRONESIM_SIM_H

#include <stddef.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NM 4
#define MAXEV 64

/* User-facing text comes in two languages; every {en, uk} pair below is indexed by this. */
enum { LANG_EN = 0, LANG_UK = 1 };
extern int sim_lang;
#define TR(en, uk) (sim_lang == LANG_UK ? (uk) : (en))

/* ───────── config ───────── */
enum { EV_GOTO, EV_STICK };
typedef struct { double t, dur; int type; double a[5]; } Event;

typedef struct {
    /* frame */
    double mass, arm, rotor_z, leg_h, Ixx, Iyy, Izz, cda_xy, cda_z, rotor_drag_k, rot_damp;
    /* battery */
    double cells, cap_mah, c_rating, r0_mohm, r1_mohm, tau1, soc0, batt_mass_g, batt_rth;
    /* wiring */
    double lead_len_m, lead_mohm_per_m, xt60_mohm, lead_nh_per_m;
    /* bus capacitor */
    double cap_uf, cap_esr_mohm, cap_ripple_a, cap_v_rating, cap_share;
    /* ESC */
    double esc_rds_mohm, esc_rds_tc, esc_fet_v, esc_tr_ns, esc_tf_ns, esc_dead_ns, esc_vf, esc_qg_nc,
           esc_vgs, esc_pwm_khz, esc_cont_a, esc_burst_a, esc_loop_nh, esc_heat_cap, esc_rth_still,
           esc_rth_flow, esc_tmax, esc_fet_tj, esc_fet_rth, esc_fet_ias, esc_lat_us, dshot, bidir, esc_slew, esc_slew_down, esc_ilim;
    /* motor */
    double kv, rm_mohm, lm_uh, i0, i0_v, motor_heat_cap, motor_rth_still, motor_rth_spin, motor_tmax, motor_wire_t,
           motor_imax, poles;
    /* prop */
    double prop_d_in, ct0, cp0, j0, prop_j, imb_gmm;
    /* flight controller */
    double gyro_hz, pid_denom, gyro_noise, gyro_bias, gyro_lpf, dterm_lpf, rpm_harm, rpm_q, spi_mhz,
           gyro_bytes, P[3], I[3], D[3], F[3], rates_type, rc_center[3], rc_max[3], rc_expo[3], pidsum_lim,
           iterm_lim, idle, airmode, rc_smooth;
    /* receiver */
    double rx_hz, rx_baud, rx_bytes, rx_air_ms;
    /* electronics power */
    double bec5_a_max, bec5_eff, load5_a, bec9_a_max, bec9_eff, load9_a, bec_vmax;
    /* environment */
    double t_amb, rho, wind[3], turb, wall_x, ceil_z;
    /* simulation */
    double duration, dt_us, log_hz, seed;
    /* autopilot */
    double pk_pos, pk_vel, pk_posz, pk_velz, pk_iz, p_vmax_xy, p_vmax_up, p_vmax_down, p_att, p_yaw, p_tilt;
    Event ev[MAXEV]; int nev;
    char log_path[512];
} Cfg;

/* One config field: drives the ini reader and writer, an editor and its hints */
typedef struct {
    const char *key;      /* key in the ini */
    int group;            /* index for cfg_group_name() */
    const char *label[2]; /* human name, {en, uk} */
    const char *unit;
    const char *help[2];  /* what it is and what it affects, {en, uk} */
    int n;                /* 1 or 3 numbers */
    size_t off;           /* offset in Cfg */
    double lo, hi;        /* sensible range */
} CfgField;

void cfg_defaults(Cfg *c);
/* Load an ini over the current values. Errors and warnings are appended to err (may be NULL).
   Events in the file replace the scenario. Returns 0, or -1 if the file can't be opened. */
int cfg_load(Cfg *c, const char *path, char *err, size_t errlen);
int cfg_load_string(Cfg *c, const char *text, const char *name, char *err, size_t errlen);
int cfg_save(const Cfg *c, const char *path);
const CfgField *cfg_fields(int *count);
double *cfg_field_ptr(Cfg *c, const CfgField *f);
const char *cfg_group_name(int group);   /* NULL past the last group */

/* ───────── report ───────── */
enum { ST_INFO = 0, ST_OK, ST_WARN, ST_OVER, ST_FAULT };
typedef struct {
    char section[128];
    char name[160];
    char text[320];      /* rows without a limit (ST_INFO) and failures (ST_FAULT; value = the part, PART_*) */
    double value, warn, limit;
    char unit[12];
    int status;
} ReportRow;

/* ───────── failures ───────── */
/* Every part that can break. ESC and motor have one entry per channel: PART_ESC + i, PART_MOTOR + i */
enum { PART_BATT = 0, PART_LEADS, PART_CAP, PART_BEC, PART_ESC, PART_MOTOR = PART_ESC + NM, PART_N = PART_MOTOR + NM };
enum { HEALTH_OK = 0, HEALTH_DEGRADED, HEALTH_FAILED };
/* One step down in health. A part can take two of them at most, so the timeline never overflows. */
typedef struct { double t; int part, level; const char *fmt; char why[160]; } Fault;   /* fmt: same pointer = same cause */
const char *sim_part_name(int part);

/* ───────── state ───────── */
typedef struct { double k, y; } Pt1;
typedef struct { double b0, b1, b2, a1, a2, x1, x2, y1, y2; } Bq;

typedef struct {
    double i, w, ph, temp, tesc, imb, duty, cmd, T, Qa, tau, p_cu, p_fe, p_esc, i_rip, vds_pk;
    double vrs_n, ge, ce, wl, vrs;
    double i_bus;               /* average current this channel draws from the bus, A */
    double tj_rise;             /* hottest MOSFET junction above tesc, K */
    double g_short;             /* a shorted half-bridge across the bus, S; 0 = the bridge works */
    double shorted;             /* share of the winding with shorted turns, 0 = healthy */
    double tmag, mag_lost;      /* magnets: °C, and the share of their flux lost for good */
} Motor;

typedef struct {
    double i_mot_max, t_mot_max, t_esc_max, vds_max, vbus_max, vbus_min, i_batt_max, i_batt_min, cell_min,
           t_batt_max, cap_rip_max, cap_vrip_max, rpm_max, mah, p_lead_max, p_esc_max, p_mot_max, ge_max,
           wall_f_max, vrs_max, ceil_max, sat_time, alt_max, speed_max;
    double burst_t[NM], burst_max, i_mot_f[NM], i_mot_fmax, ib_f, ib_fmax, ib_fmin, vc_f, vc_fmin, icap2_f,
           icap_fmax, ib_f5, ib_f5max;
    double gn_raw, gn_filt, gn_n, mo_noise, mo_n;
    double hov_i, hov_thr, hov_n;
    double t_lead_max, t_conn_max;
    int crash; double crash_t; char crash_why[128];
} Stats;

/* Where motor commands come from */
enum { FC_INTERNAL = 0, FC_EXTERNAL = 1 };
/* Who moves the sticks */
enum { PILOT_AUTO = 0, PILOT_MANUAL = 1 };

typedef struct {
    Cfg c;
    /* derived constants */
    double ke, D, Rp, A, Rlead, Llead, Cbus, ESR, th_hyst, k_eddy, pid_hz, r0p, r1p, cap_as, lead_g, lead_c;
    double mx[NM], my[NM], spin[NM];
    double dt, dt_g, dt_pid, dt_rx, rx_lat, dshot_lat, bitrate, thr_h;
    int gyro_every, rx_every, log_every, nh;
    long k;                     /* step number */
    unsigned long long rng;     /* random generator state, seeded from the config */
    /* body */
    double pos[3], vel[3], q[4], w[3], acc_b[3];  /* acc_b: specific force in body axes (what an accelerometer reads), m/s² */
    Motor m[NM];
    /* battery and bus */
    double tcap, p_form;        /* bus capacitor: core, °C; heat from its oxide conducting above the forming voltage, W */
    double v_spike;             /* PWM spikes on top of the averaged bus, V; only once the capacitor is gone, else 0 */
    double tlead, tconn;        /* battery leads and their connector, °C */
    int fc_off;                 /* the flight controller is dead or has reset: no motor commands, ESCs let go */
    double soc, v1, tbatt, i_wire, v_cap, vbus, vbatt, ibatt, p_lead, p_esc_tot, p_mot_tot, p_cu_tot, p_fe_tot, wall_f;
    double turb[3], gbias[3];
    /* flight controller */
    Pt1 glpf[3], glpf_t[3], dlpf[3], rcs[4], mo_lp[NM];
    Bq notch[3][NM][3], notch_t[3][NM][3];
    double gf[3], gf_prev[3], iterm[3], sp[3], sp_prev[3], out[NM], pend_duty[NM], pend_t, thr_cmd;
    int latched, gcount;
    /* receiver */
    double stick[4], pend_stick[4], pend_stick_t;
    double z_int;
    /* outside control */
    int pilot_mode;             /* PILOT_AUTO: scenario; PILOT_MANUAL: manual_sticks */
    double manual_sticks[4];    /* roll, pitch, yaw [-1..1], throttle [0..1] */
    int fc_mode;                /* FC_INTERNAL: own PID; FC_EXTERNAL: ext_motor */
    double ext_motor[NM];       /* 0..1, for example from Betaflight SITL */
    int ignore_crash;           /* keep going after a crash */
    Stats st;
    int health[PART_N];         /* HEALTH_*; when and why is in the timeline */
    Fault fault[2 * PART_N]; int nfault;   /* timeline, oldest first */
    FILE *log;
    int finished;
} Sim;

/* Sim is large (filters, state): it lives on the heap. */
Sim *sim_new(const Cfg *c);
void sim_free(Sim *s);
void sim_reset(Sim *s, const Cfg *c);
/* Run n physics steps (dt_us each). Returns 0 once the scenario is over or the quad has crashed. */
int sim_step(Sim *s, long n);
double sim_time(const Sim *s);
void sim_log_header(FILE *f);
/* Load report rows; max is the array size. Returns the number of rows. */
int sim_report(const Sim *s, ReportRow *rows, int max);
void sim_print_report(const Sim *s, FILE *f);
/* Angles for display, degrees */
void sim_euler(const Sim *s, double *roll, double *pitch, double *yaw);

/* ───────── thrust bench ───────── */
typedef struct { double pct, rpm, thrust_g, i_mot, i_batt, vbus, p_in, g_per_w, p_cu, p_fe, p_esc, c_load; } BenchRow;
/* Table for 10..100% throttle; hover_pct: hover throttle, tw: thrust to weight. Returns the number of rows. */
int sim_bench(const Cfg *c, BenchRow *rows, int max, double *hover_pct, double *tw);
void sim_print_bench(const Cfg *c, FILE *f);

/* ───────── log replay (replay.c) ───────── */
/* Compare the model with a blackbox_decode CSV: prints a summary to f, writes both over time to out.
   acc_1g: raw accelerometer reading at 1 g. Returns 0, or -1 with the reason on stderr. */
int replay_run(const Cfg *c, const char *path, const char *out, double acc_1g, FILE *f);

/* Betaflight Actual rates: stick -> deg/s */
double rate_curve(double x, double center, double max, double expo);

/* ───────── single motor channel, shared by the flight loop and the log replay ───────── */
/* Move duty towards M->cmd within the ESC slew and current limits */
void motor_esc(const Sim *s, Motor *M, double dt);
/* Prop out of any surface effect: thrust (N) and torque (N·m) at axial inflow vax (m/s, + = climbing) */
void motor_prop(const Sim *s, const Motor *M, double vax, double *T, double *Q);
/* Electrics, rotor speed, losses and heating for one step */
void motor_drive(const Sim *s, Motor *M, double vbus, double Qa, double dt);
/* Open-circuit voltage of a LiPo cell */
double cell_ocv(double soc);

#ifdef __cplusplus
}
#endif
#endif
