/* dronesim — ядро симулятора: конфиг, пошаговая симуляция, отчёт о нагрузках, стенд тяги.
 * Используется и консольной программой (cli.c), и GUI (gui/). Чистый C99, только libm. */
#ifndef DRONESIM_SIM_H
#define DRONESIM_SIM_H

#include <stddef.h>
#include <stdio.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NM 4
#define MAXEV 64

/* ───────── конфиг ───────── */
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

/* Описание поля конфига: для ini, редактора в GUI и подсказок */
typedef struct {
    const char *key;     /* ключ в ini */
    const char *group;   /* раздел: «Мотор», «ESC»... */
    const char *label;   /* человеческое имя */
    const char *unit;
    const char *help;    /* что это и на что влияет */
    int n;               /* 1 или 3 числа */
    size_t off;          /* смещение в Cfg */
    double lo, hi;       /* разумный диапазон для ползунка */
} CfgField;

void cfg_defaults(Cfg *c);
/* Загрузить ini поверх текущих значений. Ошибки/предупреждения дописываются в err (может быть NULL).
   Если в файле есть события, они заменяют сценарий. Возвращает 0 при успехе, -1 если файл не открыть. */
int cfg_load(Cfg *c, const char *path, char *err, size_t errlen);
int cfg_load_string(Cfg *c, const char *text, const char *name, char *err, size_t errlen);
int cfg_save(const Cfg *c, const char *path);
const CfgField *cfg_fields(int *count);
double *cfg_field_ptr(Cfg *c, const CfgField *f);
const char *cfg_group_help(const char *group);

/* ───────── отчёт ───────── */
enum { ST_INFO = 0, ST_OK, ST_WARN, ST_OVER };
typedef struct {
    char section[64];
    char name[96];
    char text[160];      /* для строк без порога (ST_INFO) */
    double value, warn, limit;
    char unit[12];
    int status;
} ReportRow;

/* ───────── состояние ───────── */
typedef struct { double k, y; } Pt1;
typedef struct { double b0, b1, b2, a1, a2, x1, x2, y1, y2; } Bq;

typedef struct {
    double i, w, ph, temp, tesc, imb, duty, cmd, T, Qa, tau, p_cu, p_fe, p_esc, i_rip, vds_pk;
    double vrs_n, ge, ce, wl, vrs;
} Motor;

typedef struct {
    double i_mot_max, t_mot_max, t_esc_max, vds_max, vbus_max, vbus_min, i_batt_max, i_batt_min, cell_min,
           t_batt_max, cap_rip_max, cap_vrip_max, rpm_max, mah, p_lead_max, p_esc_max, p_mot_max, ge_max,
           wall_f_max, vrs_max, ceil_max, sat_time, alt_max, speed_max;
    double burst_t[NM], burst_max, i_mot_f[NM], i_mot_fmax, ib_f, ib_fmax, ib_fmin, vc_f, vc_fmin, icap2_f,
           icap_fmax, ib_f5, ib_f5max;
    double gn_raw, gn_filt, gn_n, mo_noise, mo_n;
    double hov_i, hov_thr, hov_n;
    int crash; double crash_t; char crash_why[128];
} Stats;

/* Откуда берутся команды моторам */
enum { FC_INTERNAL = 0, FC_EXTERNAL = 1 };
/* Кто двигает стики */
enum { PILOT_AUTO = 0, PILOT_MANUAL = 1 };

typedef struct {
    Cfg c;
    /* производные константы */
    double ke, D, Rp, A, Rlead, Llead, Cbus, ESR, th_hyst, k_eddy, pid_hz, r0p, r1p, cap_as;
    double mx[NM], my[NM], spin[NM];
    double dt, dt_g, dt_pid, dt_rx, rx_lat, dshot_lat, bitrate, thr_h;
    int gyro_every, rx_every, log_every, nh;
    long k;                     /* номер шага */
    /* тело */
    double pos[3], vel[3], q[4], w[3], acc_b[3];  /* acc_b: удельная сила в осях тела (что видит акселерометр), м/с² */
    Motor m[NM];
    /* батарея и шина */
    double soc, v1, tbatt, i_wire, v_cap, vbus, vbatt, ibatt, p_lead, p_esc_tot, p_mot_tot, p_cu_tot, p_fe_tot, wall_f;
    double turb[3], gbias[3];
    /* полётник */
    Pt1 glpf[3], glpf_t[3], dlpf[3], rcs[4], mo_lp[NM];
    Bq notch[3][NM][3], notch_t[3][NM][3];
    double gf[3], gf_prev[3], iterm[3], sp[3], sp_prev[3], out[NM], pend_duty[NM], pend_t, thr_cmd;
    int latched, gcount;
    /* приёмник */
    double stick[4], pend_stick[4], pend_stick_t;
    double z_int;
    /* управление снаружи */
    int pilot_mode;             /* PILOT_AUTO: сценарий; PILOT_MANUAL: manual_sticks */
    double manual_sticks[4];    /* крен, тангаж, рыскание [-1..1], газ [0..1] */
    int fc_mode;                /* FC_INTERNAL: свой PID; FC_EXTERNAL: ext_motor */
    double ext_motor[NM];       /* 0..1, например от Betaflight SITL */
    int ignore_crash;           /* не останавливаться на краше (для GUI) */
    Stats st;
    FILE *log;
    int finished;
} Sim;

/* Sim большой (фильтры, состояние) — выделяйте в куче. */
Sim *sim_new(const Cfg *c);
void sim_free(Sim *s);
void sim_reset(Sim *s, const Cfg *c);
/* Сделать n шагов физики (каждый dt_us). Возвращает 0, если сценарий закончился или краш. */
int sim_step(Sim *s, long n);
double sim_time(const Sim *s);
void sim_log_header(FILE *f);
/* Строки отчёта о нагрузках; max — размер массива. Возвращает число строк. */
int sim_report(const Sim *s, ReportRow *rows, int max);
void sim_print_report(const Sim *s, FILE *f);
/* Углы для показа, градусы */
void sim_euler(const Sim *s, double *roll, double *pitch, double *yaw);

/* ───────── стенд тяги ───────── */
typedef struct { double pct, rpm, thrust_g, i_mot, i_batt, vbus, p_in, g_per_w, p_cu, p_fe, p_esc, c_load; } BenchRow;
/* Таблица 10..100% газа; hover_pct — газ висения, tw — тяговооружённость. Возвращает число строк. */
int sim_bench(const Cfg *c, BenchRow *rows, int max, double *hover_pct, double *tw);
void sim_print_bench(const Cfg *c, FILE *f);

/* Кривая рейтов Betaflight Actual: стик -> град/с */
double rate_curve(double x, double center, double max, double expo);

#ifdef __cplusplus
}
#endif
#endif
