/* Simulation core: battery -> leads -> bus capacitor -> ESC -> motor -> prop -> 6DOF frame,
 * plus the flight controller, receiver, load report and thrust bench. See README.md for the models. */
#include "sim.h"
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define G0 9.80665

/* ───────────────────────── small helpers ───────────────────────── */
static double urand(unsigned long long *r) { *r ^= *r << 13; *r ^= *r >> 7; *r ^= *r << 17; return (*r >> 11) * (1.0 / 9007199254740992.0); }
static double grand(unsigned long long *r) { double u = urand(r); if (u < 1e-300) u = 1e-300; return sqrt(-2 * log(u)) * cos(2 * PI * urand(r)); }
static double clampd(double x, double lo, double hi) { return x < lo ? lo : x > hi ? hi : x; }
static double sgn(double x) { return x > 0 ? 1 : x < 0 ? -1 : 0; }

static void pt1_init(Pt1 *f, double fc, double dt) { f->y = 0; f->k = fc <= 0 ? 1.0 : dt / (dt + 1.0 / (2 * PI * fc)); }
static double pt1(Pt1 *f, double x) { f->y += f->k * (x - f->y); return f->y; }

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

#define SOC_FLAT    0.10    /* share of the capacity between 0% and a cell at 0 V. Forced past that a cell reverses, and copper shorts
                               it from -12% on (Guo 2016, Sci Rep 6:30248); the straight line down is an estimate */

double cell_ocv(double soc) {
    static const double s[] = {0, .05, .10, .20, .30, .40, .50, .60, .70, .80, .90, 1.0};
    static const double v[] = {3.30, 3.55, 3.64, 3.70, 3.74, 3.78, 3.82, 3.87, 3.93, 4.00, 4.08, 4.20};
    if (soc < 0) return fmax(0, v[0] * (1 + soc / SOC_FLAT));
    soc = clampd(soc, 0, 1);
    for (int i = 1; i < 12; i++) if (soc <= s[i]) return v[i - 1] + (v[i] - v[i - 1]) * (soc - s[i - 1]) / (s[i] - s[i - 1]);
    return 4.2;
}

double rate_curve(double x, double c, double m, double e) {
    double ax = fabs(x);
    return x * c + (m - c) * ax * (pow(x, 5) * e + x * (1 - e));
}
/* stick -> deg/s for one axis, by the configured rates type */
static double stick_rate(const Cfg *c, int a, double x) {
    if (c->rates_type != 0) return rate_curve(x, c->rc_center[a], c->rc_max[a], c->rc_expo[a]);
    double ax = fabs(x), e = c->rc_expo[a], rc = c->rc_center[a];
    x = x * ax * ax * ax * e + x * (1 - e);
    if (rc > 2) rc += 14.54 * (rc - 2);
    return 200 * rc * x / clampd(1 - ax * c->rc_max[a], 0.01, 1);
}
static double rate_inv(const Cfg *c, int a, double r) {
    double lo = -1, hi = 1;
    if (r >= stick_rate(c, a, 1)) return 1;
    if (r <= stick_rate(c, a, -1)) return -1;
    for (int i = 0; i < 40; i++) { double mid = (lo + hi) / 2; if (stick_rate(c, a, mid) < r) lo = mid; else hi = mid; }
    return (lo + hi) / 2;
}

/* Lead and connector numbers */
#define CU_RHO      1.72e-8 /* ohm*m, copper: gives the cross-section from the resistance per metre */
#define LEAD_G      0.24    /* W/K per metre of AWG12: 66 A take it from 40 to 200 °C in free air. With the 0.3 power of the area it
                               also gives 27, 37, 51 and 89 A for AWG18, 16, 14 and 10 (TPC Chem-Gard 200 single conductors) */
#define LEAD_C      7e6     /* J/K per m^3 of copper: 3.45e6 of its own, about doubled by silicone insulation, estimate */
#define LEAD_T_INS  200.0   /* °C, silicone insulation (UL 3135) */
#define CONN_G      0.0173  /* W/K, XT60: 35 A through 1.2 mohm heat it by 85 K (Amass XT60H) */
#define CONN_C      6.0     /* J/K, about 4 g of contacts and 4 g of nylon, estimate */
#define CONN_TMAX   120.0   /* °C (Amass XT60H) */
#define T_SOLDER    217.0   /* °C, lead-free solder melts; leaded lets go at 183 */

/* ───────────────────────── derived constants ───────────────────────── */
static void derive(Sim *s) {
    const Cfg *c = &s->c;
    s->ke = 60.0 / (2 * PI * c->kv);
    s->D = c->prop_d_in * 0.0254; s->Rp = s->D / 2; s->A = PI * s->Rp * s->Rp;
    s->Rlead = 2 * c->lead_len_m * c->lead_mohm_per_m * 1e-3 + c->xt60_mohm * 1e-3;
    s->Llead = c->lead_len_m * c->lead_nh_per_m * 1e-9;
    double area = CU_RHO / (c->lead_mohm_per_m * 1e-3);
    s->lead_g = LEAD_G * pow(area / 3.31e-6, 0.3); s->lead_c = area * LEAD_C;
    s->Cbus = c->cap_uf * 1e-6; s->ESR = c->cap_esr_mohm * 1e-3;
    /* no-load loss P0 = i0*U0 at w0, split evenly: hysteresis (constant torque) and eddy currents (torque ~ w) */
    double w0 = c->kv * c->i0_v * 2 * PI / 60, P0 = c->i0 * c->i0_v;
    s->th_hyst = 0.5 * P0 / w0; s->k_eddy = 0.5 * P0 / (w0 * w0);
    s->pid_hz = c->gyro_hz / c->pid_denom;
    s->r0p = c->cells * c->r0_mohm * 1e-3; s->r1p = c->cells * c->r1_mohm * 1e-3;
    s->cap_as = c->cap_mah * 3.6;
    double a = c->arm / sqrt(2.0);
    /* Betaflight Quad X, props in: 1 rear right CW, 2 front right CCW, 3 rear left CCW, 4 front left CW */
    double X[NM] = {-a, a, -a, a}, Y[NM] = {-a, -a, a, a}, S[NM] = {-1, 1, 1, -1};
    for (int i = 0; i < NM; i++) { s->mx[i] = X[i]; s->my[i] = Y[i]; s->spin[i] = S[i]; }

    s->dt = c->dt_us * 1e-6;
    s->gyro_every = (int)fmax(1, round(1.0 / (c->gyro_hz * s->dt)));
    s->rx_every = (int)fmax(1, round(1.0 / (c->rx_hz * s->dt)));
    s->log_every = (int)fmax(1, round(1.0 / (c->log_hz * s->dt)));
    s->dt_g = s->gyro_every * s->dt; s->dt_pid = s->dt_g * c->pid_denom; s->dt_rx = s->rx_every * s->dt;
    s->bitrate = c->dshot * 1000.0;
    s->dshot_lat = 16 / s->bitrate + c->esc_lat_us * 1e-6;
    s->rx_lat = c->rx_bytes * 10 / c->rx_baud + c->rx_air_ms * 1e-3;
    s->nh = (int)clampd(c->rpm_harm, 0, 3);
}

/* ───────────────────────── failures ───────────────────────── */
/* MOSFET numbers that aren't on the first page of a datasheet */
#define FET_VBR     1.3     /* real breakdown at avalanche current / rated Vds (NXP AN10273 eq. 1, Vishay AN-1005) */
#define FET_TJ_FAIL 380.0   /* °C, junction temperature that destroys the FET (NXP AN10273, 2.2) */
#define FET_TAU     5e-3    /* s, junction to case; one pole through the Zth curve of a 5x6 mm FET (BSC010N04LS6), estimate */
#define FET_R_SHORT 5e-3    /* ohm, burnt FET + the other FET of the half-bridge + copper, estimate */
#define T_COPPER    1085.0  /* °C, copper melts: a shorted channel gets no hotter. What burns open after that isn't modelled */

const char *sim_part_name(int p) {
    static const char *const name[][2] = {
        {"battery", "батарея"}, {"leads", "дроти"}, {"capacitor", "конденсатор"}, {"BEC", "BEC"},
        {"ESC 1", "ESC 1"}, {"ESC 2", "ESC 2"}, {"ESC 3", "ESC 3"}, {"ESC 4", "ESC 4"},
        {"motor 1", "мотор 1"}, {"motor 2", "мотор 2"}, {"motor 3", "мотор 3"}, {"motor 4", "мотор 4"}};
    return p >= 0 && p < PART_N ? name[p][sim_lang == LANG_UK] : "?";
}

/* Put a part in a worse state and note when and why. Does nothing if it is already that bad. */
static void fault(Sim *s, int part, int level, const char *fmt, ...) {
    if (level <= s->health[part]) return;
    s->health[part] = level;
    Fault *f = &s->fault[s->nfault++];
    f->t = sim_time(s); f->part = part; f->level = level; f->fmt = fmt;
    va_list ap; va_start(ap, fmt); vsnprintf(f->why, sizeof f->why, fmt, ap); va_end(ap);
}

/* Capacitor numbers that aren't on the first page of a datasheet */
#define CAP_SURGE   1.15    /* surge rating / rated voltage, 30 s at a time (Chemi-Con, JIS C 5101) */
#define CAP_FORM    1.35    /* forming voltage of the anode oxide / rated voltage (Cornell Dubilier AEappGUIDE: at least 1.35) */
#define CAP_DT_RIP  5.0     /* K, core over the air at the rated ripple current; core limit = 105 °C + this (Chemi-Con E1001L, 5-3) */
#define CAP_T_FAIL  150.0   /* °C, core: steam alone is at 4.8 bar, the vent opens and the capacitor dries out, estimate */
#define CAP_HEAT    150.0   /* J/K per coulomb of C*V: 5 J/K for 1000 uF 35 V, from the volume of a 12.5x20 mm can, estimate */
/* what stays on the bus without it: the ceramics on the ESC board, already derated for DC bias */
#define CER_C       20e-6   /* F, estimate */
#define CER_ESR     3e-3    /* ohm, estimate */

/* Bus capacitor: ripple heats it, and above the forming voltage it conducts like a zener and cooks itself. Fails open. */
static void check_cap(Sim *s) {
    const Cfg *c = &s->c;
    double s2 = 0;
    if (s->health[PART_CAP] == HEALTH_FAILED) {
        /* the leads ring with the ceramics every time a FET cuts its current off the bus: first peak of a damped LC.
           Averaged PWM doesn't show it, so it is added to Vds. Independent PWM phases, squares add up */
        double z = sqrt(s->Llead / s->Cbus), damp = (s->r0p + s->Rlead + s->ESR) / (2 * z);
        for (int i = 0; i < NM; i++) { double x = s->m[i].i * sin(PI * s->m[i].duty); if (!(s->m[i].g_short > 0)) s2 += x * x; }
        s->v_spike = sqrt(s2) * z * exp(-damp * PI / 2);
        return;
    }
    for (int i = 0; i < NM; i++) { double dd = s->m[i].duty; s2 += s->m[i].i * s->m[i].i * dd * (1 - dd); }
    double irip = sqrt(s2) * c->cap_share, p_rip = irip * irip * s->ESR;
    double rth = CAP_DT_RIP / (c->cap_ripple_a * c->cap_ripple_a * s->ESR);
    s->tcap += (p_rip + s->p_form - (s->tcap - c->t_amb) / rth) / (CAP_HEAT * s->Cbus * c->cap_v_rating) * s->dt;
    if (s->vbus > CAP_SURGE * c->cap_v_rating)
        fault(s, PART_CAP, HEALTH_DEGRADED, TR("%.1f V bus, over the surge rating of a %.0f V capacitor (%.1f V)",
                                               "шина %.1f В, вище імпульсної межі конденсатора на %.0f В (%.1f В)"), s->vbus, c->cap_v_rating, CAP_SURGE * c->cap_v_rating);
    if (s->tcap > 105 + CAP_DT_RIP)
        fault(s, PART_CAP, HEALTH_DEGRADED, TR("core over %.0f °C at %.1f A of ripple: the electrolyte dries out",
                                               "осердя вище %.0f °C при %.1f А пульсацій: електроліт висихає"), 105 + CAP_DT_RIP, irip);
    if (s->tcap < CAP_T_FAIL) return;
    if (s->p_form > p_rip)
        fault(s, PART_CAP, HEALTH_FAILED, TR("vented, open circuit: %.1f V bus on a %.0f V capacitor, its oxide conducts above ~%.0f V",
                                             "розірвало, обрив: шина %.1f В на конденсаторі %.0f В, оксид проводить вище ~%.0f В"), s->vbus, c->cap_v_rating, CAP_FORM * c->cap_v_rating);
    else
        fault(s, PART_CAP, HEALTH_FAILED, TR("vented, open circuit: overheated by %.1f A of ripple, rated for %.1f A",
                                             "розірвало, обрив: перегрів від %.1f А пульсацій, розрахований на %.1f А"), irip, c->cap_ripple_a);
    s->Cbus = CER_C; s->ESR = CER_ESR; s->p_form = 0;
}

/* MOSFETs: heat in the hottest junction of each channel. Too much voltage kills through that heat too (avalanche). */
static void check_fets(Sim *s) {
    const Cfg *c = &s->c;
    double vbr = FET_VBR * c->esc_fet_v;
    for (int i = 0; i < NM; i++) {
        Motor *M = &s->m[i];
        if (M->g_short > 0) continue;
        /* two of the six FETs conduct at a time; once commutation is faster than the junction, all six share the heat */
        double share = M->w * c->poles / 2 * FET_TAU > 1 ? 1.0 / 6 : 1.0 / 2;
        double p_loss = share * M->p_esc, p_av = 0;
        if (M->vds_pk > vbr) {
            /* the loop inductance empties into the FET at every turn-off, E = L*I^2/2 * Vbr/(Vbr - Vbus), in one FET of the pair */
            double ipk = fabs(M->i) + M->i_rip / 2, e = 0.5 * c->esc_loop_nh * 1e-9 * ipk * ipk * vbr / fmax(vbr - s->vbus - s->v_spike, 1);
            p_av = 2 * share * e * c->esc_pwm_khz * 1e3;
            fault(s, PART_ESC + i, HEALTH_DEGRADED, TR("Vds spikes to %.0f V, over the breakdown of %.0f V MOSFETs (~%.0f V): avalanche at turn-off",
                                                       "викиди Vds до %.0f В, вище пробою MOSFET на %.0f В (~%.0f В): лавина при закритті"), M->vds_pk, c->esc_fet_v, vbr);
        }
        if (s->vbus > c->esc_fet_v) {
            /* the bus alone breaks down every FET that is off: 0 A at the rated voltage, Ias at Vbr (straight line, estimate).
               How far this current pulls the bus down is ignored. */
            p_av += s->vbus * c->esc_fet_ias * (s->vbus - c->esc_fet_v) / (vbr - c->esc_fet_v);
            fault(s, PART_ESC + i, HEALTH_DEGRADED, TR("%.1f V bus on %.0f V MOSFETs: they conduct while off (avalanche)",
                                                       "шина %.1f В на MOSFET %.0f В: проводять закритими (лавина)"), s->vbus, c->esc_fet_v);
        }
        M->tj_rise += ((p_loss + p_av) * c->esc_fet_rth - M->tj_rise) / FET_TAU * s->dt;
        double tj = M->tesc + M->tj_rise;
        if (tj > c->esc_fet_tj)
            fault(s, PART_ESC + i, HEALTH_DEGRADED, TR("MOSFET junction over its %.0f °C limit at %.0f A", "кристал MOSFET вище межі %.0f °C при %.0f А"), c->esc_fet_tj, fabs(M->i));
        if (tj < FET_TJ_FAIL) continue;
        if (p_av > p_loss)
            fault(s, PART_ESC + i, HEALTH_FAILED, TR("%.0f V MOSFET shorted: avalanche, %.1f V bus, spikes to %.0f V, junction at %.0f °C",
                                                     "MOSFET на %.0f В закоротило: лавина, шина %.1f В, викиди до %.0f В, кристал %.0f °C"), c->esc_fet_v, s->vbus, M->vds_pk, tj);
        else
            fault(s, PART_ESC + i, HEALTH_FAILED, TR("MOSFET shorted: overheated at %.0f A, %.1f V bus, board %.0f °C, junction %.0f °C",
                                                     "MOSFET закоротило: перегрів при %.0f А, шина %.1f В, плата %.0f °C, кристал %.0f °C"), fabs(M->i), s->vbus, M->tesc, tj);
        M->g_short = 1 / FET_R_SHORT;
    }
}

/* Motor numbers */
#define WIRE_COIL   0.125   /* first short: one coil of the 8 in series between two phases (12 teeth, star), estimate */
#define WIRE_SPREAD 50.0    /* K from the guaranteed cut-through temperature to the typical one (Synflex class 220: 350 and 400 °C) */
#define WIRE_MAX    0.75    /* share of shorted turns, stops here: the step can't follow what is left of L */
#define MAG_LOSS    0.015   /* flux lost for good per K over Tmax: N50H loses 0.605 %/K of its 20 °C coercivity (Arnold), which leaves
                               40% of it at Tmax = 120 °C; magnets sized to just hold at Tmax, estimate */
#define MAG_SHARE   0.5     /* how much of the winding's heating over the air the magnets see through the air gap, estimate */
#define MAG_TAU     30.0    /* s, bell and magnets warming up, estimate */

/* Motors: too hot, the magnets lose flux for good; hotter still, the enamel softens and turns short. One temperature stands
   for the whole winding, so a real hot spot fails earlier than this. */
static void check_motors(Sim *s) {
    const Cfg *c = &s->c;
    for (int i = 0; i < NM; i++) {
        Motor *M = &s->m[i];
        M->tmag += (c->t_amb + MAG_SHARE * (M->temp - c->t_amb) - M->tmag) / MAG_TAU * s->dt;
        if (M->tmag > c->motor_tmax) M->mag_lost = fmax(M->mag_lost, fmin(MAG_LOSS * (M->tmag - c->motor_tmax), 0.9));
        if (M->mag_lost > 0.05)
            fault(s, PART_MOTOR + i, HEALTH_DEGRADED, TR("magnets at %.0f °C, limit %.0f: 5%% of the flux gone for good, Kv %.0f -> %.0f",
                                                         "магніти %.0f °C, межа %.0f: 5%% потоку втрачено назавжди, Kv %.0f -> %.0f"), M->tmag, c->motor_tmax, c->kv, c->kv / (1 - M->mag_lost));
        if (M->temp < c->motor_wire_t) continue;
        fault(s, PART_MOTOR + i, HEALTH_FAILED, TR("shorted turns: winding at %.0f °C melts its enamel, %.0f A", "замкнуло витки: обмотка %.0f °C плавить емаль, %.0f А"), M->temp, fabs(M->i));
        M->shorted = fmax(M->shorted, fmin(WIRE_COIL + (M->temp - c->motor_wire_t) / WIRE_SPREAD, WIRE_MAX));
        M->temp = fmin(M->temp, T_COPPER);
    }
}

/* Battery numbers */
#define CELL_VMIN   2.5     /* V: a LiCoO2 cell discharged below it starts to dissolve the copper of its anode (Hossain) */
#define BATT_SWELL  80.0    /* °C, the protective layer (SEI) on the anode breaks down and makes gas (Adv. Energy Sustain. Res. 2021, 2000059) */
#define BATT_FIRE   150.0   /* °C: the PE separator has melted (140), runaway starts at 104-144 depending on the charge (Energies 2018, 11, 2191). Late side, estimate */

/* Battery: one cell stands for all. Copper dissolves once the anode runs out of lithium, so the voltage that counts is the one
   behind R0: a full pack that sags isn't hurt. What it costs shows on the next charge, not in this flight. */
static void check_batt(Sim *s) {
    if (s->health[PART_BATT] == HEALTH_FAILED) return;
    if (cell_ocv(s->soc) - s->v1 / s->c.cells < CELL_VMIN)
        fault(s, PART_BATT, HEALTH_DEGRADED, TR("drained below %.1f V per cell (%.1f V under load), %.0f mAh used: lasting damage",
                                                "розряд нижче %.1f В/банку (%.1f В під навантаженням), взято %.0f мА·год: псується назавжди"), CELL_VMIN, s->st.vc_f, s->st.mah);
    if (s->tbatt > BATT_SWELL)
        fault(s, PART_BATT, HEALTH_DEGRADED, TR("over %.0f °C at %.0f A: the cells make gas and swell", "понад %.0f °C при %.0f А: банки газують і здуваються"), BATT_SWELL, s->ibatt);
    if (s->tbatt > BATT_FIRE)
        fault(s, PART_BATT, HEALTH_FAILED, TR("fire: %.0f °C at %.0f A, the separator melts and the cells run away, no power",
                                              "пожежа: %.0f °C при %.0f А, сепаратор плавиться, тепловий розгін, живлення нема"), s->tbatt, s->ibatt);
}

/* Leads and connector: each is one lump, no heat flows into the pads or between them. Silicone doesn't melt, the solder does. */
static void check_leads(Sim *s) {
    const Cfg *c = &s->c;
    double i2 = s->ibatt * s->ibatt;
    s->tlead += (i2 * c->lead_mohm_per_m * 1e-3 * (1 + 0.00393 * (s->tlead - 20)) - s->lead_g * (s->tlead - c->t_amb)) / s->lead_c * s->dt;
    s->tconn += (i2 * c->xt60_mohm * 1e-3 - CONN_G * (s->tconn - c->t_amb)) / CONN_C * s->dt;
    if (s->health[PART_LEADS] == HEALTH_FAILED) return;
    if (s->tlead > LEAD_T_INS)
        fault(s, PART_LEADS, HEALTH_DEGRADED, TR("wire over %.0f °C at %.0f A: more than its silicone insulation takes",
                                                 "дріт понад %.0f °C при %.0f А: більше, ніж тримає силіконова ізоляція"), LEAD_T_INS, s->ibatt);
    if (s->tconn > CONN_TMAX)
        fault(s, PART_LEADS, HEALTH_DEGRADED, TR("XT60 over %.0f °C at %.0f A: its nylon softens", "XT60 понад %.0f °C при %.0f А: нейлон м'якне"), CONN_TMAX, s->ibatt);
    if (fmax(s->tlead, s->tconn) > T_SOLDER)
        fault(s, PART_LEADS, HEALTH_FAILED, TR("open circuit: %s at %.0f °C, %.0f A, its solder joints melt",
                                               "обрив: %s %.0f °C, %.0f А, пайка плавиться"), s->tlead > s->tconn ? TR("wire", "дріт") : "XT60", fmax(s->tlead, s->tconn), s->ibatt);
}

/* BEC numbers */
#define BEC_VBR     1.3     /* real breakdown / absolute maximum input, taken from MOSFETs (FET_VBR), estimate */
#define FC_VMIN     2.5     /* V on the bus: an STM32F405 needs 1.8 V plus the regulator's drop. Lower than any real board gives up, estimate */

/* BEC, and with it the flight controller, receiver and video transmitter: one part, they all die with their regulator */
static void check_bec(Sim *s) {
    const Cfg *c = &s->c;
    double v = s->vbus + s->v_spike;
    if (v > BEC_VBR * c->bec_vmax) {
        fault(s, PART_BEC, HEALTH_FAILED, TR("burnt by %.1f V, made for %.0f V: flight controller dead, no motor commands",
                                             "згорів від %.1f В, розрахований на %.0f В: польотник мертвий, моторами ніхто не керує"), v, c->bec_vmax);
        s->fc_off = 1;
    }
    if (v > c->bec_vmax)
        fault(s, PART_BEC, HEALTH_DEGRADED, TR("%.1f V at its input, over the %.0f V maximum", "%.1f В на вході, вище граничних %.0f В"), v, c->bec_vmax);
    if (s->vbus < FC_VMIN && !s->fc_off) {
        fault(s, PART_BEC, HEALTH_DEGRADED, TR("starved, %.1f V bus: the flight controller resets and disarms", "голодує, шина %.1f В: польотник перезавантажується, мотори вимкнено"), s->vbus);
        s->fc_off = 1;
    }
}

/* ───────────────────────── one motor channel ───────────────────────── */
/* The ESC doesn't jump in duty: slew limit (like ramp-up in ESC firmware) and, if set, a current limit */
void motor_esc(const Sim *s, Motor *M, double dt) {
    const Cfg *c = &s->c;
    double up = c->esc_slew > 0 ? c->esc_slew * 1000 * dt : 1;
    double down = c->esc_slew_down > 0 ? c->esc_slew_down * 1000 * dt : 1;
    double target = M->cmd;
    if (c->esc_ilim > 0 && fabs(M->i) > c->esc_ilim) target = fmin(target, M->duty - up);
    if (target > M->duty + up) M->duty += up;
    else if (target < M->duty - down) M->duty -= down;
    else M->duty = fmax(0, target);
}

void motor_prop(const Sim *s, const Motor *M, double vax, double *T, double *Q) {
    const Cfg *c = &s->c;
    double n = M->w / (2 * PI), J = n > 2 ? vax / (n * s->D) : 0;
    double ct = clampd(c->ct0 * (1 - J / c->j0), 0, 1.3 * c->ct0);
    double cp = clampd(c->cp0 * (1 - 0.5 * J / c->j0), 0.3 * c->cp0, 1.5 * c->cp0);
    *T = ct * c->rho * n * n * pow(s->D, 4);
    *Q = cp / (2 * PI) * c->rho * n * n * pow(s->D, 5);
}

void motor_drive(const Sim *s, Motor *M, double vbus, double Qa, double dt) {
    const Cfg *c = &s->c;
    double fpwm = c->esc_pwm_khz * 1e3;
    double rds = c->esc_rds_mohm * 1e-3 * (1 + c->esc_rds_tc * (M->tesc - 25));
    double rm = c->rm_mohm * 1e-3 * (1 + 0.00393 * (M->temp - 25));
    double ke = s->ke, lm = c->lm_uh * 1e-6, brake = 0;
    if (M->mag_lost > 0) ke *= 1 - M->mag_lost;
    if (M->shorted > 0) {
        /* shorted turns are a brake: the magnets drive a current around them, held back only by their own R and L.
           The ESC sees what is left of the winding: less R, L (turns squared) and EMF */
        double x = M->shorted, z = hypot(rm, x * M->w * c->poles / 2 * lm);
        brake = x * rm * ke * ke * M->w / (z * z);
        rm *= 1 - x; lm *= (1 - x) * (1 - x); ke *= 1 - x;
    }
    double deff = clampd(M->duty - sgn(M->i) * c->esc_dead_ns * 1e-9 * fpwm, 0, 1);
    /* in dead time the current runs through a body diode, so the bus gives nothing and the motor sees -Vf */
    double vdio = 2 * c->esc_dead_ns * 1e-9 * fpwm * c->esc_vf;
    double vt = deff * vbus - sgn(M->i) * vdio;
    int dead = M->g_short > 0 || s->fc_off;
    /* a dead bridge, or one without commands, only rectifies: the body diodes let the motor current flow into the bus, never out of it */
    if (dead) { deff = 0; vt = (vbus + 2 * c->esc_vf) * (M->i > 0 ? -1 : 1); }
    double di = (vt - (rm + 2 * rds) * M->i - ke * M->w) / lm;
    M->Qa = Qa;
    double tau_m = ke * M->i;
    double fric = M->w > 0 ? s->th_hyst + s->k_eddy * M->w + brake : 0;   /* brake heat is counted with the iron */
    if (M->w <= 0 && fabs(tau_m) < s->th_hyst) fric = tau_m;
    M->tau = tau_m - fric;
    double dw = (tau_m - fric - M->Qa) / c->prop_j;
    double i0 = M->i;
    M->i += di * dt;
    if (dead && ((i0 > 0 && M->i < 0) || (i0 <= 0 && M->i > 0))) M->i = 0;
    M->w += dw * dt;
    if (M->w < 0) { M->w = 0; if (M->i < 0) M->i = 0; }

    /* losses and heating */
    double irip = vbus * deff * (1 - deff) / (lm * fpwm);   /* peak to peak PWM ripple current */
    double irms2 = M->i * M->i + irip * irip / 12;
    M->i_rip = irip;
    M->p_cu = irms2 * rm;
    M->p_fe = fric * M->w;
    double p_sw = 0.5 * vbus * fabs(M->i) * (c->esc_tr_ns + c->esc_tf_ns) * 1e-9 * fpwm
                + 6 * c->esc_qg_nc * 1e-9 * c->esc_vgs * fpwm;
    M->p_esc = 2 * irms2 * rds + vdio * fabs(M->i) + p_sw;
    /* switching, gate and ripple losses aren't in the averaged motor circuit, so the bus pays for them here */
    M->i_bus = deff * M->i + (p_sw + irip * irip / 12 * (rm + 2 * rds)) / fmax(vbus, 1);
    M->vds_pk = vbus + c->esc_loop_nh * 1e-9 * fabs(M->i + irip / 2) / (c->esc_tf_ns * 1e-9);
    if (dead) { M->p_esc = vbus * vbus * M->g_short + 2 * c->esc_vf * fabs(M->i); M->i_bus = -fabs(M->i); M->vds_pk = vbus; }
    double flow = clampd(M->w / 3000, 0, 1);
    double rthm = c->motor_rth_still + (c->motor_rth_spin - c->motor_rth_still) * flow;
    M->temp += ((M->p_cu + M->p_fe) - (M->temp - c->t_amb) / rthm) / c->motor_heat_cap * dt;
}

/* ───────────────────────── statics: steady motor speed ───────────────────────── */
typedef struct { double w, i, T, p_cu, p_fe, p_esc, i_bus; } Steady;

static Steady steady(const Sim *d, double duty, double vbus, double tmot, double tesc) {
    const Cfg *c = &d->c;
    Steady s = {0};
    double rds = c->esc_rds_mohm * 1e-3 * (1 + c->esc_rds_tc * (tesc - 25));
    double rm = c->rm_mohm * 1e-3 * (1 + 0.00393 * (tmot - 25));
    double f = c->esc_pwm_khz * 1e3;
    double deff = clampd(duty - c->esc_dead_ns * 1e-9 * f, 0, 1), vdio = 2 * c->esc_dead_ns * 1e-9 * f * c->esc_vf;
    double R = rm + 2 * rds, vt = fmax(deff * vbus - vdio, 0), lo = 0, hi = vt / d->ke;
    for (int k = 0; k < 80; k++) {
        double w = (lo + hi) / 2, i = (vt - d->ke * w) / R, n = w / (2 * PI);
        double Q = c->cp0 / (2 * PI) * c->rho * n * n * pow(d->D, 5);
        if (d->ke * i - (d->th_hyst + d->k_eddy * w) - Q > 0) lo = w; else hi = w;
    }
    s.w = lo; s.i = (vt - d->ke * s.w) / R;
    double n = s.w / (2 * PI);
    s.T = c->ct0 * c->rho * n * n * pow(d->D, 4);
    s.p_fe = (d->th_hyst + d->k_eddy * s.w) * s.w;
    double irip = vbus * deff * (1 - deff) / (c->lm_uh * 1e-6 * f), irms2 = s.i * s.i + irip * irip / 12;
    double p_sw = 0.5 * vbus * fabs(s.i) * (c->esc_tr_ns + c->esc_tf_ns) * 1e-9 * f + 6 * c->esc_qg_nc * 1e-9 * c->esc_vgs * f;
    s.p_cu = irms2 * rm;
    s.p_esc = 2 * irms2 * rds + vdio * s.i + p_sw;
    s.i_bus = deff * s.i + (p_sw + irip * irip / 12 * (rm + 2 * rds)) / fmax(vbus, 1);
    return s;
}

static double aux_current(const Cfg *c, double v) {
    return (5.0 * c->load5_a / c->bec5_eff + 9.0 * c->load9_a / c->bec9_eff) / v;
}

/* All four motors on the same duty with the battery sagging under them */
static Steady settle(const Sim *d, double duty, double tm, double te, int iters, double *vbus, double *ibatt) {
    const Cfg *c = &d->c;
    double v = c->cells * cell_ocv(c->soc0), ib = 0;
    Steady s = {0};
    for (int it = 0; it < iters; it++) {
        s = steady(d, duty, v, tm, te);
        ib = NM * s.i_bus + aux_current(c, v);
        v = c->cells * cell_ocv(c->soc0) - ib * (d->r0p + d->Rlead);
    }
    *vbus = v; *ibatt = ib;
    return s;
}

/* duty that gives thrust T per motor */
static double duty_for_thrust(const Sim *d, double T, double tm, double te) {
    double lo = 0, hi = 1, v, ib;
    for (int k = 0; k < 50; k++) {
        double duty = (lo + hi) / 2;
        if (settle(d, duty, tm, te, 15, &v, &ib).T < T) lo = duty; else hi = duty;
    }
    return (lo + hi) / 2;
}

int sim_bench(const Cfg *c, BenchRow *rows, int max, double *hover_pct, double *tw) {
    Sim *d = sim_new(c);
    if (!d) return 0;
    int nr = 0;
    for (int pct = 10; pct <= 100 && nr < max; pct += 10) {
        double out = c->idle + (1 - c->idle) * pct / 100.0, v, ib;
        Steady s = settle(d, out, 25, 25, 30, &v, &ib);
        double pin = v * s.i_bus, g = s.T / G0 * 1000;
        rows[nr++] = (BenchRow){pct, s.w * 60 / (2 * PI), g, s.i, ib, v, pin, g / fmax(pin, 1e-9),
                                s.p_cu, s.p_fe, s.p_esc, ib / (c->cap_mah / 1000)};
    }
    double dh = duty_for_thrust(d, c->mass * G0 / NM, 25, 25);
    if (hover_pct) *hover_pct = (dh - c->idle) / (1 - c->idle) * 100;
    if (tw) *tw = NM * steady(d, 1.0, c->cells * cell_ocv(c->soc0) * 0.9, 25, 25).T / (c->mass * G0);
    sim_free(d);
    return nr;
}

void sim_print_bench(const Cfg *c, FILE *f) {
    BenchRow r[10]; double hov, tw;
    int n = sim_bench(c, r, 10, &hov, &tw);
    fprintf(f, TR("Thrust bench: %d motors, %.0fS %.0f mAh battery at %.0f%%, %.0fKv motor, %.1f\" prop\n"
                  "(all 4 motors on the same throttle, battery and lead sag included, parts at 25 °C)\n\n",
                  "Стенд тяги: моторів %d, батарея %.0fS %.0f мА·год, заряд %.0f%%, мотор %.0fKv, проп %.1f\"\n"
                  "(усі 4 мотори на одному газі, просадка батареї і дротів врахована, деталі при 25 °C)\n\n"),
            NM, c->cells, c->cap_mah, c->soc0 * 100, c->kv, c->prop_d_in);
    fputs(TR(" thr%      rpm  thrust,g  I_mot,A  I_bat,A   V_bus     P_in,W   g/W  copper,W    iron,W   ESC,W  C-load\n",
             " газ%    об/хв    тяга,г  I_мот,А  I_бат,А  V_шини    P_вхід,Вт  г/Вт   мідь,Вт залізо,Вт  ESC,Вт  C-нав\n"), f);
    for (int i = 0; i < n; i++)
        fprintf(f, " %3.0f  %7.0f   %7.0f  %7.1f  %7.1f  %6.2f   %8.0f  %5.2f   %7.1f  %8.1f  %6.1f  %5.1fC\n",
                r[i].pct, r[i].rpm, r[i].thrust_g, r[i].i_mot, r[i].i_batt, r[i].vbus, r[i].p_in, r[i].g_per_w,
                r[i].p_cu, r[i].p_fe, r[i].p_esc, r[i].c_load);
    fprintf(f, TR("\nWeight %.0f g. Hover: %.1f%% throttle (%.1f%% at the motor). Thrust to weight ~%.1f:1\n",
                  "\nВага %.0f г. Висіння: газ %.1f%% (вихід на мотор %.1f%%). Тягоозброєність ~%.1f:1\n"),
            c->mass * 1000, hov, (c->idle + (1 - c->idle) * hov / 100) * 100, tw);
}

/* ───────────────────────── life of a simulation ───────────────────────── */
void sim_reset(Sim *s, const Cfg *cfg) {
    Cfg keep = *cfg;           /* cfg may point into s */
    FILE *lg = s->log;
    memset(s, 0, sizeof *s);
    s->c = keep; s->log = lg;
    const Cfg *c = &s->c;
    derive(s);
    s->rng = 88172645463325252ULL ^ ((unsigned long long)(c->seed * 2654435761.0) + 1);
    s->pos[2] = c->leg_h; s->q[0] = 1;
    for (int i = 0; i < NM; i++) {
        Motor *M = &s->m[i];
        M->temp = M->tesc = M->tmag = c->t_amb; M->ph = urand(&s->rng) * 2 * PI; M->imb = 0.5 + urand(&s->rng);
        M->ge = M->ce = M->wl = M->vrs = 1;
    }
    s->soc = c->soc0; s->tbatt = s->tcap = s->tlead = s->tconn = c->t_amb;
    s->v_cap = s->vbus = s->vbatt = c->cells * cell_ocv(s->soc);
    for (int a = 0; a < 3; a++) s->gbias[a] = c->gyro_bias * (2 * urand(&s->rng) - 1);
    for (int a = 0; a < 3; a++) {
        pt1_init(&s->glpf[a], c->gyro_lpf, s->dt_g); pt1_init(&s->glpf_t[a], c->gyro_lpf, s->dt_g);
        pt1_init(&s->dlpf[a], c->dterm_lpf, s->dt_pid);
    }
    for (int a = 0; a < 4; a++) pt1_init(&s->rcs[a], c->rc_smooth, s->dt_pid);
    for (int i = 0; i < NM; i++) pt1_init(&s->mo_lp[i], 30, s->dt_pid);
    s->pend_t = s->pend_stick_t = -1;
    s->thr_h = (duty_for_thrust(s, c->mass * G0 / NM, 40, 40) - c->idle) / (1 - c->idle);
    s->st.vbus_min = s->st.cell_min = s->st.i_batt_min = s->st.vc_fmin = 1e9;
    s->st.vc_f = cell_ocv(s->soc);
}

Sim *sim_new(const Cfg *c) {
    Sim *s = calloc(1, sizeof *s);
    if (s) sim_reset(s, c);
    return s;
}
void sim_free(Sim *s) { free(s); }
double sim_time(const Sim *s) { return s->k * s->dt; }

void sim_euler(const Sim *s, double *roll, double *pitch, double *yaw) {
    double R[3][3]; q2R(s->q, R);
    *roll = atan2(R[2][1], R[2][2]) * 180 / PI;
    *pitch = -asin(clampd(R[2][0], -1, 1)) * 180 / PI;
    *yaw = atan2(R[1][0], R[0][0]) * 180 / PI;
}

void sim_log_header(FILE *f) {
    fprintf(f, "t,x,y,z,vx,vy,vz,roll,pitch,yaw,p,q,r,sp_p,sp_q,sp_r,gy_p,gy_q,gy_r,thr");
    for (int i = 1; i <= NM; i++) fprintf(f, ",out%d", i);
    for (int i = 1; i <= NM; i++) fprintf(f, ",rpm%d", i);
    for (int i = 1; i <= NM; i++) fprintf(f, ",i%d", i);
    for (int i = 1; i <= NM; i++) fprintf(f, ",T%d", i);
    for (int i = 1; i <= NM; i++) fprintf(f, ",tmot%d", i);
    for (int i = 1; i <= NM; i++) fprintf(f, ",tesc%d", i);
    fprintf(f, ",vbus,vbatt,ibatt,vcell,soc,mah,tbatt,vds_pk,p_esc,p_mot,p_cu,p_fe,p_lead,ge,vrs,wall\n");
}

/* ───────────────────────── one physics step ───────────────────────── */
static void step(Sim *s) {
    const Cfg *c = &s->c;
    const long k = s->k;
    const double dt = s->dt;
    double *pos = s->pos, *vel = s->vel, *q = s->q, *w = s->w, *turb = s->turb, *gbias = s->gbias;
    double *gf = s->gf, *gf_prev = s->gf_prev, *iterm = s->iterm, *sp = s->sp, *sp_prev = s->sp_prev;
    double *out = s->out, *pend_duty = s->pend_duty, *stick = s->stick, *pend_stick = s->pend_stick;
    Motor *m = s->m;
    Pt1 *glpf = s->glpf, *glpf_t = s->glpf_t, *dlpf = s->dlpf, *rcs = s->rcs, *mo_lp = s->mo_lp;
    Bq (*notch)[NM][3] = s->notch, (*notch_t)[NM][3] = s->notch_t;
    Stats *st = &s->st;
    FILE *lg = s->log;
    const double kf = dt / 0.1, kf1 = dt / 10.0, kf5 = dt / 5.0;   /* averaging: 0.1 s burst, 5 s sustained, 10 s capacitor heating */

        double t = k * dt;
        double R[3][3]; q2R(q, R);

        /* ── pilot: watches the quad and moves the sticks (like a human, but ideal) ── */
        if (k % s->rx_every == 0) {
            const Event *goto_ev = NULL, *stick_ev = NULL;
            for (int e = 0; e < c->nev; e++) {
                const Event *E = &c->ev[e];
                if (E->t > t) continue;
                if (E->type == EV_GOTO) goto_ev = E;
                if (E->type == EV_STICK && t < E->t + E->dur) stick_ev = E;
            }
            double cmd[4] = {0, 0, 0, 0};
            if (s->pilot_mode == PILOT_MANUAL) {
                for (int a = 0; a < 4; a++) cmd[a] = s->manual_sticks[a];
                s->z_int = 0;
            } else if (stick_ev) {
                for (int a = 0; a < 4; a++) cmd[a] = stick_ev->a[a];
                s->z_int = 0;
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
                s->z_int = clampd(s->z_int + c->pk_iz * (vd[2] - vel[2]) * s->dt_rx, -3, 3);
                ad[2] = clampd(c->pk_velz * (vd[2] - vel[2]) + s->z_int, -0.7 * G0, 2 * G0);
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
                cmd[0] = rate_inv(c, 0, rc[0]);
                cmd[1] = rate_inv(c, 1, rc[1]);
                cmd[2] = rate_inv(c, 2, -rc[2]);
                double Tz = fmax(0, dot(F, zb));
                cmd[3] = clampd(s->thr_h * sqrt(Tz / G0) + (s->thr_h > 0 ? 0 : 0), 0, 1);
                if (goto_ev && goto_ev->a[2] < 0 && pos[2] < c->leg_h + 0.01) cmd[3] = 0;
            }
            /* CRSF: 11 bits per channel */
            for (int a = 0; a < 3; a++) pend_stick[a] = round(clampd(cmd[a], -1, 1) * 819) / 819;
            pend_stick[3] = round(clampd(cmd[3], 0, 1) * 1638) / 1638;
            s->pend_stick_t = t + s->rx_lat;
        }
        if (s->pend_stick_t >= 0 && t >= s->pend_stick_t) { memcpy(stick, pend_stick, sizeof s->stick); s->pend_stick_t = -1; }

        /* ── flight controller: gyro and PID ── */
        if (k % s->gyro_every == 0) {
            for (int a = 0; a < 3; a++) {
                double tru = w[a] * 180 / PI;
                double raw = tru + gbias[a] + c->gyro_noise * grand(&s->rng);
                double g = raw, gt = tru;   /* gt: same filter on the clean signal, to measure the noise alone */
                for (int i = 0; i < NM; i++) for (int h = 0; h < s->nh; h++) {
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
                if (t > 0.5) { st->gn_raw += (raw - tru) * (raw - tru); st->gn_filt += (gf[a] - gt) * (gf[a] - gt); st->gn_n += 1; }
            }
            if (++s->gcount % (int)c->pid_denom == 0) {
                double rcv[4];
                for (int a = 0; a < 4; a++) rcv[a] = pt1(&rcs[a], stick[a]);
                sp[0] = stick_rate(c, 0, rcv[0]);
                sp[1] = stick_rate(c, 1, rcv[1]);
                sp[2] = -stick_rate(c, 2, rcv[2]);
                double thr = clampd(rcv[3], 0, 1);
                if (thr > 0.25) s->latched = 1;
                double pid[3];
                for (int a = 0; a < 3; a++) {
                    double err = sp[a] - gf[a];
                    double P = c->P[a] * 0.032029 * err;
                    if (!s->latched && thr < 0.1) iterm[a] = 0;
                    else iterm[a] = clampd(iterm[a] + c->I[a] * 0.244381 * err * s->dt_pid, -c->iterm_lim, c->iterm_lim);
                    double dd = pt1(&dlpf[a], -(gf[a] - gf_prev[a]) / s->dt_pid);
                    double D = c->D[a] * 0.000529 * dd;
                    double F = 0.013754 * c->F[a] / 100.0 * (sp[a] - sp_prev[a]) / s->dt_pid;
                    pid[a] = clampd(P + iterm[a] + D + F, -c->pidsum_lim, c->pidsum_lim);
                    gf_prev[a] = gf[a]; sp_prev[a] = sp[a];
                }
                double mix[NM], mn = 1e9, mxv = -1e9;
                for (int i = 0; i < NM; i++) {
                    mix[i] = (pid[0] * sgn(s->my[i]) + pid[1] * sgn(-s->mx[i]) + pid[2] * (-s->spin[i])) / 1000.0;
                    mn = fmin(mn, mix[i]); mxv = fmax(mxv, mix[i]);
                }
                double range = mxv - mn, th = thr;
                if (c->airmode && s->latched) {
                    if (range > 1) { for (int i = 0; i < NM; i++) mix[i] /= range; mn /= range; mxv /= range; st->sat_time += s->dt_pid; }
                    th = clampd(thr, -mn, 1 - mxv);
                }
                for (int i = 0; i < NM; i++) {
                    double mo = clampd(th + mix[i], 0, 1);
                    out[i] = c->idle + (1 - c->idle) * mo;
                    double val = round(48 + out[i] * 1999);           /* DShot: 2000 steps */
                    pend_duty[i] = (val - 48) / 1999.0;
                    double hf = out[i] - pt1(&mo_lp[i], out[i]);
                    if (t > 0.5) { st->mo_noise += hf * hf; st->mo_n += 1; }
                }
                if (s->fc_mode == FC_EXTERNAL) for (int i = 0; i < NM; i++) out[i] = pend_duty[i] = clampd(s->ext_motor[i], 0, 1);
                if (s->fc_off) for (int i = 0; i < NM; i++) out[i] = pend_duty[i] = 0;
                s->pend_t = t + s->dshot_lat;
            }
        }
        if (s->pend_t >= 0 && t >= s->pend_t) { for (int i = 0; i < NM; i++) m[i].cmd = pend_duty[i]; s->pend_t = -1; }
        for (int i = 0; i < NM; i++) motor_esc(s, &m[i], dt);

        /* ── power path: battery -> leads -> bus capacitor ── */
        double i_load = s->fc_off ? 0 : aux_current(c, fmax(s->vbus, 1));
        for (int i = 0; i < NM; i++) i_load += m[i].i_bus;
        int no_batt = s->health[PART_BATT] == HEALTH_FAILED, open = no_batt || s->health[PART_LEADS] == HEALTH_FAILED;
        double vb_oc = no_batt ? 0 : fmax(c->cells * (cell_ocv(s->soc) - s->v1 / c->cells), 0);
        /* leads (R, L) and battery R0 form one branch; the capacitor with its ESR sits on the bus */
        /* implicit in the current: R/L of the leads is faster than the step, an explicit step rings or blows up */
        double g = open ? 0 : dt / s->Llead, gs = 0;
        if (open) s->i_wire = 0;
        for (int i = 0; i < NM; i++) gs += m[i].g_short;
        double vf = s->health[PART_CAP] == HEALTH_FAILED ? 1e9 : CAP_FORM * c->cap_v_rating;
        int zener = s->v_cap >= vf;   /* the capacitor holds vf and turns the rest of the current into heat */
        if (gs > 0 || zener || dt * dt > 4 * s->Llead * s->Cbus) {
            /* shorted bridges across the bus, or leads and a small capacitor that ring faster than the step:
               the same circuit, implicit in the bus voltage too. The explicit one below blows up there */
            double z = s->ESR + (zener ? 0 : dt / s->Cbus), a = 1 / (1 + z * gs);
            s->i_wire = (s->i_wire + g * (vb_oc - a * (s->v_cap - z * i_load))) / (1 + g * (s->r0p + s->Rlead + a * z));
            s->vbus = a * (s->v_cap + z * (s->i_wire - i_load));
            double ic = s->i_wire - i_load - gs * s->vbus;
            s->p_form = zener ? fmax(vf * ic, 0) : 0;
            s->v_cap += ic / s->Cbus * dt;
        } else {
            s->i_wire = (s->i_wire + g * (vb_oc - s->v_cap + s->ESR * i_load)) / (1 + g * (s->r0p + s->Rlead + s->ESR));
            s->v_cap += (s->i_wire - i_load) / s->Cbus * dt;
            s->vbus = s->v_cap + s->ESR * (s->i_wire - i_load);
        }
        if (s->v_cap > vf) s->v_cap = vf;
        /* cut off from the battery, the bus can't be pulled below ground: the body diodes hold it */
        if (s->v_cap < 0) s->v_cap = 0;
        if (open && s->vbus < 0) s->vbus = 0;
        s->ibatt = s->i_wire;
        s->vbatt = vb_oc - s->ibatt * s->r0p;
        s->p_lead = s->ibatt * s->ibatt * s->Rlead;

        /* ── ESC + motors + props ── */
        double Fb[3] = {0, 0, 0}, Tb[3] = {0, 0, 0}, hsum = 0, wsum = 0;
        double vair_w[3] = {vel[0] - c->wind[0] - turb[0], vel[1] - c->wind[1] - turb[1], vel[2] - c->wind[2] - turb[2]};
        double vair_b[3]; mulRT(R, vair_w, vair_b);
        double fpwm = c->esc_pwm_khz * 1e3;
        s->p_esc_tot = s->p_mot_tot = s->p_cu_tot = s->p_fe_tot = 0; s->wall_f = 0;
        for (int i = 0; i < NM; i++) {
            Motor *M = &m[i];
            double r[3] = {s->mx[i], s->my[i], c->rotor_z}, wr[3], vr[3];
            cross(w, r, wr);
            for (int a = 0; a < 3; a++) vr[a] = vair_b[a] + wr[a];
            double T0, Q0; motor_prop(s, M, vr[2], &T0, &Q0);
            /* effects close to surfaces */
            double rw[3]; mulR(R, r, rw);
            double h = pos[2] + rw[2], ge = 1, ce = 1, wl = 1, vrs = 1;
            if (h > 0.4 * s->Rp && h < 5 * s->Rp) { double x = s->Rp / (4 * h); ge = clampd(1 / (1 - x * x), 1, 1.5); }
            else if (h <= 0.4 * s->Rp) ge = 1.5;
            if (c->ceil_z > 0) {
                double dc = (c->ceil_z - h) / s->Rp;
                if (dc > 0 && dc < 6) { double x = 1 / (dc + 0.0378); ce = clampd(1 / (1 - x * x / 6.924), 1, 2); }
            }
            if (c->wall_x > 0) {
                double dw = c->wall_x - (pos[0] + rw[0]);
                if (dw > s->Rp * 0.5 && dw < 6 * s->Rp) {
                    double x = s->Rp / dw; wl = clampd(1 + 0.03 * x * x, 1, 1.1);
                    double fwall = clampd(0.06 * x * x, 0, 0.15) * T0; s->wall_f += fwall;
                }
            }
            double vh = sqrt(fmax(T0, 0) / (2 * c->rho * s->A));
            if (vh > 0.5) {
                double ratio = -vr[2] / vh;
                if (ratio > 0.3 && ratio < 1.6) {
                    double sv = sin(PI * (ratio - 0.3) / 1.3);
                    vrs = 1 - 0.25 * sv * (0.6 + 0.4 * clampd(M->vrs_n, -1, 1));
                }
            }
            M->ge = ge; M->ce = ce; M->wl = wl; M->vrs = vrs;
            M->T = T0 * ge * ce * wl * vrs;
            motor_drive(s, M, s->vbus, Q0 * vrs, dt);
            if (s->v_spike > 0) M->vds_pk += s->v_spike;
            M->ph += s->spin[i] * M->w * dt;
            s->p_esc_tot += M->p_esc; s->p_cu_tot += M->p_cu; s->p_fe_tot += M->p_fe; s->p_mot_tot += M->p_cu + M->p_fe;
            wsum += M->w;

            /* forces and torques on the frame */
            double me = c->imb_gmm * 1e-6 * M->imb, fi = me * M->w * M->w;
            double f[3] = {fi * cos(M->ph), fi * sin(M->ph), M->T}, tq[3];
            cross(r, f, tq);
            for (int a = 0; a < 3; a++) { Fb[a] += f[a]; Tb[a] += tq[a]; }
            Tb[2] += -s->spin[i] * M->tau;
            hsum += s->spin[i] * c->prop_j * M->w;
        }
        /* ESC heating: 4-in-1 on a shared board, cooled by prop wash */
        {
            double flow = clampd(wsum / NM / 3000, 0, 1);
            double rthe = c->esc_rth_still + (c->esc_rth_flow - c->esc_rth_still) * flow;
            double tavg = 0; for (int i = 0; i < NM; i++) tavg += m[i].tesc / NM;
            for (int i = 0; i < NM; i++)
                m[i].tesc += (m[i].p_esc - (m[i].tesc - c->t_amb) / rthe - 0.5 * (m[i].tesc - tavg)) / c->esc_heat_cap * dt;
            for (int i = 0; i < NM; i++) m[i].tesc = fmin(m[i].tesc, T_COPPER);
        }
        check_fets(s);
        check_cap(s);
        check_motors(s);
        check_batt(s);
        check_leads(s);
        check_bec(s);
        for (int a = 0; a < 2; a++) Fb[a] += -c->rotor_drag_k * wsum * vair_b[a];
        Fb[0] += -0.5 * c->rho * c->cda_xy * vair_b[0] * fabs(vair_b[0]);
        Fb[1] += -0.5 * c->rho * c->cda_xy * vair_b[1] * fabs(vair_b[1]);
        Fb[2] += -0.5 * c->rho * c->cda_z * vair_b[2] * fabs(vair_b[2]);
        double hv[3] = {0, 0, hsum}, gy[3]; cross(w, hv, gy);
        for (int a = 0; a < 3; a++) Tb[a] += -gy[a] - c->rot_damp * w[a];

        double Fw[3]; mulR(R, Fb, Fw);
        Fw[2] -= c->mass * G0;
        Fw[0] += s->wall_f;
        /* ground */
        double pen = c->leg_h - pos[2];
        if (pen > 0) {
            double vz = vel[2];
            if (vz < -3.5 && !st->crash) { st->crash = 1; st->crash_t = t; snprintf(st->crash_why, sizeof st->crash_why, TR("hit the ground at %.1f m/s", "удар об землю на %.1f м/с"), -vz); }
            if (R[2][2] < 0.3 && !st->crash) { st->crash = 1; st->crash_t = t; snprintf(st->crash_why, sizeof st->crash_why, TR("tipped over on the ground", "перекинувся на землі")); }
            Fw[2] += fmax(0, 3000 * pen - 60 * vz);
            Fw[0] -= 3 * vel[0]; Fw[1] -= 3 * vel[1];
            double zw_b[3] = {R[2][0], R[2][1], R[2][2]}, ez[3] = {0, 0, 1}, rt[3];
            cross(ez, zw_b, rt);
            for (int a = 0; a < 3; a++) Tb[a] += 2.0 * rt[a] - 0.05 * w[a];
        }
        if (c->wall_x > 0 && pos[0] + c->arm / sqrt(2.0) + s->Rp > c->wall_x && !st->crash) {
            st->crash = 1; st->crash_t = t; snprintf(st->crash_why, sizeof st->crash_why, TR("props hit the wall", "пропи в стіну"));
        }
        if (c->ceil_z > 0 && pos[2] + c->rotor_z + 0.02 > c->ceil_z && !st->crash) {
            st->crash = 1; st->crash_t = t; snprintf(st->crash_why, sizeof st->crash_why, TR("hit the ceiling", "удар об стелю"));
        }

        { double fs[3] = {Fw[0] / c->mass, Fw[1] / c->mass, Fw[2] / c->mass + G0}; mulRT(R, fs, s->acc_b); }

        /* integrate the body */
        for (int a = 0; a < 3; a++) { vel[a] += Fw[a] / c->mass * dt; pos[a] += vel[a] * dt; }
        double Iv[3] = {c->Ixx * w[0], c->Iyy * w[1], c->Izz * w[2]}, wxI[3]; cross(w, Iv, wxI);
        w[0] += (Tb[0] - wxI[0]) / c->Ixx * dt; w[1] += (Tb[1] - wxI[1]) / c->Iyy * dt; w[2] += (Tb[2] - wxI[2]) / c->Izz * dt;
        double dq[4] = {
            0.5 * (-q[1] * w[0] - q[2] * w[1] - q[3] * w[2]), 0.5 * (q[0] * w[0] + q[2] * w[2] - q[3] * w[1]),
            0.5 * (q[0] * w[1] - q[1] * w[2] + q[3] * w[0]), 0.5 * (q[0] * w[2] + q[1] * w[1] - q[2] * w[0])};
        double qn = 0;
        for (int a = 0; a < 4; a++) { q[a] += dq[a] * dt; qn += q[a] * q[a]; }
        qn = sqrt(qn); for (int a = 0; a < 4; a++) q[a] /= qn;

        /* battery: charge, polarisation, heating */
        s->soc -= s->ibatt / s->cap_as * dt;
        double v1p = s->v1;
        s->v1 += (s->ibatt * s->r1p - s->v1) / c->tau1 * dt;
        double pb = s->ibatt * s->ibatt * s->r0p + v1p * s->ibatt;
        if (!no_batt) s->tbatt += (pb - (s->tbatt - c->t_amb) / c->batt_rth) / (c->batt_mass_g * 1.0) * dt;
        st->mah += s->ibatt * dt / 3.6;

        /* slow noise: turbulence and vortex ring state */
        if (k % s->gyro_every == 0) {
            double tau = 0.5, sg = c->turb * sqrt(2 * s->dt_g / tau);
            for (int a = 0; a < 3; a++) turb[a] += -turb[a] / tau * s->dt_g + sg * grand(&s->rng);
            for (int i = 0; i < NM; i++) m[i].vrs_n += -m[i].vrs_n / 0.05 * s->dt_g + sqrt(2 * s->dt_g / 0.05) * grand(&s->rng);
        }

        /* ── statistics ── */
        double vcell = s->vbatt / c->cells, ge_mx = 0, vrs_mn = 1;
        for (int i = 0; i < NM; i++) {
            Motor *M = &m[i];
            st->i_mot_max = fmax(st->i_mot_max, fabs(M->i));
            st->t_mot_max = fmax(st->t_mot_max, M->temp);
            st->t_esc_max = fmax(st->t_esc_max, M->tesc);
            st->vds_max = fmax(st->vds_max, M->vds_pk);
            st->rpm_max = fmax(st->rpm_max, M->w * 60 / (2 * PI));
            /* burst above the continuous rating: seconds in a row */
            st->i_mot_f[i] += kf * (fabs(M->i) - st->i_mot_f[i]);
            st->i_mot_fmax = fmax(st->i_mot_fmax, st->i_mot_f[i]);
            if (st->i_mot_f[i] > c->esc_cont_a) { st->burst_t[i] += dt; st->burst_max = fmax(st->burst_max, st->burst_t[i]); }
            else st->burst_t[i] = 0;
            ge_mx = fmax(ge_mx, M->ge); vrs_mn = fmin(vrs_mn, M->vrs);
            st->ceil_max = fmax(st->ceil_max, M->ce);
        }
        st->ge_max = fmax(st->ge_max, ge_mx); st->vrs_max = fmax(st->vrs_max, 1 - vrs_mn);
        st->wall_f_max = fmax(st->wall_f_max, s->wall_f);
        if (t > 0.05) {
            st->vbus_max = fmax(st->vbus_max, s->vbus); st->vbus_min = fmin(st->vbus_min, s->vbus);
            st->cell_min = fmin(st->cell_min, vcell);
        }
        st->i_batt_max = fmax(st->i_batt_max, s->ibatt); st->i_batt_min = fmin(st->i_batt_min, s->ibatt);
        st->ib_f5 += kf5 * (s->ibatt - st->ib_f5); st->ib_f5max = fmax(st->ib_f5max, st->ib_f5);
        st->ib_f += kf * (s->ibatt - st->ib_f); st->ib_fmax = fmax(st->ib_fmax, st->ib_f); st->ib_fmin = fmin(st->ib_fmin, st->ib_f);
        st->vc_f += kf * (vcell - st->vc_f); if (t > 0.2) st->vc_fmin = fmin(st->vc_fmin, st->vc_f);
        st->t_batt_max = fmax(st->t_batt_max, s->tbatt);
        st->p_lead_max = fmax(st->p_lead_max, s->p_lead);
        st->t_lead_max = fmax(st->t_lead_max, s->tlead); st->t_conn_max = fmax(st->t_conn_max, s->tconn);
        st->p_esc_max = fmax(st->p_esc_max, s->p_esc_tot); st->p_mot_max = fmax(st->p_mot_max, s->p_mot_tot);
        st->alt_max = fmax(st->alt_max, pos[2]); st->speed_max = fmax(st->speed_max, sqrt(dot(vel, vel)));
        {
            /* capacitor ripple from 4 channels (independent PWM phases, squares add up) */
            double s2 = 0;
            for (int i = 0; i < NM; i++) { double dd = m[i].duty; s2 += m[i].i * m[i].i * dd * (1 - dd); }
            double icap = s->health[PART_CAP] == HEALTH_FAILED ? 0 : sqrt(s2) * c->cap_share;
            st->cap_rip_max = fmax(st->cap_rip_max, icap);
            st->icap2_f += kf1 * (icap * icap - st->icap2_f); st->icap_fmax = fmax(st->icap_fmax, sqrt(st->icap2_f));
            double vr = 0;
            for (int i = 0; i < NM; i++) { double dd = m[i].duty; vr = fmax(vr, fabs(m[i].i) * dd * (1 - dd) / (fpwm * s->Cbus) + s->ESR * fabs(m[i].i) * c->cap_share); }
            if (s->health[PART_CAP] == HEALTH_FAILED) vr = 2 * s->v_spike;
            st->cap_vrip_max = fmax(st->cap_vrip_max, vr);
        }
        if (pos[2] > 0.5 && sqrt(dot(vel, vel)) < 0.3 && t > 1) {
            double th = 0; for (int i = 0; i < NM; i++) th += out[i] / NM;
            st->hov_i += s->ibatt; st->hov_thr += th; st->hov_n += 1;
        }

        if (lg && k % s->log_every == 0) {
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
                    s->vbus, s->vbatt, s->ibatt, vcell, s->soc, st->mah, s->tbatt, vds, s->p_esc_tot, s->p_mot_tot, s->p_cu_tot, s->p_fe_tot,
                    s->p_lead, ge_mx, 1 - vrs_mn, s->wall_f);
        }
}

int sim_step(Sim *s, long n) {
    long total = (long)(s->c.duration / s->dt);
    while (n-- > 0 && !s->finished) {
        if (s->k >= total) { s->finished = 1; break; }
        step(s);
        s->k++;
        if (s->st.crash && !s->ignore_crash) s->finished = 1;
    }
    return !s->finished;
}

/* ───────────────────────── load report ───────────────────────── */
typedef struct { ReportRow *r; int n, max; char section[128]; } Rep;

static void row(Rep *p, const char *name, double v, const char *unit, double warn, double lim, int high_is_bad) {
    if (p->n >= p->max) return;
    ReportRow *r = &p->r[p->n++];
    memset(r, 0, sizeof *r);
    snprintf(r->section, sizeof r->section, "%s", p->section);
    snprintf(r->name, sizeof r->name, "%s", name);
    snprintf(r->unit, sizeof r->unit, "%s", unit);
    r->value = v; r->warn = warn; r->limit = lim;
    if (high_is_bad) r->status = v >= lim ? ST_OVER : v >= warn ? ST_WARN : ST_OK;
    else r->status = v <= lim ? ST_OVER : v <= warn ? ST_WARN : ST_OK;
}
#define INFO(...) do { if (p.n < p.max) { ReportRow *r_ = &p.r[p.n++]; memset(r_, 0, sizeof *r_); \
        snprintf(r_->section, sizeof r_->section, "%s", p.section); snprintf(r_->text, sizeof r_->text, __VA_ARGS__); } } while (0)
#define SECTION(...) snprintf(p.section, sizeof p.section, __VA_ARGS__)

int sim_report(const Sim *s, ReportRow *rows, int max) {
    const Cfg *c = &s->c; const Stats *st = &s->st;
    Rep p = {rows, 0, max, ""};
    const char *V = TR("V", "В"), *A = TR("A", "А");

    SECTION("%s", TR("Failures, in order", "Відмови, за часом"));
    int shown[2 * PART_N] = {0};
    for (int i = 0; i < s->nfault; i++) {
        const Fault *f = &s->fault[i];
        if (shown[i]) continue;
        /* the same thing in ESCs or motors within 0.1 s shares a line: "ESC 1, 3"; the numbers are from the first one */
        char who[48]; snprintf(who, sizeof who, "%s", sim_part_name(f->part));
        int base = f->part >= PART_MOTOR ? PART_MOTOR : PART_ESC, on[NM] = {0}, n = 0;
        if (f->part >= PART_ESC) {
            for (int j = i; j < s->nfault; j++) {
                const Fault *g = &s->fault[j];
                if (g->fmt != f->fmt || g->part < base || g->part >= base + NM || g->t > f->t + 0.1) continue;
                shown[j] = on[g->part - base] = 1; n++;
            }
            if (n == NM) snprintf(who, sizeof who, "%s 1-%d", base == PART_ESC ? "ESC" : TR("motors", "мотори"), NM);
            else if (n > 1) {
                const char *sep = " ";
                snprintf(who, sizeof who, "%s", base == PART_ESC ? "ESC" : TR("motors", "мотори"));
                for (int m = 0; m < NM; m++) if (on[m]) { size_t l = strlen(who); snprintf(who + l, sizeof who - l, "%s%d", sep, m + 1); sep = ", "; }
            }
        }
        INFO("%.4f %s  %s: %s, %s", f->t, TR("s", "с"), who,
             f->level == HEALTH_FAILED ? TR("FAILED", "ВІДМОВА") : TR("degraded", "пошкоджено"), f->why);
        if (p.n && p.n <= p.max) { rows[p.n - 1].status = ST_FAULT; rows[p.n - 1].value = f->part; }
    }

    SECTION(TR("Battery %.0fS %.0f mAh %.0fC", "Батарея %.0fS %.0f мА·год %.0fC"), c->cells, c->cap_mah, c->c_rating);
    double c_real = c->c_rating / 3;   /* real LiPo C is usually a third of the label */
    INFO(TR("instant: up to %.0f A, cell down to %.2f V, reverse current up to %.0f A (milliseconds)",
            "миттєво: струм до %.0f А, банка просідала до %.2f В, зворотний струм до %.0f А (мілісекунди)"),
         st->i_batt_max, st->cell_min, -fmin(0, st->i_batt_min));
    row(&p, TR("burst current, 0.1 s average (limit = label C)", "піковий струм, середнє за 0.1 с (межа = C з наклейки)"), st->ib_fmax / (c->cap_mah / 1000), "C", c_real, c->c_rating, 1);
    row(&p, TR("sustained current, 5 s average (real ~C/3)", "тривалий струм, середнє за 5 с (реально ~C/3)"), st->ib_f5max / (c->cap_mah / 1000), "C", 0.8 * c_real, c_real, 1);
    row(&p, TR("lowest cell voltage, 0.1 s average", "мін. напруга банки, середнє за 0.1 с"), st->vc_fmin, V, 3.3, 3.0, 0);
    row(&p, TR("regeneration into battery, 0.1 s average", "рекуперація в батарею, середнє за 0.1 с"), fmax(0, -st->ib_fmin), A, 15, 30, 1);
    row(&p, TR("battery temperature", "температура батареї"), st->t_batt_max, "°C", 55, 65, 1);
    row(&p, TR("capacity used", "використано ємності"), st->mah / c->cap_mah * 100, "%", 70, 80, 1);
    INFO(TR("peak loss in leads+XT60: %.1f W (R=%.2f mΩ, L=%.0f nH)", "пікові втрати в дротах+XT60: %.1f Вт (R=%.2f мОм, L=%.0f нГн)"),
         st->p_lead_max, s->Rlead * 1e3, s->Llead * 1e9);
    INFO(TR("hottest: leads %.0f °C (silicone takes %.0f), XT60 %.0f °C (limit %.0f)", "найгарячіше: дроти %.0f °C (силікон тримає %.0f), XT60 %.0f °C (межа %.0f)"),
         st->t_lead_max, LEAD_T_INS, st->t_conn_max, CONN_TMAX);

    SECTION(TR("ESC bus and %.0f µF %.0f V capacitor", "Шина ESC і конденсатор %.0f мкФ %.0f В"), c->cap_uf, c->cap_v_rating);
    row(&p, TR("highest bus voltage (LC ringing, regeneration)", "макс. напруга шини (дзвін LC, рекуперація)"), st->vbus_max, V, 0.8 * c->cap_v_rating, c->cap_v_rating, 1);
    INFO(TR("lowest bus voltage (instant): %.2f V", "мін. напруга шини (миттєво): %.2f В"), st->vbus_min);
    row(&p, TR("capacitor ripple current, RMS over 10 s", "пульсації струму конденсатора, RMS за 10 с"), st->icap_fmax, A, 0.8 * c->cap_ripple_a, c->cap_ripple_a, 1);
    INFO(TR("PWM ripple on the bus: up to %.2f V peak to peak", "пульсації ШІМ на шині: до %.2f В розмах"), st->cap_vrip_max);

    SECTION(TR("ESC (channel) %.0f A / %.0f A burst, MOSFET %.0f V, %.1f mΩ", "ESC (канал) %.0f А / %.0f А пік, MOSFET %.0f В, %.1f мОм"), c->esc_cont_a, c->esc_burst_a, c->esc_fet_v, c->esc_rds_mohm);
    INFO(TR("instant phase current peak: %.0f A (hard throttle changes, milliseconds)", "миттєвий пік фазного струму: %.0f А (різкі зміни газу, мілісекунди)"), st->i_mot_max);
    row(&p, TR("phase current, 0.1 s average", "фазний струм, середнє за 0.1 с"), st->i_mot_fmax, A, c->esc_cont_a, c->esc_burst_a, 1);
    row(&p, TR("longest time above continuous rating", "найдовше вище тривалого струму"), st->burst_max, TR("s", "с"), 5, 10, 1);
    row(&p, TR("Vds spike at FET turn-off", "викид Vds при закритті FET"), st->vds_max, V, 0.8 * c->esc_fet_v, c->esc_fet_v, 1);
    row(&p, TR("MOSFET temperature", "температура MOSFET"), st->t_esc_max, "°C", 0.8 * c->esc_tmax, c->esc_tmax, 1);

    SECTION(TR("Motors %.0fKv, R=%.0f mΩ, L=%.0f µH", "Мотори %.0fKv, R=%.0f мОм, L=%.0f мкГн"), c->kv, c->rm_mohm, c->lm_uh);
    row(&p, TR("motor current, 0.1 s average", "струм мотора, середнє за 0.1 с"), st->i_mot_fmax, A, 0.85 * c->motor_imax, c->motor_imax, 1);
    row(&p, TR("winding temperature", "температура обмоток"), st->t_mot_max, "°C", 0.8 * c->motor_tmax, c->motor_tmax, 1);
    INFO(TR("top speed: %.0f rpm, eRPM %.0f", "макс. оберти: %.0f об/хв, eRPM %.0f"), st->rpm_max, st->rpm_max * c->poles / 2);

    SECTION("%s", TR("Electronics power", "Живлення електроніки"));
    row(&p, TR("5 V BEC load", "навантаження BEC 5 В"), c->load5_a / c->bec5_a_max * 100, "%", 70, 100, 1);
    row(&p, TR("9 V BEC load", "навантаження BEC 9 В"), c->load9_a / c->bec9_a_max * 100, "%", 70, 100, 1);
    INFO(TR("electronics draw from the battery: %.2f A (%.1f W)", "електроніка бере з батареї: %.2f А (%.1f Вт)"), aux_current(c, c->cells * 3.8),
         5 * c->load5_a / c->bec5_eff + 9 * c->load9_a / c->bec9_eff);

    SECTION("%s", TR("Data buses", "Шини даних"));
    double t_spi = c->gyro_bytes * 8 / (c->spi_mhz * 1e6) + 2e-6;
    row(&p, TR("gyro SPI: busy", "SPI гіро: зайнятість"), t_spi * c->gyro_hz * 100, "%", 50, 90, 1);
    double t_ds = 16 / s->bitrate + 2e-6 + (c->bidir > 0 ? 30e-6 + 21 / (s->bitrate * 5 / 4) : 0);
    row(&p, TR("DShot: frame share of the PID period", "DShot: кадр від періоду PID"), t_ds * s->pid_hz * 100, "%", 70, 100, 1);
    row(&p, TR("CRSF UART: busy", "CRSF UART: зайнятість"), c->rx_bytes * 10 / c->rx_baud * c->rx_hz * 100, "%", 60, 90, 1);
    INFO(TR("stick to motor delay: ~%.2f ms (CRSF %.2f + PID wait %.2f + DShot %.3f)", "затримка стік->мотор: ~%.2f мс (CRSF %.2f + очікування PID %.2f + DShot %.3f)"),
         (s->rx_lat + s->dt_pid / 2 + s->dshot_lat) * 1e3, s->rx_lat * 1e3, s->dt_pid / 2 * 1e3, s->dshot_lat * 1e3);

    SECTION("%s", TR("Flight controller", "Польотник"));
    if (st->gn_n > 0) INFO(TR("gyro noise (imbalance + sensor): raw %.2f °/s RMS -> after RPM filter and low-pass %.2f °/s",
                              "шум гіро (дисбаланс + датчик): сирий %.2f °/с RMS -> після RPM-фільтра і ФНЧ %.2f °/с"),
                           sqrt(st->gn_raw / st->gn_n), sqrt(st->gn_filt / st->gn_n));
    if (st->mo_n > 0) INFO(TR("motor jitter (high frequency in the PID output): %.2f%% RMS, wasted as motor heat",
                              "тремтіння моторів (ВЧ на виході PID): %.2f%% RMS, марно гріє мотори"), 100 * sqrt(st->mo_noise / st->mo_n));
    INFO(TR("mixer saturation (airmode cut the PID): %.2f s", "насичення міксера (airmode урізав PID): %.2f с"), st->sat_time);
    if (st->hov_n > 0) {
        double hi = st->hov_i / st->hov_n;
        INFO(TR("hover: %.1f%% at the motors, %.1f A -> ~%.1f min to 80%% of capacity", "висіння: газ на моторах %.1f%%, струм %.1f А -> ~%.1f хв до 80%% ємності"),
             st->hov_thr / st->hov_n * 100, hi, c->cap_mah * 0.8 / 1000 / hi * 60);
    }

    SECTION("%s", TR("Aerodynamics near surfaces", "Аеродинаміка біля поверхонь"));
    INFO(TR("ground effect: thrust up to x%.2f   wall: pulls up to %.2f N   ceiling: up to x%.2f   vortex ring: thrust -%.0f%%",
            "ефект землі: тяга до x%.2f   стіна: тягне до %.2f Н   стеля: до x%.2f   вихрове кільце: тяга -%.0f%%"),
         st->ge_max, st->wall_f_max, st->ceil_max > 0 ? st->ceil_max : 1.0, st->vrs_max * 100);
    return p.n;
}

/* pad UTF-8 text to a width counted in characters, not bytes */
static void pad(FILE *f, const char *t, int width) {
    int n = 0;
    for (const char *p = t; *p; p++) n += (*p & 0xC0) != 0x80;
    fprintf(f, "%s%*s", t, n < width ? width - n : 0, "");
}

void sim_print_report(const Sim *s, FILE *f) {
    static const char *const status[2][4] = {{"", "OK", "WARNING", "OVERLOAD"}, {"", "OK", "УВАГА", "ПЕРЕВАНТАЖЕННЯ"}};
    ReportRow r[64];
    int n = sim_report(s, r, 64);
    const Stats *st = &s->st;
    fprintf(f, TR("\n══════ dronesim: load report ══════\n", "\n══════ dronesim: звіт про навантаження ══════\n"));
    if (st->crash) fprintf(f, TR("!!! CRASH at %.2f s: %s\n", "!!! КРАШ на %.2f с: %s\n"), st->crash_t, st->crash_why);
    else fprintf(f, TR("Flew %.1f s without a crash. Max height %.1f m, max speed %.1f m/s\n", "Політ %.1f с без крашу. Макс. висота %.1f м, макс. швидкість %.1f м/с\n"),
                 sim_time(s), st->alt_max, st->speed_max);
    for (int i = 0; i < n; i++) {
        if (!i || strcmp(r[i].section, r[i - 1].section)) fprintf(f, "\n%s\n", r[i].section);
        if (r[i].status == ST_INFO || r[i].status == ST_FAULT) { fprintf(f, "  %s\n", r[i].text); continue; }
        fputs("  ", f); pad(f, r[i].name, 52);
        fprintf(f, " %9.2f ", r[i].value); pad(f, r[i].unit, 3);
        fprintf(f, TR("  limit %-7.1f [%s]\n", "  межа %-7.1f [%s]\n"), r[i].limit, status[sim_lang == LANG_UK][r[i].status]);
    }
}
