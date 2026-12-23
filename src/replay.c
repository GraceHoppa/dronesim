/* Log replay: feed the motor commands of a real flight into the model and compare what comes out.
 * Input is the CSV written by blackbox_decode (needs DShot and bidirectional DShot for eRPM). */
#include "sim.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define G0 9.80665
#define GAP 0.02        /* s: longer holes in the log restart the model from the measured speed */
#define SETTLE 0.2      /* s: not compared after a restart */

enum { C_T, C_M, C_E = C_M + NM, C_V = C_E + NM, C_I, C_AZ, C_GX, C_GY, C_N };
typedef struct { double v[C_N]; } Row;

static int cmp(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }
static double quantile(double *x, long n, double q) { qsort(x, n, sizeof *x, cmp); return x[(long)(q * (n - 1))]; }

/* split a CSV line in place; returns the number of fields */
static int split(char *line, char **f, int max) {
    int n = 0;
    line[strcspn(line, "\r\n")] = 0;
    for (char *p = line; p && n < max; ) {
        while (*p == ' ' || *p == '"') p++;
        f[n++] = p;
        if ((p = strchr(p, ','))) *p++ = 0;
    }
    return n;
}

static Row *read_log(const char *path, long *count, double *acc_scale, int *has_i, int *has_acc) {
    static const char *const names[C_N] = {"time", "motor[0]", "motor[1]", "motor[2]", "motor[3]", "eRPM[0]", "eRPM[1]", "eRPM[2]", "eRPM[3]",
                                           "vbatLatest", "amperageLatest", "accSmooth[2]", "gyroADC[0]", "gyroADC[1]"};
    enum { MAXF = 256 };
    static char line[16384]; char *f[MAXF];
    FILE *in = fopen(path, "r");
    if (!in) { perror(path); return NULL; }
    int col[C_N], nf = fgets(line, sizeof line, in) ? split(line, f, MAXF) : 0;
    double scale[C_N];
    for (int k = 0; k < C_N; k++) {
        size_t len = strlen(names[k]);
        col[k] = -1; scale[k] = 1;
        for (int i = 0; i < nf; i++) if (!strncmp(f[i], names[k], len) && (!f[i][len] || f[i][len] == ' ')) {
            col[k] = i;
            if (k == C_T) scale[k] = strstr(f[i], "(s)") ? 1 : 1e-6;
            if (k == C_AZ) scale[k] = strstr(f[i], "(g)") ? 1 : strstr(f[i], "m/s") ? 1 / G0 : 1 / *acc_scale;
        }
        if (col[k] < 0 && k < C_I) {
            fprintf(stderr, TR("%s: no '%s' column. Needs a blackbox_decode CSV with bidirectional DShot.\n", "%s: немає стовпця '%s'. Потрібен CSV з blackbox_decode з двонапрямним DShot.\n"), path, names[k]);
            fclose(in); return NULL;
        }
    }
    *has_i = col[C_I] >= 0; *has_acc = col[C_AZ] >= 0 && col[C_GX] >= 0 && col[C_GY] >= 0;
    long n = 0, cap = 0; Row *r = NULL;
    while (fgets(line, sizeof line, in)) {
        Row x; int ok = 1;
        nf = split(line, f, MAXF);
        for (int k = 0; k < C_N; k++) {
            x.v[k] = 0;
            if (col[k] < 0) continue;
            char *e = NULL;
            if (col[k] < nf) x.v[k] = strtod(f[col[k]], &e) * scale[k];
            if (!e || e == f[col[k]] || !isfinite(x.v[k])) ok = 0;
        }
        if (!ok || (n && x.v[C_T] <= r[n - 1].v[C_T])) continue;
        if (n == cap) {
            Row *q = realloc(r, (cap = cap ? cap * 2 : 4096) * sizeof *r);
            if (!q) { perror("realloc"); free(r); fclose(in); return NULL; }
            r = q;
        }
        r[n++] = x;
    }
    fclose(in);
    *count = n;
    return r;
}

/* charge at which an unloaded cell shows this voltage */
static double soc_at(double volts) {
    double lo = 0, hi = 1;
    for (int i = 0; i < 40; i++) { double m = (lo + hi) / 2; if (cell_ocv(m) < volts) lo = m; else hi = m; }
    return (lo + hi) / 2;
}

/* running regression y = a + b·x */
typedef struct { double n, x, y, xx, xy; } Fit;
static void fit_add(Fit *f, double x, double y) { f->n++; f->x += x; f->y += y; f->xx += x * x; f->xy += x * y; }
static double fit_slope(const Fit *f) { double d = f->n * f->xx - f->x * f->x; return d > 0 ? (f->n * f->xy - f->x * f->y) / d : 0; }

int replay_run(const Cfg *c, const char *path, const char *out, double acc_1g, FILE *f) {
    enum { BINS = 10 };
    long n = 0; int has_i, has_acc, ret = -1;
    Row *r = read_log(path, &n, &acc_1g, &has_i, &has_acc);
    if (!r) return -1;
    double *err[BINS] = {0}, *meas[BINS] = {0}, *all = NULL, *n2 = NULL, *ct = NULL; long nb[BINS] = {0}, na = 0, nt = 0, nn = 0;
    FILE *o = NULL; Sim *s = NULL;
    if (n < 100) { fprintf(stderr, TR("%s: too short to compare\n", "%s: замало даних для порівняння\n"), path); goto done; }
    for (long i = 0; i < n; i++) for (int k = 0; k < NM; k++) if (r[i].v[C_M + k] < 48 || r[i].v[C_M + k] > 2047) {
        fprintf(stderr, TR("%s: motor values outside 48..2047, this isn't a DShot log\n", "%s: значення моторів поза 48..2047, це не лог з DShot\n"), path); goto done;
    }
    if (!(s = sim_new(c)) || !(all = malloc(n * NM * sizeof *all)) || !(n2 = malloc(n * sizeof *n2)) || !(ct = malloc(n * sizeof *ct))) { perror("malloc"); goto done; }
    for (int b = 0; b < BINS; b++) if (!(err[b] = malloc(n * NM * sizeof **err)) || !(meas[b] = malloc(n * NM * sizeof **meas))) { perror("malloc"); goto done; }
    if (!(o = fopen(out, "w"))) { perror(out); goto done; }
    fprintf(o, "t,rpm1,rpm2,rpm3,rpm4,model1,model2,model3,model4,vbat,model_vbat,ibat,model_ibat,acc_z\n");

    const double to_rpm = 100 / (c->poles / 2), aux = 5 * c->load5_a / c->bec5_eff + 9 * c->load9_a / c->bec9_eff;
    const double rtot = s->r0p + s->Rlead;
    double soc = -1, v1 = 0, ok_from = 0, slow[2] = {0}, fast[2] = {0}, vm = 0, worst_v = 0, worst_m = 0, worst_drop = 0, off_v = 0;
    Fit sag = {0}, cur = {0};
    for (long i = 0; i < n; i++) {
        const double *x = r[i].v, t = x[C_T], span = i ? t - r[i - 1].v[C_T] : 0;
        if (!i || span > GAP) {
            for (int k = 0; k < NM; k++) {
                Motor *M = &s->m[k];
                M->w = x[C_E + k] * to_rpm * 2 * PI / 60; M->i = 0; M->duty = (x[C_M + k] - 48) / 1999;
            }
            ok_from = t + SETTLE;
        } else {
            long steps = (long)ceil(span / s->dt); double h = span / steps;
            for (int k = 0; k < NM; k++) {
                Motor *M = &s->m[k];
                M->cmd = (r[i - 1].v[C_M + k] - 48) / 1999;
                for (long j = 0; j < steps; j++) {
                    double T, Q; motor_esc(s, M, h); motor_prop(s, M, 0, &T, &Q); motor_drive(s, M, x[C_V], Q, h);
                }
            }
        }
        double ib = aux / fmax(x[C_V], 1);
        for (int k = 0; k < NM; k++) ib += s->m[k].i_bus;
        if (t >= ok_from) {
            if (soc < 0) { soc = soc_at((x[C_V] + ib * rtot) / c->cells); slow[0] = fast[0] = x[C_V]; slow[1] = fast[1] = ib; }
            soc -= ib / s->cap_as * span; v1 += (ib * s->r1p - v1) / c->tau1 * span;
            vm = c->cells * cell_ocv(soc) - v1 - ib * rtot;
            /* the pack's resistance shows in how voltage follows current between 50 ms and 5 s */
            const double y[2] = {x[C_V], ib};
            for (int j = 0; j < 2; j++) { fast[j] += fmin(1, span / 0.05) * (y[j] - fast[j]); slow[j] += fmin(1, span / 5) * (y[j] - slow[j]); }
            fit_add(&sag, fast[1] - slow[1], fast[0] - slow[0]);
            if (slow[0] - fast[0] > worst_drop) { worst_drop = slow[0] - fast[0]; worst_v = fast[0]; worst_m = fast[1]; }
            off_v += vm - x[C_V];
            if (has_i) fit_add(&cur, ib, x[C_I]);
            double sum = 0, lo = 1e9;
            for (int k = 0; k < NM; k++) {
                double rpm = x[C_E + k] * to_rpm, model = s->m[k].w * 60 / (2 * PI), duty = (x[C_M + k] - 48) / 1999;
                sum += pow(rpm / 60, 2); lo = fmin(lo, rpm);
                if (rpm < 1000 || duty < c->idle + 0.02) continue;      /* at idle the air turns the props */
                int b = (int)fmin(BINS - 1, duty * BINS);
                double e = (model / rpm - 1) * 100;
                err[b][nb[b]] = e; meas[b][nb[b]++] = rpm; all[na++] = fabs(e);
            }
            if (has_acc && lo > 1000 && fabs(x[C_AZ] - 1) < 0.5 && hypot(x[C_GX], x[C_GY]) < 100) {
                n2[nn] = sum; ct[nn++] = x[C_AZ] * G0 / (c->rho * pow(s->D, 4) * sum);   /* Ct per kg of mass */
            }
        }
        fprintf(o, "%.6f", t);
        for (int k = 0; k < NM; k++) fprintf(o, ",%.0f", x[C_E + k] * to_rpm);
        for (int k = 0; k < NM; k++) fprintf(o, ",%.0f", s->m[k].w * 60 / (2 * PI));
        fprintf(o, ",%.2f,%.2f,%.2f,%.2f,%.3f\n", x[C_V], soc < 0 ? x[C_V] : vm, x[C_I], ib, x[C_AZ]);
    }
    if (!na || sag.n < 1) { fprintf(stderr, TR("%s: no flight in this log\n", "%s: у цьому лозі немає польоту\n"), path); goto done; }

    fprintf(f, TR("\n══════ dronesim: model against a real flight ══════\n%s, %.1f s\n", "\n══════ dronesim: модель проти реального польоту ══════\n%s, %.1f с\n"), path, r[n - 1].v[C_T] - r[0].v[C_T]);
    fputs(TR("\nMotor speed, same commands and same voltage as in the log\n  duty        samples   real rpm   model error, median (10%..90% of samples)\n",
             "\nОберти моторів, ті самі команди і напруга, що в лозі\n  шпаруватість   точок  реальні об/хв   похибка моделі, медіана (10%..90% точок)\n"), f);
    for (int b = 0; b < BINS; b++) {
        if (nb[b] < 100) continue;
        double lo = quantile(err[b], nb[b], 0.1), md = quantile(err[b], nb[b], 0.5), hi = quantile(err[b], nb[b], 0.9);
        fprintf(f, "  %3d-%3d%%  %9ld   %8.0f   %+6.1f%%   (%+.1f%% .. %+.1f%%)%s\n", b * 10, b * 10 + 10, nb[b], quantile(meas[b], nb[b], 0.5), md, lo, hi,
                fabs(md) > 10 ? TR("   <- OFF BY MORE THAN 10%", "   <- РОЗБІЖНІСТЬ БІЛЬШЕ 10%") : "");
    }
    fprintf(f, TR("  typical error over the whole log: %.1f%%\n", "  типова похибка за весь лог: %.1f%%\n"), quantile(all, na, 0.5));

    if (nn > 500) {
        /* keep the airborne part: on the ground the accelerometer also shows 1 g, at far lower rpm */
        double *tmp = malloc(nn * sizeof *tmp);
        if (tmp) {
            memcpy(tmp, n2, nn * sizeof *tmp);
            double floor2 = 0.4 * quantile(tmp, nn, 0.75);
            free(tmp);
            for (long i = 0; i < nn; i++) if (n2[i] > floor2) ct[nt++] = ct[i];
        }
        if (nt > 500) {
            double k = quantile(ct, nt, 0.5);
            fprintf(f, TR("\nThrust, from the accelerometer and rpm in level-ish flight\n"
                          "  the log only fixes Ct divided by mass: %.3f per kg\n"
                          "  with mass = %.3f kg from the config, Ct should be %.3f (config: %.3f)\n"
                          "  with Ct = %.3f from the config, the quad would weigh %.0f g\n",
                          "\nТяга, з акселерометра й обертів у спокійному польоті\n"
                          "  лог визначає лише Ct, поділений на масу: %.3f на кг\n"
                          "  з mass = %.3f кг з конфігу Ct має бути %.3f (у конфігу: %.3f)\n"
                          "  з Ct = %.3f з конфігу квад важив би %.0f г\n"), k, c->mass, k * c->mass, c->ct0, c->ct0, c->ct0 / k * 1000);
        }
    }
    fprintf(f, TR("\nBattery, using the model's current\n"
                  "  model voltage is off by %+.2f V on average\n"
                  "  deepest dip in the log: to %.2f V at a modelled %.0f A\n",
                  "\nБатарея, за струмом моделі\n"
                  "  напруга моделі в середньому відрізняється на %+.2f В\n"
                  "  найглибша просадка в лозі: до %.2f В при модельних %.0f А\n"), off_v / sag.n, worst_v, worst_m);
    /* without real current swings the slope is noise */
    if (sag.xx / sag.n - pow(sag.x / sag.n, 2) > 9)
        fprintf(f, TR("  sag suggests very roughly %.0f mΩ for pack and leads (config: %.0f mΩ)\n",
                      "  за просадкою батарея з дротами має дуже приблизно %.0f мОм (у конфігу: %.0f мОм)\n"), -fit_slope(&sag) * 1e3, rtot * 1e3);
    else fputs(TR("  flight too gentle to estimate pack resistance\n", "  політ занадто спокійний, щоб оцінити опір батареї\n"), f);
    if (has_i) {
        double b = fit_slope(&cur);
        fprintf(f, TR("  the quad's current sensor reads %+.1f A %+.2f x the model's current\n", "  датчик струму квада показує %+.1f А %+.2f x струм моделі\n"), (cur.y - b * cur.x) / cur.n, b);
    }
    ret = 0;
done:
    if (o && fclose(o)) { perror(out); ret = -1; }
    if (!ret) fprintf(f, TR("\nEverything over time: %s\n", "\nУсе за часом: %s\n"), out);
    for (int b = 0; b < BINS; b++) { free(err[b]); free(meas[b]); }
    free(all); free(n2); free(ct); free(r); sim_free(s);
    return ret;
}
