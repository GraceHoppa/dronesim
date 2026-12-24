/* Browser side of the core: a flat interface that JavaScript can call. */
#include "sim.h"
#include "shim.h"

#define JS(name) __attribute__((import_module("env"), import_name(name)))
#define EXPORT(name) __attribute__((export_name(name)))

/* ── libc pieces ── */
JS("format") void js_format(char *buf, size_t n, const char *fmt, va_list ap);
int vsnprintf(char *b, size_t n, const char *fmt, va_list ap) { js_format(b, n, fmt, ap); return 0; }
int snprintf(char *b, size_t n, const char *fmt, ...) { va_list ap; va_start(ap, fmt); js_format(b, n, fmt, ap); va_end(ap); return 0; }
int fprintf(FILE *f, const char *fmt, ...) { (void)f; (void)fmt; return 0; }
int fputs(const char *s, FILE *f) { (void)s; (void)f; return 0; }
void *memset(void *d, int c, size_t n) { char *p = d; while (n--) *p++ = (char)c; return d; }
void *memcpy(void *d, const void *s, size_t n) { char *p = d; const char *q = s; while (n--) *p++ = *q++; return d; }
size_t strlen(const char *s) { size_t n = 0; while (s[n]) n++; return n; }
int strcmp(const char *a, const char *b) { while (*a && *a == *b) a++, b++; return (unsigned char)*a - (unsigned char)*b; }
char *strcpy(char *d, const char *s) { char *p = d; while ((*p++ = *s++)) {} return d; }
double fmin(double a, double b) { return a < b ? a : b; }
double fmax(double a, double b) { return a > b ? a : b; }

/* the core only ever allocates whole Sims: the live one and a short-lived one for the bench */
static Sim pool[2]; static int used[2];
void *calloc(size_t n, size_t size) {
    for (int i = 0; i < 2; i++) if (!used[i] && n * size <= sizeof *pool) { used[i] = 1; return memset(&pool[i], 0, sizeof *pool); }
    return NULL;
}
void free(void *p) { for (int i = 0; i < 2; i++) if (p == &pool[i]) used[i] = 0; }

/* ── interface ── */
static Cfg cfg; static Sim *sim; static int strapped;
static ReportRow rows[64]; static double state[64]; static BenchRow bench[10]; static double bench_out[2];

EXPORT("defaults") void w_defaults(void) { cfg_defaults(&cfg); }
EXPORT("lang") void w_lang(int l) { sim_lang = l; }
EXPORT("field_count") int w_field_count(void) { int n; cfg_fields(&n); return n; }
static const CfgField *field(int i) { int n; return cfg_fields(&n) + i; }
EXPORT("field_text") const char *w_field_text(int i, int what) {
    const CfgField *f = field(i);
    return what == 0 ? f->key : what == 1 ? f->label[sim_lang] : what == 2 ? f->unit : what == 3 ? f->help[sim_lang] : cfg_group_name(f->group);
}
EXPORT("field_n") int w_field_n(int i) { return field(i)->n; }
EXPORT("field_lo") double w_field_lo(int i) { return field(i)->lo; }
EXPORT("field_hi") double w_field_hi(int i) { return field(i)->hi; }
EXPORT("get") double w_get(int i, int j) { return cfg_field_ptr(&cfg, field(i))[j]; }
EXPORT("set") void w_set(int i, int j, double v) { cfg_field_ptr(&cfg, field(i))[j] = v; }

/* power up; strap = 1 holds the frame still, like on a thrust stand */
EXPORT("power_up") void w_power_up(int strap) {
    strapped = strap;
    cfg.nev = 1; cfg.ev[0] = (Event){0, 0, EV_GOTO, {0, 0, 2, 0, 0}};
    if (!sim) sim = sim_new(&cfg); else sim_reset(sim, &cfg);
    sim->ignore_crash = 1;
    if (strap) sim->pos[2] = 2;
}
EXPORT("sticks") void w_sticks(int manual, double roll, double pitch, double yaw, double thr) {
    sim->pilot_mode = manual ? PILOT_MANUAL : PILOT_AUTO;
    sim->manual_sticks[0] = roll; sim->manual_sticks[1] = pitch; sim->manual_sticks[2] = yaw; sim->manual_sticks[3] = thr;
}
EXPORT("run") int w_run(int steps) {
    if (!strapped) return sim_step(sim, steps);
    while (steps > 0) {
        int n = steps < 20 ? steps : 20;
        if (!sim_step(sim, n)) return 0;
        steps -= n;
        for (int a = 0; a < 3; a++) sim->pos[a] = a == 2 ? 2 : 0, sim->vel[a] = sim->w[a] = sim->iterm[a] = 0;
        sim->q[0] = 1; sim->q[1] = sim->q[2] = sim->q[3] = 0;
    }
    return 1;
}
EXPORT("state") const double *w_state(void) {
    const Sim *s = sim; double *o = state;
    *o++ = sim_time(s);
    for (int i = 0; i < 3; i++) *o++ = s->pos[i];
    for (int i = 0; i < 4; i++) *o++ = s->q[i];
    *o++ = s->vbus; *o++ = s->vbatt; *o++ = s->ibatt; *o++ = s->soc; *o++ = s->tbatt; *o++ = s->p_lead; *o++ = s->st.crash;
    for (int i = 0; i < NM; i++) {
        const Motor *m = &s->m[i];
        *o++ = m->w * 60 / 6.283185307179586; *o++ = m->i; *o++ = m->T; *o++ = m->temp; *o++ = m->tesc; *o++ = m->vds_pk; *o++ = m->duty; *o++ = m->p_esc;
    }
    return state;
}
EXPORT("report") int w_report(void) { return sim_report(sim, rows, 64); }
EXPORT("row_text") const char *w_row_text(int i, int what) { return what == 0 ? rows[i].section : what == 1 ? rows[i].name : what == 2 ? rows[i].text : rows[i].unit; }
EXPORT("row_num") double w_row_num(int i, int what) { return what == 0 ? rows[i].value : what == 1 ? rows[i].warn : what == 2 ? rows[i].limit : rows[i].status; }
EXPORT("bench") const double *w_bench(void) { sim_bench(&cfg, bench, 10, &bench_out[0], &bench_out[1]); return bench_out; }
