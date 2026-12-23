/* Command line program: scenario flight with a load report, the thrust bench, or a log replay. */
#include "sim.h"
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv) {
    static Cfg c;
    static char err[4096];
    const char *ini = NULL, *out = NULL, *log = NULL;
    double acc_1g = 2048;
    int bench = 0, bad = 0;
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        int more = i + 1 < argc;
        if (!strcmp(a, "--bench")) bench = 1;
        else if (!strcmp(a, "--out") && more) out = argv[++i];
        else if (!strcmp(a, "--replay") && more) log = argv[++i];
        else if (!strcmp(a, "--acc-1g") && more) acc_1g = atof(argv[++i]);
        else if (!strcmp(a, "--lang") && more) sim_lang = !strcmp(argv[++i], "uk") ? LANG_UK : LANG_EN;
        else if (*a != '-' && !ini) ini = a;
        else bad = 1;
    }
    if (!ini || bad || acc_1g <= 0) {
        fprintf(stderr, "usage: %s config.ini [--bench | --replay blackbox.csv [--acc-1g 2048]] [--out file.csv] [--lang en|uk]\n", argv[0]);
        return 1;
    }
    cfg_defaults(&c);
    if (cfg_load(&c, ini, err, sizeof err)) { perror(ini); return 1; }
    fputs(err, stderr);
    if (log) return replay_run(&c, log, out ? out : "replay.csv", acc_1g, stdout) ? 1 : 0;
    if (out) snprintf(c.log_path, sizeof c.log_path, "%s", out);
    if (bench) { sim_print_bench(&c, stdout); return 0; }

    Sim *s = sim_new(&c);
    if (!s) { perror("sim_new"); return 1; }
    if (!(s->log = fopen(c.log_path, "w"))) { perror(c.log_path); return 1; }
    sim_log_header(s->log);
    while (sim_step(s, 100000)) {}
    if (fclose(s->log)) { perror(c.log_path); return 1; }
    sim_print_report(s, stdout);
    printf(TR("\nEverything over time: %s  (plots: python3 plot.py %s)\n", "\nУсе за часом: %s  (графіки: python3 plot.py %s)\n"), c.log_path, c.log_path);
    sim_free(s);
    return 0;
}
