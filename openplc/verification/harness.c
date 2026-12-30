/* Accelerated run of the iec2c output (same C code the editor's simulator runs).
   usage: harness <scenario.txt> <out.csv>
   scenario lines: <time_s> <VAR> <value>   (applied when sim time reaches time_s)
                   <time_s> END
   one scan = 100 ms of simulated time; CSV row every 1 s. */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "iec_std_lib.h"
#include "POUS.h"

TIME __CURRENT_TIME;
BOOL __DEBUG;
extern FANCOOLING RES0__INSTANCE0;
void config_init__(void);
void config_run__(unsigned long tick);
#define I RES0__INSTANCE0

static int set_var(const char *n, double v) {
#define R_(x) if (!strcmp(n, #x)) { I.x.value = (REAL)v; return 1; }
#define B_(x) if (!strcmp(n, #x)) { I.x.value = v != 0; return 1; }
#define N_(x) if (!strcmp(n, #x)) { I.x.value = (INT)v; return 1; }
    N_(MODE) R_(HEATER_PCT) R_(SP_OFFSET) R_(T_SAFE) R_(MANUAL_FAN) B_(SPLIT_EN)
    return 0;
}

int main(int argc, char **argv) {
    FILE *sc = fopen(argv[1], "r"), *out = fopen(argv[2], "w");
    double ev_t[200]; char ev_n[200][32]; double ev_v[200]; int ne = 0, k = 0;
    double t_end = 0;
    char line[256];
    while (fgets(line, sizeof line, sc)) {
        double t, v; char n[32];
        int c = sscanf(line, "%lf %31s %lf", &t, n, &v);
        if (c == 2 && !strcmp(n, "END")) t_end = t;
        else if (c == 3) { ev_t[ne] = t; strcpy(ev_n[ne], n); ev_v[ne] = v; ne++; }
    }
    config_init__();
    fprintf(out, "t,MODE,T_BLK,SP,N_REF,N_FF,PID_T,FAN_DUTY,FAN_ON,BURST,ALARM,HEATER_ON,PID_N,N_MEAS,N_CMD,SAT,OUT_AUTO,IN_AUTO,SAT_N\n");
    unsigned long tick;
    for (tick = 0; tick <= (unsigned long)(t_end * 10 + 0.5); tick++) {
        double t = tick / 10.0;
        while (k < ne && ev_t[k] <= t + 1e-9) {
            if (!set_var(ev_n[k], ev_v[k])) { fprintf(stderr, "unknown var %s\n", ev_n[k]); return 1; }
            k++;
        }
        __CURRENT_TIME.tv_sec = tick / 10;
        __CURRENT_TIME.tv_nsec = (tick % 10) * 100000000L;
        config_run__(tick);
        if (tick % 10 == 0)
            fprintf(out, "%.1f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%.4f,%.4f,%.4f,%d,%d,%d,%d\n", t,
                    I.MODE.value, I.T_BLK.value, I.SP.value, I.N_REF.value, I.N_FF.value, I.PID_T.value,
                    I.FAN_DUTY.value, I.FAN_ON.value, I.BURST.value, I.ALARM.value, I.HEATER_ON.value,
                    I.PID_N.value, I.N_MEAS.value, I.N_CMD.value, I.SAT.value, I.OUT_AUTO.value, I.IN_AUTO.value, I.SAT_N.value);
    }
    fclose(out);
    return 0;
}
