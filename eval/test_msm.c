/* test_msm.c : MSM4復号(io/rtcm_msm)を convbin の 基準局RINEX と差分検証
 *
 * 使い方: ./test_msm <base.rtcm3> <base.obs>
 *   base.rtcm3 を RTCM3 フレーム走査(CRC24Q検証)→ MSM4(1074/1094/1114)を obs_t に復号、
 *   1005/1006 → 基準局ECEF。同じ生データから convbin が作った base.obs(RINEX)と
 *   エポック対応させ各衛星・各band の P/L を突き合わせ、ECEF は APPROX POSITION と比較。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_sat.h"
#include "../io/rtcm_msm.h"
#include "../io/bits.h"
#include "rinex.h"

static uint8_t *read_file(const char *path, long *n) {
    FILE *fp = fopen(path, "rb"); if (!fp) return NULL;
    fseek(fp, 0, SEEK_END); *n = ftell(fp); fseek(fp, 0, SEEK_SET);
    uint8_t *b = malloc(*n);
    if (b && fread(b, 1, *n, fp) != (size_t)*n) { free(b); b = NULL; }
    fclose(fp); return b;
}
static const obsd_t *find_rsat(const obs_t *r, int sat) {
    for (int i = 0; i < r->n; i++) if (r->data[i].sat == sat) return &r->data[i];
    return NULL;
}

/* 1 MSM epoch(out) を RINEX(rin)と突合して統計更新 */
static void cmp_epoch(const obs_t *u, robs_t *ro, obs_t *rin, int *have,
                      long *matched, long *nP, long *nL, long *badP, long *badL,
                      double *maxdP, double *maxdL, long *u_only, long *r_only) {
    const double TOLP = 0.05, TOLL = 0.01;
    while (*have && gtime_diff(u->time, rin->time) > 0.3) *have = rinex_read_epoch(ro, rin);
    if (!*have || fabs(gtime_diff(u->time, rin->time)) > 0.3) return;
    (*matched)++;
    for (int k = 0; k < u->n; k++) {
        const obsd_t *du = &u->data[k];
        const obsd_t *dr = find_rsat(rin, du->sat);
        for (int f = 0; f < NFREQ; f++) {
            int up = du->P[f] != 0.0, rp = dr && dr->P[f] != 0.0;
            if (up && rp) { double d = fabs(du->P[f]-dr->P[f]); (*nP)++; if (d>*maxdP)*maxdP=d; if (d>TOLP)(*badP)++; }
            else if (up != rp) { if (up) (*u_only)++; else (*r_only)++; }
            int ul = du->L[f] != 0.0, rl = dr && dr->L[f] != 0.0;
            if (ul && rl) { double d = fabs(du->L[f]-dr->L[f]); (*nL)++; if (d>*maxdL)*maxdL=d; if (d>TOLL)(*badL)++; }
        }
    }
    *have = rinex_read_epoch(ro, rin);
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s base.rtcm3 base.obs\n", argv[0]); return 2; }
    long nbuf; uint8_t *buf = read_file(argv[1], &nbuf);
    if (!buf) { fprintf(stderr, "cannot read %s\n", argv[1]); return 2; }

    robs_t ro;
    if (rinex_open_obs(argv[2], &ro)) { fprintf(stderr, "cannot open %s\n", argv[2]); return 2; }
    obs_t rin; int have = rinex_read_epoch(&ro, &rin);
    if (!have) { fprintf(stderr, "no epoch in %s\n", argv[2]); return 2; }
    gtime_t ref = rin.time;                 /* 週解決の基準(RINEX先頭epoch) */

    rtcm_obs_t st; memset(&st, 0, sizeof(st));
    double ecef[3] = {0,0,0}; int have_ecef = 0;
    long frames = 0, crcerr = 0, matched = 0;
    long nP = 0, nL = 0, badP = 0, badL = 0, u_only = 0, r_only = 0;
    double maxdP = 0, maxdL = 0;

    for (long i = 0; i + 3 <= nbuf; ) {
        if (buf[i] != 0xD3) { i++; continue; }
        int len = ((buf[i+1] & 0x03) << 8) | buf[i+2];
        if (i + 3 + len + 3 > nbuf) { i++; continue; }
        uint32_t c = crc24q(buf + i, 3 + len);
        uint32_t rc = ((uint32_t)buf[i+3+len]<<16)|((uint32_t)buf[i+3+len+1]<<8)|buf[i+3+len+2];
        if (c != rc) { crcerr++; i++; continue; }
        frames++;
        const uint8_t *fr = buf + i; int flen = 3 + len + 3;
        int type = getbitu(fr, 24, 12);
        if (type == 1005 || type == 1006) {
            if (rtcm_decode_sta(fr, flen, ecef)) have_ecef = 1;
        } else {
            obs_t out;
            if (rtcm_decode_msm4(fr, flen, ref, &st, &out) == 1)
                cmp_epoch(&out, &ro, &rin, &have, &matched, &nP, &nL, &badP, &badL, &maxdP, &maxdL, &u_only, &r_only);
        }
        i += flen;
    }
    if (st.have)   /* 最後の未emit epoch */
        cmp_epoch(&st.obs, &ro, &rin, &have, &matched, &nP, &nL, &badP, &badL, &maxdP, &maxdL, &u_only, &r_only);
    rinex_close_obs(&ro);
    free(buf);

    printf("RTCM frames (CRC ok)  : %ld   (crcErr %ld)\n", frames, crcerr);
    printf("epochs matched RINEX  : %ld\n", matched);
    printf("P pairs : %ld  max|dP|=%.4f m  (>0.05m: %ld)\n", nP, maxdP, badP);
    printf("L pairs : %ld  max|dL|=%.5f cyc (>0.01: %ld)\n", nL, maxdL, badL);
    printf("one-sided P : msm-only=%ld  rinex-only=%ld\n", u_only, r_only);
    if (have_ecef) {
        printf("base ECEF (1005/6)    : %.4f %.4f %.4f\n", ecef[0], ecef[1], ecef[2]);
        printf("RINEX APPROX POS      : %.4f %.4f %.4f\n", ro.apprpos[0], ro.apprpos[1], ro.apprpos[2]);
        printf("  dECEF |Δ|           : %.4f m\n",
               sqrt((ecef[0]-ro.apprpos[0])*(ecef[0]-ro.apprpos[0])+
                    (ecef[1]-ro.apprpos[1])*(ecef[1]-ro.apprpos[1])+
                    (ecef[2]-ro.apprpos[2])*(ecef[2]-ro.apprpos[2])));
    }
    int ecef_ok = have_ecef &&
        fabs(ecef[0]-ro.apprpos[0])<0.01 && fabs(ecef[1]-ro.apprpos[1])<0.01 && fabs(ecef[2]-ro.apprpos[2])<0.01;
    int ok = (matched > 0) && (nP > 0) && !badP && !badL && ecef_ok;
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
