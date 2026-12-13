/* test_rtcmnav.c : RTCM暦復号(io/rtcm_nav)を convbin の RINEX NAV と差分検証
 *
 * 使い方: ./test_rtcmnav <base.rtcm3> <base.nav>
 *   base.rtcm3 の 1019/1044/1046 を eph_t に復号し、同じ生データから convbin が作った
 *   base.nav(RINEX, rinex.c)の同一sat・最近toe の暦と衛星位置(eph2pos)で突合。
 *   正しければ位置 < mm、toe週/秒 厳密一致。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_sat.h"
#include "../io/rtcm_nav.h"
#include "../io/bits.h"
#include "rinex.h"

static uint8_t *rf(const char*p,long*n){FILE*f=fopen(p,"rb");if(!f)return 0;fseek(f,0,SEEK_END);*n=ftell(f);fseek(f,0,SEEK_SET);uint8_t*b=malloc(*n);if(b&&fread(b,1,*n,f)!=(size_t)*n){free(b);b=0;}fclose(f);return b;}

static const eph_t *find_reph(const ephstore_t *es, int sat, gtime_t t, double *dt_out) {
    const eph_t *best = NULL; double bd = 1e18;
    for (int i = 0; i < es->n; i++) {
        if (es->eph[i].sat != sat) continue;
        double dt = fabs(gtime_diff(t, es->eph[i].toe));
        if (dt < bd) { bd = dt; best = &es->eph[i]; }
    }
    if (dt_out) *dt_out = bd;
    return best;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s base.rtcm3 base.nav\n", argv[0]); return 2; }
    long nb; uint8_t *buf = rf(argv[1], &nb); if (!buf) { fprintf(stderr,"read err\n"); return 2; }
    static ephstore_t es;
    if (rinex_read_nav(argv[2], &es)) { fprintf(stderr, "cannot read %s\n", argv[2]); return 2; }
    static nav_t nav; memset(&nav, 0, sizeof(nav));

    long ndec=0, nmatch=0, norinex=0, bad_week=0, bad_toe=0;
    double maxpos=0, maxdts=0;
    int seen[4]={0,0,0,0};
    for (long i = 0; i + 6 < nb; ) {
        if (buf[i] != 0xD3) { i++; continue; }
        int len = ((buf[i+1]&0x03)<<8)|buf[i+2]; if (i+3+len+3 > nb) { i++; continue; }
        uint32_t c = crc24q(buf+i, 3+len);
        uint32_t rc = ((uint32_t)buf[i+3+len]<<16)|((uint32_t)buf[i+3+len+1]<<8)|buf[i+3+len+2];
        if (c != rc) { i++; continue; }
        const uint8_t *fr = buf+i; int flen = 3+len+3;
        eph_t de; int sat = rtcm_decode_eph(fr, flen, &de);
        if (sat > 0) {
            nav.eph[sat-1] = de;
            ndec++;
            int prn, sy = satsys(sat, &prn);
            if (sy==SYS_GPS) seen[0]=1; else if (sy==SYS_GAL) seen[1]=1; else if (sy==SYS_QZS) seen[2]=1;
            const eph_t *e = &nav.eph[sat-1];
            double dt; const eph_t *r = find_reph(&es, sat, e->toe, &dt);
            if (!r || dt > 1.0) { norinex++; i += flen; continue; }
            nmatch++;
            if (e->toe.week != r->toe.week) bad_week++;
            if (fabs(e->toe.tow - r->toe.tow) > 1e-6) bad_toe++;
            double rs_u[3], rs_r[3], du, dr;
            if (eph2pos(e, e->toe, rs_u, &du)==0 && eph2pos(r, e->toe, rs_r, &dr)==0) {
                double d = sqrt((rs_u[0]-rs_r[0])*(rs_u[0]-rs_r[0])+(rs_u[1]-rs_r[1])*(rs_u[1]-rs_r[1])+(rs_u[2]-rs_r[2])*(rs_u[2]-rs_r[2]));
                if (d > maxpos) maxpos = d;
                if (fabs(du-dr) > maxdts) maxdts = fabs(du-dr);
            }
        }
        i += flen;
    }
    free(buf);
    printf("eph decoded        : %ld\n", ndec);
    printf("matched RINEX NAV  : %ld  (no-rinex %ld)\n", nmatch, norinex);
    printf("sys covered        : GPS=%d GAL=%d QZS=%d\n", seen[0], seen[1], seen[2]);
    printf("exact mismatch     : week=%ld toe=%ld\n", bad_week, bad_toe);
    printf("max sat pos diff   : %.4f m\n", maxpos);
    printf("max sat clk diff   : %.3e s\n", maxdts);
    int ok = (nmatch>0) && !bad_week && !bad_toe && maxpos<0.01 && maxdts<1e-9;
    printf("%s\n", ok?"PASS":"FAIL");
    return ok?0:1;
}
