/* test_sfrbx.c : SFRBX復号(io/ubx_sfrbx)を convbin の RINEX NAV と差分検証
 *
 * 使い方: ./test_sfrbx <rover.ubx> <rover.nav>
 *   rover.ubx を UBX フレーム走査→RXM-SFRBX を eph_t に復号(nav_t に蓄積)。
 *   暦が1衛星分揃うたび、同じ生データから convbin が作った rover.nav(RINEX, rinex.c)の
 *   同一sat・最近toe の暦と突き合わせる。衛星位置(eph2pos)で全軌道要素を畳んで比較し、
 *   toe週/toe秒/iode は厳密一致を要求。正しければ位置 < mm, dts < ns で一致するはず。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_sat.h"
#include "../io/ubx_sfrbx.h"
#include "rinex.h"

static int ubx_cksum_ok(const uint8_t *f, int len) {
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a += f[i]; b += a; }
    return a == f[6 + len] && b == f[7 + len];
}
static uint8_t *read_file(const char *path, long *n) {
    FILE *fp = fopen(path, "rb"); if (!fp) return NULL;
    fseek(fp, 0, SEEK_END); *n = ftell(fp); fseek(fp, 0, SEEK_SET);
    uint8_t *b = malloc(*n);
    if (b && fread(b, 1, *n, fp) != (size_t)*n) { free(b); b = NULL; }
    fclose(fp); return b;
}

/* ephstore から sat が一致し toe が t に最も近い暦を返す */
static const eph_t *find_reph(const ephstore_t *es, int sat, gtime_t t, double *dt_out) {
    const eph_t *best = NULL; double best_dt = 1e18;
    for (int i = 0; i < es->n; i++) {
        if (es->eph[i].sat != sat) continue;
        double dt = fabs(gtime_diff(t, es->eph[i].toe));
        if (dt < best_dt) { best_dt = dt; best = &es->eph[i]; }
    }
    if (dt_out) *dt_out = best_dt;
    return best;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s rover.ubx rover.nav\n", argv[0]); return 2; }
    long nbuf; uint8_t *buf = read_file(argv[1], &nbuf);
    if (!buf) { fprintf(stderr, "cannot read %s\n", argv[1]); return 2; }

    static ephstore_t es;
    if (rinex_read_nav(argv[2], &es)) { fprintf(stderr, "cannot read %s\n", argv[2]); return 2; }

    static nav_t nav; memset(&nav, 0, sizeof(nav));
    static sfrbx_state_t st; memset(&st, 0, sizeof(st));

    long ndec = 0, nmatch = 0, no_rinex = 0;
    long bad_week = 0, bad_toe = 0, bad_iode = 0;
    double maxpos = 0, maxdts = 0;
    int seen_sys[4] = {0,0,0,0};   /* G,E,J 復号できた衛星種別 */

    for (long i = 0; i + 8 <= nbuf; ) {
        if (buf[i] != 0xB5 || buf[i+1] != 0x62) { i++; continue; }
        int len = buf[i+4] | (buf[i+5] << 8);
        if (i + 8 + len > nbuf) { i++; continue; }
        if (!ubx_cksum_ok(buf + i, len)) { i++; continue; }
        if (buf[i+2] == 0x02 && buf[i+3] == 0x13) {          /* RXM-SFRBX */
            int sat = ubx_decode_sfrbx(buf + i + 6, len, &nav, &st);
            if (sat > 0) {
                ndec++;
                const eph_t *e = &nav.eph[sat-1];
                int prn, sys = satsys(sat, &prn);
                if (sys==SYS_GPS) seen_sys[0]=1; else if (sys==SYS_GAL) seen_sys[1]=1;
                else if (sys==SYS_QZS) seen_sys[2]=1;

                double dt; const eph_t *r = find_reph(&es, sat, e->toe, &dt);
                if (!r || dt > 1.0) { no_rinex++; i += 8 + len; continue; }
                nmatch++;
                if (e->toe.week != r->toe.week) bad_week++;
                if (fabs(e->toe.tow - r->toe.tow) > 1e-6) bad_toe++;
                if (e->iode != r->iode) bad_iode++;
                /* 衛星位置/時計で全軌道要素を畳んで比較(t=我々のtoe) */
                double rs_u[3], rs_r[3], dts_u, dts_r;
                if (eph2pos(e, e->toe, rs_u, &dts_u)==0 && eph2pos(r, e->toe, rs_r, &dts_r)==0) {
                    double d = sqrt((rs_u[0]-rs_r[0])*(rs_u[0]-rs_r[0]) +
                                    (rs_u[1]-rs_r[1])*(rs_u[1]-rs_r[1]) +
                                    (rs_u[2]-rs_r[2])*(rs_u[2]-rs_r[2]));
                    if (d > maxpos) maxpos = d;
                    double dd = fabs(dts_u - dts_r);
                    if (dd > maxdts) maxdts = dd;
                }
            }
        }
        i += 8 + len;
    }
    free(buf);

    printf("eph decoded (完成数)   : %ld\n", ndec);
    printf("matched RINEX         : %ld   (no-rinex: %ld)\n", nmatch, no_rinex);
    printf("sys covered           : GPS=%d GAL=%d QZS=%d\n", seen_sys[0], seen_sys[1], seen_sys[2]);
    printf("exact mismatch        : week=%ld toe=%ld iode=%ld\n", bad_week, bad_toe, bad_iode);
    printf("max sat pos diff      : %.4f m\n", maxpos);
    printf("max sat clock diff    : %.3e s\n", maxdts);

    int ok = (nmatch > 0) && !bad_week && !bad_toe && !bad_iode &&
             (maxpos < 0.01) && (maxdts < 1e-9);
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
