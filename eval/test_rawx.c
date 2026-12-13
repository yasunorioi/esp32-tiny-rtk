/* test_rawx.c : RAWX復号(io/ubx_rawx)を convbin の RINEX と差分検証するホストテスト
 *
 * 使い方: ./test_rawx <rover.ubx> <rover.obs>
 *   rover.ubx を UBX フレーム走査→RXM-RAWX を obs_t に復号し、
 *   同じ生データから convbin が作った rover.obs (RINEX, rinex.c で読む) と
 *   エポック対応させ、各衛星・各band の擬似距離P/位相L を突き合わせる。
 * 正しければ P は mm、L は ~1e-3 cycle 以下で一致するはず。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_sat.h"
#include "../io/ubx_rawx.h"
#include "rinex.h"

/* UBX チェックサム(Fletcher, class..payload) */
static int ubx_cksum_ok(const uint8_t *frame, int len) { /* frame=0xB5..payload末尾, len=本体長 */
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 6 + len; i++) { a += frame[i]; b += a; }  /* cls,id,lenlo,lenhi,payload */
    return a == frame[6 + len] && b == frame[7 + len];
}

static uint8_t *read_file(const char *path, long *n) {
    FILE *fp = fopen(path, "rb");
    if (!fp) return NULL;
    fseek(fp, 0, SEEK_END); *n = ftell(fp); fseek(fp, 0, SEEK_SET);
    uint8_t *buf = malloc(*n);
    if (buf && fread(buf, 1, *n, fp) != (size_t)*n) { free(buf); buf = NULL; }
    fclose(fp);
    return buf;
}

/* RINEX 側で sat を探す */
static const obsd_t *find_rsat(const obs_t *r, int sat) {
    for (int i = 0; i < r->n; i++) if (r->data[i].sat == sat) return &r->data[i];
    return NULL;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s rover.ubx rover.obs\n", argv[0]); return 2; }
    long nbuf;
    uint8_t *buf = read_file(argv[1], &nbuf);
    if (!buf) { fprintf(stderr, "cannot read %s\n", argv[1]); return 2; }

    robs_t ro;
    if (rinex_open_obs(argv[2], &ro)) { fprintf(stderr, "cannot open %s\n", argv[2]); return 2; }
    obs_t rin; int have_rin = rinex_read_epoch(&ro, &rin);

    static rawx_state_t st;
    memset(&st, 0, sizeof(st));

    /* 統計 */
    long epochs = 0, matched = 0;
    long nP = 0, nL = 0, badP = 0, badL = 0;
    double maxdP = 0, sumdP = 0, maxdL = 0, sumdL = 0;
    long u_only = 0, r_only = 0;         /* 片側のみに在った(sat,band)のP */
    const double TOLP = 0.05, TOLL = 0.01;

    for (long i = 0; i + 8 <= nbuf; ) {
        if (buf[i] != 0xB5 || buf[i+1] != 0x62) { i++; continue; }
        int len = buf[i+4] | (buf[i+5] << 8);
        if (i + 6 + len + 2 > nbuf) { i++; continue; }
        if (!ubx_cksum_ok(buf + i, len)) { i++; continue; }
        int cls = buf[i+2], id = buf[i+3];
        if (cls == 0x02 && id == 0x15) {           /* RXM-RAWX */
            obs_t u;
            if (ubx_decode_rawx(buf + i + 6, len, &u, &st) >= 0) {
                epochs++;
                /* RINEX を u.time まで進める(1Hz同期。eps=0.3s) */
                while (have_rin && gtime_diff(u.time, rin.time) > 0.3)
                    have_rin = rinex_read_epoch(&ro, &rin);
                if (have_rin && fabs(gtime_diff(u.time, rin.time)) <= 0.3) {
                    matched++;
                    /* u 側の各観測を RINEX と突合 */
                    for (int k = 0; k < u.n; k++) {
                        const obsd_t *du = &u.data[k];
                        const obsd_t *dr = find_rsat(&rin, du->sat);
                        for (int f = 0; f < NFREQ; f++) {
                            int up = du->P[f] != 0.0, rp = dr && dr->P[f] != 0.0;
                            if (up && rp) {
                                double d = fabs(du->P[f] - dr->P[f]);
                                nP++; sumdP += d; if (d > maxdP) maxdP = d; if (d > TOLP) badP++;
                            } else if (up != rp) u_only += (up && !rp), r_only += (!up && rp);
                            int ul = du->L[f] != 0.0, rl = dr && dr->L[f] != 0.0;
                            if (ul && rl) {
                                double d = fabs(du->L[f] - dr->L[f]);
                                nL++; sumdL += d; if (d > maxdL) maxdL = d; if (d > TOLL) badL++;
                            }
                        }
                    }
                    /* RINEX 側だけに在った sat の P も片側カウント */
                    for (int k = 0; k < rin.n; k++) {
                        if (!find_rsat(&u, rin.data[k].sat)) {
                            for (int f = 0; f < NFREQ; f++) if (rin.data[k].P[f] != 0.0) r_only++;
                        }
                    }
                    have_rin = rinex_read_epoch(&ro, &rin);
                }
            }
        }
        i += 6 + len + 2;
    }
    rinex_close_obs(&ro);
    free(buf);

    printf("RAWX frames decoded : %ld (epochs)\n", epochs);
    printf("epochs matched RINEX : %ld\n", matched);
    printf("P pairs  : %ld   max|dP|=%.4f m  mean=%.5f m  (>%.2fm: %ld)\n",
           nP, maxdP, nP ? sumdP / nP : 0, TOLP, badP);
    printf("L pairs  : %ld   max|dL|=%.5f cyc mean=%.6f cyc (>%.2f: %ld)\n",
           nL, maxdL, nL ? sumdL / nL : 0, TOLL, badL);
    printf("one-sided P : ubx-only=%ld  rinex-only=%ld\n", u_only, r_only);

    int ok = (matched > 0) && (nP > 0) && (badP == 0) && (badL == 0);
    printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
