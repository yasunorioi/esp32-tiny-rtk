#define _POSIX_C_SOURCE 199309L   /* clock_gettime/CLOCK_MONOTONIC (c99では要明示) */
/* eval_rtk.c : coreエンジンをRINEX実データで回し、RTKLIB真値と突き合わせる評価ドライバ
 *
 * 使い方:
 *   eval_rtk <rover.obs> <base.obs> <nav> <truthX> <truthY> <truthZ> [baseX baseY baseZ]
 * 真値はRTKLIB static解のFIX平均ECEF。base座標省略時はbase.obsのAPPROX POSITIONを使う。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

/* rtk_process 1回の所要時間計測(host, 単調時計) */
static double now_us(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec*1e6 + t.tv_nsec*1e-3;
}
#include "../core/rtk_types.h"
#include "../core/rtk_math.h"
#include "../core/rtk.h"
#include "rinex.h"

static ephstore_t store;
static obs_t base_epochs[400];
static int   nbase = 0;

int main(int argc, char **argv) {
    if (argc < 7) {
        fprintf(stderr, "usage: %s rover.obs base.obs nav truthX truthY truthZ [baseX baseY baseZ]\n", argv[0]);
        return 2;
    }
    const char *rover_path = argv[1], *base_path = argv[2], *nav_path = argv[3];
    double truth[3] = { atof(argv[4]), atof(argv[5]), atof(argv[6]) };

    if (rinex_read_nav(nav_path, &store) < 0) { fprintf(stderr, "nav読込失敗\n"); return 1; }
    printf("暦 %d 本読込\n", store.n);

    robs_t rov, bas;
    if (rinex_open_obs(rover_path, &rov) < 0) { fprintf(stderr, "rover.obs開けず\n"); return 1; }
    if (rinex_open_obs(base_path, &bas) < 0) { fprintf(stderr, "base.obs開けず\n"); return 1; }

    double basepos[3];
    if (argc >= 10) { basepos[0]=atof(argv[7]); basepos[1]=atof(argv[8]); basepos[2]=atof(argv[9]); }
    else { basepos[0]=bas.apprpos[0]; basepos[1]=bas.apprpos[1]; basepos[2]=bas.apprpos[2]; }
    printf("base ECEF: %.4f %.4f %.4f\n", basepos[0], basepos[1], basepos[2]);

    /* base全エポックをメモリへ */
    while (nbase < 400 && rinex_read_epoch(&bas, &base_epochs[nbase])) nbase++;
    printf("base %d エポック\n", nbase);

    double tpos[3]; ecef2pos(truth, tpos);

    rtkopt_t opt = rtk_default_opt();
    opt.navsys = SYS_GPS | SYS_GAL | SYS_QZS;   /* 既定はBeiDou除外 */
    if (getenv("BDS")) { opt.navsys |= SYS_BDS; printf("[BeiDou B1I 有効(IGSO/MEO, GEOは除外)]\n"); }
    opt.nfreq = getenv("NF") ? atoi(getenv("NF")) : NFREQ;  /* 使用周波数数(既定=全3周波)。NF=2で2周波比較 */
    printf("[nfreq=%d]\n", opt.nfreq);
    if (getenv("RTK_STATIC")) { opt.proc_pos = 1e-3; opt.dynamic = 0; printf("[静的モード proc_pos=%.0e]\n", opt.proc_pos); }
    if (getenv("RATIO_MIN")) { opt.ratio_min = atof(getenv("RATIO_MIN")); printf("[ratio_min=%.1f]\n", opt.ratio_min); }
    if (getenv("CSDET")) { opt.slip_gfmw = 1; printf("[GF/MWサイクルスリップ検出 有効]\n"); }
    if (getenv("HOLD")) { opt.hold_ar = atoi(getenv("HOLD")); printf("[FIXホールド hold_ar=%d]\n", opt.hold_ar); }
    int instant = getenv("INSTANT") ? 1 : 0;   /* 1=毎エポック再初期化(EKF履歴なし=瞬時fix評価) */
    if (instant) printf("[瞬時モード: 各エポックをEKF履歴なしで単独解(EWLカスケードの比較基準)]\n");
    rtk_t rtk; rtk_init(&rtk, &opt, basepos);

    /* ---- 実機replay用キャプチャ(CAPTURE=path)。navは1本だけ, obsは有効分のみ詰める ---- */
    FILE *cap = getenv("CAPTURE") ? fopen(getenv("CAPTURE"), "wb") : NULL;
    int capN = 0, capMax = getenv("CAPMAX") ? atoi(getenv("CAPMAX")) : 60;
    long capCountPos = 0;
    /* ---- REPEAT: 同一シーケンスを繰返しプロファイル用に長時間化 ---- */
    int REP = getenv("REPEAT") ? atoi(getenv("REPEAT")) : 1;
    int quiet = (REP > 1 || cap) ? 1 : 0;

    int nep=0, nfix=0, nflt=0, nsingle=0, nnone=0;
    double sumh2=0, sumv2=0, maxh=0, maxv=0;      /* FIXのENU誤差統計 */
    double fsumh2=0, fsumv2=0;                    /* FLOATのENU誤差統計 */
    int fixh_cnt=0;
    int nfalse=0;                                 /* 偽FIX(FIXなのに水平>5cm) */
    long nslip=0; int nslip_ep=0;                 /* GF/MW検出スリップ: 総数/検出エポック数 */
    double fx=0, fy=0, fz=0, fx2=0, fy2=0, fz2=0; /* FIX解の自己散布(真値非依存) */
    double tsum=0, tmax=0, tmin=1e18; long tn=0;  /* rtk_process 計時[µs] */

    obs_t rovobs;
    for (int rep = 0; rep < REP; rep++) {
      if (rep > 0) { rinex_close_obs(&rov); rinex_open_obs(rover_path, &rov); rtk_init(&rtk, &opt, basepos); }
      while (rinex_read_epoch(&rov, &rovobs)) {
        /* 同時刻のbaseエポックを探す(±0.5s) */
        int bi = -1;
        for (int i = 0; i < nbase; i++) {
            double dt = (base_epochs[i].time.week - rovobs.time.week)*604800.0
                      + (base_epochs[i].time.tow - rovobs.time.tow);
            if (fabs(dt) < 0.5) { bi = i; break; }
        }
        if (bi < 0) continue;
        nep++;

        nav_t nav; rinex_build_nav(&store, rovobs.time, &nav);

        /* replayキャプチャ: [magic][nav_t][int N] のあと, epochごとに
         *   [gtime rover.time][int n][obsd×n][gtime base.time][int n][obsd×n] */
        int capSkip = getenv("CAPSKIP") ? atoi(getenv("CAPSKIP")) : 0;
        if (cap && rep == 0 && nep > capSkip && capN < capMax) {
            if (capN == 0) {
                uint32_t magic = 0x52544B31u; /* "RTK1" */
                fwrite(&magic, 4, 1, cap);
                fwrite(&nav, sizeof(nav), 1, cap);
                capCountPos = ftell(cap); int z = 0; fwrite(&z, 4, 1, cap);
            }
            obs_t *bo = &base_epochs[bi];
            fwrite(&rovobs.time, sizeof(gtime_t), 1, cap); fwrite(&rovobs.n, 4, 1, cap);
            fwrite(rovobs.data, sizeof(obsd_t), rovobs.n, cap);
            fwrite(&bo->time, sizeof(gtime_t), 1, cap); fwrite(&bo->n, 4, 1, cap);
            fwrite(bo->data, sizeof(obsd_t), bo->n, cap);
            capN++;
        }

        if (instant) rtk_init(&rtk, &opt, basepos);   /* 履歴を毎回捨てる */
        double _t0 = now_us();
        int stat = rtk_process(&rtk, &rovobs, &base_epochs[bi], &nav);
        double _dt = now_us() - _t0;
        tsum += _dt; tn++;
        if (_dt > tmax) tmax = _dt;
        if (_dt < tmin) tmin = _dt;
        if (rtk.sol.nslip) { nslip += rtk.sol.nslip; nslip_ep++; }

        double d[3] = { rtk.sol.rr[0]-truth[0], rtk.sol.rr[1]-truth[1], rtk.sol.rr[2]-truth[2] };
        double enu[3]; ecef2enu(tpos, d, enu);
        double herr = sqrt(enu[0]*enu[0]+enu[1]*enu[1]);
        double verr = fabs(enu[2]);

        if (stat == SOLQ_FIX) {
            nfix++; sumh2 += herr*herr; sumv2 += verr*verr; fixh_cnt++;
            if (herr > maxh) maxh = herr;
            if (verr > maxv) maxv = verr;
            if (herr > 0.05) { nfalse++;          /* 偽FIX候補 */
                if (!quiet) printf("  [偽FIX] ep%03d ns(fix)=%d ratio=%.1f H=%.3f V=%.3f\n",
                       nep, rtk.sol.ns, rtk.sol.ratio, herr, verr); }
            /* 真値からの偏差(小さい値)で累積し桁落ちを回避 */
            fx+=d[0]; fy+=d[1]; fz+=d[2];
            fx2+=d[0]*d[0]; fy2+=d[1]*d[1]; fz2+=d[2]*d[2];
        }
        else if (stat == SOLQ_FLOAT)  { nflt++;  fsumh2+=herr*herr; fsumv2+=verr*verr; }
        else if (stat == SOLQ_SINGLE) { nsingle++; }
        else                          { nnone++; }

        if (!quiet && (nep <= 5 || nep%50 == 0))
            printf("  ep%03d stat=%d ns=%2d ratio=%5.1f  E=%+.3f N=%+.3f U=%+.3f  H=%.3f V=%.3f\n",
                   nep, stat, rtk.sol.ns, rtk.sol.ratio, enu[0], enu[1], enu[2], herr, verr);
      }
    }
    rinex_close_obs(&rov); rinex_close_obs(&bas);
    if (cap) { fseek(cap, capCountPos, SEEK_SET); fwrite(&capN, 4, 1, cap); fclose(cap);
               printf("[CAPTURE] %d エポックを書き出し\n", capN); }

    printf("\n==== 計時 (rtk_process 1回, host) ====\n");
    if (tn) printf("エポック %ld : 平均 %.1f µs  最小 %.1f µs  最大 %.1f µs  (合計 %.2f ms)\n",
                   tn, tsum/tn, tmin, tmax, tsum/1e3);

    printf("\n==== 評価結果 (対RTKLIB真値) ====\n");
    printf("エポック総数 %d : FIX %d (%.1f%%)  FLOAT %d  SINGLE %d  NONE %d\n",
           nep, nfix, 100.0*nfix/(nep?nep:1), nflt, nsingle, nnone);
    printf("GF/MWスリップ検出: %ld件 (%d エポック)\n", nslip, nslip_ep);
    if (fixh_cnt) {
        printf("FIX   : 水平RMS=%.3f m  鉛直RMS=%.3f m  水平最大=%.3f m  鉛直最大=%.3f m\n",
               sqrt(sumh2/fixh_cnt), sqrt(sumv2/fixh_cnt), maxh, maxv);
        printf("FIX信頼: 偽FIX(水平>5cm)=%d/%d  ", nfalse, nfix);
        /* FIX解の自己散布(静止設置なら真値非依存の整合性指標) */
        double mx=fx/nfix, my=fy/nfix, mz=fz/nfix;
        double sx=sqrt(fx2/nfix-mx*mx), sy=sqrt(fy2/nfix-my*my), sz=sqrt(fz2/nfix-mz*mz);
        printf("自己散布3D-std=%.4f m (X%.4f Y%.4f Z%.4f)\n", sqrt(sx*sx+sy*sy+sz*sz), sx,sy,sz);
        printf("自作エンジン平均FIX ECEF: %.4f %.4f %.4f\n", truth[0]+mx, truth[1]+my, truth[2]+mz);
    }
    if (nflt) {
        printf("FLOAT : 水平RMS=%.3f m  鉛直RMS=%.3f m\n",
               sqrt(fsumh2/nflt), sqrt(fsumv2/nflt));
    }
    return 0;
}
