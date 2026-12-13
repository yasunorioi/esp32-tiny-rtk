/* rtk.c : RTKエンジン本体 (時間相関EKF版)
 *
 * 状態 x = [rover ECEF 3] + [単一差分アンビ B^s (衛星×周波数, cycle)]
 *   DDではなくSDを状態に持つ → 参照衛星が変わっても状態変換不要
 *   (DDは観測更新時に B^s - B^ref で合成)。アンビはプロセスノイズ≈0で保持・先鋭化。
 *
 * 1エポックの流れ:
 *   SPP(未初期化時)→共通衛星/参照衛星(ヒステリシス)→状態を現集合にリマップ
 *   (継続衛星は値/共分散引継、新規/スリップ=LLIは再初期化)→EKF時間更新→DD観測更新
 *   →フロート位置出力→SD→DD変換し整数化を試行(丸め; LAMBDAはTODO)→FIXなら位置再解
 *
 * TODO(研究): LAMBDA整数解、DD観測の非対角共分散、対流圏/電離層、BeiDou時系、
 *   ESP32向けメモリ/精度削減(現状の大きな静的行列バッファとdoubleは暫定)。
 */
#include <math.h>
#include <string.h>
#ifdef CS_DEBUG
#include <stdio.h>
#endif
#include "rtk_types.h"
#include "rtk_math.h"
#include "rtk_sat.h"
#include "rtk_obs.h"
#include "rtk_amb.h"
#include "rtk.h"

#define INITVAR_POS 900.0    /* 位置初期分散 (30m)^2 */
#define INITVAR_AMB 900.0    /* SDアンビ初期分散 (30cycle)^2 */
#define MR          (2*MAXAMB)
#ifndef MIN_FIXDD
#define MIN_FIXDD   8        /* 部分アンビ解決で残す最小DD数。小さすぎる部分集合は冗長度不足で
                              * 誤整数がratio検定を通りうる(初期エポックで実測)。8=冗長度5で安全。-Dで調律 */
#endif
#ifndef FIX_RESID_MAX
#define FIX_RESID_MAX 0.02   /* fix後検証: 固定DDの位相残差RMS上限[m]。超えたら誤fixとして棄却(偽FIX防止)。-Dで調律 */
#endif
/* ---- GF/MW サイクルスリップ検出の閾値(LLIを補完する独立検出) ---- */
#ifndef THRES_GF
#define THRES_GF   0.05      /* geometry-free SD位相の一次差分スリップ閾値[m]。1cycle(L1=0.19m)より十分小、
                              * 短基線のSD電離層揺らぎより大。これを超える飛び=スリップ。-Dで調律 */
#endif
#ifndef THRES_MW
#define THRES_MW   3.0       /* Melbourne-Wübbena WLアンビ(SD)の走行平均からの飛び閾値[cycle]。
                              * WL波長~0.86m, SDコード雑音~0.5cycleの数σ。GFが弱いΔφ比を補完。-Dで調律 */
#endif
#ifndef MW_NMAX
#define MW_NMAX    30        /* MW走行平均の最大サンプル数(上限で一定重みに) */
#endif

/* ---- 作業バッファ(単スレッド前提の静的) ----
 * EKF観測更新の行列は fp_t(既定double)。幾何(rs_,ddrho)と状態xはdouble。
 * SPP/FIXの位置再解はdoubleで別持ち。逐次スカラ更新なのでm×m行列は持たない
 * (Hb/vb/Rbに観測を積み、kalman()が1本ずつ処理)。 */
static fp_t Hb[MR*NX], vb[MR], Rb[MR];
static fp_t PhtCol[NX];      /* 逐次更新の P·hᵀ (1観測ぶん) */
static double x0buf[NX];     /* 更新前状態のスナップショット(残差の走行補正用) */
static fp_t Pn[NX*NX];
static double xn[NX];
static double Hs[MAXOBS*4], vs[MAXOBS], ws[MAXOBS];  /* SPP/FIX用(double) */
static double aDD[MAXAMB], QDD[MAXAMB*MAXAMB], intDD[MAXAMB];
static double ambwork[MAXAMB*MAXAMB + 2*MAXAMB];
static double asub[MAXAMB], Qsub[MAXAMB*MAXAMB], intsub[MAXAMB];  /* partial AR 部分集合作業用 */
static int    aractive[MAXAMB], fixidx[MAXAMB];
static double rs_[MAXSAT][3]; static double dts_[MAXSAT]; static int ok_[MAXSAT];
static double rsb_[MAXSAT][3]; static double dtsb_[MAXSAT]; static int okb_[MAXSAT]; /* base時刻の衛星位置 */
static uint8_t cs_slip[MAXSAT][NFREQ];   /* GF/MW検出の当該エポックのスリップフラグ */


/* Sagnac補正込みの幾何距離。e[3]=受信機->衛星の単位視線。失敗で-1 */
static double geodist(const double *rs, const double *rr, double *e) {
    for (int k = 0; k < 3; k++) e[k] = rs[k] - rr[k];
    double r = norm3(e);
    if (r <= 0.0) return -1.0;
    for (int k = 0; k < 3; k++) e[k] /= r;
    return r + OMGE*(rs[0]*rr[1] - rs[1]*rr[0]) / CLIGHT;
}
static double grange(const double *rs, const double *rr) {
    double e[3]; return geodist(rs, rr, e);
}

/* 重み付き最小二乗 (SPP/FIX位置再解で使用)。dx=(H^T W H)^-1 H^T W v */
static int solve_wls(const double *H, const double *v, const double *w,
                     int R, int nx, double *dx) {
    static double N[NX*NX], b[NX], Ni[NX*NX], wk[NX*NX]; static int ix[NX];
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < nx; j++) {
            double s = 0.0;
            for (int r = 0; r < R; r++) s += H[r*nx+i]*w[r]*H[r*nx+j];
            N[i*nx+j] = s;
        }
        double s = 0.0;
        for (int r = 0; r < R; r++) s += H[r*nx+i]*w[r]*v[r];
        b[i] = s;
    }
    mat_copy(Ni, N, nx, nx);
    if (mat_inv(Ni, nx, wk, ix) < 0) return -1;
    mat_mul(Ni, b, dx, nx, nx, 1);
    return 0;
}

static void compute_sats(const obs_t *o, const nav_t *nav,
                         double rs[][3], double *dts, int *ok) {
    for (int s = 0; s < MAXSAT; s++) ok[s] = 0;
    for (int i = 0; i < o->n; i++) {
        int sat = o->data[i].sat;
        const eph_t *eph = &nav->eph[sat-1];
        if (eph->sat != sat || eph->A <= 0.0) continue;
        double P = o->data[i].P[0]; if (P <= 0.0) P = 2.0e7;
        gtime_t tt = o->data[i].time; tt.tow -= P / CLIGHT;
        double d;
        if (eph2pos(eph, tt, rs[sat-1], &d) == 0) { dts[sat-1] = d; ok[sat-1] = 1; }
    }
}

/* 単独測位(符号WLS)。rr[3]に結果。使用衛星数 */
static int spp(const obs_t *o, const nav_t *nav, double rr[3]) {
    compute_sats(o, nav, rs_, dts_, ok_);
    double x[4] = { rr[0], rr[1], rr[2], 0.0 };
    int nused = 0;
    for (int iter = 0; iter < 10; iter++) {
        int R = 0;
        for (int i = 0; i < o->n; i++) {
            int sat = o->data[i].sat;
            if (!ok_[sat-1] || o->data[i].P[0] <= 0.0) continue;
            double e[3]; double rng = geodist(rs_[sat-1], x, e);
            if (rng < 0.0) continue;
            double azel[2]; sat_azel(x, rs_[sat-1], azel);
            if (iter > 0 && azel[1] < 0.0) continue;
            vs[R] = o->data[i].P[0] + CLIGHT*dts_[sat-1] - (rng + x[3]);
            Hs[R*4+0]=-e[0]; Hs[R*4+1]=-e[1]; Hs[R*4+2]=-e[2]; Hs[R*4+3]=1.0;
            double sel = sin(azel[1] > 0.05 ? azel[1] : 0.05);
            ws[R] = sel*sel/(10.0*10.0);
            R++;
        }
        if (R < 4) return 0;
        double dx[4];
        if (solve_wls(Hs, vs, ws, R, 4, dx) < 0) return 0;
        for (int k = 0; k < 4; k++) x[k] += dx[k];
        nused = R;
        if (dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2] < 1e-6) break;
    }
    rr[0]=x[0]; rr[1]=x[1]; rr[2]=x[2];
    return nused;
}

rtkopt_t rtk_default_opt(void) {
    rtkopt_t o;
    o.elmin=15.0*D2R; o.ratio_min=3.0;
    o.err_phase=0.003; o.err_code=0.3;
    o.proc_pos=30.0; o.proc_amb=1e-4;
    o.navsys=SYS_GPS|SYS_GAL|SYS_QZS|SYS_BDS; o.nfreq=2; o.dynamic=1;
    o.slip_gfmw=0;   /* GF/MWスリップ検出は既定OFF(LLIのみ)。静止では比検定/残差検証と役割重複。
                        3周波kinematic/瞬時fixでの誤整数防止に効くので用途に応じ1に */
    o.hold_ar=1;     /* FIXホールド既定ON */
    return o;
}

void rtk_init(rtk_t *rtk, const rtkopt_t *opt, const double *base_ecef) {
    memset(rtk, 0, sizeof(*rtk));
    rtk->opt = *opt;
    for (int k = 0; k < 3; k++) rtk->rb[k] = base_ecef[k];
}

/* slot検索(現状態) */
static int slot_find(const rtk_t *rtk, int sat, int frq) {
    for (int i = 0; i < rtk->namb; i++)
        if (rtk->ambsat[i]==sat && rtk->ambfrq[i]==frq) return i;
    return -1;
}

/* EKF観測更新(逐次スカラ)。状態xはdouble、共分散P・観測H,v,Rはfp_t。成功0。
 * 観測を1本ずつ処理: S_i=hPhᵀ+R_i(スカラ)で割るだけ=m×m逆行列を作らない。
 * 対角R前提では一括更新と数学的に同値だが、条件数の悪いS⁻¹を回避しfloat耐性が高く、
 * O(m³)とm×m作業行列(数十KB)が消える。
 *   残差v[i]は更新前xでの予測残差なので、走行する現x向けに y=v[i]-h·(x-x0) で補正。 */
static int kalman(double *x, fp_t *P, int nx,
                  const fp_t *H, const fp_t *v, const fp_t *R, int m) {
    for (int a = 0; a < nx; a++) x0buf[a] = x[a];      /* 更新前スナップショット */
    for (int i = 0; i < m; i++) {
        const fp_t *h = &H[i*nx];
        for (int a = 0; a < nx; a++) {                 /* PhtCol = P hᵀ */
            fp_t s = 0; for (int b = 0; b < nx; b++) s += P[a*nx+b]*h[b];
            PhtCol[a] = s;
        }
        fp_t sden = R[i];                              /* S_i = h Phᵀ + R_i (スカラ) */
        for (int b = 0; b < nx; b++) sden += h[b]*PhtCol[b];
        if (sden <= 0) return -1;                      /* 非正定 */
        double adj = 0.0;                              /* 走行補正 y = v[i] - h·(x-x0) */
        for (int b = 0; b < nx; b++) adj += (double)h[b]*(x[b]-x0buf[b]);
        double y = (double)v[i] - adj;
        fp_t invs = (fp_t)(1.0/sden);
        for (int a = 0; a < nx; a++) x[a] += (double)(PhtCol[a]*invs)*y;   /* x += K y */
        for (int a = 0; a < nx; a++) {                 /* P -= PhtCol PhtColᵀ / S_i */
            fp_t ka = PhtCol[a]*invs;
            for (int b = 0; b < nx; b++) P[a*nx+b] -= ka*PhtCol[b];
        }
    }
    return 0;
}

/* DD 1本 */
typedef struct {
    int sat, ref, frq, ss, sr;   /* ss=slot(sat), sr=slot(ref) */
    double lam, ddPhi, ddP, el;
} dd_t;

/* 中央値(配列を破壊的に部分ソート)。n<=0で0。 */
static double median_d(double *v, int n) {
    if (n <= 0) return 0.0;
    for (int i = 1; i < n; i++) {           /* 挿入ソート(nは1エポックの衛星数で小さい) */
        double t = v[i]; int j = i-1;
        while (j >= 0 && v[j] > t) { v[j+1] = v[j]; j--; }
        v[j+1] = t;
    }
    return (n & 1) ? v[n/2] : 0.5*(v[n/2-1]+v[n/2]);
}

/* GF/MW サイクルスリップ検出。受信機LLIを補完する独立検出。
 *   単一差分(rover-base)の geometry-free 位相 GF=λ0·L0-λf·Lf と、
 *   Melbourne-Wübbena ワイドレーンアンビ MW を衛星ごと・band0とのペア(0,f)で追跡。
 *   【共通モード除去】基準局の一斉位相調整や電離層ドリフトは全衛星に同程度乗り、
 *   二重差分では参照衛星との差で相殺される=実スリップではない。そこでエポックごとに
 *   全衛星のGF/MW一次差分の中央値を引き、残差がしきい値を超えた衛星だけをスリップ判定。
 *   真のスリップは1衛星に出る差分なので中央値除去で浮く。
 *   band局在: 全ペアが飛んだらband0共通スリップ(全band再初期化)、一部のみならそのbandのみ。
 *   slip[sat-1][f]=1 を立て呼出側で該当SDアンビを再初期化させる。戻り=フラグ総数。 */
static double cs_gfnew[MAXOBS][NFREQ], cs_mwnew[MAXOBS][NFREQ];  /* 当該エポックのGF/MW */
static int    cs_esat[MAXOBS];                                  /* エントリ衛星 */
static uint8_t cs_epres[MAXOBS][NFREQ], cs_ehist[MAXOBS][NFREQ];
static double  cs_tmp[MAXOBS];                                  /* 中央値計算の一時配列 */
static int detect_slips(rtk_t *rtk, const obs_t *rover, const obs_t *base,
                        int reinit_all, uint8_t slip[][NFREQ]) {
    const rtkopt_t *opt = &rtk->opt;
    int nf = (opt->nfreq < NFREQ) ? opt->nfreq : NFREQ;
    int total = 0;
    for (int s = 0; s < MAXSAT; s++) for (int f = 0; f < NFREQ; f++) slip[s][f] = 0;
    if (reinit_all)   /* ギャップ/初回: 履歴を全消去し再基準化 */
        for (int s = 0; s < MAXSAT; s++) for (int f = 0; f < NFREQ; f++) rtk->cs_ok[s][f] = 0;

    /* ---- パスA: 全共通衛星のGF/MWと一次差分を算出 ---- */
    int ne = 0;
    for (int ir = 0; ir < rover->n && ne < MAXOBS; ir++) {
        int sat = rover->data[ir].sat;
        int ib = obs_index(base, sat);
        if (ib < 0) continue;
        const obsd_t *R = &rover->data[ir], *B = &base->data[ib];
        if (R->L[0]==0 || B->L[0]==0 || R->P[0]==0 || B->P[0]==0) {
            for (int f = 1; f < NFREQ; f++) rtk->cs_ok[sat-1][f] = 0;  /* band0欠測=連続性切れ */
            continue;
        }
        double f0 = sat2freq(sat, 0), lam0 = CLIGHT/f0;
        double sdL0 = R->L[0] - B->L[0];        /* [cycle] */
        double sdP0 = R->P[0] - B->P[0];        /* [m] */
        cs_esat[ne] = sat;
        for (int f = 0; f < NFREQ; f++) { cs_epres[ne][f] = 0; cs_ehist[ne][f] = 0; }
        for (int f = 1; f < nf; f++) {
            if (R->L[f]==0 || B->L[f]==0 || R->P[f]==0 || B->P[f]==0) {
                rtk->cs_ok[sat-1][f] = 0; continue;
            }
            double ff = sat2freq(sat, f), lamf = CLIGHT/ff;
            double sdLf = R->L[f] - B->L[f];
            double sdPf = R->P[f] - B->P[f];
            double gf = lam0*sdL0 - lamf*sdLf;                        /* GF SD位相 [m] */
            double lamw = CLIGHT/(f0 - ff);                           /* WL波長 */
            double mw = (sdL0 - sdLf) - (f0*sdP0 + ff*sdPf)/((f0+ff)*lamw);  /* MW WLアンビ [cycle] */
            cs_gfnew[ne][f] = gf; cs_mwnew[ne][f] = mw; cs_epres[ne][f] = 1;
            if (rtk->cs_ok[sat-1][f]) cs_ehist[ne][f] = 1;   /* 一次差分は後で算出 */
        }
        ne++;
    }

    /* ---- パスB: band毎に一次差分の中央値(共通モード)を推定 ---- */
    double medgf[NFREQ] = {0}, medmw[NFREQ] = {0};
    for (int f = 1; f < nf; f++) {
        int m = 0;
        for (int e = 0; e < ne; e++) if (cs_ehist[e][f])
            cs_tmp[m++] = cs_gfnew[e][f] - rtk->cs_gf[cs_esat[e]-1][f];
        medgf[f] = median_d(cs_tmp, m);
        m = 0;
        for (int e = 0; e < ne; e++) if (cs_ehist[e][f])
            cs_tmp[m++] = cs_mwnew[e][f] - rtk->cs_mw[cs_esat[e]-1][f];
        medmw[f] = median_d(cs_tmp, m);
    }

    /* ---- パスC: 共通モード除去後の残差でスリップ判定し履歴更新 ---- */
    for (int e = 0; e < ne; e++) {
        int sat = cs_esat[e];
        int jmp[NFREQ] = {0}, np = 0, nj = 0;
        for (int f = 1; f < nf; f++) {
            if (!cs_epres[e][f]) continue;
            np++;
            int jump = 0;
            double rgf = 0.0, rmw = 0.0;
            if (cs_ehist[e][f]) {                         /* 共通モード除去後の残差で判定 */
                rgf = (cs_gfnew[e][f] - rtk->cs_gf[sat-1][f]) - medgf[f];
                rmw = (cs_mwnew[e][f] - rtk->cs_mw[sat-1][f]) - medmw[f];
                if (fabs(rgf) > THRES_GF) jump = 1;
                if (fabs(rmw) > THRES_MW) jump = 1;
            }
            if (jump || !cs_ehist[e][f]) {
                rtk->cs_mw[sat-1][f] = cs_mwnew[e][f]; rtk->cs_n[sat-1][f] = 1;  /* 平均リセット */
            } else {                                      /* MWは走行平均でコード雑音を抑圧 */
                int n = rtk->cs_n[sat-1][f]; if (n < MW_NMAX) n++;
                rtk->cs_mw[sat-1][f] += (cs_mwnew[e][f] - rtk->cs_mw[sat-1][f]) / n;
                rtk->cs_n[sat-1][f] = (uint8_t)n;
            }
            rtk->cs_gf[sat-1][f] = cs_gfnew[e][f];        /* GFは一次差分: 最新値を保持(残差算出後) */
            rtk->cs_ok[sat-1][f] = 1;
            if (jump) { jmp[f] = 1; nj++;
#ifdef CS_DEBUG
                fprintf(stderr, "  [slip] sat=%d f=%d rGF=%+.3f rMW=%+.3f (medGF=%+.3f medMW=%+.3f)\n",
                        sat, f, rgf, rmw, medgf[f], medmw[f]);
#endif
            }
        }
        if (nj == 0) continue;
        if (nj == np) {               /* 全ペアが飛んだ=band0共通スリップ→全band再初期化 */
            slip[sat-1][0] = 1; total++;
            for (int f = 1; f < nf; f++) if (cs_epres[e][f]) { slip[sat-1][f] = 1; total++; }
        } else {                      /* 一部ペアのみ=band0は健全、該当bandのみ */
            for (int f = 1; f < nf; f++) if (jmp[f]) { slip[sat-1][f] = 1; total++; }
        }
    }
    return total;
}

int rtk_process(rtk_t *rtk, const obs_t *rover, const obs_t *base,
                const nav_t *nav) {
    const rtkopt_t *opt = &rtk->opt;
    sol_t *sol = &rtk->sol;
    int was_init = rtk->initialized;
    memset(sol, 0, sizeof(*sol));
    sol->time = rover->time;
    sol->age  = (float)gtime_diff(rover->time, base->time);

    compute_sats(rover, nav, rs_, dts_, ok_);
    /* base観測の時刻で衛星位置を別途計算(rover/base間の秒端数ずれ対策。
     * これを怠るとDD位相に(DDレンジレート)×Δtの誤差=数cmが乗りfixできない) */
    compute_sats(base, nav, rsb_, dtsb_, okb_);
#ifdef NO_TIME_SYNC
    memcpy(rsb_, rs_, sizeof(rs_));   /* 敵対的検証用: 時刻同期を無効化(base=rover時刻) */
#endif

    /* 線形化基準位置 rr0 */
    double rr0[3];
    if (was_init && norm3(rtk->x) > 1.0) {
        for (int k = 0; k < 3; k++) rr0[k] = rtk->x[k];
    } else {
        for (int k = 0; k < 3; k++) rr0[k] = rtk->rb[k];
        if (spp(rover, nav, rr0) < 4) { sol->stat = SOLQ_NONE; return sol->stat; }
    }
    for (int k = 0; k < 3; k++) sol->rr[k] = rr0[k];
    sol->stat = SOLQ_SINGLE;

    double dt = was_init ? gtime_diff(rover->time, rtk->tprev) : 0.0;
    int reinit_all = (!was_init) || dt <= 0.0 || dt > 10.0;

    /* GF/MWでサイクルスリップを独立検出(受信機LLIを補完)。既定OFF、opt.slip_gfmwで有効化。 */
    if (opt->slip_gfmw)
        sol->nslip = (uint16_t)detect_slips(rtk, rover, base, reinit_all, cs_slip);

    /* 共通衛星と仰角 */
    int csat[MAXSAT], csys[MAXSAT]; double cel[MAXSAT]; int nc = 0;
    for (int i = 0; i < rover->n; i++) {
        int sat = rover->data[i].sat, sys = satsys(sat, 0);
        if (!(sys & opt->navsys) || !ok_[sat-1]) continue;
        if (obs_index(base, sat) < 0) continue;
        double azel[2]; sat_azel(rr0, rs_[sat-1], azel);
        if (azel[1] < opt->elmin) continue;
        csat[nc]=sat; csys[nc]=sys; cel[nc]=azel[1]; nc++;
    }
    /* 参照衛星(ヒステリシス: 前回refが残っていれば維持) */
    int refsat[4];
    select_refsat(csat, csys, cel, nc, refsat);
    for (int si = 0; si < 4; si++) {
        int rp = rtk->refprev[si];
        if (rp) for (int i = 0; i < nc; i++)
            if (csat[i]==rp && cel[i] >= opt->elmin) { refsat[si]=rp; break; }
    }

    /* 欲しいアンビ集合 W = 共通衛星(ref含む)×有効周波数 */
    int Wsat[MAXAMB], Wfrq[MAXAMB], nw = 0;
    int nf = (opt->nfreq < NFREQ) ? opt->nfreq : NFREQ;
    for (int i = 0; i < nc && nw < MAXAMB; i++) {
        int sat = csat[i];
        int irs = obs_index(rover, sat), ibs = obs_index(base, sat);
        const obsd_t *Rs = &rover->data[irs], *Bs = &base->data[ibs];
        for (int f = 0; f < nf && nw < MAXAMB; f++) {
            if (Rs->L[f]==0||Bs->L[f]==0||Rs->P[f]==0||Bs->P[f]==0) continue;
            Wsat[nw]=sat; Wfrq[nw]=f; nw++;
        }
    }
    if (nw < 2) { rtk->tprev = rover->time; return sol->stat; }

    /* ---- 状態リマップ(継続は引継、新規/スリップは再初期化) ---- */
    int old_nx = 3 + rtk->namb;
    int nx = 3 + nw;
    int src[MAXAMB];
    for (int i = 0; i < nw; i++) {
        src[i] = -1;
        if (reinit_all) continue;
        int j = slot_find(rtk, Wsat[i], Wfrq[i]);
        if (j < 0) continue;
        /* スリップ判定(rover/base LLI bit0 + GF/MW独立検出)。どれかが立てば再初期化 */
        int ir = obs_index(rover, Wsat[i]), ib = obs_index(base, Wsat[i]);
        int f = Wfrq[i];
        if ((rover->data[ir].LLI[f] & 1) || (base->data[ib].LLI[f] & 1)) continue;
        if (opt->slip_gfmw && cs_slip[Wsat[i]-1][f]) continue;
        src[i] = j;
    }
    for (int i = 0; i < nx*nx; i++) Pn[i] = 0;
    /* pos */
    for (int k = 0; k < 3; k++) xn[k] = rr0[k];
    for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++)
        Pn[a*nx+b] = was_init ? rtk->P[a*old_nx+b] : (a==b ? INITVAR_POS : 0.0);
    double qp = opt->proc_pos*opt->proc_pos*(dt>0?dt:1.0);
    for (int a = 0; a < 3; a++) Pn[a*nx+a] += qp;
    /* amb */
    for (int i = 0; i < nw; i++) {
        int sat = Wsat[i], f = Wfrq[i];
        if (src[i] >= 0) {
            int s = src[i];
            xn[3+i] = rtk->x[3+s];
            for (int a = 0; a < 3; a++) {
                double val = rtk->P[(3+s)*old_nx + a];
                Pn[(3+i)*nx + a] = val; Pn[a*nx + (3+i)] = val;
            }
        } else {
            int ir = obs_index(rover, sat), ib = obs_index(base, sat);
            double lam = CLIGHT/sat2freq(sat, f);
            double sd_phase = rover->data[ir].L[f] - base->data[ib].L[f];
            double sd_rho = geodist(rs_[sat-1], rr0, (double[3]){0,0,0})
                          - grange(rsb_[sat-1], rtk->rb);
            xn[3+i] = sd_phase - sd_rho/lam;
            Pn[(3+i)*nx + (3+i)] = INITVAR_AMB;
        }
    }
    for (int i = 0; i < nw; i++) if (src[i] >= 0)
        for (int j = 0; j < nw; j++) if (src[j] >= 0)
            Pn[(3+i)*nx + (3+j)] = rtk->P[(3+src[i])*old_nx + (3+src[j])];
    double qa = opt->proc_amb*opt->proc_amb*(dt>0?dt:1.0);
    for (int i = 0; i < nw; i++) if (src[i] >= 0) Pn[(3+i)*nx+(3+i)] += qa;

    /* 新状態を確定 */
    for (int i = 0; i < nx; i++) rtk->x[i] = xn[i];
    for (int i = 0; i < nx*nx; i++) rtk->P[i] = Pn[i];
    rtk->namb = nw;
    for (int i = 0; i < nw; i++) { rtk->ambsat[i]=Wsat[i]; rtk->ambfrq[i]=Wfrq[i]; }

    /* ---- DDリスト構築 ---- */
    static dd_t dd[MAXAMB]; int nDD = 0;
    for (int i = 0; i < nc; i++) {
        int sat = csat[i], sys = csys[i], si = sys_index(sys), ref = refsat[si];
        if (sat == ref) continue;
        for (int f = 0; f < nf; f++) {
            int ss = slot_find(rtk, sat, f), sr = slot_find(rtk, ref, f);
            if (ss < 0 || sr < 0 || nDD >= MAXAMB) continue;
            int irs=obs_index(rover,sat), ibs=obs_index(base,sat);
            int irr=obs_index(rover,ref), ibr=obs_index(base,ref);
            const obsd_t *Rs=&rover->data[irs],*Bs=&base->data[ibs];
            const obsd_t *Rr=&rover->data[irr],*Br=&base->data[ibr];
            dd[nDD].sat=sat; dd[nDD].ref=ref; dd[nDD].frq=f;
            dd[nDD].ss=ss; dd[nDD].sr=sr;
            dd[nDD].lam=CLIGHT/sat2freq(sat,f);
            dd[nDD].ddPhi=(Rs->L[f]-Bs->L[f])-(Rr->L[f]-Br->L[f]);
            dd[nDD].ddP  =(Rs->P[f]-Bs->P[f])-(Rr->P[f]-Br->P[f]);
            dd[nDD].el = cel[i];
            nDD++;
        }
    }
    if (nDD < 1) { rtk->tprev = rover->time;
        for (int si=0;si<4;si++) rtk->refprev[si]=refsat[si];
        return sol->stat; }

    /* ---- FIXホールド可否: 検証済み整数を保ちLAMBDA/EKFを低レート化(mosaic流AR分離) ----
     * 条件: ホールド有効 & 非再初期化 & 参照衛星不変 & 全DDの両スロットが継続(スリップ/新規でない)
     *       & 全DDに保持整数がある。どれか欠けたらフルARへ落ちる。 */
    int can_hold = 0;
    if (opt->hold_ar && rtk->hold_valid && !reinit_all) {
        can_hold = 1;
        for (int si = 0; si < 4; si++)
            if (refsat[si] != rtk->refprev[si]) { can_hold = 0; break; }
        for (int k = 0; k < nDD && can_hold; k++) {
            if (src[dd[k].ss] < 0 || src[dd[k].sr] < 0) { can_hold = 0; break; }
            int found = -1;
            for (int h = 0; h < rtk->hold_n; h++)
                if (rtk->hold_sat[h]==dd[k].sat && rtk->hold_ref[h]==dd[k].ref
                    && rtk->hold_frq[h]==dd[k].frq) { found = h; break; }
            if (found < 0) { can_hold = 0; break; }
            intDD[k] = rtk->hold_N[found];
        }
    }

    int skip_ekf = can_hold && opt->hold_ar >= 2;  /* 2=EKFも省く(攻め) / 1=LAMBDAのみ省く(安全) */
    int nfix = 0; double ratio = 0.0;

  if (!skip_ekf) {
    /* ---- EKF観測更新(位相+符号 DD) ---- */
    int m = 0;
    for (int k = 0; k < nDD; k++) {
        double es[3], er[3];
        double rsr = geodist(rs_[dd[k].sat-1], rtk->x, es);
        double rrr = geodist(rs_[dd[k].ref-1], rtk->x, er);
        double rsb = grange(rsb_[dd[k].sat-1], rtk->rb);
        double rrb = grange(rsb_[dd[k].ref-1], rtk->rb);
        double ddrho = (rsr-rsb)-(rrr-rrb);
        double g[3] = { er[0]-es[0], er[1]-es[1], er[2]-es[2] };
        double sel = sin(dd[k].el>0.087?dd[k].el:0.087);
        /* 位相 (残差vは差分後の小さい量なのでfloatで可。計算はdouble) */
        fp_t *h = &Hb[m*nx]; for (int j=0;j<nx;j++) h[j]=0;
        h[0]=(fp_t)g[0]; h[1]=(fp_t)g[1]; h[2]=(fp_t)g[2];
        h[3+dd[k].ss]=(fp_t)dd[k].lam; h[3+dd[k].sr]=(fp_t)(-dd[k].lam);
        double hphase = ddrho + dd[k].lam*(rtk->x[3+dd[k].ss]-rtk->x[3+dd[k].sr]);
        vb[m] = (fp_t)(dd[k].lam*dd[k].ddPhi - hphase);
        Rb[m] = (fp_t)(opt->err_phase*opt->err_phase*2.0/(sel*sel));
        m++;
        /* 符号 */
        h = &Hb[m*nx]; for (int j=0;j<nx;j++) h[j]=0;
        h[0]=(fp_t)g[0]; h[1]=(fp_t)g[1]; h[2]=(fp_t)g[2];
        vb[m] = (fp_t)(dd[k].ddP - ddrho);
        Rb[m] = (fp_t)(opt->err_code*opt->err_code*2.0/(sel*sel));
        m++;
    }
    if (kalman(rtk->x, rtk->P, nx, Hb, vb, Rb, m) == 0) {
        for (int k = 0; k < 3; k++) sol->rr[k] = rtk->x[k];
        sol->stat = SOLQ_FLOAT;
        sol->ns = (uint8_t)(nDD + 1);
    }
  }

  if (!can_hold) {
    /* ---- 整数化: LAMBDA + 部分アンビ解決(partial AR) ----
     * まず全DDで比検定。通らなければ float分散(QDD対角)が最大のDDから1本ずつ落として再探索し、
     * 比検定が通る最大の部分集合をfixする。疎なL5や偏ったBDSが全体を道連れにするのを防ぐ。*/
    for (int k = 0; k < nDD; k++) aDD[k] = rtk->x[3+dd[k].ss] - rtk->x[3+dd[k].sr];
    for (int k = 0; k < nDD; k++) for (int l = 0; l < nDD; l++) {
        int sk=3+dd[k].ss, rk=3+dd[k].sr, sl=3+dd[l].ss, rl=3+dd[l].sr;
        QDD[k*nDD+l] = rtk->P[sk*nx+sl] - rtk->P[sk*nx+rl] - rtk->P[rk*nx+sl] + rtk->P[rk*nx+rl];
    }
    for (int k = 0; k < nDD; k++) aractive[k] = 1;
    int nact = nDD;
    while (nact >= MIN_FIXDD) {
        int idx[MAXAMB], m = 0;
        for (int k = 0; k < nDD; k++) if (aractive[k]) idx[m++] = k;
        for (int i = 0; i < m; i++) asub[i] = aDD[idx[i]];
        for (int i = 0; i < m; i++) for (int j = 0; j < m; j++)
            Qsub[i*m+j] = QDD[idx[i]*nDD + idx[j]];
        double r = 0.0;
        int ok = amb_resolve(asub, Qsub, m, intsub, &r, ambwork);
        if (nact == nDD) ratio = r;                 /* 全集合の比検定値(表示・比較用) */
        if (ok && r >= opt->ratio_min) {
            for (int i = 0; i < m; i++) { intDD[idx[i]] = intsub[i]; fixidx[i] = idx[i]; }
            nfix = m; ratio = r; break;
        }
        /* 最も不確かな(float分散最大の)DDを1本落として再挑戦 */
        int worst = -1; double wv = -1.0;
        for (int k = 0; k < nDD; k++)
            if (aractive[k] && QDD[k*nDD+k] > wv) { wv = QDD[k*nDD+k]; worst = k; }
        if (worst < 0) break;
        aractive[worst] = 0; nact--;
    }
  } else {
    /* ---- ホールド経路: EKF/LAMBDAをスキップし保持整数で位置伝播のみ ---- */
    nfix = nDD;
    for (int k = 0; k < nDD; k++) fixidx[k] = k;
    ratio = opt->ratio_min;
    sol->stat = SOLQ_FLOAT;                 /* 下の固定WLS検証でFIXへ格上げ */
    sol->ns = (uint8_t)(nDD + 1);
    for (int k = 0; k < 3; k++) sol->rr[k] = rtk->x[k];
    rtk->hold_age++;
  }
    sol->ratio = (float)ratio;
    if (nfix >= MIN_FIXDD) {
        double xf[3] = { rtk->x[0], rtk->x[1], rtk->x[2] };
        for (int iter = 0; iter < 10; iter++) {
            for (int i = 0; i < nfix; i++) {
                int k = fixidx[i];
                double es[3], er[3];
                double rsr=geodist(rs_[dd[k].sat-1], xf, es);
                double rrr=geodist(rs_[dd[k].ref-1], xf, er);
                double rsb=grange(rsb_[dd[k].sat-1], rtk->rb);
                double rrb=grange(rsb_[dd[k].ref-1], rtk->rb);
                double ddrho=(rsr-rsb)-(rrr-rrb);
                double sel=sin(dd[k].el>0.087?dd[k].el:0.087);
                double *h=&Hs[i*3]; h[0]=er[0]-es[0]; h[1]=er[1]-es[1]; h[2]=er[2]-es[2];
                vs[i]=dd[k].lam*(dd[k].ddPhi - intDD[k]) - ddrho;
                ws[i]=sel*sel/(opt->err_phase*opt->err_phase*2.0);
            }
            double dx[3];
            if (solve_wls(Hs, vs, ws, nfix, 3, dx) < 0) break;
            for (int k = 0; k < 3; k++) xf[k] += dx[k];
            if (dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2] < 1e-8) break;
        }
        /* fix後検証: 固定DDの位相残差RMS。誤整数は残差がdm級に残るので棄却(偽FIX防止) */
        double rr2 = 0.0;
        for (int i = 0; i < nfix; i++) {
            int k = fixidx[i];
            double rsr=grange(rs_[dd[k].sat-1], xf), rrr=grange(rs_[dd[k].ref-1], xf);
            double rsb=grange(rsb_[dd[k].sat-1], rtk->rb), rrb=grange(rsb_[dd[k].ref-1], rtk->rb);
            double ddrho=(rsr-rsb)-(rrr-rrb);
            double resid=dd[k].lam*(dd[k].ddPhi - intDD[k]) - ddrho;
            rr2 += resid*resid;
        }
        if (sqrt(rr2/nfix) < FIX_RESID_MAX) {
            for (int k = 0; k < 3; k++) sol->rr[k] = xf[k];
            sol->stat = SOLQ_FIX;
            sol->ns = (uint8_t)nfix;
            /* 検証通過 → 整数を(sat,ref,frq)でホールド保存。次epoch以降LAMBDA/EKFを省く */
            if (opt->hold_ar) {
                rtk->hold_n = 0;
                for (int i = 0; i < nfix; i++) {
                    int k = fixidx[i];
                    rtk->hold_sat[rtk->hold_n] = dd[k].sat;
                    rtk->hold_ref[rtk->hold_n] = dd[k].ref;
                    rtk->hold_frq[rtk->hold_n] = dd[k].frq;
                    rtk->hold_N[rtk->hold_n]   = intDD[k];
                    rtk->hold_n++;
                }
                rtk->hold_valid = 1;
            }
        } else if (can_hold) {
            /* ホールド中に残差検証が落ちた(未検出スリップ等) → ホールド破棄し次epochフルAR */
            rtk->hold_valid = 0; rtk->hold_age = 0;
        }
    }

    rtk->tprev = rover->time;
    for (int si = 0; si < 4; si++) rtk->refprev[si] = refsat[si];
    rtk->initialized = 1;
    return sol->stat;
}
