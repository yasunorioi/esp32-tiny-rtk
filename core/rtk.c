/* rtk.c : RTKエンジン本体
 *
 * 解法(第一段):
 *   1) 単独測位(SPP, 符号最小二乗) で rover 概位置を得る
 *   2) rover/base 共通衛星を選び、システム毎に最大仰角を参照衛星に
 *   3) 二重差分(DD) 位相/符号で [位置3 + DDアンビ(cycle)] を瞬時フロート最小二乗
 *   4) 丸め法で整数化を試み、通れば位相のみで位置を再解(FIX)、だめならFLOAT
 *
 * TODO(研究課題): 時間相関EKF(エポック跨ぎでアンビ保持・スリップ処理)、
 *   LAMBDA整数解、DD観測の非対角共分散、対流圏/電離層のモデル化、BeiDou GEO。
 */
#include <math.h>
#include <string.h>
#include "rtk_types.h"
#include "rtk_math.h"
#include "rtk_sat.h"
#include "rtk_obs.h"
#include "rtk_amb.h"
#include "rtk.h"

/* ---- 作業バッファ(大きいので静的。単スレッド前提で非リエントラント) ---- */
#define MAXROW (2*MAXAMB)
static double Hb[MAXROW*NX];
static double vb[MAXROW];
static double wb[MAXROW];
static double Nb[NX*NX], Ninv[NX*NX], NtWv[NX], mwork[NX*NX];
static int    ipiv[NX];

/* Sagnac補正込みの幾何距離。e[3]=受信機->衛星の単位視線。失敗で-1 */
static double geodist(const double *rs, const double *rr, double *e) {
    for (int k = 0; k < 3; k++) e[k] = rs[k] - rr[k];
    double r = norm3(e);
    if (r <= 0.0) return -1.0;
    for (int k = 0; k < 3; k++) e[k] /= r;
    return r + OMGE*(rs[0]*rr[1] - rs[1]*rr[0]) / CLIGHT;
}

/* 視線ベクトル不要版(基準局側など) */
static double grange(const double *rs, const double *rr) {
    double e[3];
    return geodist(rs, rr, e);
}

/* 重み付き最小二乗: dx = (H^T W H)^-1 H^T W v, cov=(H^T W H)^-1。成功0 */
static int solve_wls(const double *H, const double *v, const double *w,
                     int R, int nx, double *dx, double *cov) {
    for (int i = 0; i < nx; i++) {
        for (int j = 0; j < nx; j++) {
            double s = 0.0;
            for (int r = 0; r < R; r++) s += H[r*nx+i]*w[r]*H[r*nx+j];
            Nb[i*nx+j] = s;
        }
        double s = 0.0;
        for (int r = 0; r < R; r++) s += H[r*nx+i]*w[r]*v[r];
        NtWv[i] = s;
    }
    mat_copy(Ninv, Nb, nx, nx);
    if (mat_inv(Ninv, nx, mwork, ipiv) < 0) return -1;
    mat_mul(Ninv, NtWv, dx, nx, nx, 1);
    if (cov) mat_copy(cov, Ninv, nx, nx);
    return 0;
}

/* 衛星位置/時計をsatごとに算出(送信時刻=受信時刻-P/c)。rs[sat-1][3], dts[sat-1] */
static void compute_sats(const obs_t *o, const nav_t *nav,
                         double rs[][3], double *dts, int *ok) {
    for (int i = 0; i < o->n; i++) {
        int sat = o->data[i].sat;
        ok[sat-1] = 0;
        const eph_t *eph = &nav->eph[sat-1];
        if (eph->sat != sat || eph->A <= 0.0) continue;
        double P = o->data[i].P[0];
        if (P <= 0.0) P = 2.0e7;  /* 概略の伝搬時間用 */
        gtime_t tt = o->data[i].time;
        tt.tow -= P / CLIGHT;
        double d;
        if (eph2pos(eph, tt, rs[sat-1], &d) == 0) { dts[sat-1] = d; ok[sat-1] = 1; }
    }
}

/* ---- 単独測位(SPP): 符号擬似距離の重み付き最小二乗。rr[3]に結果。使用衛星数を返す ---- */
static int spp(const obs_t *o, const nav_t *nav, double rr[3]) {
    static double rs[MAXSAT][3]; static double dts[MAXSAT]; static int ok[MAXSAT];
    compute_sats(o, nav, rs, dts, ok);
    double x[4] = { rr[0], rr[1], rr[2], 0.0 };  /* [xyz, 受信機時計(m)] */
    int nused = 0;
    for (int iter = 0; iter < 10; iter++) {
        int R = 0;
        double pos[3]; ecef2pos(x, pos);
        for (int i = 0; i < o->n; i++) {
            int sat = o->data[i].sat;
            if (!ok[sat-1] || o->data[i].P[0] <= 0.0) continue;
            double e[3];
            double rng = geodist(rs[sat-1], x, e);
            if (rng < 0.0) continue;
            double azel[2]; sat_azel(x, rs[sat-1], azel);
            if (iter > 0 && azel[1] < 0.0) continue;    /* 地平線下は反復後に除外 */
            double v = o->data[i].P[0] + CLIGHT*dts[sat-1] - (rng + x[3]);
            Hb[R*4+0] = -e[0]; Hb[R*4+1] = -e[1]; Hb[R*4+2] = -e[2]; Hb[R*4+3] = 1.0;
            vb[R] = v;
            double sel = sin(azel[1] > 0.05 ? azel[1] : 0.05);
            wb[R] = sel*sel / (10.0*10.0);               /* 符号σ≈10m */
            R++;
            (void)pos;
        }
        if (R < 4) return 0;
        double dx[4], cov[16];
        if (solve_wls(Hb, vb, wb, R, 4, dx, cov) < 0) return 0;
        for (int k = 0; k < 4; k++) x[k] += dx[k];
        nused = R;
        if (dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2] < 1e-6) break;
    }
    rr[0] = x[0]; rr[1] = x[1]; rr[2] = x[2];
    return nused;
}

rtkopt_t rtk_default_opt(void) {
    rtkopt_t o;
    o.elmin     = 15.0 * D2R;
    o.ratio_min = 3.0;
    o.err_phase = 0.003;    /* 3mm */
    o.err_code  = 0.3;      /* 0.3m */
    o.proc_pos  = 100.0;
    o.proc_amb  = 1e-6;
    o.navsys    = SYS_GPS|SYS_GAL|SYS_QZS|SYS_BDS;
    o.nfreq     = 2;
    o.dynamic   = 1;
    return o;
}

void rtk_init(rtk_t *rtk, const rtkopt_t *opt, const double *base_ecef) {
    memset(rtk, 0, sizeof(*rtk));
    rtk->opt = *opt;
    for (int k = 0; k < 3; k++) rtk->rb[k] = base_ecef[k];
    rtk->initialized = 0;
}

/* DD1本の素データ */
typedef struct {
    int sat, ref, frq;
    double lam;          /* 波長[m] */
    double ddPhi;        /* DD位相[cycle] */
    double ddP;          /* DD符号[m] */
    double el;           /* 衛星仰角[rad] */
} dd_t;

int rtk_process(rtk_t *rtk, const obs_t *rover, const obs_t *base,
                const nav_t *nav) {
    const rtkopt_t *opt = &rtk->opt;
    sol_t *sol = &rtk->sol;
    memset(sol, 0, sizeof(*sol));
    sol->time = rover->time;
    sol->age  = (float)gtime_diff(rover->time, base->time);

    /* 1) SPPで概位置 */
    double rr[3] = { rtk->sol.rr[0], rtk->sol.rr[1], rtk->sol.rr[2] };
    if (norm3(rr) < 1.0) { rr[0] = rtk->rb[0]; rr[1] = rtk->rb[1]; rr[2] = rtk->rb[2]; }
    int nspp = spp(rover, nav, rr);
    if (nspp < 4) { sol->stat = SOLQ_NONE; return sol->stat; }
    for (int k = 0; k < 3; k++) sol->rr[k] = rr[k];
    sol->stat = SOLQ_SINGLE;
    sol->ns   = (uint8_t)nspp;

    /* 衛星位置(rover時刻) */
    static double rs[MAXSAT][3]; static double dts[MAXSAT]; static int ok[MAXSAT];
    compute_sats(rover, nav, rs, dts, ok);

    /* 2) 共通衛星と仰角 */
    int    csat[MAXSAT], csys[MAXSAT]; double cel[MAXSAT];
    int nc = 0;
    for (int i = 0; i < rover->n; i++) {
        int sat = rover->data[i].sat;
        int sys = satsys(sat, 0);
        if (!(sys & opt->navsys) || !ok[sat-1]) continue;
        if (obs_index(base, sat) < 0) continue;
        double azel[2]; sat_azel(rr, rs[sat-1], azel);
        if (azel[1] < opt->elmin) continue;
        csat[nc] = sat; csys[nc] = sys; cel[nc] = azel[1]; nc++;
    }
    int refsat[4];
    if (select_refsat(csat, csys, cel, nc, refsat) == 0) return sol->stat;

    /* 3) DDを構築 */
    static dd_t dd[MAXAMB];
    int M = 0;
    int nf = (opt->nfreq < NFREQ) ? opt->nfreq : NFREQ;
    for (int i = 0; i < nc && M < MAXAMB; i++) {
        int sat = csat[i], sys = csys[i];
        int si = sys_index(sys);
        int ref = refsat[si];
        if (sat == ref) continue;
        int ir_s = obs_index(rover, sat), ib_s = obs_index(base, sat);
        int ir_r = obs_index(rover, ref), ib_r = obs_index(base, ref);
        if (ir_s<0||ib_s<0||ir_r<0||ib_r<0) continue;
        const obsd_t *Rs=&rover->data[ir_s],*Bs=&base->data[ib_s];
        const obsd_t *Rr=&rover->data[ir_r],*Br=&base->data[ib_r];
        for (int f = 0; f < nf && M < MAXAMB; f++) {
            if (Rs->L[f]==0||Bs->L[f]==0||Rr->L[f]==0||Br->L[f]==0) continue;
            if (Rs->P[f]==0||Bs->P[f]==0||Rr->P[f]==0||Br->P[f]==0) continue;
            double freq = sat2freq(sat, f);
            dd[M].sat=sat; dd[M].ref=ref; dd[M].frq=f;
            dd[M].lam = CLIGHT/freq;
            dd[M].ddPhi = (Rs->L[f]-Bs->L[f]) - (Rr->L[f]-Br->L[f]);
            dd[M].ddP   = (Rs->P[f]-Bs->P[f]) - (Rr->P[f]-Br->P[f]);
            dd[M].el = cel[i];
            M++;
        }
    }
    if (M < 3) return sol->stat;   /* DD不足。SPP単独のまま */

    int nx = 3 + M;
    if (nx > NX) M = NX - 3, nx = NX;  /* 安全側に切り詰め */

    /* 4) フロート最小二乗(位置+DDアンビ)を反復 */
    double ddN[MAXAMB]; double Qamb[MAXAMB*MAXAMB];
    double x3[3] = { rr[0], rr[1], rr[2] };
    for (int iter = 0; iter < 10; iter++) {
        int R = 0;
        for (int m = 0; m < M; m++) {
            double es[3], er[3];
            double rng_s_r = geodist(rs[dd[m].sat-1], x3, es);   /* rover->sat, es保持 */
            double rng_r_r = geodist(rs[dd[m].ref-1], x3, er);   /* rover->ref, er保持 */
            double rng_s_b = grange(rs[dd[m].sat-1], rtk->rb);   /* base->sat */
            double rng_r_b = grange(rs[dd[m].ref-1], rtk->rb);   /* base->ref */
            double ddrho = (rng_s_r - rng_s_b) - (rng_r_r - rng_r_b);
            double g[3] = { er[0]-es[0], er[1]-es[1], er[2]-es[2] }; /* d(ddρ)/dp */
            double sel = sin(dd[m].el > 0.05 ? dd[m].el : 0.05);
            /* 位相行 */
            double *h = &Hb[R*nx];
            for (int j = 0; j < nx; j++) h[j] = 0.0;
            h[0]=g[0]; h[1]=g[1]; h[2]=g[2]; h[3+m]=dd[m].lam;
            vb[R] = dd[m].lam*dd[m].ddPhi - ddrho;
            wb[R] = sel*sel / (opt->err_phase*opt->err_phase*2.0);
            R++;
            /* 符号行 */
            h = &Hb[R*nx];
            for (int j = 0; j < nx; j++) h[j] = 0.0;
            h[0]=g[0]; h[1]=g[1]; h[2]=g[2];
            vb[R] = dd[m].ddP - ddrho;
            wb[R] = sel*sel / (opt->err_code*opt->err_code*2.0);
            R++;
        }
        double dx[NX], cov[NX*NX];
        if (solve_wls(Hb, vb, wb, R, nx, dx, cov) < 0) return sol->stat;
        for (int k = 0; k < 3; k++) x3[k] += dx[k];
        for (int m = 0; m < M; m++) {
            ddN[m] = dx[3+m];
            for (int n2 = 0; n2 < M; n2++) Qamb[m*M+n2] = cov[(3+m)*nx+(3+n2)];
        }
        if (dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2] < 1e-8) break;
    }
    for (int k = 0; k < 3; k++) sol->rr[k] = x3[k];
    sol->stat = SOLQ_FLOAT;
    sol->ns   = (uint8_t)(M + 1);

    /* 5) 整数化を試みる */
    double intN[MAXAMB], ratio = 0.0, ambwork[MAXAMB*MAXAMB + 2*MAXAMB];
    int fixok = amb_resolve(ddN, Qamb, M, intN, &ratio, ambwork);
    sol->ratio = (float)ratio;
    if (fixok && ratio >= opt->ratio_min) {
        /* 位相のみ・整数固定で位置を再解(3未知数) */
        double xf[3] = { x3[0], x3[1], x3[2] };
        for (int iter = 0; iter < 10; iter++) {
            int R = 0;
            for (int m = 0; m < M; m++) {
                double es[3], er[3];
                double rng_s_r = geodist(rs[dd[m].sat-1], xf, es);
                double rng_r_r = geodist(rs[dd[m].ref-1], xf, er);
                double rng_s_b = grange(rs[dd[m].sat-1], rtk->rb);
                double rng_r_b = grange(rs[dd[m].ref-1], rtk->rb);
                double ddrho = (rng_s_r - rng_s_b) - (rng_r_r - rng_r_b);
                double g[3] = { er[0]-es[0], er[1]-es[1], er[2]-es[2] };
                double sel = sin(dd[m].el > 0.05 ? dd[m].el : 0.05);
                double *h = &Hb[R*3];
                h[0]=g[0]; h[1]=g[1]; h[2]=g[2];
                vb[R] = dd[m].lam*(dd[m].ddPhi - intN[m]) - ddrho;
                wb[R] = sel*sel / (opt->err_phase*opt->err_phase*2.0);
                R++;
            }
            double dx[3], cov[9];
            if (solve_wls(Hb, vb, wb, R, 3, dx, cov) < 0) break;
            for (int k = 0; k < 3; k++) xf[k] += dx[k];
            if (dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2] < 1e-8) break;
        }
        for (int k = 0; k < 3; k++) sol->rr[k] = xf[k];
        sol->stat = SOLQ_FIX;
    }

    rtk->tprev = rover->time;
    rtk->initialized = 1;
    return sol->stat;
}
