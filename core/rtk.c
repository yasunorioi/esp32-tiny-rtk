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
#include "rtk_types.h"
#include "rtk_math.h"
#include "rtk_sat.h"
#include "rtk_obs.h"
#include "rtk_amb.h"
#include "rtk.h"

#define INITVAR_POS 900.0    /* 位置初期分散 (30m)^2 */
#define INITVAR_AMB 900.0    /* SDアンビ初期分散 (30cycle)^2 */
#define MR          (2*MAXAMB)

/* ---- 作業バッファ(大。単スレッド前提の静的。ESP32では要削減=TODO) ---- */
static double Hb[MR*NX], vb[MR], Rb[MR];
static double Ht[NX*MR], PHt[NX*MR], Smat[MR*MR], Kk[NX*MR], HP[MR*NX], KHP[NX*NX], dxx[NX];
static double invwork[MR*MR]; static int invidx[MR];
static double Pn[NX*NX], xn[NX];
static double aDD[MAXAMB], QDD[MAXAMB*MAXAMB], intDD[MAXAMB];
static double ambwork[MAXAMB*MAXAMB + 2*MAXAMB];
static double rs_[MAXSAT][3]; static double dts_[MAXSAT]; static int ok_[MAXSAT];
static double rsb_[MAXSAT][3]; static double dtsb_[MAXSAT]; static int okb_[MAXSAT]; /* base時刻の衛星位置 */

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
            vb[R] = o->data[i].P[0] + CLIGHT*dts_[sat-1] - (rng + x[3]);
            Hb[R*4+0]=-e[0]; Hb[R*4+1]=-e[1]; Hb[R*4+2]=-e[2]; Hb[R*4+3]=1.0;
            double sel = sin(azel[1] > 0.05 ? azel[1] : 0.05);
            Rb[R] = sel*sel/(10.0*10.0);
            R++;
        }
        if (R < 4) return 0;
        double dx[4];
        if (solve_wls(Hb, vb, Rb, R, 4, dx) < 0) return 0;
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

/* EKF一括更新 x,P (nx) を観測 H(m×nx),v(m),R(m) で更新。成功0 */
static int kalman(double *x, double *P, int nx,
                  const double *H, const double *v, const double *R, int m) {
    mat_tran(H, Ht, m, nx);               /* Ht nx×m */
    mat_mul(P, Ht, PHt, nx, nx, m);       /* PHt nx×m */
    mat_mul(H, PHt, Smat, m, nx, m);      /* S m×m */
    for (int i = 0; i < m; i++) Smat[i*m+i] += R[i];
    if (mat_inv(Smat, m, invwork, invidx) < 0) return -1;
    mat_mul(PHt, Smat, Kk, nx, m, m);     /* K nx×m */
    mat_mul(Kk, v, dxx, nx, m, 1);        /* dx nx */
    for (int i = 0; i < nx; i++) x[i] += dxx[i];
    mat_mul(H, P, HP, m, nx, nx);         /* HP m×nx */
    mat_mul(Kk, HP, KHP, nx, m, nx);      /* KHP nx×nx */
    for (int i = 0; i < nx*nx; i++) P[i] -= KHP[i];
    return 0;
}

/* DD 1本 */
typedef struct {
    int sat, ref, frq, ss, sr;   /* ss=slot(sat), sr=slot(ref) */
    double lam, ddPhi, ddP, el;
} dd_t;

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
        /* スリップ判定(rover/base LLI bit0) */
        int ir = obs_index(rover, Wsat[i]), ib = obs_index(base, Wsat[i]);
        int f = Wfrq[i];
        if ((rover->data[ir].LLI[f] & 1) || (base->data[ib].LLI[f] & 1)) continue;
        src[i] = j;
    }
    mat_zero(Pn, nx, nx);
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
    mat_copy(rtk->x, xn, nx, 1);
    mat_copy(rtk->P, Pn, nx, nx);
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
        /* 位相 */
        double *h = &Hb[m*nx]; for (int j=0;j<nx;j++) h[j]=0.0;
        h[0]=g[0]; h[1]=g[1]; h[2]=g[2];
        h[3+dd[k].ss]=dd[k].lam; h[3+dd[k].sr]=-dd[k].lam;
        double hphase = ddrho + dd[k].lam*(rtk->x[3+dd[k].ss]-rtk->x[3+dd[k].sr]);
        vb[m] = dd[k].lam*dd[k].ddPhi - hphase;
        Rb[m] = opt->err_phase*opt->err_phase*2.0/(sel*sel);
        m++;
        /* 符号 */
        h = &Hb[m*nx]; for (int j=0;j<nx;j++) h[j]=0.0;
        h[0]=g[0]; h[1]=g[1]; h[2]=g[2];
        vb[m] = dd[k].ddP - ddrho;
        Rb[m] = opt->err_code*opt->err_code*2.0/(sel*sel);
        m++;
    }
    if (kalman(rtk->x, rtk->P, nx, Hb, vb, Rb, m) == 0) {
        for (int k = 0; k < 3; k++) sol->rr[k] = rtk->x[k];
        sol->stat = SOLQ_FLOAT;
        sol->ns = (uint8_t)(nDD + 1);
    }

    /* ---- 整数化(SD→DD変換して丸め; LAMBDAはTODO) ---- */
    for (int k = 0; k < nDD; k++) aDD[k] = rtk->x[3+dd[k].ss] - rtk->x[3+dd[k].sr];
    for (int k = 0; k < nDD; k++) for (int l = 0; l < nDD; l++) {
        int sk=3+dd[k].ss, rk=3+dd[k].sr, sl=3+dd[l].ss, rl=3+dd[l].sr;
        QDD[k*nDD+l] = rtk->P[sk*nx+sl] - rtk->P[sk*nx+rl] - rtk->P[rk*nx+sl] + rtk->P[rk*nx+rl];
    }
    double ratio = 0.0;
    int fixok = amb_resolve(aDD, QDD, nDD, intDD, &ratio, ambwork);
    sol->ratio = (float)ratio;
    if (fixok && ratio >= opt->ratio_min) {
        double xf[3] = { rtk->x[0], rtk->x[1], rtk->x[2] };
        for (int iter = 0; iter < 10; iter++) {
            for (int k = 0; k < nDD; k++) {
                double es[3], er[3];
                double rsr=geodist(rs_[dd[k].sat-1], xf, es);
                double rrr=geodist(rs_[dd[k].ref-1], xf, er);
                double rsb=grange(rsb_[dd[k].sat-1], rtk->rb);
                double rrb=grange(rsb_[dd[k].ref-1], rtk->rb);
                double ddrho=(rsr-rsb)-(rrr-rrb);
                double sel=sin(dd[k].el>0.087?dd[k].el:0.087);
                double *h=&Hb[k*3]; h[0]=er[0]-es[0]; h[1]=er[1]-es[1]; h[2]=er[2]-es[2];
                vb[k]=dd[k].lam*(dd[k].ddPhi - intDD[k]) - ddrho;
                Rb[k]=sel*sel/(opt->err_phase*opt->err_phase*2.0);
            }
            double dx[3];
            if (solve_wls(Hb, vb, Rb, nDD, 3, dx) < 0) break;
            for (int k = 0; k < 3; k++) xf[k] += dx[k];
            if (dx[0]*dx[0]+dx[1]*dx[1]+dx[2]*dx[2] < 1e-8) break;
        }
        for (int k = 0; k < 3; k++) sol->rr[k] = xf[k];
        sol->stat = SOLQ_FIX;
    }

    rtk->tprev = rover->time;
    for (int si = 0; si < 4; si++) rtk->refprev[si] = refsat[si];
    rtk->initialized = 1;
    return sol->stat;
}
