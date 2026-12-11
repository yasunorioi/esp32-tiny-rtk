/* rtk_amb.c : 整数アンビギュイティ解決 (LAMBDA法, 混合精度)
 *
 * LAMBDA (Teunissen): フロートDDアンビ a と共分散 Q から
 *   min_z (a-z)^T Q^-1 (a-z) を満たす整数ベクトル z を求める。
 *   1) Q = L^T D L 分解  2) 去相関(Z変換)  3) 整数探索  4) 逆Z変換
 * 公開I/Fはdouble。内部作業は fp_t(既定double)。-DRTK_FP_FLOATでfloat化できるが
 * 共分散の条件数が大きくfloatではFIX崩壊するため既定double(rtk_types.h参照)。
 */
#include <math.h>
#include <string.h>
#include "rtk_types.h"
#include "rtk_amb.h"

#define LOOPMAX 10000
#define SGN(x)   ((x) <= 0 ? (fp_t)-1.0 : (fp_t)1.0)
#define RND(x)   floor((double)(x) + 0.5)
#define SWAP(x,y) do { fp_t _t=(x); (x)=(y); (y)=_t; } while (0)

/* 列優先 index: 要素(i,j)= M[i+j*n] */

static int LD(int n, const fp_t *Q, fp_t *L, fp_t *D) {
    static fp_t A[MAXAMB*MAXAMB];
    memcpy(A, Q, sizeof(fp_t)*n*n);
    for (int i = n-1; i >= 0; i--) {
        if ((D[i] = A[i+i*n]) <= 0.0f) return -1;
        fp_t a = sqrt(D[i]);
        for (int j = 0; j <= i; j++) L[i+j*n] = A[i+j*n]/a;
        for (int j = 0; j <= i-1; j++)
            for (int k = 0; k <= j; k++) A[j+k*n] -= L[i+k*n]*L[i+j*n];
        for (int j = 0; j <= i; j++) L[i+j*n] /= L[i+i*n];
    }
    return 0;
}

static void gauss(int n, fp_t *L, fp_t *Z, int i, int j) {
    int mu = (int)RND(L[i+j*n]);
    if (mu != 0) {
        for (int k = i; k < n; k++) L[k+j*n] -= (fp_t)mu*L[k+i*n];
        for (int k = 0; k < n; k++) Z[k+j*n] -= (fp_t)mu*Z[k+i*n];
    }
}

static void perm(int n, fp_t *L, fp_t *D, int j, fp_t del, fp_t *Z) {
    fp_t eta = D[j]/del;
    fp_t lam = D[j+1]*L[j+1+j*n]/del;
    D[j] = eta*D[j+1]; D[j+1] = del;
    for (int k = 0; k <= j-1; k++) {
        fp_t a0 = L[j+k*n], a1 = L[j+1+k*n];
        L[j+k*n]   = -L[j+1+j*n]*a0 + a1;
        L[j+1+k*n] =  eta*a0 + lam*a1;
    }
    L[j+1+j*n] = lam;
    for (int k = j+2; k < n; k++) SWAP(L[k+j*n], L[k+(j+1)*n]);
    for (int k = 0; k < n; k++)   SWAP(Z[k+j*n], Z[k+(j+1)*n]);
}

static void reduction(int n, fp_t *L, fp_t *D, fp_t *Z) {
    int j = n-2, k = n-2;
    while (j >= 0) {
        if (j <= k) for (int i = j+1; i < n; i++) gauss(n, L, Z, i, j);
        fp_t del = D[j] + L[j+1+j*n]*L[j+1+j*n]*D[j+1];
        if (del + 1e-6 < D[j+1]) {
            perm(n, L, D, j, del, Z);
            k = j; j = n-2;
        } else j--;
    }
}

static int search(int n, int m, const fp_t *L, const fp_t *D,
                  const fp_t *zs, fp_t *zn, fp_t *s) {
    static fp_t S[MAXAMB*MAXAMB], dist[MAXAMB], zb[MAXAMB], z[MAXAMB], step[MAXAMB];
    int k = n-1, nn = 0, imax = 0;
    fp_t maxdist = 1e18;
    for (int i = 0; i < n*n; i++) S[i] = 0.0f;
    dist[k] = 0.0f;
    zb[k] = zs[k]; z[k] = RND(zb[k]);
    fp_t y = zb[k] - z[k]; step[k] = SGN(y);
    for (int c = 0; c < LOOPMAX; c++) {
        fp_t newdist = dist[k] + y*y/D[k];
        if (newdist < maxdist) {
            if (k != 0) {
                dist[--k] = newdist;
                for (int i = 0; i <= k; i++)
                    S[k+i*n] = S[k+1+i*n] + (z[k+1]-zb[k+1])*L[k+1+i*n];
                zb[k] = zs[k] + S[k+k*n];
                z[k] = RND(zb[k]); y = zb[k]-z[k]; step[k] = SGN(y);
            } else {
                if (nn < m) {
                    if (nn == 0 || newdist > s[imax]) imax = nn;
                    for (int i = 0; i < n; i++) zn[i+nn*n] = z[i];
                    s[nn++] = newdist;
                } else {
                    if (newdist < s[imax]) {
                        for (int i = 0; i < n; i++) zn[i+imax*n] = z[i];
                        s[imax] = newdist;
                        for (int i = imax = 0; i < m; i++) if (s[imax] < s[i]) imax = i;
                    }
                    maxdist = s[imax];
                }
                z[0] += step[0]; y = zb[0]-z[0]; step[0] = -step[0] - SGN(step[0]);
            }
        } else {
            if (k == n-1) break;
            k++;
            z[k] += step[k]; y = zb[k]-z[k]; step[k] = -step[k] - SGN(step[k]);
        }
    }
    for (int i = 0; i < m-1; i++) for (int j = i+1; j < m; j++)
        if (s[i] > s[j]) {
            SWAP(s[i], s[j]);
            for (int kk = 0; kk < n; kk++) SWAP(zn[kk+i*n], zn[kk+j*n]);
        }
    return nn > 0 ? 0 : -1;
}

int lambda(const double *a, const double *Q, int n, int m,
           double *cands, double *res) {
    if (n <= 0 || m <= 0 || n > MAXAMB) return -1;
    static fp_t L[MAXAMB*MAXAMB], D[MAXAMB], Z[MAXAMB*MAXAMB];
    static fp_t Qf[MAXAMB*MAXAMB], af[MAXAMB], zt[MAXAMB], E[MAXAMB*2], sf[2];
    for (int i = 0; i < n*n; i++) Qf[i] = (fp_t)Q[i];
    for (int i = 0; i < n; i++) af[i] = (fp_t)a[i];
    for (int i = 0; i < n*n; i++) Z[i] = 0.0f;
    for (int i = 0; i < n; i++) Z[i+i*n] = 1.0f;
    for (int i = 0; i < n*n; i++) L[i] = 0.0f;

    if (LD(n, Qf, L, D) != 0) return -1;
    reduction(n, L, D, Z);
    for (int i = 0; i < n; i++) {                 /* zt = Z^T a */
        fp_t s = 0.0f;
        for (int k = 0; k < n; k++) s += Z[k+i*n]*af[k];
        zt[i] = s;
    }
    if (search(n, m, L, D, zt, E, sf) != 0) return -1;
    for (int j = 0; j < m; j++) res[j] = (double)sf[j];

    /* cands = Z^-T E (Z^T cands = E). Zは単模整数なのでZ^-1も整数。ガウス消去でZ^-1 */
    static fp_t Aug[MAXAMB*MAXAMB], I[MAXAMB*MAXAMB];
    for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) Aug[i*n+j] = Z[i+j*n];
    for (int i = 0; i < n*n; i++) I[i] = 0.0f;
    for (int i = 0; i < n; i++) I[i*n+i] = 1.0f;
    for (int c = 0; c < n; c++) {
        int piv = c; fp_t big = fabs(Aug[c*n+c]);
        for (int r = c+1; r < n; r++) { fp_t v = fabs(Aug[r*n+c]); if (v > big) { big = v; piv = r; } }
        if (big < 1e-6) return -1;
        if (piv != c) for (int j = 0; j < n; j++) { SWAP(Aug[c*n+j], Aug[piv*n+j]); SWAP(I[c*n+j], I[piv*n+j]); }
        fp_t d = Aug[c*n+c];
        for (int j = 0; j < n; j++) { Aug[c*n+j] /= d; I[c*n+j] /= d; }
        for (int r = 0; r < n; r++) if (r != c) {
            fp_t f = Aug[r*n+c]; if (f == 0.0f) continue;
            for (int j = 0; j < n; j++) { Aug[r*n+j] -= f*Aug[c*n+j]; I[r*n+j] -= f*I[c*n+j]; }
        }
    }
    for (int j = 0; j < m; j++)
        for (int i = 0; i < n; i++) {
            fp_t s = 0.0f;
            for (int k = 0; k < n; k++) s += I[k*n+i]*E[k+j*n];
            cands[i+j*n] = (double)floor(s + 0.5);
        }
    return 0;
}

int amb_resolve(const double *a, const double *Q, int n,
                double *out, double *ratio, double *work) {
    (void)work;
    if (n <= 0) { *ratio = 0.0; return 0; }
    static double cands[MAXAMB*2]; double res[2];
    if (lambda(a, Q, n, 2, cands, res) != 0) { *ratio = 0.0; return 0; }
    *ratio = (res[0] > 1e-9) ? res[1]/res[0] : 999.0;
    for (int i = 0; i < n; i++) out[i] = cands[i];   /* 列0=最良 */
    return 1;
}
