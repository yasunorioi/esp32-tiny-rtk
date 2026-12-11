/* rtk_amb.c : 整数アンビギュイティ解決 (LAMBDA法)
 *
 * LAMBDA (Teunissen): フロートDDアンビ a と共分散 Q から
 *   min_z (a-z)^T Q^-1 (a-z) を満たす整数ベクトル z を求める。
 *   1) Q = L^T D L 分解
 *   2) 去相関(Z変換): 整数ガウス変換+置換でQを対角に近づける(探索を速く/確実に)
 *   3) 整数探索(search-and-shrink)で上位m候補
 *   4) 逆Z変換で元空間の整数解に戻す
 * de Jonge & Tiberius / RTKLIB lambda() に準拠。固定サイズ・動的確保なし。
 */
#include <math.h>
#include <string.h>
#include "rtk_types.h"
#include "rtk_amb.h"

#define LOOPMAX 10000
#define SGN(x)   ((x) <= 0.0 ? -1.0 : 1.0)
#define RND(x)   floor((x) + 0.5)
#define SWAP(x,y) do { double _t=(x); (x)=(y); (y)=_t; } while (0)

/* 列優先 index: 要素(i,j)= M[i+j*n] */

/* Q = L^T D L 分解 (L:単位下三角, D:対角). 成功0 */
static int LD(int n, const double *Q, double *L, double *D) {
    static double A[MAXAMB*MAXAMB];
    memcpy(A, Q, sizeof(double)*n*n);
    for (int i = n-1; i >= 0; i--) {
        if ((D[i] = A[i+i*n]) <= 0.0) return -1;
        double a = sqrt(D[i]);
        for (int j = 0; j <= i; j++) L[i+j*n] = A[i+j*n]/a;
        for (int j = 0; j <= i-1; j++)
            for (int k = 0; k <= j; k++) A[j+k*n] -= L[i+k*n]*L[i+j*n];
        for (int j = 0; j <= i; j++) L[i+j*n] /= L[i+i*n];
    }
    return 0;
}

/* 整数ガウス変換 (L[i,j]を整数化) */
static void gauss(int n, double *L, double *Z, int i, int j) {
    int mu = (int)RND(L[i+j*n]);
    if (mu != 0) {
        for (int k = i; k < n; k++) L[k+j*n] -= (double)mu*L[k+i*n];
        for (int k = 0; k < n; k++) Z[k+j*n] -= (double)mu*Z[k+i*n];
    }
}

/* 置換(列j,j+1の入替え相当) */
static void perm(int n, double *L, double *D, int j, double del, double *Z) {
    double eta = D[j]/del;
    double lam = D[j+1]*L[j+1+j*n]/del;
    D[j] = eta*D[j+1]; D[j+1] = del;
    for (int k = 0; k <= j-1; k++) {
        double a0 = L[j+k*n], a1 = L[j+1+k*n];
        L[j+k*n]   = -L[j+1+j*n]*a0 + a1;
        L[j+1+k*n] =  eta*a0 + lam*a1;
    }
    L[j+1+j*n] = lam;
    for (int k = j+2; k < n; k++) SWAP(L[k+j*n], L[k+(j+1)*n]);
    for (int k = 0; k < n; k++)   SWAP(Z[k+j*n], Z[k+(j+1)*n]);
}

/* 去相関(LAMBDA reduction). Z(単模整数行列)も構築 */
static void reduction(int n, double *L, double *D, double *Z) {
    int j = n-2, k = n-2;
    while (j >= 0) {
        if (j <= k) for (int i = j+1; i < n; i++) gauss(n, L, Z, i, j);
        double del = D[j] + L[j+1+j*n]*L[j+1+j*n]*D[j+1];
        if (del + 1e-6 < D[j+1]) {
            perm(n, L, D, j, del, Z);
            k = j; j = n-2;
        } else j--;
    }
}

/* 整数最小二乗 探索(上位m候補). zn:n×m整数解, s:m残差(2乗ノルム). 成功0 */
static int search(int n, int m, const double *L, const double *D,
                  const double *zs, double *zn, double *s) {
    static double S[MAXAMB*MAXAMB], dist[MAXAMB], zb[MAXAMB], z[MAXAMB], step[MAXAMB];
    int k = n-1, nn = 0, imax = 0;
    double maxdist = 1e99;
    for (int i = 0; i < n*n; i++) S[i] = 0.0;
    dist[k] = 0.0;
    zb[k] = zs[k]; z[k] = RND(zb[k]);
    double y = zb[k] - z[k]; step[k] = SGN(y);
    for (int c = 0; c < LOOPMAX; c++) {
        double newdist = dist[k] + y*y/D[k];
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
    /* s昇順に並べ替え */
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
    static double L[MAXAMB*MAXAMB], D[MAXAMB], Z[MAXAMB*MAXAMB];
    static double zt[MAXAMB], E[MAXAMB*2];
    /* Z = I */
    for (int i = 0; i < n*n; i++) Z[i] = 0.0;
    for (int i = 0; i < n; i++) Z[i+i*n] = 1.0;
    for (int i = 0; i < n*n; i++) L[i] = 0.0;

    if (LD(n, Q, L, D) != 0) return -1;
    reduction(n, L, D, Z);
    /* zt = Z^T a */
    for (int i = 0; i < n; i++) {
        double s = 0.0;
        for (int k = 0; k < n; k++) s += Z[k+i*n]*a[k];
        zt[i] = s;
    }
    if (search(n, m, L, D, zt, E, res) != 0) return -1;
    /* cands = Z^-T E  (Z^T cands = E). Zは単模整数なのでZ^-1も整数 */
    static double Zi[MAXAMB*MAXAMB], wk[MAXAMB*MAXAMB]; static int ix[MAXAMB];
    /* Zを行優先に写してmat_inv(行優先)でZ^-1を得る */
    for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) Zi[i*n+j] = Z[i+j*n];
    /* mat_inv を使わず自前(rtk_math依存を避ける): ガウス消去で Z^-1 */
    {
        static double Aug[MAXAMB*MAXAMB]; /* Zi(行優先)を破壊 */
        memcpy(Aug, Zi, sizeof(double)*n*n);
        static double I[MAXAMB*MAXAMB];
        for (int i = 0; i < n*n; i++) I[i] = 0.0;
        for (int i = 0; i < n; i++) I[i*n+i] = 1.0;
        for (int c = 0; c < n; c++) {
            int piv = c; double big = fabs(Aug[c*n+c]);
            for (int r = c+1; r < n; r++) { double v = fabs(Aug[r*n+c]); if (v > big) { big = v; piv = r; } }
            if (big < 1e-9) return -1;
            if (piv != c) for (int j = 0; j < n; j++) { SWAP(Aug[c*n+j], Aug[piv*n+j]); SWAP(I[c*n+j], I[piv*n+j]); }
            double d = Aug[c*n+c];
            for (int j = 0; j < n; j++) { Aug[c*n+j] /= d; I[c*n+j] /= d; }
            for (int r = 0; r < n; r++) if (r != c) {
                double f = Aug[r*n+c]; if (f == 0.0) continue;
                for (int j = 0; j < n; j++) { Aug[r*n+j] -= f*Aug[c*n+j]; I[r*n+j] -= f*I[c*n+j]; }
            }
        }
        /* I = Z^-1 (行優先). cands[i + j*n] = sum_k (Z^-T)[i][k] E[k][j] = sum_k Z^-1[k][i] E[k+j*n] */
        for (int j = 0; j < m; j++)
            for (int i = 0; i < n; i++) {
                double s = 0.0;
                for (int k = 0; k < n; k++) s += I[k*n+i]*E[k+j*n];
                cands[i+j*n] = RND(s);
            }
        (void)wk; (void)ix;
    }
    return 0;
}

/* フロートDDアンビ a(cycle) と共分散 Q から整数解を試みる(LAMBDA)。
 *   out  : 最良整数解(cycle)
 *   ratio: 比検定値 = 第2残差/第1残差 (大きいほど信頼。しきい値はopt.ratio_min)
 *   戻り値: 1=解あり(採否は呼び出し側がratioで判断) / 0=失敗 */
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
