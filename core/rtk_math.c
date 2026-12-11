/* rtk_math.c : 線形代数 + WGS84測地変換 の実装 */
#include <math.h>
#include "rtk_types.h"
#include "rtk_math.h"

/* ================= ベクトル ================= */
double dot3(const double *a, const double *b) {
    return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}
double norm3(const double *a) {
    return sqrt(dot3(a, a));
}
void cross3(const double *a, const double *b, double *c) {
    c[0] = a[1]*b[2] - a[2]*b[1];
    c[1] = a[2]*b[0] - a[0]*b[2];
    c[2] = a[0]*b[1] - a[1]*b[0];
}

/* ================= 行列 (row-major) ================= */
void mat_zero(double *A, int n, int m) {
    for (int i = 0; i < n*m; i++) A[i] = 0.0;
}
void mat_eye(double *A, int n) {
    mat_zero(A, n, n);
    for (int i = 0; i < n; i++) A[i*n + i] = 1.0;
}
void mat_copy(double *dst, const double *src, int n, int m) {
    for (int i = 0; i < n*m; i++) dst[i] = src[i];
}
void mat_mul(const double *A, const double *B, double *C, int n, int m, int k) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < k; j++) {
            double s = 0.0;
            for (int l = 0; l < m; l++) s += A[i*m + l] * B[l*k + j];
            C[i*k + j] = s;
        }
}
void mat_tran(const double *A, double *C, int n, int m) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < m; j++) C[j*n + i] = A[i*m + j];
}

/* ガウス・ジョルダン(部分ピボット)で in-place 逆行列。work[n*n], idx[n] は作業領域 */
int mat_inv(double *A, int n, double *work, int *idx) {
    mat_eye(work, n);                 /* work = I, これを一緒に変形してA^-1を得る */
    for (int i = 0; i < n; i++) idx[i] = i;
    for (int c = 0; c < n; c++) {
        /* 部分ピボット選択 */
        int piv = c; double big = fabs(A[c*n + c]);
        for (int r = c+1; r < n; r++) {
            double v = fabs(A[r*n + c]);
            if (v > big) { big = v; piv = r; }
        }
        if (big < 1e-300) return -1;  /* 特異 */
        if (piv != c) {
            for (int j = 0; j < n; j++) {
                double t = A[c*n+j]; A[c*n+j] = A[piv*n+j]; A[piv*n+j] = t;
                t = work[c*n+j]; work[c*n+j] = work[piv*n+j]; work[piv*n+j] = t;
            }
        }
        double d = A[c*n + c];
        for (int j = 0; j < n; j++) { A[c*n+j] /= d; work[c*n+j] /= d; }
        for (int r = 0; r < n; r++) {
            if (r == c) continue;
            double f = A[r*n + c];
            if (f == 0.0) continue;
            for (int j = 0; j < n; j++) {
                A[r*n+j]    -= f * A[c*n+j];
                work[r*n+j] -= f * work[c*n+j];
            }
        }
    }
    mat_copy(A, work, n, n);
    return 0;
}

/* ================= WGS84 測地変換 ================= */
void ecef2pos(const double *r, double *pos) {
    const double e2 = FE_WGS84 * (2.0 - FE_WGS84);
    double r2 = r[0]*r[0] + r[1]*r[1];
    double z = r[2], zk = 0.0, v = RE_WGS84, sinp;
    /* 緯度の反復計算 */
    for (int i = 0; i < 100 && fabs(z - zk) >= 1e-4; i++) {
        zk = z;
        sinp = z / sqrt(r2 + z*z);
        v = RE_WGS84 / sqrt(1.0 - e2*sinp*sinp);
        z = r[2] + v*e2*sinp;
    }
    pos[0] = (r2 > 1e-12) ? atan(z / sqrt(r2)) : (r[2] > 0 ? PI/2 : -PI/2);
    pos[1] = (r2 > 1e-12) ? atan2(r[1], r[0]) : 0.0;
    pos[2] = sqrt(r2 + z*z) - v;
}

void pos2ecef(const double *pos, double *r) {
    double sinp = sin(pos[0]), cosp = cos(pos[0]);
    double sinl = sin(pos[1]), cosl = cos(pos[1]);
    double e2 = FE_WGS84 * (2.0 - FE_WGS84);
    double v = RE_WGS84 / sqrt(1.0 - e2*sinp*sinp);
    r[0] = (v + pos[2]) * cosp * cosl;
    r[1] = (v + pos[2]) * cosp * sinl;
    r[2] = (v*(1.0 - e2) + pos[2]) * sinp;
}

void xyz2enu(const double *pos, double *E) {
    double sinp = sin(pos[0]), cosp = cos(pos[0]);
    double sinl = sin(pos[1]), cosl = cos(pos[1]);
    /* 行: E,N,U。 ENU = E * dXYZ */
    E[0] = -sinl;          E[1] =  cosl;          E[2] = 0.0;
    E[3] = -sinp*cosl;     E[4] = -sinp*sinl;     E[5] = cosp;
    E[6] =  cosp*cosl;     E[7] =  cosp*sinl;     E[8] = sinp;
}

void ecef2enu(const double *pos, const double *r, double *e) {
    double E[9];
    xyz2enu(pos, E);
    mat_mul(E, r, e, 3, 3, 1);
}
