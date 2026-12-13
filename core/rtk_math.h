/* rtk_math.h : 固定サイズ線形代数 + WGS84測地変換
 * 行列は row-major の double 配列。記憶域は呼び出し側が確保する(動的確保なし)。
 */
#ifndef RTK_MATH_H
#define RTK_MATH_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---- ベクトル(3次元) ---- */
double dot3(const double *a, const double *b);
double norm3(const double *a);
void   cross3(const double *a, const double *b, double *c);

/* ---- 行列 (A は n×m 等, row-major) ---- */
void   mat_zero(double *A, int n, int m);
void   mat_eye(double *A, int n);
void   mat_copy(double *dst, const double *src, int n, int m);
/* C(n×k) = A(n×m) * B(m×k) */
void   mat_mul(const double *A, const double *B, double *C, int n, int m, int k);
/* C(m×n) = A(n×m)^T */
void   mat_tran(const double *A, double *C, int n, int m);
/* A(n×n) を in-place で逆行列化。成功0 / 特異-1 (作業領域 work[n*n], idx[n]) */
int    mat_inv(double *A, int n, double *work, int *idx);

/* ---- WGS84 測地変換 ---- */
/* ECEF r[3] -> 測地 pos[3]={lat,lon,h} (rad,rad,m) */
void   ecef2pos(const double *r, double *pos);
/* 測地 pos[3] -> ECEF r[3] */
void   pos2ecef(const double *pos, double *r);
/* pos地点のECEF->ENU回転行列 E[9] (row-major 3×3) */
void   xyz2enu(const double *pos, double *E);
/* ECEF差分ベクトル r[3] を pos地点のENU e[3] へ */
void   ecef2enu(const double *pos, const double *r, double *e);

#ifdef __cplusplus
}
#endif

#endif /* RTK_MATH_H */
