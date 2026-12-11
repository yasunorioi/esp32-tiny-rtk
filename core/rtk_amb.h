/* rtk_amb.h : 整数アンビギュイティ解決
 *
 * 第一段は「丸め法(integer rounding) + 簡易比検定」。これは弱いが骨格として動く。
 * 本命は LAMBDA(整数最小二乗) で、lambda() のインタフェースを用意し中身はTODO。
 */
#ifndef RTK_AMB_H
#define RTK_AMB_H

/* フロートDDアンビ a[n] (cycle) とその共分散 Q[n*n] から整数解を試みる。
 *   out[n]  : 整数解 (cycle)
 *   *ratio  : 比検定値 (大きいほど信頼。しきい値はopt.ratio_min)
 *   戻り値  : 1=採択(fix) / 0=棄却(float維持)
 * work は作業領域 [n*n + 2n] 以上。 */
int amb_resolve(const double *a, const double *Q, int n,
                double *out, double *ratio, double *work);

/* LAMBDA法(整数最小二乗) — TODO: 本実装。現状は未実装(-1)。 */
int lambda(const double *a, const double *Q, int n, int m,
           double *cands, double *res);

#endif /* RTK_AMB_H */
