/* rtk_amb.c : 整数アンビギュイティ解決 (第一段: 丸め法) */
#include <math.h>
#include "rtk_amb.h"

/* 丸め法 + 簡易比検定。
 *  best  = Σ ((a_i - round(a_i))/σ_i)^2   : 最良(=丸め)整数解の正規化残差
 *  second= Σ ((a_i - round2(a_i))/σ_i)^2  : 各成分を次に近い整数へ倒した時の残差
 *  ratio = second/best  (大きいほど丸め解が際立つ=信頼できる)
 *
 * これは成分独立の近似で、相関を無視している。正しくは LAMBDA の
 * 整数最小二乗で第1/第2候補を探索して比をとる(→ lambda() をTODO実装後に差し替え)。 */
int amb_resolve(const double *a, const double *Q, int n,
                double *out, double *ratio, double *work) {
    (void)work;
    if (n <= 0) { *ratio = 0.0; return 0; }
    double best = 0.0, second = 0.0;
    double worst_frac = 0.0;
    for (int i = 0; i < n; i++) {
        double var = Q[i*n + i];
        double sig2 = (var > 1e-12) ? var : 1e-12;
        double r = floor(a[i] + 0.5);           /* 最近整数 */
        double frac = a[i] - r;                 /* [-0.5,0.5] */
        double other = (frac >= 0.0) ? r + 1.0 : r - 1.0;  /* 次に近い整数 */
        out[i] = r;
        best   += (frac*frac) / sig2;
        double df = a[i] - other;
        second += (df*df) / sig2;
        if (fabs(frac) > worst_frac) worst_frac = fabs(frac);
    }
    *ratio = (best > 1e-12) ? (second / best) : 999.0;
    /* 採否は呼び出し側が ratio>=ratio_min で判断するが、
     * どの成分も整数から離れすぎている場合はここでも弾く。 */
    if (worst_frac > 0.4) return 0;
    return 1;
}

int lambda(const double *a, const double *Q, int n, int m,
           double *cands, double *res) {
    (void)a; (void)Q; (void)n; (void)m; (void)cands; (void)res;
    /* TODO: LAMBDA法(Teunissen) — Z変換で去相関→整数最小二乗探索。
     *       de Jonge & Tiberius のアルゴリズムを固定サイズで実装する。 */
    return -1;
}
