/* prec_test.c : 単精度(float)が測位幾何で使えるかの動的範囲検証
 * 絶対レンジ(~2e7 m)をmmで保持するには仮数部が足りるか。
 * floatは仮数24bit≈7桁十進 → 2e7 m では分解能 ~1-2 m。mm不可能。
 * 一方、差分(DD)後の小さい量はfloatでmm可。→ 混合精度の設計根拠。
 */
#include <stdio.h>
#include <math.h>

int main(void) {
    /* 汎用の受信機2点と衛星(概ねの値。動的範囲の実証が目的なので実位置は不要) */
    double rs[3] = { 15600000.0, 12800000.0, 17500000.0 };   /* 衛星ECEF ~2.6e7 */
    double rr[3] = { -3700000.0, 2900000.0, 4300000.0 };     /* rover (~6.4e6) */
    double rb[3] = { -3700400.0, 2899200.0, 4300600.0 };     /* base (基線~1km) */

    /* 倍精度の基準レンジ */
    double dsr=0, dbr=0;
    for (int k=0;k<3;k++){ double a=rs[k]-rr[k]; dsr+=a*a; }
    for (int k=0;k<3;k++){ double a=rs[k]-rb[k]; dbr+=a*a; }
    dsr=sqrt(dsr); dbr=sqrt(dbr);

    /* 単精度でレンジ計算(絶対値をfloatで保持) */
    float fsr=0, fbr=0;
    for (int k=0;k<3;k++){ float a=(float)rs[k]-(float)rr[k]; fsr+=a*a; }
    for (int k=0;k<3;k++){ float a=(float)rs[k]-(float)rb[k]; fbr+=a*a; }
    fsr=sqrtf(fsr); fbr=sqrtf(fbr);

    printf("=== 絶対レンジ(~2e7 m) ===\n");
    printf("rover: double=%.4f  float=%.4f  誤差=%.4f m\n", dsr, (double)fsr, fabs((double)fsr-dsr));
    printf("base : double=%.4f  float=%.4f  誤差=%.4f m\n", dbr, (double)fbr, fabs((double)fbr-dbr));

    /* 単一差分(rover-base) */
    double d_sd = dsr - dbr;
    float  f_sd = fsr - fbr;
    printf("\n=== SD = rover-base (~数百m) ===\n");
    printf("double=%.6f  float(絶対値をfloatで引き算)=%.6f  誤差=%.6f m\n",
           d_sd, (double)f_sd, fabs((double)f_sd - d_sd));

    /* 混合: 差分はdoubleで取り、結果(小)だけfloatに格納 */
    float f_sd_mixed = (float)(dsr - dbr);
    printf("混合(差分はdouble→結果のみfloat): float=%.6f  誤差=%.6f m\n",
           (double)f_sd_mixed, fabs((double)f_sd_mixed - d_sd));

    printf("\n=== float仮数部の分解能 ===\n");
    printf("2e7 m 近傍のfloat刻み = %.4f m\n", (double)(nextafterf(2e7f, 3e7f) - 2e7f));
    printf("3e2 m 近傍のfloat刻み = %.6f m\n", (double)(nextafterf(3e2f, 4e2f) - 3e2f));
    return 0;
}
