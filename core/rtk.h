/* rtk.h : RTKエンジン公開API
 *
 * 使い方:
 *   rtkopt_t opt = rtk_default_opt();
 *   rtk_t rtk; rtk_init(&rtk, &opt, base_ecef);
 *   for each epoch: rtk_process(&rtk, &rover_obs, &base_obs, &nav);  // rtk.sol に解
 *
 * 第一段の解法: 単独測位(SPP)→二重差分(DD)瞬時フロート最小二乗→丸め整数化。
 * 時間相関EKF と LAMBDA は今後の差し替え対象(rtk_amb.c / 下記 TODO 参照)。
 */
#ifndef RTK_H
#define RTK_H

#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    rtkopt_t opt;
    double   rb[3];          /* 基準局ECEF [m] (既知) */
    sol_t    sol;            /* 最新解 */
    gtime_t  tprev;
    int      initialized;

    /* --- EKF(時間相関フィルタ)状態 --- */
    double   x[NX];          /* 状態: [rover xyz(絶対)] + [SDアンビ B^s(cycle)]。double必須 */
    fp_t     P[NX*NX];       /* 共分散(混合精度: 既定float) */
    int      namb;           /* 現在のSDアンビ状態数 */
    int      ambsat[MAXAMB]; /* slot i の衛星(satno) */
    int      ambfrq[MAXAMB]; /* slot i の周波数band */
    int      refprev[4];     /* 前エポックの参照衛星(G,E,J,C) ヒステリシス用 */

    /* --- GF/MW サイクルスリップ検出の履歴(衛星×band。bandはband0とのペア、f=0未使用) --- */
    double   cs_gf[MAXSAT][NFREQ];  /* 前エポックの単一差分 geometry-free 位相 [m] */
    double   cs_mw[MAXSAT][NFREQ];  /* 単一差分 Melbourne-Wübbena WLアンビの走行平均 [cycle] */
    uint8_t  cs_n[MAXSAT][NFREQ];   /* MW走行平均のサンプル数(上限MW_NMAX<255) */
    uint8_t  cs_ok[MAXSAT][NFREQ];  /* 前値が有効か(連続性あり) */

    /* --- FIXホールド(AR低レート化): 検証済みDD整数を(sat,ref,frq)で保持。
     *     スリップ/参照衛星変化が無い限り LAMBDA/EKF を回さず固定WLSで位置伝播のみ。 --- */
    int      hold_valid;                 /* 保持整数が有効か */
    int      hold_n;                     /* 保持DD数 */
    int      hold_sat[MAXAMB];
    int      hold_ref[MAXAMB];
    int      hold_frq[MAXAMB];
    double   hold_N[MAXAMB];             /* DD固定整数 [cycle] */
    int      hold_age;                   /* ホールド継続epoch数 */
} rtk_t;

rtkopt_t rtk_default_opt(void);
void     rtk_init(rtk_t *rtk, const rtkopt_t *opt, const double *base_ecef);

/* 1エポック処理。戻り値 = sol.stat (SOLQ_*)。 */
int      rtk_process(rtk_t *rtk, const obs_t *rover, const obs_t *base,
                     const nav_t *nav);

#ifdef __cplusplus
}
#endif

#endif /* RTK_H */
