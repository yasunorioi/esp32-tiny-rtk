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

typedef struct {
    rtkopt_t opt;
    double   rb[3];          /* 基準局ECEF [m] (既知) */
    sol_t    sol;            /* 最新解 */
    gtime_t  tprev;
    int      initialized;

    /* --- 以下は将来のEKF(時間相関フィルタ)用に予約。第一段では未使用 --- */
    double   x[NX];          /* 状態: [rover xyz] + [DDアンビ(cycle)] */
    double   P[NX*NX];       /* 共分散 */
    int      namb;           /* 現在のアンビ状態数 */
    int      ambsat[MAXAMB];
    int      ambfrq[MAXAMB];
} rtk_t;

rtkopt_t rtk_default_opt(void);
void     rtk_init(rtk_t *rtk, const rtkopt_t *opt, const double *base_ecef);

/* 1エポック処理。戻り値 = sol.stat (SOLQ_*)。 */
int      rtk_process(rtk_t *rtk, const obs_t *rover, const obs_t *base,
                     const nav_t *nav);

#endif /* RTK_H */
