/* base_coast.h : 基準局観測の時刻外挿(短地平線coast)
 *
 * NTRIP遅延/base<roverレート/軽ジッタに備え、直近2つのbase epochから位相・擬似距離の
 * レートを finite-diff し rover時刻へ線形外挿する。ホスト(eval/test_basegap)とファーム
 * (corr)で同一コードを使う。【実測(2026-12-13)】有効地平線は age<=~1.5s
 * (超えると搬送波位相の加速度項が sub-cycle 誤差→FIX崩壊＆断後フィルタ汚染)。長断は
 * 外挿せず素通り(EKF状態保持)かrover単独coastが正解。C99・動的確保なし。 */
#ifndef IO_BASE_COAST_H
#define IO_BASE_COAST_H

#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* b0=target以前で最新の利用可能base, b1=その前。各sat/bandで rate=(b0-b1)/dt を出し
 * target時刻へ線形外挿した観測を out に作る。rateが取れた(両epoch有効・位相スリップ無・
 * 基線0.1-3.0s)観測のみ出力(stale値のZOHは擬似800m/位相4000cyc級誤差で有害なので除外)。
 * age=gtime_diff(target,b0->time) が [-0.6, maxage] の外なら out->n=0。 */
void base_extrap(const obs_t *b0, const obs_t *b1, gtime_t target, double maxage, obs_t *out);

#ifdef __cplusplus
}
#endif

#endif /* IO_BASE_COAST_H */
