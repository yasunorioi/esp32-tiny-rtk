/* rtk_obs.h : 観測のマッチング・参照衛星選択 */
#ifndef RTK_OBS_H
#define RTK_OBS_H

#include "rtk_types.h"

/* obs配列からsatのインデックスを返す。無ければ-1 */
int obs_index(const obs_t *o, int sat);

/* システムごとに最大仰角の衛星を参照衛星に選ぶ。
 *   sats[n]   : 候補satno
 *   sys[n]    : 各satのシステム(SYS_*)
 *   el[n]     : 各satの仰角[rad]
 *   refsat[]  : SYS_GPS..BDS 各ビットに対応する参照satno(無ければ0)。
 *               呼び出し側で satsys()のビットで引く。
 * 戻り値: 参照衛星が選ばれたシステム数 */
int select_refsat(const int *sats, const int *sys, const double *el, int n,
                  int refsat[4]);

/* SYS_* ビット -> refsat[]配列の添字(0..3)。未対応は-1 */
int sys_index(int sys);

#endif /* RTK_OBS_H */
