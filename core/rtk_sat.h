/* rtk_sat.h : 衛星ID/周波数・時刻・放送暦→衛星位置/時計・幾何(仰角方位角) */
#ifndef RTK_SAT_H
#define RTK_SAT_H

#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 衛星連番(satno)とシステム/PRNの相互変換 */
int    satno(int sys, int prn);          /* 失敗0 */
int    satsys(int sat, int *prn);        /* satのシステムを返しprnを設定 */
double sat2freq(int sat, int band);      /* band0=L1系, band1=L2/E5b系, band2=L5/E5a系。[Hz] */

/* 時刻差 a-b [s] (週番号を考慮) */
double gtime_diff(gtime_t a, gtime_t b);

/* 放送暦から時刻tの衛星ECEF位置 rs[3] と時計バイアス *dts[s] を計算。成功0/失敗-1 */
int    eph2pos(const eph_t *eph, gtime_t t, double *rs, double *dts);

/* rover ECEF位置 rr[3] から見た衛星 rs[3] の方位角/仰角 azel[2]={az,el}[rad] */
void   sat_azel(const double *rr, const double *rs, double *azel);

#ifdef __cplusplus
}
#endif

#endif /* RTK_SAT_H */
