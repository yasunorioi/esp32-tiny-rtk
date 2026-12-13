/* rtcm_msm.h : RTCM3 MSM4 → 基準局 obs_t, および 1005/1006 → 基準局ECEF
 *
 * 対象: 1074(GPS)/1094(GAL)/1114(QZS) の MSM4、1005/1006(基準局ARP)。
 * BDS(1124)は過去結果で逆効果のため意図的に除外。
 * 移植元: RTKLIB rtcm3.c(decode_msm_head/decode_msm4/save_msm_obs/decode_type1005-6)。
 * 出力規約は eval/rinex.c に一致(band0=L1系/band1=L2・E5b系/band2=L5系, 同band civil優先)。
 * 入力フレームは先頭 0xD3 の完全な RTCM3 フレーム(CRC検証は呼び出し側)。C99。 */
#ifndef IO_RTCM_MSM_H
#define IO_RTCM_MSM_H

#include <stdint.h>
#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* MSM の複数メッセージ(同一epochのGPS/GAL/QZS)を1つのobsに束ねる累積状態 */
typedef struct {
    obs_t   obs;                 /* 累積中epoch */
    int     have;                /* obs に有効epochが入っているか */
    uint8_t lock[MAXSAT][NFREQ]; /* 前epochの lock-time indicator(RTKLIB lossoflockでスリップ判定) */
} rtcm_obs_t;

/* MSM4 フレームを復号。ref=tow→週解決用の概略時刻(rover現在時刻など、週だけ使う)。
 * 新しいepochの開始を検出したら直前の完成epochを out にコピーして 1 を返す(呼び出し側が消費)。
 * まだ同一epochを累積中なら 0。MSM4以外/対象外sys(BDS含む)は 0。長さ/CRC以前の不正は -1。
 * ストリーム終端では st->have なら st->obs が最後の未emit epoch。 */
int rtcm_decode_msm4(const uint8_t *frame, int len, gtime_t ref, rtcm_obs_t *st, obs_t *out);

/* 1005/1006 → 基準局ARPのECEF[m] を ecef[3] に。対象メッセージなら 1、非対象 0。
 * アンテナ高(1006)は別補正扱いで加算しない(ARP位置をそのまま基準座標とする)。 */
int rtcm_decode_sta(const uint8_t *frame, int len, double *ecef);

#ifdef __cplusplus
}
#endif

#endif /* IO_RTCM_MSM_H */
