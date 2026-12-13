/* gnss.h : 受信機非依存の共通インターフェース。
 * 実装は受信機ごと(gnss_f9p.cpp=UBX, 将来 gnss_mosaic.cpp=SBF)で、
 * ビルドフラグ -DGNSS_<機種> で1つだけコンパイルされる。
 *
 * 現段階は bring-up 用(生観測の有効化と流量集計)。コアへ繋ぐ段で
 * int gnss_get_obs(obs_t*) を足して RAWX/SFRBX → obs_t/nav_t を返す。 */
#ifndef GNSS_H
#define GNSS_H

#include <stdint.h>
#include <stdbool.h>
#include "rtk_types.h"      /* obs_t (core/。platformio の -I../core で解決) */

/* bring-up 集計(1秒窓のカウンタ + 直近値) */
typedef struct {
    uint32_t bytes;        /* 窓内の受信バイト数 */
    uint32_t rawx;         /* 窓内の生観測メッセージ数(UBX-RXM-RAWX等) */
    uint32_t sfrbx;        /* 窓内の暦サブフレーム数 */
    uint32_t nmea;         /* 窓内のNMEA文数 */
    int      last_meas;    /* 直近の生観測メッセージの観測数(sat×freq) */
    int      neph;         /* 放送暦(SFRBX)が揃った衛星数 */
    int8_t   ack;          /* 設定応答: 1=ACK, -1=NAK, 0=未 */
    char     last_gga[128];/* 直近のGGA文([0]非0で有効) */
} gnss_stat_t;

void gnss_begin(void);                              /* 受信機を設定(baud/生観測有効化) */
void gnss_service(void);                            /* loopで呼ぶ: 受信バイトを処理 */
void gnss_get_stat(gnss_stat_t *out, bool reset);   /* 集計取得(resetで窓カウンタをクリア) */

/* 直近エポックの rover 観測を out にコピー。新規エポックがあれば 1(消費)、無ければ 0。
 * RAWX 1本=1エポック。gnss_service() で復号済みの最新 obs_t を返す。 */
int  gnss_get_obs(obs_t *out);

/* 蓄積中の放送暦(SFRBX復号)。rtk_process にそのまま渡せる。暦ありsat数は stat.neph。
 * 非const: base由来の暦(RTCM 1019等)で欠落satを埋める corr_fill_eph に渡すため。 */
nav_t *gnss_nav(void);

#endif /* GNSS_H */
