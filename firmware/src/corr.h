/* corr.h : 補正源(基準局RTCM)の受信機非依存インターフェース。
 * 実装は corr_ntrip.cpp(NTRIP over WiFi)等で、ビルドフラグ -DCORR_<源> で選択。
 * bring-up 段は RTCM3 の種別/流量を集計。コア接続段で get_obs(obs_t*,base座標) を足す。 */
#ifndef CORR_H
#define CORR_H

#include <stdint.h>
#include <stdbool.h>
#include "rtk_types.h"      /* obs_t, gtime_t (core/。-I../core で解決) */

typedef struct { uint16_t type; uint16_t cnt; } corr_msg_t;

typedef struct {
    bool     link_up;        /* 補正リンク(WiFi+caster)確立済か */
    char     ip[16];         /* 取得IP(表示用) */
    uint32_t bytes;          /* 窓内の受信バイト */
    uint32_t frames;         /* 窓内の正常RTCM3フレーム(CRC一致) */
    uint32_t crc_err;        /* 窓内のCRC不一致 */
    corr_msg_t types[12];    /* 窓内に見たRTCMメッセージ種別と数 */
    int      ntypes;
    int      base_nsat;      /* 直近に復号した基準局epochの衛星数 */
    bool     ecef_ok;        /* 1005/1006 で基準局ECEFを取得済か */
    double   ecef[3];        /* 基準局ARP ECEF [m] */
} corr_stat_t;

void corr_begin(void);                              /* WiFi(ポータル)接続→caster接続 */
void corr_service(void);                            /* loopで呼ぶ: RTCM受信/再接続 */
void corr_get_stat(corr_stat_t *out, bool reset);   /* 集計取得(resetで窓クリア) */

/* MSM の tow→週解決に使う基準時刻(rover現在時刻)を設定。epochごとに main が渡す。 */
void corr_set_ref_time(gtime_t t);
/* 直近に復号完了した基準局観測を out に、ARP座標を ecef[3] に。新規epochがあれば 1、無ければ 0。 */
int  corr_get_obs(obs_t *out, double ecef[3]);

#endif /* CORR_H */
