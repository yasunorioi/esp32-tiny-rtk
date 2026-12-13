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
/* 基準局ARPのECEFが既知(1005/1006受信済)なら ecef[3] に入れて 1、未取得なら 0。 */
int  corr_base_ecef(double ecef[3]);
/* 直近2つのbase epochから t時刻へ外挿した基準局観測を out に。得られれば 1(base<rover/
 * 軽遅延を短地平線externalで橋渡し)。base無/古すぎ(age>maxage)/外挿不能なら 0。 */
int  corr_get_base_at(gtime_t t, double maxage, obs_t *out);
/* RTCM暦(1019/1044/1046)で得た base 由来の暦で、nav の欠落sat(eph.sat==0)を埋める。
 * rover SFRBX の取りこぼし(例QZS J02)を基準局暦で補完する。 */
void corr_fill_eph(nav_t *nav);

#endif /* CORR_H */
