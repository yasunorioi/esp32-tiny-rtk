/* rtcm_nav.h : RTCM3 放送暦メッセージ → eph_t (GPS 1019 / QZS 1044 / GAL I/NAV 1046)
 *
 * 更新後の基地局が暦も配信するようになったので、base経由で暦を取得できる
 * (rover SFRBX依存を減らす・J02等の取りこぼし解消)。移植元: RTKLIB rtcm3.c
 * decode_type1019/1044/1046。GAL F/NAV(1045)は I/NAV(1046)で足りるため除外、
 * BDS(1042)/GLONASS(1020)も除外。出力規約は ubx_sfrbx と同一(A=sqrtA², GAL週+1024)。C99。 */
#ifndef IO_RTCM_NAV_H
#define IO_RTCM_NAV_H

#include <stdint.h>
#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* RTCM3フレーム(先頭0xD3)の暦メッセージを 1衛星分の eph_t (*out) に復号。
 * 復号できたら satno(>0)、対象外メッセージは 0、長さ不正は -1。
 * 格納は呼び出し側(nav_t でも小型storeでも)。 */
int rtcm_decode_eph(const uint8_t *frame, int len, eph_t *out);

#ifdef __cplusplus
}
#endif

#endif /* IO_RTCM_NAV_H */
