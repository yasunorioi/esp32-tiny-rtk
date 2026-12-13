/* ubx_sfrbx.h : UBX-RXM-SFRBX payload → 放送暦 eph_t (GPS/QZS LNAV, GAL I/NAV)
 *
 * サブフレーム/ページを衛星ごとに蓄積し、1衛星分の暦が揃ったら nav->eph[sat-1] を更新。
 * 移植元: RTKLIB rcv/ublox.c(decode_nav/decode_enav)+ rcvraw.c(decode_subfrm1-3/
 * decode_gal_inav)。出力規約は eval/rinex.c に一致(A=sqrtA², GAL週=gst週+1024)。
 * BDS(D1)/GLONASS/SBAS は意図的に除外。C99・動的確保なし。 */
#ifndef IO_UBX_SFRBX_H
#define IO_UBX_SFRBX_H

#include <stdint.h>
#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 衛星ごとのサブフレーム/ページ蓄積バッファ。
 * GPS/QZS: サブフレーム1,2,3 を 24bit×10=30B ずつ [0..89]。
 * GAL I/NAV: word type t を 16B ずつ [t*16..]、[112] に受信済 type のビットフラグ。 */
typedef struct {
    uint8_t subfrm[MAXSAT][128];
} sfrbx_state_t;

/* UBX-RXM-SFRBX の payload(6バイトUBXヘッダ除去後, 長さ len)を復号。
 * 暦が1衛星分揃って nav->eph[sat-1] を更新したら その satno(>0) を返す。
 * 未完成/対象外(BDS等)は 0。長さ不正は -1。 */
int ubx_decode_sfrbx(const uint8_t *payload, int len, nav_t *nav, sfrbx_state_t *st);

#ifdef __cplusplus
}
#endif

#endif /* IO_UBX_SFRBX_H */
