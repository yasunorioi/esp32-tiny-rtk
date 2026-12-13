/* ubx_rawx.h : UBX-RXM-RAWX payload → obs_t 復号 (GPS/GAL/QZS, BDS除外)
 *
 * ホスト(eval)とファーム(ESP32)で共有する C99・動的確保なし。
 * 出力規約は eval/rinex.c (convbin が出す RINEX の読み口) に一致させる:
 *   band0=L1系, band1=L2/E5b系, band2=L5/E5a系 (F9Pは2周波=band2は空)
 *   satno 連番, P[m]/L[cycle], 同一band内に複数信号が来たら先勝ち(=civil優先想定)。
 * BDS(gnssId=3)は過去結果で逆効果のため意図的に除外。
 */
#ifndef IO_UBX_RAWX_H
#define IO_UBX_RAWX_H

#include <stdint.h>
#include "rtk_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* locktime/half-cycle のエポック間履歴(LLI スリップ判定用)。rover 1面を常駐。 */
typedef struct {
    uint16_t lockt[MAXSAT][NFREQ];  /* 前エポックの locktime [ms] */
    uint8_t  half [MAXSAT][NFREQ];  /* 前エポックの half-cycle subtracted フラグ */
    uint8_t  seen [MAXSAT][NFREQ];  /* その(sat,band)を過去に観測したか */
} rawx_state_t;

/* UBX-RXM-RAWX の payload(先頭6バイトUBXヘッダを除いた本体, 長さ len)を obs に復号。
 * st!=NULL ならエポック間 locktime 履歴から LLI(bit0=slip, bit1=half-cycle未確定)を立てる。
 * 戻り値: obs->n にセットした衛星数(>=0)。長さ不正は -1。 */
int ubx_decode_rawx(const uint8_t *payload, int len, obs_t *obs, rawx_state_t *st);

#ifdef __cplusplus
}
#endif

#endif /* IO_UBX_RAWX_H */
