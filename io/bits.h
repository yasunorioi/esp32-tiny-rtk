/* bits.h : MSBファーストのビット抽出/設定 と CRC24Q。
 * RTKLIB (rtkcmn.c) の getbitu/getbits/setbitu/rtk_crc24q と同一仕様。
 * SFRBX(サブフレーム組立/暦)と RTCM(MSM/座標) の両復号で共有。C99。 */
#ifndef IO_BITS_H
#define IO_BITS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* buff の bit 位置 pos から len ビットを MSB-first で取り出す(符号無し/符号付き) */
uint32_t getbitu(const uint8_t *buff, int pos, int len);
int32_t  getbits(const uint8_t *buff, int pos, int len);
/* data の下位 len ビットを buff の bit 位置 pos へ MSB-first で書く */
void     setbitu(uint8_t *buff, int pos, int len, uint32_t data);
/* RTCM/Galileo の CRC-24Q (多項式 0x1864CFB)。先頭 len バイトに対して計算 */
uint32_t crc24q(const uint8_t *buff, int len);

#ifdef __cplusplus
}
#endif

#endif /* IO_BITS_H */
