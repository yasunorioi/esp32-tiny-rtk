/* bits.c : getbitu/getbits/setbitu/crc24q (RTKLIB rtkcmn.c 準拠)。bits.h 参照。 */
#include "bits.h"

uint32_t getbitu(const uint8_t *buff, int pos, int len) {
    uint32_t bits = 0;
    for (int i = pos; i < pos + len; i++)
        bits = (bits << 1) + ((buff[i / 8] >> (7 - i % 8)) & 1u);
    return bits;
}

int32_t getbits(const uint8_t *buff, int pos, int len) {
    uint32_t bits = getbitu(buff, pos, len);
    if (len <= 0 || 32 <= len || !(bits & (1u << (len - 1))))
        return (int32_t)bits;
    return (int32_t)(bits | (~0u << len));   /* 符号拡張 */
}

void setbitu(uint8_t *buff, int pos, int len, uint32_t data) {
    uint32_t mask = 1u << (len - 1);
    if (len <= 0 || 32 < len) return;
    for (int i = pos; i < pos + len; i++, mask >>= 1) {
        if (data & mask) buff[i / 8] |=  (1u << (7 - i % 8));
        else             buff[i / 8] &= ~(1u << (7 - i % 8));
    }
}

uint32_t crc24q(const uint8_t *buff, int len) {
    uint32_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= (uint32_t)buff[i] << 16;
        for (int j = 0; j < 8; j++) {
            crc <<= 1;
            if (crc & 0x1000000) crc ^= 0x1864CFB;
        }
    }
    return crc & 0xFFFFFF;
}
