/* ubx_sfrbx.c : SFRBX → eph_t (GPS/QZS LNAV, GAL I/NAV)。ubx_sfrbx.h 参照。
 * 移植元: RTKLIB rcv/ublox.c + rcvraw.c (BSD, T.Takasu)。 */
#include <string.h>
#include "ubx_sfrbx.h"
#include "bits.h"
#include "rtk_sat.h"

/* ---- 放送暦の 2^-n スケール定数(RTKLIB rtklib.h) ---- */
#define P2_5   0.03125
#define P2_19  1.907348632812500E-06
#define P2_29  1.862645149230957E-09
#define P2_31  4.656612873077393E-10
#define P2_32  2.328306436538696E-10
#define P2_33  1.164153218269348E-10
#define P2_34  5.820766091346740E-11
#define P2_43  1.136868377216160E-13
#define P2_46  1.421085471520200E-14
#define P2_55  2.775557561562891E-17
#define P2_59  1.734723475976810E-18
#define SC2RAD PI                       /* セミサークル→ラジアン */
#define GPS_WEEK_ROLL 2048              /* 10bit週→満週 (2019-04〜2038-11 有効) */

static uint32_t U4(const uint8_t *p) {  /* UBX little-endian U4 */
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static int ubx_sys(int gnssId) {        /* BDS/GLO/SBAS は 0(除外) */
    switch (gnssId) { case 0: return SYS_GPS; case 2: return SYS_GAL; case 5: return SYS_QZS; default: return 0; }
}

/* tow を [0,604800) へ正規化しつつ週を調整した gtime_t */
static gtime_t mkt(int week, double tow) {
    while (tow >= 604800.0) { tow -= 604800.0; week++; }
    while (tow <  0.0)      { tow += 604800.0; week--; }
    gtime_t t; t.week = week; t.tow = tow; return t;
}

/* ===== GPS/QZS LNAV: サブフレーム1,2,3(各30B)から暦 ===== */
static int decode_eph_gps(const uint8_t *b, eph_t *eph) {
    const uint8_t *s1 = b, *s2 = b + 30, *s3 = b + 60;
    if (getbitu(s1,43,3)!=1 || getbitu(s2,43,3)!=2 || getbitu(s3,43,3)!=3) return 0;

    int i, week, iodc0, iodc1, tgd, iode3;
    double tow, toc, toes, sqrtA;

    /* --- subframe 1 --- */
    tow   = getbitu(s1,24,17) * 6.0;             /* 送信時刻(HOW TOW) */
    i = 48;
    week  = getbitu(s1,i,10); i += 10;
    i += 2;                                       /* code on L2 */
    eph->sva = getbitu(s1,i,4); i += 4;
    eph->svh = getbitu(s1,i,6); i += 6;
    iodc0 = getbitu(s1,i,2);    i += 2;
    i += 1 + 87;                                  /* L2P flag + 予約 */
    tgd   = getbits(s1,i,8);    i += 8;
    iodc1 = getbitu(s1,i,8);    i += 8;
    toc   = getbitu(s1,i,16) * 16.0; i += 16;
    eph->f2 = getbits(s1,i,8)  * P2_55; i += 8;
    eph->f1 = getbits(s1,i,16) * P2_43; i += 16;
    eph->f0 = getbits(s1,i,22) * P2_31;
    eph->tgd  = (tgd == -128) ? 0.0 : tgd * P2_31;
    eph->iodc = (iodc0 << 8) + iodc1;
    week = week + GPS_WEEK_ROLL;

    /* --- subframe 2 --- */
    i = 48;
    eph->iode = getbitu(s2,i,8);  i += 8;
    eph->crs  = getbits(s2,i,16) * P2_5;         i += 16;
    eph->deln = getbits(s2,i,16) * P2_43*SC2RAD; i += 16;
    eph->M0   = getbits(s2,i,32) * P2_31*SC2RAD; i += 32;
    eph->cuc  = getbits(s2,i,16) * P2_29;        i += 16;
    eph->e    = getbitu(s2,i,32) * P2_33;        i += 32;
    eph->cus  = getbits(s2,i,16) * P2_29;        i += 16;
    sqrtA     = getbitu(s2,i,32) * P2_19;        i += 32;
    toes      = getbitu(s2,i,16) * 16.0;
    eph->A    = sqrtA * sqrtA;

    /* --- subframe 3 --- */
    i = 48;
    eph->cic  = getbits(s3,i,16) * P2_29;        i += 16;
    eph->OMG0 = getbits(s3,i,32) * P2_31*SC2RAD; i += 32;
    eph->cis  = getbits(s3,i,16) * P2_29;        i += 16;
    eph->i0   = getbits(s3,i,32) * P2_31*SC2RAD; i += 32;
    eph->crc  = getbits(s3,i,16) * P2_5;         i += 16;
    eph->omg  = getbits(s3,i,32) * P2_31*SC2RAD; i += 32;
    eph->OMGd = getbits(s3,i,24) * P2_43*SC2RAD; i += 24;
    iode3     = getbitu(s3,i,8); i += 8;
    eph->idot = getbits(s3,i,14) * P2_43*SC2RAD;
    if (iode3 != eph->iode || iode3 != (eph->iodc & 0xFF)) return 0;  /* IODE/IODC整合 */

    /* 週跨ぎ調整(RTKLIB decode_subfrm3) */
    if      (toes < tow - 302400.0) { week++; tow -= 604800.0; }
    else if (toes > tow + 302400.0) { week--; tow += 604800.0; }
    eph->week = week;
    eph->toe  = mkt(week, toes);
    eph->toc  = mkt(week, toc);
    return 1;
}

/* GPS/QZS: 1サブフレームを取り込み、id==3 で3枚揃えば暦を復号 */
static int sfrbx_gps(const uint8_t *p, int len, int sat, nav_t *nav, sfrbx_state_t *st) {
    if (len < 48) return -1;                      /* 10 words 必要 */
    uint32_t words[10];
    const uint8_t *q = p + 8;
    for (int i = 0; i < 10; i++, q += 4) words[i] = U4(q) >> 6;  /* パリティ6bit除去=24bitデータ */
    int id = (words[1] >> 2) & 7;
    if (id < 1 || id > 5) return -1;
    if (id > 3) return 0;                          /* アルマナック/ion-utc は暦に不要 */
    uint8_t *sf = st->subfrm[sat-1] + (id-1)*30;
    for (int i = 0; i < 10; i++) setbitu(sf, i*24, 24, words[i]);
    if (id != 3) return 0;
    eph_t eph; memset(&eph, 0, sizeof(eph));
    if (!decode_eph_gps(st->subfrm[sat-1], &eph)) return 0;
    eph.sat = sat;
    nav->eph[sat-1] = eph;
    return sat;
}

/* ===== Galileo I/NAV: word type 0..6 を蓄積し、7枚揃えば暦 ===== */
static int decode_eph_gal(const uint8_t *buff, eph_t *eph) {
    int i, time_f, week, svid, e5b_hs, e1b_hs, e5b_dvs, e1b_dvs, type[6], iod[4];
    double toes, toc, sqrtA, tow;

    i = 0;                                         /* word type 0 */
    type[0] = getbitu(buff,i,6);  i += 6;
    time_f  = getbitu(buff,i,2);  i += 2 + 88;
    week    = getbitu(buff,i,12); i += 12;
    tow     = getbitu(buff,i,20);

    i = 128;                                       /* word type 1 */
    type[1] = getbitu(buff,i,6);  i += 6;
    iod[0]  = getbitu(buff,i,10);  i += 10;
    toes    = getbitu(buff,i,14) * 60.0;           i += 14;
    eph->M0 = getbits(buff,i,32) * P2_31*SC2RAD;   i += 32;
    eph->e  = getbitu(buff,i,32) * P2_33;          i += 32;
    sqrtA   = getbitu(buff,i,32) * P2_19;

    i = 128*2;                                     /* word type 2 */
    type[2]  = getbitu(buff,i,6);  i += 6;
    iod[1]   = getbitu(buff,i,10); i += 10;
    eph->OMG0= getbits(buff,i,32) * P2_31*SC2RAD;  i += 32;
    eph->i0  = getbits(buff,i,32) * P2_31*SC2RAD;  i += 32;
    eph->omg = getbits(buff,i,32) * P2_31*SC2RAD;  i += 32;
    eph->idot= getbits(buff,i,14) * P2_43*SC2RAD;

    i = 128*3;                                     /* word type 3 */
    type[3]  = getbitu(buff,i,6);  i += 6;
    iod[2]   = getbitu(buff,i,10); i += 10;
    eph->OMGd= getbits(buff,i,24) * P2_43*SC2RAD;  i += 24;
    eph->deln= getbits(buff,i,16) * P2_43*SC2RAD;  i += 16;
    eph->cuc = getbits(buff,i,16) * P2_29;         i += 16;
    eph->cus = getbits(buff,i,16) * P2_29;         i += 16;
    eph->crc = getbits(buff,i,16) * P2_5;          i += 16;
    eph->crs = getbits(buff,i,16) * P2_5;          i += 16;
    eph->sva = getbitu(buff,i,8);

    i = 128*4;                                     /* word type 4 */
    type[4]  = getbitu(buff,i,6);  i += 6;
    iod[3]   = getbitu(buff,i,10); i += 10;
    svid     = getbitu(buff,i,6);  i += 6;
    eph->cic = getbits(buff,i,16) * P2_29;         i += 16;
    eph->cis = getbits(buff,i,16) * P2_29;         i += 16;
    toc      = getbitu(buff,i,14) * 60.0;          i += 14;
    eph->f0  = getbits(buff,i,31) * P2_34;         i += 31;
    eph->f1  = getbits(buff,i,21) * P2_46;         i += 21;
    eph->f2  = getbits(buff,i,6)  * P2_59;

    i = 128*5;                                     /* word type 5 */
    type[5]  = getbitu(buff,i,6);  i += 6 + 41;
    eph->tgd = getbits(buff,i,10) * P2_32;         i += 10;  /* BGD E5a/E1 (単tgdに格納) */
    i += 10;                                                 /* BGD E5b/E1 は未使用 */
    e5b_hs   = getbitu(buff,i,2);  i += 2;
    e1b_hs   = getbitu(buff,i,2);  i += 2;
    e5b_dvs  = getbitu(buff,i,1);  i += 1;
    e1b_dvs  = getbitu(buff,i,1);

    if (type[0]!=0||type[1]!=1||type[2]!=2||type[3]!=3||type[4]!=4) return 0;
    if (time_f != 2) return 0;
    if (iod[0]!=iod[1]||iod[0]!=iod[2]||iod[0]!=iod[3]) return 0;
    if (!(eph->sat = satno(SYS_GAL, svid))) return 0;

    eph->A = sqrtA * sqrtA;
    eph->iode = eph->iodc = iod[0];
    eph->svh = (e5b_hs<<7)|(e5b_dvs<<6)|(e1b_hs<<1)|e1b_dvs;

    /* GST(week,tow) → GPST。week跨ぎ調整後 GPS週 = gst週+1024。 */
    double tt = toes - tow;
    if      (tt >  302400.0) week--;
    else if (tt < -302400.0) week++;
    eph->week = week + 1024;
    eph->toe  = mkt(week + 1024, toes);
    eph->toc  = mkt(week + 1024, toc);
    return 1;
}

/* Galileo: 1ページ(even+odd 2ワード)を取り込み、type0-6 が揃えば暦 */
static int sfrbx_gal(const uint8_t *p, int len, int sat, nav_t *nav, sfrbx_state_t *st) {
    if (len < 40) return -1;                       /* 8 words 必要 */
    uint8_t buff[32], crc_buff[26] = {0};
    const uint8_t *q = p + 8;
    for (int i = 0, k = 0; i < 8; i++, q += 4)     /* 各32bitワードをbig-endian化 */
        for (int j = 0; j < 4; j++) buff[k++] = q[3-j];

    int part1 = getbitu(buff,0,1),  page1 = getbitu(buff,1,1);
    int part2 = getbitu(buff+16,0,1), page2 = getbitu(buff+16,1,1);
    if (page1 == 1 || page2 == 1) return 0;        /* alert page */
    if (part1 != 0 || part2 != 1) return -1;        /* even→odd でない */

    /* ページCRC (4パッド + 114 + 82 bit) */
    for (int i = 0, j = 4;   i < 15; i++, j += 8) setbitu(crc_buff, j, 8, getbitu(buff,   i*8, 8));
    for (int i = 0, j = 118; i < 11; i++, j += 8) setbitu(crc_buff, j, 8, getbitu(buff+16, i*8, 8));
    if (crc24q(crc_buff, 25) != getbitu(buff+16, 82, 24)) return -1;

    int type = getbitu(buff, 2, 6);
    if (type > 6) return 0;                         /* 暦/ion/utc 以外は無視 */
    uint8_t *frm = st->subfrm[sat-1];
    if (type == 2) frm[112] = 0;                    /* word0-6 フラグをクリア */

    int k = type * 16;                              /* ページデータ 112+16bit を格納 */
    for (int i = 0, j = 2; i < 14; i++, j += 8) frm[k++] = (uint8_t)getbitu(buff,    j, 8);
    for (int i = 0, j = 2; i <  2; i++, j += 8) frm[k++] = (uint8_t)getbitu(buff+16, j, 8);

    frm[112] |= (1 << type);
    if (frm[112] != 0x7F) return 0;                 /* type0-6 未達 */

    eph_t eph; memset(&eph, 0, sizeof(eph));
    if (!decode_eph_gal(frm, &eph)) return 0;
    if (eph.sat != sat) return -1;
    nav->eph[sat-1] = eph;
    return sat;
}

int ubx_decode_sfrbx(const uint8_t *p, int len, nav_t *nav, sfrbx_state_t *st) {
    if (len < 8) return -1;
    int sys = ubx_sys(p[0]);
    if (!sys) return 0;                             /* BDS/GLO/SBAS 除外 */
    int sat = satno(sys, p[1]);                     /* QZS svId=1..10(+192しない) */
    if (!sat) return 0;
    if (sys == SYS_GPS || sys == SYS_QZS) return sfrbx_gps(p, len, sat, nav, st);
    return sfrbx_gal(p, len, sat, nav, st);
}
