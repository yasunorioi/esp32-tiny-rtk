/* rtcm_nav.c : RTCM3 暦(1019 GPS/1044 QZS/1046 GAL I/NAV)→ eph_t。rtcm_nav.h 参照。
 * 移植元: RTKLIB rtcm3.c (BSD, T.Takasu)。 */
#include <string.h>
#include "rtcm_nav.h"
#include "bits.h"
#include "rtk_sat.h"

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
#define SC2RAD PI
#define GPS_WEEK_ROLL 2048               /* 10bit週→満週(2019-04〜2038-11) */

static gtime_t mkt(int week, double tow) {
    while (tow >= 604800.0) { tow -= 604800.0; week++; }
    while (tow <  0.0)      { tow += 604800.0; week--; }
    gtime_t t; t.week = week; t.tow = tow; return t;
}

/* ---- 1019: GPS LNAV ephemeris ---- */
static int dec_1019(const uint8_t *b, eph_t *out) {
    int i = 24 + 12;
    eph_t e; memset(&e, 0, sizeof(e));
    double toc, sqrtA; int prn, week, tgd;
    prn   = getbitu(b,i,6);               i += 6;
    week  = getbitu(b,i,10);              i += 10;
    e.sva = getbitu(b,i,4);               i += 4;
    i += 2;                               /* code on L2 */
    e.idot= getbits(b,i,14)*P2_43*SC2RAD; i += 14;
    e.iode= getbitu(b,i,8);               i += 8;
    toc   = getbitu(b,i,16)*16.0;         i += 16;
    e.f2  = getbits(b,i,8)*P2_55;         i += 8;
    e.f1  = getbits(b,i,16)*P2_43;        i += 16;
    e.f0  = getbits(b,i,22)*P2_31;        i += 22;
    e.iodc= getbitu(b,i,10);              i += 10;
    e.crs = getbits(b,i,16)*P2_5;         i += 16;
    e.deln= getbits(b,i,16)*P2_43*SC2RAD; i += 16;
    e.M0  = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.cuc = getbits(b,i,16)*P2_29;        i += 16;
    e.e   = getbitu(b,i,32)*P2_33;        i += 32;
    e.cus = getbits(b,i,16)*P2_29;        i += 16;
    sqrtA = getbitu(b,i,32)*P2_19;        i += 32;
    double toes = getbitu(b,i,16)*16.0;   i += 16;
    e.cic = getbits(b,i,16)*P2_29;        i += 16;
    e.OMG0= getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.cis = getbits(b,i,16)*P2_29;        i += 16;
    e.i0  = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.crc = getbits(b,i,16)*P2_5;         i += 16;
    e.omg = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.OMGd= getbits(b,i,24)*P2_43*SC2RAD; i += 24;
    tgd   = getbits(b,i,8);               i += 8;
    e.svh = getbitu(b,i,6);
    if (prn >= 40) return 0;              /* SBAS は除外 */
    int sat = satno(SYS_GPS, prn); if (!sat) return 0;
    e.sat = sat; e.tgd = tgd * P2_31; e.A = sqrtA*sqrtA;
    e.week = week + GPS_WEEK_ROLL;
    e.toe = mkt(e.week, toes); e.toc = mkt(e.week, toc);
    *out = e;
    return sat;
}

/* ---- 1044: QZSS LNAV ephemeris ---- */
static int dec_1044(const uint8_t *b, eph_t *out) {
    int i = 24 + 12;
    eph_t e; memset(&e, 0, sizeof(e));
    double toc, sqrtA; int prn, week, tgd;
    prn   = getbitu(b,i,4);               i += 4;   /* QZS: 1..10(そのまま satno へ) */
    toc   = getbitu(b,i,16)*16.0;         i += 16;
    e.f2  = getbits(b,i,8)*P2_55;         i += 8;
    e.f1  = getbits(b,i,16)*P2_43;        i += 16;
    e.f0  = getbits(b,i,22)*P2_31;        i += 22;
    e.iode= getbitu(b,i,8);               i += 8;
    e.crs = getbits(b,i,16)*P2_5;         i += 16;
    e.deln= getbits(b,i,16)*P2_43*SC2RAD; i += 16;
    e.M0  = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.cuc = getbits(b,i,16)*P2_29;        i += 16;
    e.e   = getbitu(b,i,32)*P2_33;        i += 32;
    e.cus = getbits(b,i,16)*P2_29;        i += 16;
    sqrtA = getbitu(b,i,32)*P2_19;        i += 32;
    double toes = getbitu(b,i,16)*16.0;   i += 16;
    e.cic = getbits(b,i,16)*P2_29;        i += 16;
    e.OMG0= getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.cis = getbits(b,i,16)*P2_29;        i += 16;
    e.i0  = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.crc = getbits(b,i,16)*P2_5;         i += 16;
    e.omg = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.OMGd= getbits(b,i,24)*P2_43*SC2RAD; i += 24;
    e.idot= getbits(b,i,14)*P2_43*SC2RAD; i += 14;
    i += 2;                               /* code */
    week  = getbitu(b,i,10);              i += 10;
    e.sva = getbitu(b,i,4);               i += 4;
    e.svh = getbitu(b,i,6);               i += 6;
    tgd   = getbits(b,i,8);               i += 8;
    e.iodc= getbitu(b,i,10);
    int sat = satno(SYS_QZS, prn); if (!sat) return 0;
    e.sat = sat; e.tgd = tgd * P2_31; e.A = sqrtA*sqrtA;
    e.week = week + GPS_WEEK_ROLL;
    e.toe = mkt(e.week, toes); e.toc = mkt(e.week, toc);
    *out = e;
    return sat;
}

/* ---- 1046: Galileo I/NAV ephemeris ---- */
static int dec_1046(const uint8_t *b, eph_t *out) {
    int i = 24 + 12;
    eph_t e; memset(&e, 0, sizeof(e));
    double toc, sqrtA; int prn, week, e5b_hs, e5b_dvs, e1_hs, e1_dvs;
    prn   = getbitu(b,i,6);               i += 6;
    week  = getbitu(b,i,12);              i += 12;
    e.iode= getbitu(b,i,10);              i += 10;
    e.sva = getbitu(b,i,8);               i += 8;
    e.idot= getbits(b,i,14)*P2_43*SC2RAD; i += 14;
    toc   = getbitu(b,i,14)*60.0;         i += 14;
    e.f2  = getbits(b,i,6)*P2_59;         i += 6;
    e.f1  = getbits(b,i,21)*P2_46;        i += 21;
    e.f0  = getbits(b,i,31)*P2_34;        i += 31;
    e.crs = getbits(b,i,16)*P2_5;         i += 16;
    e.deln= getbits(b,i,16)*P2_43*SC2RAD; i += 16;
    e.M0  = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.cuc = getbits(b,i,16)*P2_29;        i += 16;
    e.e   = getbitu(b,i,32)*P2_33;        i += 32;
    e.cus = getbits(b,i,16)*P2_29;        i += 16;
    sqrtA = getbitu(b,i,32)*P2_19;        i += 32;
    double toes = getbitu(b,i,14)*60.0;   i += 14;
    e.cic = getbits(b,i,16)*P2_29;        i += 16;
    e.OMG0= getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.cis = getbits(b,i,16)*P2_29;        i += 16;
    e.i0  = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.crc = getbits(b,i,16)*P2_5;         i += 16;
    e.omg = getbits(b,i,32)*P2_31*SC2RAD; i += 32;
    e.OMGd= getbits(b,i,24)*P2_43*SC2RAD; i += 24;
    e.tgd = getbits(b,i,10)*P2_32;        i += 10;   /* BGD E5a/E1 */
    i += 10;                              /* BGD E5b/E1 未使用 */
    e5b_hs = getbitu(b,i,2);              i += 2;
    e5b_dvs= getbitu(b,i,1);              i += 1;
    e1_hs  = getbitu(b,i,2);              i += 2;
    e1_dvs = getbitu(b,i,1);
    int sat = satno(SYS_GAL, prn); if (!sat) return 0;
    e.sat = sat; e.iodc = e.iode; e.A = sqrtA*sqrtA;
    e.svh = (e5b_hs<<7)|(e5b_dvs<<6)|(e1_hs<<1)|e1_dvs;
    e.week = week + 1024;                 /* gal-week = gst週+1024 = GPS週 */
    e.toe = mkt(e.week, toes); e.toc = mkt(e.week, toc);
    *out = e;
    return sat;
}

int rtcm_decode_eph(const uint8_t *frame, int len, eph_t *out) {
    int type = getbitu(frame, 24, 12);
    int need;                             /* payload最小bit数(RTKLIB準拠, i=36起点) */
    switch (type) {
        case 1019: need = 476; break;
        case 1044: need = 473; break;
        case 1046: need = 492; break;
        default: return 0;                /* 1045(F/NAV)/1042(BDS)/1020(GLO)等は無視 */
    }
    if (36 + need > len * 8) return -1;
    switch (type) {
        case 1019: return dec_1019(frame, out);
        case 1044: return dec_1044(frame, out);
        case 1046: return dec_1046(frame, out);
    }
    return 0;
}
