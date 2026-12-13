/* ubx_rawx.c : UBX-RXM-RAWX payload → obs_t (GPS/GAL/QZS)。ubx_rawx.h 参照。 */
#include <string.h>
#include "ubx_rawx.h"
#include "rtk_sat.h"

/* ---- UBX は little-endian。x86/ESP32(S3)とも LE なので memcpy で読む ---- */
static uint8_t  U1(const uint8_t *p){ return p[0]; }
static uint16_t U2(const uint8_t *p){ return (uint16_t)(p[0] | (p[1] << 8)); }
static double   R8(const uint8_t *p){ double v; memcpy(&v, p, 8); return v; }
static float    R4(const uint8_t *p){ float  v; memcpy(&v, p, 4); return v; }

/* u-blox gnssId → コアの SYS_*。BDS(3)/SBAS(1)/GLONASS(6)は 0(除外) */
static int ubx_sys(int gnssId) {
    switch (gnssId) {
        case 0: return SYS_GPS;
        case 2: return SYS_GAL;
        case 5: return SYS_QZS;
        default: return 0;
    }
}

/* (gnssId,sigId) → band 添字(0..NFREQ-1)。未使用信号は -1。
 * u-blox UBX-RXM-RAWX の sigId 表(M9/F9/F10共通)に基づき、F9P(L1/L2)と F10N(L1/L5)の
 * 両方を1枚でカバー。受信機がどの信号を出すかに依らずマップ=受信機非依存:
 *   band0=L1系, band1=L2/E5b系, band2=L5/E5a系(1176.45MHz)
 * GPS : 0=L1C/A(b0), 3=L2CL 4=L2CM(b1), 6=L5I 7=L5Q(b2)
 * GAL : 0=E1C 1=E1B(b0), 5=E5bI 6=E5bQ(b1), 3=E5aI 4=E5aQ(b2)
 * QZS : 0=L1C/A(b0), 4=L2CM 5=L2CL(b1), 8=L5I 9=L5Q(b2)
 * (F9Pは L2 のみ=band1, F10Nは L5 のみ=band2 を出す。他方は自然に空) */
static int ubx_band(int gnssId, int sigId) {
    switch (gnssId) {
        case 0: return (sigId==0) ? 0 : ((sigId==3||sigId==4) ? 1 : ((sigId==6||sigId==7) ? 2 : -1));
        case 2: return (sigId==0||sigId==1) ? 0 : ((sigId==5||sigId==6) ? 1 : ((sigId==3||sigId==4) ? 2 : -1));
        case 5: return (sigId==0) ? 0 : ((sigId==4||sigId==5) ? 1 : ((sigId==8||sigId==9) ? 2 : -1));
        default: return -1;
    }
}

/* obs 内の sat のインデックスを返す。無ければ末尾に新規作成(0初期化)。満杯は -1。 */
static int find_or_add(obs_t *o, int sat) {
    for (int i = 0; i < o->n; i++) if (o->data[i].sat == sat) return i;
    if (o->n >= MAXOBS) return -1;
    obsd_t *d = &o->data[o->n];
    memset(d, 0, sizeof(*d));
    d->sat = sat; d->time = o->time;
    return o->n++;
}

int ubx_decode_rawx(const uint8_t *p, int len, obs_t *obs, rawx_state_t *st) {
    if (len < 16) return -1;
    int nmeas = U1(p + 11);
    if (len < 16 + 32 * nmeas) return -1;

    double tow = R8(p + 0);
    int    week = U2(p + 8);
    obs->time.week = week;
    obs->time.tow  = tow;
    obs->n = 0;

    for (int i = 0; i < nmeas; i++) {
        const uint8_t *q = p + 16 + 32 * i;
        int sys = ubx_sys(U1(q + 20));
        if (!sys) continue;
        int band = ubx_band(U1(q + 20), U1(q + 22));
        if (band < 0) continue;
        int prn = U1(q + 21);                 /* GPS/GAL/QZS とも svId=prn (QZSは1..10) */
        int sat = satno(sys, prn);
        if (!sat) continue;

        int idx = find_or_add(obs, sat);
        if (idx < 0) continue;
        obsd_t *d = &obs->data[idx];
        if (d->P[band] != 0.0 || d->L[band] != 0.0) continue;  /* 同band既出=先勝ち */

        double prMes = R8(q + 0);
        double cpMes = R8(q + 8);
        float  doMes = R4(q + 16);
        int lockt = U2(q + 24);
        int cno   = U1(q + 26);
        int trk   = U1(q + 30);               /* b0=pr有効,b1=cp有効,b2=halfCyc有効,b3=halfCyc減算済 */

        int prValid = (trk & 1);
        int cpValid = (trk & 2) && (cpMes != -0.5);
        int halfV   = (trk & 4) ? 1 : 0;
        int halfSub = (trk & 8) ? 1 : 0;

        d->P[band]   = prValid ? prMes : 0.0;
        d->L[band]   = cpValid ? cpMes : 0.0;
        d->D[band]   = doMes;
        d->SNR[band] = (uint8_t)cno;

        uint8_t lli = 0;
        if (cpValid) {
            if (!halfV) lli |= 2;             /* half-cycle 未確定 */
            if (st) {
                int s = sat - 1;
                if (st->seen[s][band] &&
                    (lockt == 0 || lockt < st->lockt[s][band] || halfSub != st->half[s][band]))
                    lli |= 1;                 /* locktime リセット or half-cycle 変化=スリップ */
                st->lockt[s][band] = (uint16_t)lockt;
                st->half[s][band]  = (uint8_t)halfSub;
                st->seen[s][band]  = 1;
            }
        }
        d->LLI[band] = lli;
    }

    /* P がどの band でも無効な衛星を除去(rinex.c の "any" 条件に合わせる)。 */
    int w = 0;
    for (int i = 0; i < obs->n; i++) {
        int any = 0;
        for (int f = 0; f < NFREQ; f++) if (obs->data[i].P[f] != 0.0) { any = 1; break; }
        if (any) { if (w != i) obs->data[w] = obs->data[i]; w++; }
    }
    obs->n = w;
    return obs->n;
}
