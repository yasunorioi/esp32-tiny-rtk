/* rtcm_msm.c : RTCM3 MSM4 → obs_t / 1005-1006 → ECEF。rtcm_msm.h 参照。
 * 移植元: RTKLIB rtcm3.c (BSD, T.Takasu)。 */
#include <string.h>
#include "rtcm_msm.h"
#include "bits.h"
#include "rtk_sat.h"

#define RANGE_MS (CLIGHT * 0.001)       /* 1 ms の距離 [m] */
#define P2_10    0.0009765625           /* 2^-10 */
#define P2_24    5.960464477539063E-08  /* 2^-24 */
#define P2_29    1.862645149230957E-09  /* 2^-29 */
#define P2_31    4.656612873077393E-10  /* 2^-31 (MSM7位相) */

/* システム/バンドの目標周波数桁(eval/rinex.c と同一)。band2='5'=L5/E5a。 */
static const char band_digit[4][NFREQ] = {
    {'1','2','5'},  /* GPS */
    {'1','7','5'},  /* GAL  E1,E5b,E5a */
    {'1','2','5'},  /* QZS */
    {'2', 0 , 0 },  /* BDS(除外) */
};
/* 同一周波数内の信号選択優先(civil優先)。rinex.c の ATTR_PRIO と同一。 */
static const char ATTR_PRIO[] = "CLXSQIEABDZWPY";

/* MSM 信号ID(1..32) → RINEX obsコード2文字(RTKLIB rtcm3.c)。GPS/GAL/QZSのみ。 */
static const char *msm_sig_gps[32] = {
    ""  ,"1C","1P","1W","1Y","1M",""  ,"2C","2P","2W","2Y","2M",
    ""  ,""  ,"2S","2L","2X",""  ,""  ,""  ,""  ,"5I","5Q","5X",
    ""  ,""  ,""  ,""  ,""  ,"1S","1L","1X"
};
static const char *msm_sig_gal[32] = {
    ""  ,"1C","1A","1B","1X","1Z",""  ,"6C","6A","6B","6X","6Z",
    ""  ,"7I","7Q","7X",""  ,"8I","8Q","8X",""  ,"5I","5Q","5X",
    ""  ,""  ,""  ,""  ,""  ,""  ,""  ,""
};
static const char *msm_sig_qzs[32] = {
    ""  ,"1C",""  ,""  ,""  ,""  ,""  ,""  ,"6S","6L","6X",""  ,
    ""  ,""  ,"2S","2L","2X",""  ,""  ,""  ,""  ,"5I","5Q","5X",
    ""  ,""  ,""  ,""  ,""  ,"1S","1L","1X"
};

static double getbits_38(const uint8_t *buff, int pos) {   /* 38bit符号付き(RTKLIB) */
    return (double)getbits(buff, pos, 32) * 64.0 + getbitu(buff, pos + 32, 6);
}

/* sys と 信号ID(1..32) → RINEXコード2文字。範囲外は "" */
static const char *msm_sig(int sys, int sigid) {
    if (sigid < 1 || sigid > 32) return "";
    switch (sys) {
        case SYS_GPS: return msm_sig_gps[sigid - 1];
        case SYS_GAL: return msm_sig_gal[sigid - 1];
        case SYS_QZS: return msm_sig_qzs[sigid - 1];
        default: return "";
    }
}

/* sys → band_digit 行添字。BDS(=3)は呼ばない(除外)。不明 -1 */
static int sys_row(int sys) {
    switch (sys) { case SYS_GPS: return 0; case SYS_GAL: return 1; case SYS_QZS: return 2; default: return -1; }
}
/* RINEXコード(例"2W")→ band(0..NFREQ-1) と attr優先度。不明は band=-1 */
static int code_band(int row, const char *sig, int *prio) {
    if (!sig || !sig[0]) return -1;
    int band = -1;
    for (int f = 0; f < NFREQ; f++) if (band_digit[row][f] == sig[0]) { band = f; break; }
    if (band < 0) return -1;
    const char *ap = sig[1] ? strchr(ATTR_PRIO, sig[1]) : 0;
    *prio = ap ? (int)(ap - ATTR_PRIO) : 50;
    return band;
}

static int obs_find_or_add(obs_t *o, int sat, gtime_t t) {
    for (int i = 0; i < o->n; i++) if (o->data[i].sat == sat) return i;
    if (o->n >= MAXOBS) return -1;
    obsd_t *d = &o->data[o->n];
    memset(d, 0, sizeof(*d));
    d->sat = sat; d->time = t;
    return o->n++;
}

int rtcm_decode_sta(const uint8_t *frame, int len, double *ecef) {
    (void)len;
    int i = 24, type = getbitu(frame, i, 12);
    if (type != 1005 && type != 1006) return 0;
    i = 24 + 12 + 12 + 6 + 4;             /* type,staid,itrf,reserved をスキップ */
    ecef[0] = getbits_38(frame, i) * 0.0001; i += 38 + 2;
    ecef[1] = getbits_38(frame, i) * 0.0001; i += 38 + 2;
    ecef[2] = getbits_38(frame, i) * 0.0001;
    return 1;
}

int rtcm_decode_msm(const uint8_t *frame, int len, gtime_t ref, rtcm_obs_t *st, obs_t *out) {
    int i = 24, type = getbitu(frame, i, 12); i += 12;
    int sys, msm7;
    switch (type) {                        /* MSM4 と MSM7、BDS(1124/1127)は無視 */
        case 1074: sys = SYS_GPS; msm7 = 0; break;
        case 1077: sys = SYS_GPS; msm7 = 1; break;
        case 1094: sys = SYS_GAL; msm7 = 0; break;
        case 1097: sys = SYS_GAL; msm7 = 1; break;
        case 1114: sys = SYS_QZS; msm7 = 0; break;
        case 1117: sys = SYS_QZS; msm7 = 1; break;
        default:   return 0;
    }
    int row = sys_row(sys);

    /* ---- ヘッダ(MSM4/7共通) ---- */
    if (i + 157 > len * 8) return -1;
    i += 12;                               /* staid */
    double tow = getbitu(frame, i, 30) * 0.001; i += 30;
    i += 1 + 3 + 7 + 2 + 2 + 1 + 3;        /* sync,iod,time_s,clk*,smooth,tint */
    int sats[64], sigs[32], nsat = 0, nsig = 0;
    for (int j = 1; j <= 64; j++) if (getbitu(frame, i++, 1)) sats[nsat++] = j;
    for (int j = 1; j <= 32; j++) if (getbitu(frame, i++, 1)) sigs[nsig++] = j;
    if (nsat * nsig > 64 || i + nsat * nsig > len * 8) return -1;
    uint8_t cell[64];
    int ncell = 0;
    for (int j = 0; j < nsat * nsig; j++) { cell[j] = (uint8_t)getbitu(frame, i++, 1); if (cell[j]) ncell++; }
    int satbits = msm7 ? 36 : 18, cellbits = msm7 ? 80 : 48;
    if (i + nsat * satbits + ncell * cellbits > len * 8) return -1;

    /* ---- 衛星データ(rough range)。MSM7は ext info(4) と phase-range-rate(14) を含む ---- */
    double r[64];
    for (int j = 0; j < nsat; j++) { int rng = getbitu(frame, i, 8); i += 8; r[j] = (rng != 255) ? rng * RANGE_MS : 0.0; }
    if (msm7) i += 4 * nsat;               /* 拡張衛星情報(GLONASS FCN等) 読み飛ばし */
    for (int j = 0; j < nsat; j++) { int rm = getbitu(frame, i, 10); i += 10; if (r[j] != 0.0) r[j] += rm * P2_10 * RANGE_MS; }
    if (msm7) i += 14 * nsat;              /* 概位相レート 読み飛ばし(ドップラ未使用) */

    /* ---- 信号データ(cell単位, field-major)。MSM4/7でビット幅・スケール・sentinelが異なる ---- */
    int    prb  = msm7 ? 20 : 15,          prinv = msm7 ? -524288  : -16384;
    double prsc = msm7 ? P2_29 : P2_24;
    int    cpb  = msm7 ? 24 : 22,          cpinv = msm7 ? -8388608 : -2097152;
    double cpsc = msm7 ? P2_31 : P2_29;
    int    lkb  = msm7 ? 10 : 4,           cnb  = msm7 ? 10 : 6;
    double cnsc = msm7 ? 0.0625 : 1.0;
    double pr[64], cp[64], cnr[64]; int lock[64], half[64];
    for (int j = 0; j < ncell; j++) { int v = getbits(frame, i, prb); i += prb; pr[j] = (v != prinv) ? v * prsc * RANGE_MS : -1e16; }
    for (int j = 0; j < ncell; j++) { int v = getbits(frame, i, cpb); i += cpb; cp[j] = (v != cpinv) ? v * cpsc * RANGE_MS : -1e16; }
    for (int j = 0; j < ncell; j++) { lock[j] = getbitu(frame, i, lkb); i += lkb; }
    for (int j = 0; j < ncell; j++) { half[j] = getbitu(frame, i, 1); i += 1; }
    for (int j = 0; j < ncell; j++) { cnr[j]  = getbitu(frame, i, cnb) * cnsc; i += cnb; }
    if (msm7) i += 15 * ncell;             /* 精位相レート 読み飛ばし */

    /* ---- epoch 時刻(tow→週をrefで解決) ---- */
    gtime_t g; g.week = ref.week; g.tow = tow;
    double dt = tow - ref.tow;
    if      (dt < -302400.0) g.week++;
    else if (dt >  302400.0) g.week--;

    /* 新epoch開始なら直前epochをemit */
    int emitted = 0;
    if (st->have && gtime_diff(g, st->obs.time) != 0.0) {
        *out = st->obs; emitted = 1;
        st->obs.n = 0; st->have = 0;
    }
    st->obs.time = g; st->have = 1;

    /* ---- band ごとに1信号を sigmask から固定選択 ----
     * RTKLIB sigindex / eval/rinex.c と同じく「ストリーム単位で band ごとに1コードへ統一」する。
     * 衛星ごとに最良コードを選ぶ(civil優先の per-sat)と、ある衛星は L2CL・別の衛星は L2CM…と
     * 混在し、rover(単一コード)との DD で L2C 成分食い違い→整数が解けず結合比検定が落ちる。
     * sigmask(全衛星共通の信号集合)から band ごとに最良 attr のコードを1つ固定すれば、
     * その band に該当コードが無い衛星は欠測(=rinex.c と一致)になり DD が清潔に保たれる。 */
    int bandsig[NFREQ], bandprio[NFREQ];
    for (int f = 0; f < NFREQ; f++) { bandsig[f] = -1; bandprio[f] = 99; }
    for (int sk = 0; sk < nsig; sk++) {
        int prio, band = code_band(row, msm_sig(sys, sigs[sk]), &prio);
        if (band >= 0 && prio < bandprio[band]) { bandprio[band] = prio; bandsig[band] = sk; }
    }

    int cellj = 0;
    for (int si = 0; si < nsat; si++) {
        int prn = sats[si];                /* QZS=1..10 でそのまま satno に渡せる */
        int sat = satno(sys, prn);
        int idx = sat ? obs_find_or_add(&st->obs, sat, g) : -1;
        for (int sk = 0; sk < nsig; sk++) {
            if (!cell[sk + si * nsig]) continue;
            int j = cellj++;
            if (idx < 0) continue;
            int dummy, band = code_band(row, msm_sig(sys, sigs[sk]), &dummy);
            if (band < 0 || bandsig[band] != sk) continue;   /* その band の固定コードのみ採用 */
            obsd_t *d = &st->obs.data[idx];
            double wl = CLIGHT / sat2freq(sat, band);
            if (r[si] != 0.0 && pr[j] > -1e12) d->P[band] = r[si] + pr[j];
            if (r[si] != 0.0 && cp[j] > -1e12 && wl > 0.0) d->L[band] = (r[si] + cp[j]) / wl;
            d->SNR[band] = (uint8_t)cnr[j];
            /* サイクルスリップ: lock-time indicator が減少/両0 なら slip(RTKLIB lossoflock)。bit1=half-cycle未確定 */
            int lk = lock[j], prev = st->lock[sat-1][band];
            int slip = (!lk && !prev) || (lk < prev);
            st->lock[sat-1][band] = (uint16_t)lk;
            d->LLI[band] = (uint8_t)((slip ? 1 : 0) | (half[j] ? 2 : 0));
        }
    }
    return emitted;
}
