/* rinex.c : RINEX 3.04 OBS/NAV リーダ実装 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_sat.h"
#include "rinex.h"

/* ---- 暦日→GPST ---- */
static int is_leap(int y) { return (y%4==0 && y%100!=0) || y%400==0; }

gtime_t cal2gpst(int y, int mo, int d, int h, int mi, double s) {
    static const int mday[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    long days = 0;
    for (int yy = 1980; yy < y; yy++) days += is_leap(yy) ? 366 : 365;
    for (int mm = 1; mm < mo; mm++) {
        days += mday[mm-1];
        if (mm == 2 && is_leap(y)) days += 1;
    }
    days += (d - 1);
    days -= 5;              /* 1980-01-06 が起点 */
    gtime_t t;
    t.week = (int)(days / 7);
    long dow = days % 7;
    t.tow = dow*86400.0 + h*3600.0 + mi*60.0 + s;
    return t;
}

/* 1-2文字のシステム→0..3 (G,E,J,C)。他は-1 */
static int letter2idx(char c) {
    switch (c) { case 'G': return 0; case 'E': return 1;
                 case 'J': return 2; case 'C': return 3; default: return -1; }
}
static int idx2sys(int i) {
    switch (i) { case 0: return SYS_GPS; case 1: return SYS_GAL;
                 case 2: return SYS_QZS; case 3: return SYS_BDS; default: return 0; }
}

/* ============== NAV ============== */
static double parseD(const char *s) {   /* D19.12 の "D"を"E"に直して atof */
    char buf[32]; int n = 0;
    for (int i = 0; s[i] && n < 31; i++) buf[n++] = (s[i]=='D'||s[i]=='d') ? 'E' : s[i];
    buf[n] = 0;
    return atof(buf);
}
/* 継続行(4値×D19.12)を val[4] に */
static void parse_orbit(const char *line, double val[4]) {
    for (int k = 0; k < 4; k++) {
        char f[20]; int off = 4 + 19*k, len = (int)strlen(line), n = 0;
        for (int i = 0; i < 19 && off+i < len; i++) f[n++] = line[off+i];
        f[n] = 0;
        val[k] = (n > 0) ? parseD(f) : 0.0;
    }
}

int rinex_read_nav(const char *path, ephstore_t *st) {
    FILE *fp = fopen(path, "r");
    if (!fp) return -1;
    st->n = 0;
    char line[256];
    int inhdr = 1;
    while (fgets(line, sizeof(line), fp)) {
        if (inhdr) { if (strstr(line, "END OF HEADER")) inhdr = 0; continue; }
        int si = letter2idx(line[0]);
        if (si < 0) continue;                 /* G/E/J/C 以外(R等)は行頭で判断して読み飛ばし */
        /* 1行目: SV + epoch + af0 af1 af2 */
        int prn, Y,Mo,D,H,Mi,Sx;
        char sv[4] = { line[0], line[1], line[2], 0 };
        prn = atoi(sv+1);
        char rest[256]; strncpy(rest, line+3, sizeof(rest)); rest[sizeof(rest)-1]=0;
        /* epoch と 3つのD値 */
        char a0[24], a1[24], a2[24];
        if (sscanf(rest, "%d %d %d %d %d %d %23s %23s %23s",
                   &Y,&Mo,&D,&H,&Mi,&Sx, a0,a1,a2) < 9) continue;
        double orbit[7][4];
        int oklines = 1;
        for (int k = 0; k < 7; k++) {
            if (!fgets(line, sizeof(line), fp)) { oklines = 0; break; }
            parse_orbit(line, orbit[k]);
        }
        if (!oklines) break;
        if (st->n >= MAXEPH) break;

        eph_t *e = &st->eph[st->n];
        memset(e, 0, sizeof(*e));
        int sys = idx2sys(si);
        e->sat = satno(sys, prn);
        if (e->sat == 0) continue;
        e->f0 = parseD(a0); e->f1 = parseD(a1); e->f2 = parseD(a2);
        e->toc = cal2gpst(Y,Mo,D,H,Mi,(double)Sx);
        /* orbit1: IODE,Crs,deln,M0 */
        e->iode=(int)orbit[0][0]; e->crs=orbit[0][1]; e->deln=orbit[0][2]; e->M0=orbit[0][3];
        /* orbit2: Cuc,e,Cus,sqrtA */
        e->cuc=orbit[1][0]; e->e=orbit[1][1]; e->cus=orbit[1][2];
        double sqrtA=orbit[1][3]; e->A=sqrtA*sqrtA;
        /* orbit3: Toe,Cic,OMG0,Cis */
        double toe=orbit[2][0]; e->cic=orbit[2][1]; e->OMG0=orbit[2][2]; e->cis=orbit[2][3];
        /* orbit4: i0,Crc,omg,OMGd */
        e->i0=orbit[3][0]; e->crc=orbit[3][1]; e->omg=orbit[3][2]; e->OMGd=orbit[3][3];
        /* orbit5: idot,codes,week,flag */
        e->idot=orbit[4][0]; int week=(int)orbit[4][2];
        /* orbit6: sva,svh,tgd,iodc (BDSは tgd=TGD1(B1I)) */
        e->sva=(int)orbit[5][0]; e->svh=(int)orbit[5][1]; e->tgd=orbit[5][2]; e->iodc=(int)orbit[5][3];
        /* BDS: 放送週=BDS週→GPS週(+1356)、toe/tocはBDT(=GPST-14s)→+14s。
         * BDS/GPS週境界は同位相(2006-01-01は日曜)なので週内秒は+14で整合。 */
        if (sys == SYS_BDS) { week += 1356; toe += 14.0; e->toc.tow += 14.0; }
        e->week = week;
        e->toe.week = week; e->toe.tow = toe;
        e->toc.week = week;
        /* +14sで週末跨ぎした場合の補正 */
        if (e->toe.tow >= 604800.0) { e->toe.tow -= 604800.0; e->toe.week++; }
        if (e->toc.tow >= 604800.0) { e->toc.tow -= 604800.0; e->toc.week++; }
        st->n++;
    }
    fclose(fp);
    return 0;
}

void rinex_build_nav(const ephstore_t *st, gtime_t t, nav_t *nav) {
    memset(nav, 0, sizeof(*nav));
    double bestdt[MAXSAT];
    for (int i = 0; i < MAXSAT; i++) bestdt[i] = 1e18;
    for (int i = 0; i < st->n; i++) {
        const eph_t *e = &st->eph[i];
        if (e->sat <= 0 || e->sat > MAXSAT) continue;
        double dt = fabs(gtime_diff(t, e->toe));
        if (dt < bestdt[e->sat-1]) { bestdt[e->sat-1] = dt; nav->eph[e->sat-1] = *e; }
    }
}

/* ============== OBS ============== */
/* システム/バンドの目標周波数桁: band0, band1, band2 (0=無)。
 * band2='5'=L5/E5a(1176.45MHz)。sat2freq の band↔周波数と桁を一致させること。 */
static const char band_digit[4][NFREQ] = {
    {'1','2','5'},  /* GPS  L1,L2,L5 */
    {'1','7','5'},  /* GAL  E1,E5b,E5a (基準局はE5b無し→band1は自然に欠落) */
    {'1','2','5'},  /* QZS  L1,L2,L5 */
    {'2', 0 , 0 },  /* BDS  B1I(のみ, 第一評価は除外) */
};

int rinex_open_obs(const char *path, robs_t *o) {
    o->fp = fopen(path, "r");
    if (!o->fp) return -1;
    for (int s = 0; s < 4; s++) for (int f = 0; f < NFREQ; f++) { o->ci[s][f]=-1; o->li[s][f]=-1; }
    o->apprpos[0]=o->apprpos[1]=o->apprpos[2]=0.0;
    char line[512];
    while (fgets(line, sizeof(line), o->fp)) {
        if (strstr(line, "APPROX POSITION XYZ"))
            sscanf(line, "%lf %lf %lf", &o->apprpos[0], &o->apprpos[1], &o->apprpos[2]);
        if (strstr(line, "SYS / # / OBS TYPES")) {
            int si = letter2idx(line[0]);
            int ntype = atoi(line+1);
            if (si >= 0) {
                /* コード列を収集(≤13型,1行前提) */
                char codes[32][4]; int nc = 0;
                char *p = line + 7;
                while (nc < ntype && nc < 32) {
                    while (*p==' ') p++;
                    if (*p=='\0' || *p=='\n') break;
                    codes[nc][0]=p[0]; codes[nc][1]=p[1]; codes[nc][2]=p[2]; codes[nc][3]=0;
                    nc++; p += 3;
                }
                /* 同一周波数内の信号選択: civil(L2C=X/L/S, C/A=C, L5=Q/I/X)を
                 * 半コードP(Y)=W/P/Yより優先。ローバーC2L↔基準局C2X等、受信機が違う
                 * 属性でも同じL2Cを拾い、交差可用率を最大化する(L2 DD形成率 28%→72%)。*/
                static const char *ATTR_PRIO = "CLXSQIEABDZWPY";
                for (int f = 0; f < NFREQ; f++) {
                    char dg = band_digit[si][f];
                    if (dg == 0) continue;
                    int bestcp = 99, bestlp = 99;
                    for (int k = 0; k < nc; k++) {
                        if (codes[k][1] != dg) continue;
                        const char *ap = strchr(ATTR_PRIO, codes[k][2]);
                        int prio = ap ? (int)(ap - ATTR_PRIO) : 50;
                        if (codes[k][0]=='C' && prio < bestcp) { bestcp = prio; o->ci[si][f] = k; }
                        if (codes[k][0]=='L' && prio < bestlp) { bestlp = prio; o->li[si][f] = k; }
                    }
                }
            }
        }
        if (strstr(line, "END OF HEADER")) break;
    }
    return 0;
}

void rinex_close_obs(robs_t *o) { if (o->fp) { fclose(o->fp); o->fp=NULL; } }

/* 16桁フィールドの数値(先頭14桁)。空白なら0 */
static double obs_field(const char *line, int linelen, int k) {
    int off = 3 + 16*k;
    if (off >= linelen) return 0.0;
    char buf[16]; int n = 0, blank = 1;
    for (int i = 0; i < 14 && off+i < linelen; i++) {
        buf[n] = line[off+i];
        if (buf[n] != ' ') blank = 0;
        n++;
    }
    buf[n] = 0;
    return blank ? 0.0 : atof(buf);
}

int rinex_read_epoch(robs_t *o, obs_t *obs) {
    char line[512];
    /* エポックヘッダ行 "> y m d h mi s flag nsat" を探す */
    int nsat = 0, Y,Mo,D,H,Mi; double S;
    while (fgets(line, sizeof(line), o->fp)) {
        if (line[0] == '>') {
            int flag;
            if (sscanf(line+1, "%d %d %d %d %d %lf %d %d",
                       &Y,&Mo,&D,&H,&Mi,&S,&flag,&nsat) >= 8) break;
        }
    }
    if (nsat <= 0) return 0;
    obs->time = cal2gpst(Y,Mo,D,H,Mi,S);
    obs->n = 0;
    for (int i = 0; i < nsat; i++) {
        if (!fgets(line, sizeof(line), o->fp)) break;
        int len = (int)strlen(line);
        int si = letter2idx(line[0]);
        if (si < 0) continue;                 /* R(GLONASS)等は捨てる */
        /* 2桁PRN "G01","E26" 等 (RINEX3はゼロ詰め) */
        int prn = (line[1]==' ' ? 0 : (line[1]-'0'))*10 + (line[2]-'0');
        int sat = satno(idx2sys(si), prn);
        if (sat == 0 || obs->n >= MAXOBS) continue;
        obsd_t *d = &obs->data[obs->n];
        memset(d, 0, sizeof(*d));
        d->time = obs->time; d->sat = sat;
        int any = 0;
        for (int f = 0; f < NFREQ; f++) {
            if (o->ci[si][f] >= 0) { d->P[f] = obs_field(line, len, o->ci[si][f]); if (d->P[f]!=0) any=1; }
            if (o->li[si][f] >= 0) {
                d->L[f] = obs_field(line, len, o->li[si][f]);
                /* LLI: 位相フィールドの15桁目(数値14桁の直後)。bit0=サイクルスリップ */
                int off = 3 + 16*o->li[si][f] + 14;
                if (off < len && line[off] >= '1' && line[off] <= '9') d->LLI[f] = (uint8_t)(line[off]-'0');
            }
        }
        if (any) obs->n++;
    }
    return 1;
}
