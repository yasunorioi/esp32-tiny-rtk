/* rtk_sat.c : 衛星ID/周波数・放送暦→位置/時計・幾何 */
#include <math.h>
#include "rtk_types.h"
#include "rtk_math.h"
#include "rtk_sat.h"

/* ---- satno連番割当て: GPS[1..32] GAL[33..68] QZS[69..78] BDS[79..141] ---- */
int satno(int sys, int prn) {
    switch (sys) {
        case SYS_GPS: return (prn >= 1 && prn <= NSAT_GPS) ? prn : 0;
        case SYS_GAL: return (prn >= 1 && prn <= NSAT_GAL) ? NSAT_GPS + prn : 0;
        case SYS_QZS: return (prn >= 1 && prn <= NSAT_QZS) ? NSAT_GPS+NSAT_GAL + prn : 0;
        case SYS_BDS: return (prn >= 1 && prn <= NSAT_BDS) ? NSAT_GPS+NSAT_GAL+NSAT_QZS + prn : 0;
        default: return 0;
    }
}

int satsys(int sat, int *prn) {
    int p = 0, sys = SYS_NONE;
    if (sat <= 0 || sat > MAXSAT) { if (prn) *prn = 0; return SYS_NONE; }
    if (sat <= NSAT_GPS)                         { sys = SYS_GPS; p = sat; }
    else if ((sat -= NSAT_GPS) <= NSAT_GAL)      { sys = SYS_GAL; p = sat; }
    else if ((sat -= NSAT_GAL) <= NSAT_QZS)      { sys = SYS_QZS; p = sat; }
    else if ((sat -= NSAT_QZS) <= NSAT_BDS)      { sys = SYS_BDS; p = sat; }
    if (prn) *prn = p;
    return sys;
}

double sat2freq(int sat, int band) {
    int sys = satsys(sat, 0);
    if (band == 0) {          /* L1系: GPS L1 / GAL E1 / QZS L1 / BDS B1I */
        return (sys == SYS_BDS) ? FREQ_B1I : FREQ_L1;
    } else if (band == 1) {   /* L2/E5b系 */
        switch (sys) {
            case SYS_GAL: return FREQ_E5B;    /* GAL E5b */
            case SYS_BDS: return FREQ_B2I;
            default:      return FREQ_L2;     /* GPS/QZS L2 */
        }
    } else {                  /* band==2: L5/E5a系 (1176.45MHz 共通) */
        return FREQ_L5;       /* GPS L5 / GAL E5a / QZS L5 (BDS B2a=同値) */
    }
}

double gtime_diff(gtime_t a, gtime_t b) {
    return (a.week - b.week) * 604800.0 + (a.tow - b.tow);
}

/* ケプラー方程式 E = M + e sinE を反復求解 */
static double kepler(double M, double e) {
    double E = M, dE = 1.0;
    for (int i = 0; i < 30 && fabs(dE) > 1e-13; i++) {
        dE = (E - e*sin(E) - M) / (1.0 - e*cos(E));
        E -= dE;
    }
    return E;
}

int eph2pos(const eph_t *eph, gtime_t t, double *rs, double *dts) {
    if (!eph || eph->sat <= 0 || eph->A <= 0.0) return -1;
    int prn; int sys = satsys(eph->sat, &prn);
    /* BDS GEO(C01-05, C59-63)は固定点用の別式が要る。骨格の標準Keplerでは不正なので除外(TODO)。*/
    if (sys == SYS_BDS && (prn <= 5 || prn >= 59)) return -1;
    double mu   = (sys == SYS_GAL || sys == SYS_BDS) ? MU_GAL : MU_GPS;
    double omge = OMGE;   /* BeiDou GEOは本来別扱いだが骨格では共通(TODO) */

    double tk = gtime_diff(t, eph->toe);
    double A  = eph->A;
    double n0 = sqrt(mu / (A*A*A));
    double n  = n0 + eph->deln;
    double M  = eph->M0 + n*tk;
    double E  = kepler(M, eph->e);
    double sinE = sin(E), cosE = cos(E);

    double nu  = atan2(sqrt(1.0 - eph->e*eph->e)*sinE, cosE - eph->e);
    double phi = nu + eph->omg;
    double s2 = sin(2.0*phi), c2 = cos(2.0*phi);
    double u = phi + eph->cus*s2 + eph->cuc*c2;
    double r = A*(1.0 - eph->e*cosE) + eph->crs*s2 + eph->crc*c2;
    double i = eph->i0 + eph->idot*tk + eph->cis*s2 + eph->cic*c2;
    double x = r*cos(u), y = r*sin(u);

    double OMG = eph->OMG0 + (eph->OMGd - omge)*tk - omge*eph->toe.tow;
    double sinO = sin(OMG), cosO = cos(OMG), cosi = cos(i), sini = sin(i);
    rs[0] = x*cosO - y*cosi*sinO;
    rs[1] = x*sinO + y*cosi*cosO;
    rs[2] = y*sini;

    /* 衛星時計 (相対論補正 + Tgd) */
    double tc = gtime_diff(t, eph->toc);
    double rel = -2.0*sqrt(mu*A)*eph->e*sinE / (CLIGHT*CLIGHT);
    *dts = eph->f0 + eph->f1*tc + eph->f2*tc*tc + rel - eph->tgd;
    return 0;
}

void sat_azel(const double *rr, const double *rs, double *azel) {
    double los[3] = { rs[0]-rr[0], rs[1]-rr[1], rs[2]-rr[2] };
    double rng = norm3(los);
    double pos[3], enu[3];
    ecef2pos(rr, pos);
    if (rng < 1e-9) { azel[0] = 0.0; azel[1] = PI/2; return; }
    for (int k = 0; k < 3; k++) los[k] /= rng;   /* 単位視線 */
    ecef2enu(pos, los, enu);
    azel[0] = atan2(enu[0], enu[1]);              /* 方位角 (E,N) */
    if (azel[0] < 0.0) azel[0] += 2.0*PI;
    azel[1] = asin(enu[2]);                        /* 仰角 */
}
