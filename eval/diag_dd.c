/* diag_dd.c : 幾何モデル単体診断
 * 真値位置を入れてDDフロートアンビ=(λ·ddΦ-ddρ)/λ を計算し、整数からのズレ(残差)を見る。
 * モデルが正しければ残差はmm級(整数近く)。dm級ならddρ(衛星位置/幾何)にバグ。
 * フィルタを通さず各エポックで評価するので、時間ドリフトの有無も分かる。
 */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_math.h"
#include "../core/rtk_sat.h"
#include "rinex.h"

static ephstore_t store;
static obs_t base_ep[400]; static int nbase=0;

static double geodist(const double *rs, const double *rr) {
    double e[3]; for(int k=0;k<3;k++) e[k]=rs[k]-rr[k];
    double r=norm3(e);
    return r + OMGE*(rs[0]*rr[1]-rs[1]*rr[0])/CLIGHT;
}

/* Saastamoinen 標準大気 対流圏スラント遅延[m] (RTKLIB tropmodel相当) */
static double tropmodel(const double *pos, double el) {
    if (el <= 0) return 0.0;
    double hgt = pos[2] < 0 ? 0 : (pos[2] > 1e4 ? 1e4 : pos[2]);
    double humi = 0.7;
    double pres = 1013.25*pow(1-2.2557e-5*hgt, 5.2568);
    double temp = 15.0 - 6.5e-3*hgt + 273.16;
    double e = 6.108*humi*exp((17.15*temp-4684.0)/(temp-38.45));
    double z = PI/2.0 - el, cz = cos(z);
    double trph = 0.0022768*pres/(1-0.00266*cos(2*pos[0])-0.00028*hgt/1e3)/cz;
    double trpw = 0.002277*(1255.0/temp+0.05)*e/cz;
    return trph + trpw;
}
static int use_trop = 0;
static double rng_trop(const double *rs, const double *rr) {
    double g = geodist(rs, rr);
    if (use_trop) { double pos[3],az[2]; ecef2pos(rr,pos); sat_azel(rr,rs,az); g += tropmodel(pos,az[1]); }
    return g;
}

int main(int argc, char **argv) {
    if (argc<10){fprintf(stderr,"usage: diag_dd rover.obs base.obs nav tX tY tZ bX bY bZ\n");return 2;}
    double truth[3]={atof(argv[4]),atof(argv[5]),atof(argv[6])};
    double rb[3]={atof(argv[7]),atof(argv[8]),atof(argv[9])};
    if(getenv("TROP")) use_trop=1;
    rinex_read_nav(argv[3],&store);
    robs_t rov,bas; rinex_open_obs(argv[1],&rov); rinex_open_obs(argv[2],&bas);
    while(nbase<400 && rinex_read_epoch(&bas,&base_ep[nbase])) nbase++;

    obs_t ro;
    int epn=0;
    while(rinex_read_epoch(&rov,&ro)){
        int bi=-1;
        for(int i=0;i<nbase;i++){
            double dt=(base_ep[i].time.week-ro.time.week)*604800.0+(base_ep[i].time.tow-ro.time.tow);
            if(fabs(dt)<0.5){bi=i;break;}
        }
        if(bi<0) continue;
        epn++;
        if(!(epn==1||epn==150||epn==300)) continue;
        obs_t *bo=&base_ep[bi];
        nav_t nav; rinex_build_nav(&store,ro.time,&nav);

        /* 衛星位置(GPSのみ, band0)。rover時刻とbase時刻で別々に計算 */
        int wantsys = getenv("SYS") ? atoi(getenv("SYS")) : SYS_GPS;  /* 対象システム(1=GPS,8=BDS) */
        int sats[64]; double el[64]; double rs[64][3]; double rsb[64][3]; int n=0;
        for(int i=0;i<ro.n;i++){
            int sat=ro.data[i].sat; if(satsys(sat,0)!=wantsys) continue;
            { int pp; if(satsys(sat,&pp)==SYS_BDS && (pp<=5||pp>=59)) continue; } /* BDS GEO除外 */
            const eph_t *e=&nav.eph[sat-1]; if(e->sat!=sat||e->A<=0) continue;
            int bidx=-1; for(int j=0;j<bo->n;j++) if(bo->data[j].sat==sat){bidx=j;break;}
            if(bidx<0) continue;
            double P=ro.data[i].P[0]; if(P<=0)continue;
            gtime_t tt=ro.time; tt.tow-=P/CLIGHT;
            double d,rss[3]; if(eph2pos(e,tt,rss,&d)!=0) continue;
            /* base時刻の衛星位置 */
            double Pb=bo->data[bidx].P[0]; if(Pb<=0)Pb=P;
            gtime_t tb=bo->time; tb.tow-=Pb/CLIGHT;
            double db,rssb[3]; if(eph2pos(e,tb,rssb,&db)!=0) continue;
            double az[2]; sat_azel(truth,rss,az);
            if(az[1]<15*D2R) continue;
            sats[n]=sat; el[n]=az[1];
            rs[n][0]=rss[0];rs[n][1]=rss[1];rs[n][2]=rss[2];
            rsb[n][0]=rssb[0];rsb[n][1]=rssb[1];rsb[n][2]=rssb[2]; n++;
        }
        if(n<2){ printf("== epoch %d: GPS衛星不足(n=%d) ==\n",epn,n); continue; }
        /* 参照=最大仰角 */
        int ri=0; for(int i=1;i<n;i++) if(el[i]>el[ri]) ri=i;
        int ref=sats[ri];
        int irr=-1,ibr=-1; for(int j=0;j<ro.n;j++) if(ro.data[j].sat==ref)irr=j;
        for(int j=0;j<bo->n;j++) if(bo->data[j].sat==ref)ibr=j;
        int band = getenv("BAND") ? atoi(getenv("BAND")) : 0;   /* 位相DDを見る周波数band(0=L1,2=L5) */
        double lam=CLIGHT/sat2freq(ref,band);
        double rng_ref_r=rng_trop(rs[ri],truth), rng_ref_b=rng_trop(rsb[ri],rb);
        double sum2=0; int m=0; double maxf=0;
        printf("== epoch %d (n_GPS=%d, ref=G%02d) ==\n",epn,n,ref%100);
        for(int i=0;i<n;i++){
            if(i==ri) continue;
            int sat=sats[i];
            int irs=-1,ibs=-1; for(int j=0;j<ro.n;j++) if(ro.data[j].sat==sat)irs=j;
            for(int j=0;j<bo->n;j++) if(bo->data[j].sat==sat)ibs=j;
            if(irs<0||ibs<0) continue;
            if(ro.data[irs].L[band]==0||bo->data[ibs].L[band]==0||ro.data[irr].L[band]==0||bo->data[ibr].L[band]==0) continue;
            double ddPhi=(ro.data[irs].L[band]-bo->data[ibs].L[band])-(ro.data[irr].L[band]-bo->data[ibr].L[band]);
            double rng_s_r=rng_trop(rs[i],truth), rng_s_b=rng_trop(rsb[i],rb);
            double ddrho=(rng_s_r-rng_s_b)-(rng_ref_r-rng_ref_b);
            double ddN=ddPhi-ddrho/lam;
            double frac=ddN-floor(ddN+0.5);
            sum2+=frac*frac*lam*lam; m++;
            if(fabs(frac)>maxf)maxf=fabs(frac);
            printf("  G%02d el=%4.1f  frac=%+.3f (%+.3fm)\n", sat%100, el[i]*R2D, frac, frac*lam);
        }
        if(m) printf("  --> 位相DD残差RMS=%.4f m  最大frac=%.3f cyc  (m=%d)\n",sqrt(sum2/m),maxf,m);
    }
    return 0;
}
