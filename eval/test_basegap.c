/* test_basegap.c : 基準局の遅延/欠測に対する「base観測の時刻外挿」層の試作＆ベンチ
 *
 * 現場条件(NTRIPがcellular経由で遅延, 4G<->5Gハンドオフで数秒断, base自体1Hz<rover)を
 * 模擬する: base.rtcm3 のepochを blackout窓/間引きで"落とし"、各roverエポックに対し
 *   - noextrap: 同時刻(<0.6s)のbaseが在る時だけ処理(断で解が出ない=現状相当)
 *   - extrap  : 直近2つの"利用可能"baseから各sat/bandの位相・擬似距離レートを出し
 *               rover時刻へ線形外挿したbaseで処理(age上限maxageで打切)
 * を両方走らせ FIX率/自己散布を比較する。外挿がどのギャップ長までcm-FIXを保てるか測る。
 *
 * 使い方: ./test_basegap <rover.ubx> <base.rtcm3>
 *   env: GAP_START(s) GAP_LEN(s)=中央のblackout, DECIMATE(=Nで1/N Hzに間引き), MAXAGE(s,既定1.5)
 *
 * 【ベンチ結論(2026-12-13, 実データ)】base位相の線形外挿が有効なのは age<=~1.5s まで。
 *   MAXAGE 0.5-1.5s: FIX≒noextrap(70.2-70.4% vs 71.2%)で短断/base<rover を無損失で橋渡し。
 *   2s=69.9%, 3s=65.7%, 10s=36%(=加速度項でsub-cycle誤差→FIX崩壊＆断後もフィルタ汚染)。
 *   → 長断(ハンドオフ数秒)は外挿禁物。素通り(noextrapはEKF状態保持で断後~70%復帰)か
 *     保持整数でのrover単独coast(hold_ar拡張)が正解。外挿は短地平線(<=1.5s)専用。
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_math.h"
#include "../core/rtk_sat.h"
#include "../core/rtk.h"
#include "../io/ubx_rawx.h"
#include "../io/ubx_sfrbx.h"
#include "../io/rtcm_msm.h"
#include "../io/bits.h"

static uint8_t *read_file(const char *p, long *n) {
    FILE *fp = fopen(p, "rb"); if (!fp) return NULL;
    fseek(fp, 0, SEEK_END); *n = ftell(fp); fseek(fp, 0, SEEK_SET);
    uint8_t *b = malloc(*n);
    if (b && fread(b, 1, *n, fp) != (size_t)*n) { free(b); b = NULL; }
    fclose(fp); return b;
}
static int ubx_ck(const uint8_t *f, int len) {
    uint8_t a=0,b=0; for (int i=2;i<6+len;i++){a+=f[i];b+=a;} return a==f[6+len]&&b==f[7+len];
}

static obs_t rov_ep[400]; static int nrov = 0;
static obs_t bas_ep[400]; static int nbas = 0;
static uint8_t avail[400];                 /* そのbaseエポックが現場で届いているか */
static nav_t nav;
static eph_t estore[4096]; static int nstore = 0;
static rawx_state_t rst; static sfrbx_state_t sst; static rtcm_obs_t bst;

/* ---- base観測の時刻外挿(試作) ----
 * 直近2つの利用可能base b0(最新<=target)・b1(その前)から各sat/bandのレートを finite-diff し
 * target時刻へ線形外挿。P/Lとも rate が取れた(両epoch有効・スリップ無・妥当間隔)ものだけ出力。
 * rate が取れない観測は除外(stale値のZOHは擬似距離800m/位相4000cyc級の誤差で有害)。 */
static void base_extrap(const obs_t *b0, const obs_t *b1, gtime_t target, double maxage, obs_t *out) {
    out->time = target; out->n = 0;
    double age = gtime_diff(target, b0->time);
    if (age < -0.6 || age > maxage) return;              /* b0が未来 or 古すぎ */
    for (int i = 0; i < b0->n; i++) {
        const obsd_t *d0 = &b0->data[i];
        const obsd_t *d1 = NULL;
        for (int j = 0; j < b1->n; j++) if (b1->data[j].sat == d0->sat) { d1 = &b1->data[j]; break; }
        double dtb = d1 ? gtime_diff(b0->time, b1->time) : 0.0;
        int rate_ok = d1 && dtb > 0.1 && dtb < 3.0;      /* finite-diff の基線 */
        obsd_t *o = &out->data[out->n];
        memset(o, 0, sizeof(*o)); o->sat = d0->sat; o->time = target;
        int any = 0;
        for (int f = 0; f < NFREQ; f++) {
            if (d0->P[f] != 0.0 && rate_ok && d1->P[f] != 0.0) {
                o->P[f] = d0->P[f] + (d0->P[f] - d1->P[f]) / dtb * age; any = 1;
            }
            if (d0->L[f] != 0.0 && rate_ok && d1->L[f] != 0.0 && !(d0->LLI[f] & 1) && !(d1->LLI[f] & 1)) {
                o->L[f] = d0->L[f] + (d0->L[f] - d1->L[f]) / dtb * age;
                o->LLI[f] = d0->LLI[f];
            }
        }
        if (any) out->n++;
    }
}

static void build_nav(gtime_t t, nav_t *navsel) {
    memset(navsel, 0, sizeof(*navsel));
    double best[MAXSAT]; for (int s=0;s<MAXSAT;s++) best[s]=1e18;
    for (int e=0;e<nstore;e++){ int s=estore[e].sat; if(s<1||s>MAXSAT) continue;
        double dt=fabs(gtime_diff(t, estore[e].toe));
        if(dt<best[s-1]){ best[s-1]=dt; navsel->eph[s-1]=estore[e]; } }
}

/* 1シナリオ1モードを走らせFIX率等を返す。extrap=0でnoextrap */
static void run(const double *basepos, int extrap, double maxage,
                int *o_nep, int *o_nfix, double *o_scat, double *o_maxdev) {
    rtkopt_t opt = rtk_default_opt();
    opt.navsys = SYS_GPS|SYS_GAL|SYS_QZS; opt.nfreq = NFREQ;
    opt.proc_pos = 1e-3; opt.dynamic = 0;
    rtk_t rtk; rtk_init(&rtk, &opt, basepos);
    int nep=0, nfix=0; static double fx[400],fy[400],fz[400];
    for (int r = 0; r < nrov; r++) {
        gtime_t tr = rov_ep[r].time;
        /* 利用可能baseのうち time<=tr+0.6 で最も新しい b0, その前 b1 */
        int i0=-1,i1=-1;
        for (int b=0;b<nbas;b++){ if(!avail[b]) continue;
            if (gtime_diff(bas_ep[b].time, tr) <= 0.6) { i1=i0; i0=b; } }
        if (i0<0) continue;                       /* 使えるbaseが無い */
        obs_t binp; const obs_t *bp;
        if (!extrap) {
            if (fabs(gtime_diff(tr, bas_ep[i0].time)) >= 0.6) continue;  /* 同時刻baseが無い=解なし */
            bp = &bas_ep[i0];
        } else {
            if (i1>=0) { base_extrap(&bas_ep[i0], &bas_ep[i1], tr, maxage, &binp); bp=&binp; }
            else {
                if (fabs(gtime_diff(tr, bas_ep[i0].time)) >= 0.6) continue;  /* 外挿不能&遠い */
                bp = &bas_ep[i0];
            }
            if (bp->n < 4) continue;
        }
        nav_t navsel; build_nav(tr, &navsel);
        nep++;
        int stat = rtk_process(&rtk, &rov_ep[r], bp, &navsel);
        if (stat==SOLQ_FIX){ fx[nfix]=rtk.sol.rr[0];fy[nfix]=rtk.sol.rr[1];fz[nfix]=rtk.sol.rr[2];nfix++; }
    }
    double mx=0,my=0,mz=0,scat=0,maxd=0;
    if(nfix){ for(int i=0;i<nfix;i++){mx+=fx[i];my+=fy[i];mz+=fz[i];} mx/=nfix;my/=nfix;mz/=nfix;
        double sx=0,sy=0,sz=0; for(int i=0;i<nfix;i++){double dx=fx[i]-mx,dy=fy[i]-my,dz=fz[i]-mz;
            sx+=dx*dx;sy+=dy*dy;sz+=dz*dz; double dd=sqrt(dx*dx+dy*dy+dz*dz); if(dd>maxd)maxd=dd;}
        scat=sqrt((sx+sy+sz)/nfix); }
    *o_nep=nep; *o_nfix=nfix; *o_scat=scat; *o_maxdev=maxd;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s rover.ubx base.rtcm3\n", argv[0]); return 2; }
    long nru,nrt; uint8_t *ru=read_file(argv[1],&nru), *rt=read_file(argv[2],&nrt);
    if(!ru||!rt){fprintf(stderr,"read error\n");return 2;}
    for (long i=0;i+8<=nru;){ if(ru[i]!=0xB5||ru[i+1]!=0x62){i++;continue;}
        int len=ru[i+4]|(ru[i+5]<<8); if(i+8+len>nru||!ubx_ck(ru+i,len)){i++;continue;}
        if(ru[i+2]==0x02&&ru[i+3]==0x15&&nrov<400){ if(ubx_decode_rawx(ru+i+6,len,&rov_ep[nrov],&rst)>=0)nrov++; }
        else if(ru[i+2]==0x02&&ru[i+3]==0x13){ int s=ubx_decode_sfrbx(ru+i+6,len,&nav,&sst); if(s>0&&nstore<4096)estore[nstore++]=nav.eph[s-1]; }
        i+=8+len; }
    gtime_t ref = nrov?rov_ep[0].time:(gtime_t){0,0};
    double basepos[3]={0,0,0}; int have_base=0;
    for (long i=0;i+3<=nrt;){ if(rt[i]!=0xD3){i++;continue;}
        int len=((rt[i+1]&0x03)<<8)|rt[i+2]; if(i+3+len+3>nrt){i++;continue;}
        if(crc24q(rt+i,3+len)!=(((uint32_t)rt[i+3+len]<<16)|((uint32_t)rt[i+3+len+1]<<8)|rt[i+3+len+2])){i++;continue;}
        const uint8_t*fr=rt+i; int flen=3+len+3; int type=getbitu(fr,24,12);
        if(type==1005||type==1006){ if(rtcm_decode_sta(fr,flen,basepos))have_base=1; }
        else { obs_t out; if(rtcm_decode_msm4(fr,flen,ref,&bst,&out)==1&&nbas<400)bas_ep[nbas++]=out; }
        i+=flen; }
    if(bst.have&&nbas<400)bas_ep[nbas++]=bst.obs;
    if(!nrov||!nbas||!have_base){printf("FAIL 復号不足\n");return 1;}

    /* ---- base可用性の模擬 ---- */
    double gapS = getenv("GAP_START")?atof(getenv("GAP_START")):-1;
    double gapL = getenv("GAP_LEN")?atof(getenv("GAP_LEN")):0;
    int deci = getenv("DECIMATE")?atoi(getenv("DECIMATE")):1;
    double maxage = getenv("MAXAGE")?atof(getenv("MAXAGE")):1.5;  /* 実データで安全な外挿地平線 */
    gtime_t t0 = bas_ep[0].time;
    int navail=0;
    for (int b=0;b<nbas;b++){
        double rel = gtime_diff(bas_ep[b].time, t0);
        int ok = 1;
        if (deci>1 && (b % deci)!=0) ok=0;
        if (gapS>=0 && rel>=gapS && rel<gapS+gapL) ok=0;   /* blackout窓 */
        avail[b]=ok; navail+=ok;
    }
    int neph=0; for(int i=0;i<MAXSAT;i++) if(nav.eph[i].sat) neph++;
    printf("rover %d / base %d(avail %d) epoch, eph %d, basepos ok=%d\n", nrov, nbas, navail, neph, have_base);
    printf("シナリオ: GAP_START=%.0f GAP_LEN=%.0f DECIMATE=%d MAXAGE=%.0f\n", gapS, gapL, deci, maxage);

    int ne0,nf0,ne1,nf1; double s0,m0,s1,m1;
    run(basepos, 0, maxage, &ne0,&nf0,&s0,&m0);
    run(basepos, 1, maxage, &ne1,&nf1,&s1,&m1);
    printf("  noextrap : 解%3d  FIX %3d (%.1f%%)  scat=%.4f max=%.4f\n", ne0,nf0,100.0*nf0/(ne0?ne0:1),s0,m0);
    printf("  extrap   : 解%3d  FIX %3d (%.1f%%)  scat=%.4f max=%.4f\n", ne1,nf1,100.0*nf1/(ne1?ne1:1),s1,m1);
    free(ru);free(rt);
    return 0;
}
