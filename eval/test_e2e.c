/* test_e2e.c : 生データ(rover.ubx + base.rtcm3)だけから obs_t/eph_t/base を復号し、
 * 時刻マッチング→rtk_process まで通すエンドツーエンド検証(=M4の統合そのもの)。
 *
 * 使い方: ./test_e2e <rover.ubx> <base.rtcm3>
 *   RINEX を一切使わず io/ の復号器のみでコア入力を作る。デコーダはM1-M3でconvbinと
 *   ビット一致済なので、これは「SFRBX暦蓄積→毎epoch最良toe選択→時刻マッチング→
 *   rtk_process」の全結合が実機同等に cm級RTK解を出すことを確認する(静的モード)。 */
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
static nav_t nav;
static eph_t estore[4096]; static int nstore = 0;   /* 全eph snapshot(毎epoch最良toe選択用) */
static rawx_state_t rst; static sfrbx_state_t sst; static rtcm_obs_t bst;

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s rover.ubx base.rtcm3\n", argv[0]); return 2; }
    long nru, nrt;
    uint8_t *ru = read_file(argv[1], &nru), *rt = read_file(argv[2], &nrt);
    if (!ru || !rt) { fprintf(stderr, "read error\n"); return 2; }

    /* ---- rover.ubx -> obs_t エポック列 + eph snapshot ---- */
    for (long i = 0; i + 8 <= nru; ) {
        if (ru[i]!=0xB5||ru[i+1]!=0x62) { i++; continue; }
        int len = ru[i+4]|(ru[i+5]<<8);
        if (i+8+len > nru || !ubx_ck(ru+i,len)) { i++; continue; }
        if (ru[i+2]==0x02 && ru[i+3]==0x15 && nrov<400) {
            if (ubx_decode_rawx(ru+i+6, len, &rov_ep[nrov], &rst) >= 0) nrov++;
        } else if (ru[i+2]==0x02 && ru[i+3]==0x13) {
            int sat = ubx_decode_sfrbx(ru+i+6, len, &nav, &sst);
            if (sat > 0 && nstore < 4096) estore[nstore++] = nav.eph[sat-1];
        }
        i += 8+len;
    }
    gtime_t ref = nrov ? rov_ep[0].time : (gtime_t){0,0};

    /* ---- base.rtcm3 -> base obs_t エポック列 + base ECEF ---- */
    double basepos[3] = {0,0,0}; int have_base = 0;
    for (long i = 0; i + 3 <= nrt; ) {
        if (rt[i]!=0xD3) { i++; continue; }
        int len = ((rt[i+1]&0x03)<<8)|rt[i+2];
        if (i+3+len+3 > nrt) { i++; continue; }
        uint32_t c = crc24q(rt+i, 3+len);
        uint32_t rc = ((uint32_t)rt[i+3+len]<<16)|((uint32_t)rt[i+3+len+1]<<8)|rt[i+3+len+2];
        if (c != rc) { i++; continue; }
        const uint8_t *fr = rt+i; int flen = 3+len+3;
        int type = getbitu(fr,24,12);
        if (type==1005||type==1006) { if (rtcm_decode_sta(fr,flen,basepos)) have_base=1; }
        else { obs_t out; if (rtcm_decode_msm4(fr,flen,ref,&bst,&out)==1 && nbas<400) bas_ep[nbas++]=out; }
        i += flen;
    }
    if (bst.have && nbas<400) bas_ep[nbas++] = bst.obs;

    int neph = 0; for (int i=0;i<MAXSAT;i++) if (nav.eph[i].sat) neph++;
    printf("rover %d epoch, base %d epoch, eph %d sat, base ECEF ok=%d\n", nrov, nbas, neph, have_base);
    printf("base ECEF: %.4f %.4f %.4f\n", basepos[0], basepos[1], basepos[2]);
    if (!nrov || !nbas || !have_base) { printf("FAIL (復号不足)\n"); return 1; }

    /* ---- 時刻マッチング + rtk_process(静的モード) ---- */
    rtkopt_t opt = rtk_default_opt();
    opt.navsys = SYS_GPS|SYS_GAL|SYS_QZS;
    opt.nfreq = NFREQ;
    opt.proc_pos = 1e-3; opt.dynamic = 0;
    rtk_t rtk; rtk_init(&rtk, &opt, basepos);

    int nep=0, nfix=0, nflt=0, nsingle=0, nnone=0;
    static double fx[400], fy[400], fz[400];
    for (int r = 0; r < nrov; r++) {
        int bi = -1;
        for (int b = 0; b < nbas; b++)
            if (fabs(gtime_diff(bas_ep[b].time, rov_ep[r].time)) < 0.5) { bi = b; break; }
        if (bi < 0) continue;
        nep++;
        /* 毎epoch: 蓄積暦から各satの最良toeを選び nav_t を組む(rinex_build_nav相当) */
        nav_t navsel; memset(&navsel, 0, sizeof(navsel));
        { double best[MAXSAT]; for (int s=0;s<MAXSAT;s++) best[s]=1e18;
          for (int e=0;e<nstore;e++){ int s=estore[e].sat; if(s<1||s>MAXSAT) continue;
            double dt=fabs(gtime_diff(rov_ep[r].time, estore[e].toe));
            if(dt<best[s-1]){ best[s-1]=dt; navsel.eph[s-1]=estore[e]; } } }
        int stat = rtk_process(&rtk, &rov_ep[r], &bas_ep[bi], &navsel);
        if      (stat==SOLQ_FIX)   { fx[nfix]=rtk.sol.rr[0]; fy[nfix]=rtk.sol.rr[1]; fz[nfix]=rtk.sol.rr[2]; nfix++; }
        else if (stat==SOLQ_FLOAT) nflt++;
        else if (stat==SOLQ_SINGLE) nsingle++;
        else nnone++;
    }

    printf("\n==== E2E (生データのみ->rtk_process, 静的) ====\n");
    printf("マッチ epoch %d : FIX %d (%.1f%%)  FLOAT %d  SINGLE %d  NONE %d\n",
           nep, nfix, 100.0*nfix/(nep?nep:1), nflt, nsingle, nnone);

    double maxdev = 0, scat3 = 0;
    if (nfix > 0) {
        double mx=0,my=0,mz=0;
        for (int i=0;i<nfix;i++){ mx+=fx[i]; my+=fy[i]; mz+=fz[i]; } mx/=nfix; my/=nfix; mz/=nfix;
        double sx=0,sy=0,sz=0;
        for (int i=0;i<nfix;i++){
            double dx=fx[i]-mx,dy=fy[i]-my,dz=fz[i]-mz;
            sx+=dx*dx; sy+=dy*dy; sz+=dz*dz;
            double dd=sqrt(dx*dx+dy*dy+dz*dz); if (dd>maxdev) maxdev=dd;
        }
        scat3 = sqrt((sx+sy+sz)/nfix);
        printf("FIX自己散布 3D-std=%.4f m  平均からの最大偏差=%.4f m\n", scat3, maxdev);
        printf("平均FIX ECEF: %.4f %.4f %.4f\n", mx, my, mz);
    }
    /* 合否: 生データからFIXが相当数(>30%)、自己散布cm級、大外れ無し(<10cm=偽FIX無) */
    int ok = (nfix > nep*3/10) && (scat3 < 0.02) && (maxdev < 0.10);
    printf("%s\n", ok ? "PASS" : "FAIL");
    free(ru); free(rt);
    return ok ? 0 : 1;
}
