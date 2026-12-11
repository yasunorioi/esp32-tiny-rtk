/* test_core.c : core/ の基礎演算スモークテスト(ホストPCで実行)
 * 機械的・検証可能な層(測地変換/行列/衛星ID/Kepler)が正しいことを確認する。
 * ビルド: core/ で `make test`
 */
#include <stdio.h>
#include <math.h>
#include "../core/rtk_types.h"
#include "../core/rtk_math.h"
#include "../core/rtk_sat.h"

static int fails = 0;
#define CHECK(cond, msg) do { \
    if (cond) { printf("  ok  : %s\n", msg); } \
    else      { printf("  FAIL: %s\n", msg); fails++; } } while (0)

int main(void) {
    printf("== geodesy 往復 ==\n");
    /* 汎用の測地点 LLH -> ECEF -> LLH が戻るか(実位置非依存) */
    double pos0[3] = { 35.0*D2R, 135.0*D2R, 100.0 };   /* lat,lon,h */
    double r0[3], pos[3];
    pos2ecef(pos0, r0);
    ecef2pos(r0, pos);
    double de = fabs(pos[0]-pos0[0])*RE_WGS84 + fabs(pos[1]-pos0[1])*RE_WGS84 + fabs(pos[2]-pos0[2]);
    printf("  lat=%.6f lon=%.6f h=%.3f  往復誤差~=%.2e m\n", pos[0]*R2D, pos[1]*R2D, pos[2], de);
    CHECK(de < 1e-4, "LLH<->ECEF 往復 < 0.1mm");
    CHECK(fabs(pos[0]-pos0[0]) < 1e-9 && fabs(pos[1]-pos0[1]) < 1e-9 && fabs(pos[2]-pos0[2]) < 1e-3,
          "緯度経度高さが一致");

    printf("== 行列 逆行列 ==\n");
    double A[9] = { 4,3,0, 3,4,-1, 0,-1,4 };
    double Acopy[9], I[9], w[9]; int idx[3];
    mat_copy(Acopy, A, 3, 3);
    int rc = mat_inv(Acopy, 3, w, idx);
    mat_mul(A, Acopy, I, 3, 3, 3);
    double err = 0;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
        err += fabs(I[i*3+j] - (i==j?1.0:0.0));
    printf("  inv rc=%d  |A*A^-1 - I|=%.2e\n", rc, err);
    CHECK(rc == 0 && err < 1e-12, "3x3 逆行列 A*A^-1=I");

    printf("== 衛星ID 往復 ==\n");
    int idok = 1;
    int cases[][2] = { {SYS_GPS,1},{SYS_GPS,32},{SYS_GAL,1},{SYS_QZS,5},{SYS_BDS,63} };
    for (int c = 0; c < 5; c++) {
        int sat = satno(cases[c][0], cases[c][1]);
        int prn, sys = satsys(sat, &prn);
        if (sys != cases[c][0] || prn != cases[c][1]) idok = 0;
    }
    CHECK(idok, "satno/satsys 往復一致");

    printf("== Kepler(eph2pos) ==\n");
    /* e=0 の円軌道なら |rs| == A になるはず */
    eph_t e; for (unsigned k = 0; k < sizeof(e); k++) ((char*)&e)[k] = 0;
    double sqrtA = 5153.6;
    e.sat = satno(SYS_GPS, 1);
    e.A = sqrtA*sqrtA;
    e.e = 0.0; e.i0 = 0.97; e.OMG0 = 0.3; e.omg = 0.5; e.M0 = 1.0;
    e.week = 2300; e.toe.week = 2300; e.toe.tow = 100000.0;
    e.toc = e.toe;
    gtime_t t = e.toe;   /* tk=0 */
    double rs[3], dts;
    int er = eph2pos(&e, t, rs, &dts);
    double rad = norm3(rs);
    printf("  rc=%d |rs|=%.3f A=%.3f 差=%.2e dts=%.2e\n", er, rad, e.A, fabs(rad-e.A), dts);
    CHECK(er == 0 && fabs(rad - e.A) < 1e-3, "円軌道 |rs|==A");
    CHECK(fabs(dts) < 1e-12, "e=0,tk=0 で衛星時計≈0");

    printf("\n結果: %s (失敗=%d)\n", fails==0 ? "PASS" : "FAIL", fails);
    return fails ? 1 : 0;
}
