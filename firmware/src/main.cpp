/* esp32-tiny-rtk firmware : アプリ本体(薄い配線)
 *
 * ボード(ピン)=board_<board>.h, 受信機=gnss_<receiver>.cpp, 補正源=corr_<src>.cpp を
 * ビルドフラグで選択。本ファイルは board/gnss/corr/core を繋ぐだけ。
 * フロー: rover(RAWX→obs_t, SFRBX→nav)と 基準局(NTRIP MSM4→obs_t, 1006→ECEF)を復号し、
 *   同時刻でマッチングして rtk_process を回し、1Hzで解(FIX/FLOAT/位置)を表示する。
 * 配線: 受信機 TXD1→G39, RXD1←G38, GND共通 (board_atoms3.h)。WiFiはWiFiManagerポータル。
 */
#include <Arduino.h>
#include "board.h"
#include "gnss.h"
#include "corr.h"
#include "rtk.h"
#include "rtk_math.h"
#include "rtk_sat.h"      /* gtime_diff */

static rtk_t  rtk;                  /* EKF状態(大きいので常駐) */
static bool   rtkReady = false;     /* base ECEF を得て rtk_init 済 */
static double baseEcef[3] = {0,0,0};
#define BASE_MAXAGE 1.5             /* base短地平線外挿の有効age上限[s](eval実測の安全域) */

/* 直近解の要約(1Hz表示用) */
static int    solStat = SOLQ_NONE, solNs = 0;
static float  solRatio = 0;
static double solLLH[3] = {0,0,0};  /* lat[deg], lon[deg], h[m] */

static const char *statStr(int s) {
    return s==SOLQ_FIX?"FIX":s==SOLQ_FLOAT?"FLOAT":s==SOLQ_SINGLE?"SINGLE":"----";
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println();
    Serial.printf("=== esp32-tiny-rtk : %s / on-device RTK ===\n", BOARD_NAME);
    Serial.printf("heap free %u KB / PSRAM %u KB\n",
                  (unsigned)(ESP.getFreeHeap()/1024), (unsigned)(ESP.getPsramSize()/1024));
    corr_begin();   /* WiFi(ポータル)→caster。未設定なら 'esp32-tiny-rtk' APで設定 */
    gnss_begin();   /* F9P: RAWX/SFRBX有効化＋460800昇速 */
    Serial.println("---- RTK開始 ----");
}

void loop() {
    static uint32_t tStat = 0;
    static obs_t roLatest;           /* 直近 rover 観測(大きいので static) */
    static obs_t bnow;               /* rover時刻へ外挿した基準局観測 */
    static int   roN = 0;
    gnss_service();
    corr_service();

    /* base ECEF(1005/1006)を得たら rtk を一度だけ初期化 */
    if (!rtkReady && corr_base_ecef(baseEcef)) {
        rtkopt_t opt = rtk_default_opt();
        opt.navsys = SYS_GPS|SYS_GAL|SYS_QZS;   /* BDS除外 */
        opt.nfreq  = NFREQ;
        rtk_init(&rtk, &opt, baseEcef);
        rtkReady = true;
    }

    /* rover 新エポック: 週をcorrへ渡し、rover時刻へ外挿した base で rtk_process。
     * base は NTRIP で ~1epoch 遅れ&1Hz<rover なので、短地平線外挿(≤BASE_MAXAGE)で橋渡し。
     * base が古すぎ/未着(外挿不能)なら今は解を更新しない(=stage2 rover単独coastは後続)。 */
    if (gnss_get_obs(&roLatest)) {
        roN = roLatest.n;
        corr_set_ref_time(roLatest.time);
        if (rtkReady && corr_get_base_at(roLatest.time, BASE_MAXAGE, &bnow)) {
            corr_fill_eph(gnss_nav());   /* rover SFRBXの暦欠落をbase暦(RTCM)で補完(例QZS J02) */
            solStat  = rtk_process(&rtk, &roLatest, &bnow, gnss_nav());
            solNs    = rtk.sol.ns;
            solRatio = rtk.sol.ratio;
            ecef2pos(rtk.sol.rr, solLLH);
        }
    }

    uint32_t now = millis();
    if (now - tStat >= 1000) {
        gnss_stat_t g; gnss_get_stat(&g, true);
        corr_stat_t c; corr_get_stat(&c, true);
        Serial.printf("[rover] %lu B/s  RAWX=%lu(obs %dsat)  SFRBX=%lu(eph %d)  ACK=%s\n",
                      (unsigned long)g.bytes,(unsigned long)g.rawx, roN,
                      (unsigned long)g.sfrbx, g.neph, g.ack==1?"OK":g.ack==-1?"NAK":"-");
        Serial.printf("[base ] link=%s  RTCM=%lu(crcErr %lu)  obs=%dsat  ECEF%s\n",
                      c.link_up?"UP":"--", (unsigned long)c.frames,
                      (unsigned long)c.crc_err, c.base_nsat, c.ecef_ok?"=OK":"=--");
        Serial.printf("[SOL  ] %s  ns=%d ratio=%.1f  lat=%.8f lon=%.8f h=%.3f\n",
                      statStr(solStat), solNs, solRatio,
                      solLLH[0]*R2D, solLLH[1]*R2D, solLLH[2]);
        tStat = now;
    }
}
