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
static obs_t  baseObs;              /* 直近の基準局観測 */
static bool   baseValid = false;
static double baseEcef[3] = {0,0,0};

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

/* rover と base の最新エポックが同時刻で揃ったら処理(到着順に依存しない)。
 * 実時間では base(NTRIP)が rover より1epoch程度遅れて届くため、両方を控えて
 * nominal秒が一致した組を1回だけ rtk_process する。 */
static obs_t   roLatest;             /* 直近 rover 観測 */
static bool    roValid = false;
static gtime_t lastProc = {0, -1.0}; /* 最後に処理した rover 時刻(二重処理防止) */

static void try_rtk(void) {
    if (!rtkReady || !roValid || !baseValid) return;
    if (fabs(gtime_diff(roLatest.time, baseObs.time)) >= 0.5) return;   /* 同epochでない */
    if (gtime_diff(roLatest.time, lastProc) == 0.0) return;             /* 既に処理済 */
    solStat  = rtk_process(&rtk, &roLatest, &baseObs, gnss_nav());
    solNs    = rtk.sol.ns;
    solRatio = rtk.sol.ratio;
    ecef2pos(rtk.sol.rr, solLLH);
    lastProc = roLatest.time;
}

void loop() {
    static uint32_t tStat = 0;
    static int   roN = 0;
    gnss_service();
    corr_service();

    /* 基準局観測/座標が来たら控え、ECEF取得済みなら rtk を初期化し、マッチ試行 */
    if (corr_get_obs(&baseObs, baseEcef)) {
        baseValid = true;
        if (!rtkReady && (baseEcef[0]!=0.0 || baseEcef[1]!=0.0)) {
            rtkopt_t opt = rtk_default_opt();
            opt.navsys = SYS_GPS|SYS_GAL|SYS_QZS;   /* BDS除外 */
            opt.nfreq  = NFREQ;
            rtk_init(&rtk, &opt, baseEcef);
            rtkReady = true;
        }
        try_rtk();                   /* base到着側からもマッチ(baseはroverより遅れて届く) */
    }

    /* rover の新エポックで: 週をcorrへ渡し、控えてマッチ試行 */
    if (gnss_get_obs(&roLatest)) {
        roN = roLatest.n; roValid = true;
        corr_set_ref_time(roLatest.time);
        try_rtk();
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
