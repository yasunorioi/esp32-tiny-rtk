/* esp32-tiny-rtk firmware : アプリ本体(薄い配線)
 *
 * ボード(ピン)=board_<board>.h, 受信機=gnss_<receiver>.cpp, 補正源=corr_<src>.cpp を
 * ビルドフラグで選択。本ファイルは board/gnss/corr/core を繋ぐだけ。
 * 現段階は bring-up: rover 生観測(RAWX)と基準局補正(NTRIP RTCM)の流量を並べて表示。
 * 配線: 受信機 TXD1→G39, RXD1←G38, GND共通 (board_atoms3.h)。WiFiはWiFiManagerポータル。
 */
#include <Arduino.h>
#include "board.h"
#include "gnss.h"
#include "corr.h"

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println();
    Serial.printf("=== esp32-tiny-rtk : %s / rover+base bring-up ===\n", BOARD_NAME);
    Serial.printf("heap free %u KB / PSRAM %u KB\n",
                  (unsigned)(ESP.getFreeHeap()/1024), (unsigned)(ESP.getPsramSize()/1024));
    corr_begin();   /* WiFi(ポータル)→caster。未設定なら 'esp32-tiny-rtk' APで設定 */
    gnss_begin();   /* F9P: RAWX/SFRBX有効化＋460800昇速 */
    Serial.println("---- bring-up開始 ----");
}

void loop() {
    static uint32_t tStat = 0;
    static obs_t ro;                 /* 復号済み rover 観測(大きいので static) */
    static int   roN = 0;            /* 直近エポックの衛星数 */
    static double roP0 = 0, roL0 = 0; int roSat = 0;
    gnss_service();
    corr_service();

    if (gnss_get_obs(&ro)) {         /* 新エポックを復号できたら要約を控える */
        roN = ro.n;
        if (ro.n > 0) { roSat = ro.data[0].sat; roP0 = ro.data[0].P[0]; roL0 = ro.data[0].L[0]; }
        corr_set_ref_time(ro.time);  /* 基準局MSMの tow→週解決に rover 時刻を渡す */
    }

    uint32_t now = millis();
    if (now - tStat >= 1000) {
        gnss_stat_t g; gnss_get_stat(&g, true);
        corr_stat_t c; corr_get_stat(&c, true);
        Serial.printf("[rover] %lu B/s  RAWX=%lu(meas %d)  obs=%dsat(sat%d P=%.1f L=%.1f)  SFRBX=%lu(eph %d)  NMEA=%lu  ACK=%s\n",
                      (unsigned long)g.bytes,(unsigned long)g.rawx,g.last_meas,
                      roN, roSat, roP0, roL0,
                      (unsigned long)g.sfrbx, g.neph,(unsigned long)g.nmea,
                      g.ack==1?"OK":g.ack==-1?"NAK":"-");
        Serial.printf("[base ] link=%s ip=%s  %lu B/s  RTCM=%lu(crcErr %lu)  obs=%dsat  ",
                      c.link_up?"UP":"--", c.ip, (unsigned long)c.bytes,
                      (unsigned long)c.frames, (unsigned long)c.crc_err, c.base_nsat);
        for (int i=0;i<c.ntypes;i++) Serial.printf("%u:%u ", c.types[i].type, c.types[i].cnt);
        if (c.ecef_ok) Serial.printf(" ECEF=%.1f,%.1f,%.1f", c.ecef[0], c.ecef[1], c.ecef[2]);
        Serial.println();
        tStat = now;
    }
}
