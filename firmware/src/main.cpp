/* esp32-tiny-rtk firmware : アプリ本体(薄い配線)
 *
 * ボード(ピン)= board_<board>.h, 受信機ドライバ= gnss_<receiver>.cpp をビルドフラグで選択。
 * 本ファイルは board/gnss/core を繋ぐだけ。現段階は bring-up(生観測の流量表示)。
 * 配線: 受信機 TXD1→G39, RXD1←G38, GND共通 (board_atoms3.h)。
 */
#include <Arduino.h>
#include "board.h"
#include "gnss.h"

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println();
    Serial.printf("=== esp32-tiny-rtk : %s / GNSS bring-up ===\n", BOARD_NAME);
    Serial.printf("heap free %u KB / PSRAM %u KB\n",
                  (unsigned)(ESP.getFreeHeap()/1024), (unsigned)(ESP.getPsramSize()/1024));
    gnss_begin();
    Serial.println("---- sniff開始 (ACK待ち) ----");
}

void loop() {
    static uint32_t tStat = 0;
    gnss_service();

    uint32_t now = millis();
    if (now - tStat >= 1000) {
        gnss_stat_t s;
        gnss_get_stat(&s, true);
        Serial.printf("[stat] %lu B/s  RAWX=%lu(meas %d)  SFRBX=%lu  NMEA=%lu  ACK=%s\n",
                      (unsigned long)s.bytes, (unsigned long)s.rawx, s.last_meas,
                      (unsigned long)s.sfrbx, (unsigned long)s.nmea,
                      s.ack==1?"OK":s.ack==-1?"NAK":"-");
        if (s.last_gga[0]) Serial.printf("  %s\n", s.last_gga);
        tStat = now;
    }
}
