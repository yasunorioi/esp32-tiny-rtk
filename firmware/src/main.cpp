/* esp32-tiny-rtk firmware : AtomS3 疎通スモーク
 *
 * ツールチェイン/書き込み/ネイティブUSBシリアルの疎通確認用。
 * チップ情報・Flash・空きヒープ・PSRAM有無を1回表示し、1秒毎に生存ログを吐く。
 * (空きヒープはメモリ予算—no-PSRAM 512KB にRTKコア+WiFi/NTRIPが載るか—の実測材料)
 */
#include <Arduino.h>

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("=== esp32-tiny-rtk : AtomS3 疎通スモーク ===");
    Serial.printf("chip     : %s rev%d, %d core @ %u MHz\n",
                  ESP.getChipModel(), ESP.getChipRevision(),
                  ESP.getChipCores(), (unsigned)ESP.getCpuFreqMHz());
    Serial.printf("flash    : %u KB\n", (unsigned)(ESP.getFlashChipSize() / 1024));
    Serial.printf("heap     : total %u KB / free %u KB\n",
                  (unsigned)(ESP.getHeapSize() / 1024),
                  (unsigned)(ESP.getFreeHeap() / 1024));
    Serial.printf("PSRAM    : %u KB (0ならPSRAM無し=AtomS3想定どおり)\n",
                  (unsigned)(ESP.getPsramSize() / 1024));
    Serial.println("setup ok. heartbeat ↓");
}

void loop() {
    static uint32_t n = 0;
    Serial.printf("[%lu] alive  free heap=%u KB\n",
                  (unsigned long)n++, (unsigned)(ESP.getFreeHeap() / 1024));
    delay(1000);
}
