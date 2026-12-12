/* board_atoms3.h : M5Stack AtomS3 (ESP32-S3FN8 / SRAM 512KB / PSRAM無し) のピン定義。
 * 受信機UARTは AtomS3 の G39/G38 に割当(配線: 受信機TXD1→G39, 受信機RXD1←G38, GND共通)。 */
#ifndef BOARD_ATOMS3_H
#define BOARD_ATOMS3_H

#define BOARD_NAME         "AtomS3"
#define GNSS_UART_RX_PIN   39   /* G39 = UART1 RX ← 受信機 TXD1 */
#define GNSS_UART_TX_PIN   38   /* G38 = UART1 TX → 受信機 RXD1 */
#define BTN_PIN            41   /* AtomS3 画面下ボタン(押下=LOW)。起動時押下でWiFi再設定ポータル */

#endif /* BOARD_ATOMS3_H */
