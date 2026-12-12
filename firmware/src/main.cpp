/* esp32-tiny-rtk firmware : F9P RAWX 有効化＋UBXスニファ (AtomS3)
 *
 * 配線: F9P TXD1→G39(UART1 RX), F9P RXD1←G38(UART1 TX), GND共通。3.3V直結。
 * 起動時に F9P へ UBX-CFG-VALSET(RAMレイヤ=非破壊,再起動で戻る)を送り、UART1に
 *   - UBX-RXM-RAWX  (搬送波位相/擬似距離=生観測) ... tiny-rtkコアのrover入力
 *   - UBX-RXM-SFRBX (放送サブフレーム=暦)
 * を有効化。以後 UBX/NMEA を解析し、RAWXのフレーム数と衛星数(numMeas)/SFRBX/NMEA/ACK
 * を1秒毎に表示する。F9P UART1 既定 38400bps。
 */
#include <Arduino.h>

static const int  RX_PIN = 39;     /* G39 = UART1 RX ← F9P TXD1 */
static const int  TX_PIN = 38;     /* G38 = UART1 TX → F9P RXD1 */
static const uint32_t BAUD_DEF = 38400;    /* F9P UART1 既定 */
static const uint32_t BAUD_HI  = 460800;   /* RAWX+NMEA が余裕で載る運用速度 */

/* ---- UBX 送信(チェックサム付与) ---- */
static void ubxSend(uint8_t cls, uint8_t id, const uint8_t *pl, uint16_t len) {
    uint8_t h[6] = {0xB5,0x62,cls,id,(uint8_t)(len&0xFF),(uint8_t)(len>>8)};
    uint8_t a=0,b=0;
    for (int i=2;i<6;i++){ a+=h[i]; b+=a; }
    for (int i=0;i<len;i++){ a+=pl[i]; b+=a; }
    Serial1.write(h,6); Serial1.write(pl,len); Serial1.write(a); Serial1.write(b);
}

/* UBX-CFG-VALSET: UART1 の RAWX/SFRBX を有効化 (version0, layer=RAM) */
static void enable_rawx(void) {
    const uint8_t pl[] = {
        0x00, 0x01, 0x00, 0x00,              /* version=0, layers=RAM(0x01), reserved */
        0xA5,0x02,0x91,0x20, 0x01,           /* CFG-MSGOUT-UBX_RXM_RAWX_UART1  = 1 */
        0x32,0x02,0x91,0x20, 0x01,           /* CFG-MSGOUT-UBX_RXM_SFRBX_UART1 = 1 */
    };
    ubxSend(0x06, 0x8A, pl, sizeof(pl));     /* CFG-VALSET */
}

/* UBX-CFG-VALSET: UART1 ボーレートを BAUD_HI に (RAMレイヤ) */
static void set_uart1_baud_hi(void) {
    const uint8_t pl[] = {
        0x00, 0x01, 0x00, 0x00,              /* version=0, layers=RAM, reserved */
        0x01,0x00,0x52,0x40,                 /* CFG-UART1-BAUDRATE (U4) */
        (uint8_t)(BAUD_HI&0xFF),(uint8_t)((BAUD_HI>>8)&0xFF),
        (uint8_t)((BAUD_HI>>16)&0xFF),(uint8_t)((BAUD_HI>>24)&0xFF),
    };
    ubxSend(0x06, 0x8A, pl, sizeof(pl));
}

/* ---- 受信パーサ(UBXフレーム + NMEA行を1本のバイト列から分離) ---- */
enum { P_IDLE, P_NMEA, P_S2, P_CLS, P_ID, P_L1, P_L2, P_PAY, P_CKA, P_CKB };
static int st = P_IDLE;
static uint8_t uCls,uId, ckA,ckB, rCkA, numMeas;
static uint16_t uLen,uIdx;
static char nbuf[128]; static int nlen;

/* 集計(1秒窓) */
static uint32_t cRawx=0,cSfrbx=0,cNmea=0,cBytes=0; static int lastMeas=0;
static int ackState=0;   /* 0=未, 1=ACK, -1=NAK */
static char lastGGA[128]={0};

static void onUbx(void) {
    if (uCls==0x02 && uId==0x15) { cRawx++; lastMeas=numMeas; }       /* RXM-RAWX */
    else if (uCls==0x02 && uId==0x13) cSfrbx++;                        /* RXM-SFRBX */
    else if (uCls==0x05 && uId==0x01) ackState=1;                      /* ACK-ACK */
    else if (uCls==0x05 && uId==0x00) ackState=-1;                     /* ACK-NAK */
}
static void onNmea(void) {
    cNmea++;
    if (!strncmp(nbuf,"$GNGGA",6) || !strncmp(nbuf,"$GPGGA",6))
        strncpy(lastGGA, nbuf, sizeof(lastGGA)-1);
}

static void feed(uint8_t c) {
    cBytes++;
    switch (st) {
    case P_IDLE:
        if (c==0xB5) st=P_S2;
        else if (c=='$') { st=P_NMEA; nlen=0; nbuf[nlen++]='$'; }
        break;
    case P_NMEA:
        if (c=='\r'||c=='\n') { if(nlen>5){nbuf[nlen]=0; onNmea();} st=P_IDLE; }
        else if (nlen<127) nbuf[nlen++]=(char)c; else st=P_IDLE;
        break;
    case P_S2:  st = (c==0x62)?P_CLS:(c==0xB5?P_S2:P_IDLE); if(st==P_CLS){ckA=ckB=0;} break;
    case P_CLS: uCls=c; ckA+=c; ckB+=ckA; st=P_ID;  break;
    case P_ID:  uId=c;  ckA+=c; ckB+=ckA; st=P_L1;  break;
    case P_L1:  uLen=c; ckA+=c; ckB+=ckA; st=P_L2;  break;
    case P_L2:  uLen|=((uint16_t)c<<8); ckA+=c; ckB+=ckA; uIdx=0; numMeas=0;
                st = uLen ? P_PAY : P_CKA; break;
    case P_PAY:
        if (uCls==0x02 && uId==0x15 && uIdx==11) numMeas=c;   /* RAWX numMeas @off11 */
        ckA+=c; ckB+=ckA;
        if (++uIdx>=uLen) st=P_CKA;
        break;
    case P_CKA: rCkA=c; st=P_CKB; break;
    case P_CKB: if (ckA==rCkA && ckB==c) onUbx(); st=P_IDLE; break;
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);
    Serial.println();
    Serial.println("=== esp32-tiny-rtk : F9P RAWX有効化＋UBXスニファ (G39=RX,G38=TX) ===");
    Serial.printf("heap free %u KB / PSRAM %u KB\n",
                  (unsigned)(ESP.getFreeHeap()/1024), (unsigned)(ESP.getPsramSize()/1024));
    /* F9Pは再起動していない限り前回RAMの460800が残る可能性がある。
     * どちらの速度でも最終的に460800で噛み合うよう自己修復シーケンスで設定する。 */
    Serial1.begin(BAUD_DEF, SERIAL_8N1, RX_PIN, TX_PIN);
    delay(100);
    Serial.printf("F9P設定: @%lu で RAWX/SFRBX有効化 → UART1を%luへ昇速\n",
                  (unsigned long)BAUD_DEF, (unsigned long)BAUD_HI);
    enable_rawx();          delay(100);     /* F9P@38400 の場合に効く */
    set_uart1_baud_hi();    delay(150);     /* F9P@38400 なら460800へ移行 */
    Serial1.updateBaudRate(BAUD_HI);        /* ローカルも追従 */
    while (Serial1.available()) Serial1.read();   /* 境界のゴミを捨てる */
    delay(50);
    enable_rawx();                          /* F9Pが既に460800だった場合に効く(冪等) */
    Serial.printf("ローカルUART1=%lu bps。---- sniff開始 (ACK待ち) ----\n",(unsigned long)BAUD_HI);
}

void loop() {
    static uint32_t tStat=0;
    while (Serial1.available()) feed((uint8_t)Serial1.read());

    uint32_t now=millis();
    if (now - tStat >= 1000) {
        Serial.printf("[stat] %lu B/s  RAWX=%lu(meas %d)  SFRBX=%lu  NMEA=%lu  ACK=%s\n",
                      (unsigned long)cBytes,(unsigned long)cRawx,lastMeas,
                      (unsigned long)cSfrbx,(unsigned long)cNmea,
                      ackState==1?"OK":ackState==-1?"NAK":"-");
        if (lastGGA[0]) { Serial.printf("  %s\n", lastGGA); lastGGA[0]=0; }
        cBytes=cRawx=cSfrbx=cNmea=0;
        tStat=now;
    }
}
