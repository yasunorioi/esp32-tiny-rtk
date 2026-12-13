/* gnss_f9p.cpp : u-blox ZED-F9P 受信機ドライバ (UBX, 2周波)。-DGNSS_F9P で有効。
 *
 * 起動時に F9P へ UBX-CFG-VALSET(RAMレイヤ=非破壊)を送り UART1 に
 *   UBX-RXM-RAWX (生搬送波位相/擬似距離=tiny-rtkコアの rover 入力)
 *   UBX-RXM-SFRBX(放送サブフレーム=暦)
 * を有効化し、38400既定では帯域飽和するので 460800 へ昇速する。
 * 受信バイトから UBX フレームと NMEA 行を分離し、bring-up 用に流量を集計する。
 * (コア接続段で RAWX/SFRBX → obs_t/nav_t 変換を本ファイルに足す) */
#ifdef GNSS_F9P

#include <Arduino.h>
#include "board.h"
#include "gnss.h"
#include "ubx_rawx.h"      /* RAWX  → obs_t 復号 (io/。platformio の -I../io で解決) */
#include "ubx_sfrbx.h"     /* SFRBX → eph_t 復号 */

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

static void enable_rawx(void) {                  /* UART1 の RAWX/SFRBX を有効化(RAM) */
    const uint8_t pl[] = {
        0x00, 0x01, 0x00, 0x00,                  /* version=0, layers=RAM, reserved */
        0xA5,0x02,0x91,0x20, 0x01,               /* CFG-MSGOUT-UBX_RXM_RAWX_UART1  = 1 */
        0x32,0x02,0x91,0x20, 0x01,               /* CFG-MSGOUT-UBX_RXM_SFRBX_UART1 = 1 */
    };
    ubxSend(0x06, 0x8A, pl, sizeof(pl));
}

static void set_uart1_baud_hi(void) {            /* UART1 ボーレートを BAUD_HI に(RAM) */
    const uint8_t pl[] = {
        0x00, 0x01, 0x00, 0x00,
        0x01,0x00,0x52,0x40,                     /* CFG-UART1-BAUDRATE (U4) */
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

/* 集計状態 */
static uint32_t cBytes=0,cRawx=0,cSfrbx=0,cNmea=0; static int lastMeas=0;
static int8_t ackState=0; static char lastGGA[128]={0};

/* UBX payload バッファ+復号先。RAWX=16+32*numMeas(全系で~100meas→~3.3KB)、SFRBXは小。 */
static uint8_t  pay[4096];
static obs_t    g_obs;                /* 直近に復号した rover 観測(1エポック) */
static bool     g_fresh = false;      /* 未消費の新エポックがあるか */
static rawx_state_t  g_rawx_st;       /* locktime 履歴(LLI スリップ判定) */
static nav_t         g_nav;           /* 蓄積中の放送暦(SFRBX) */
static sfrbx_state_t g_sfrbx_st;      /* サブフレーム/ページ蓄積 */
static int      g_neph = 0;           /* 暦が揃った衛星数 */

static void onUbx(void) {
    if (uCls==0x02 && uId==0x15) {                                    /* RXM-RAWX */
        cRawx++; lastMeas=numMeas;
        if (uLen <= sizeof(pay) && ubx_decode_rawx(pay, uLen, &g_obs, &g_rawx_st) >= 0)
            g_fresh = true;                                           /* obs_t 更新 */
    }
    else if (uCls==0x02 && uId==0x13) {                               /* RXM-SFRBX */
        cSfrbx++;
        if (uLen <= sizeof(pay) && ubx_decode_sfrbx(pay, uLen, &g_nav, &g_sfrbx_st) > 0) {
            int n = 0;                                                /* 暦ありsat数を再集計 */
            for (int i = 0; i < MAXSAT; i++) if (g_nav.eph[i].sat) n++;
            g_neph = n;
        }
    }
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
        if (uIdx < sizeof(pay)) pay[uIdx]=c;                  /* payload をバッファ(復号用) */
        ckA+=c; ckB+=ckA;
        if (++uIdx>=uLen) st=P_CKA;
        break;
    case P_CKA: rCkA=c; st=P_CKB; break;
    case P_CKB: if (ckA==rCkA && ckB==c) onUbx(); st=P_IDLE; break;
    }
}

/* ---- 公開API ---- */
void gnss_begin(void) {
    /* RAWXフレームは~2KB/epoch。WiFi等でloopがジッタすると既定256BのRX FIFOが溢れ
     * フレーム破損→取りこぼす。数epoch分の余裕を持たせる(begin前に設定要)。 */
    Serial1.setRxBufferSize(4096);
    /* F9Pは再起動していない限り前回RAMの460800が残る可能性がある。38400/460800
     * どちらに居ても最終的に460800で噛み合う自己修復シーケンスで設定する。 */
    Serial1.begin(BAUD_DEF, SERIAL_8N1, GNSS_UART_RX_PIN, GNSS_UART_TX_PIN);
    delay(100);
    enable_rawx();          delay(100);     /* F9P@38400 の場合に効く */
    set_uart1_baud_hi();    delay(150);     /* F9P@38400 なら460800へ移行 */
    Serial1.updateBaudRate(BAUD_HI);        /* ローカルも追従 */
    while (Serial1.available()) Serial1.read();
    delay(50);
    enable_rawx();                          /* F9Pが既に460800だった場合に効く(冪等) */
}

void gnss_service(void) {
    while (Serial1.available()) feed((uint8_t)Serial1.read());
}

int gnss_get_obs(obs_t *out) {
    if (!g_fresh) return 0;
    *out = g_obs;
    g_fresh = false;
    return 1;
}

const nav_t *gnss_nav(void) { return &g_nav; }

void gnss_get_stat(gnss_stat_t *o, bool reset) {
    o->bytes=cBytes; o->rawx=cRawx; o->sfrbx=cSfrbx; o->nmea=cNmea;
    o->last_meas=lastMeas; o->neph=g_neph; o->ack=ackState;
    strncpy(o->last_gga, lastGGA, sizeof(o->last_gga)-1);
    o->last_gga[sizeof(o->last_gga)-1]=0;
    if (reset) { cBytes=cRawx=cSfrbx=cNmea=0; lastGGA[0]=0; }  /* 窓カウンタ/GGAをクリア */
}

#endif /* GNSS_F9P */
