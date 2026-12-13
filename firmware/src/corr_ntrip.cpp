/* corr_ntrip.cpp : NTRIP over WiFi の補正源ドライバ。-DCORR_NTRIP で有効。
 *
 * WiFi は WiFiManager(初回/接続失敗/起動時ボタン押下でポータル=スマホ設定)。
 * caster へ NTRIPClient.reqRaw(認証不要)で接続し RTCM3 ストリームを受信。
 * bring-up として RTCM3 をフレーミング(D3+長さ+CRC24Q)し、CRC一致フレームの
 * メッセージ種別(1006/1074/1094/1114/1124等)と流量を集計する。
 * (コア接続段で MSM4→base obs_t, 1006→base座標 の復号を本ファイルに足す) */
#ifdef CORR_NTRIP

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include "NTRIPClient.h"
#include "board.h"
#include "corr.h"
#include "rtcm_msm.h"     /* MSM4→base obs_t, 1005/1006→ECEF (io/) */
#include "bits.h"         /* crc24q (io/。共有実装) */
#include "secrets.h"

static NTRIPClient ntrip;
static WiFiManager wm;            /* ノンブロッキングで常駐(process()で駆動) */
static bool linkUp = false;
static uint32_t lastTry = 0;

/* ---- 集計 ---- */
static uint32_t cBytes=0, cFrames=0, cCrcErr=0;
static corr_msg_t cTypes[12]; static int cN=0;

/* ---- RTCM3 フレーミング ---- */
static uint8_t  fr[1040]; static int fpos=0, flen=0;

/* ---- MSM4/1006 復号状態 ---- */
static rtcm_obs_t g_st;              /* MSM 複数メッセージを1epochに束ねる累積 */
static obs_t      g_base;            /* 直近に復号完了した基準局観測 */
static bool       g_base_fresh=false;
static int        g_base_nsat=0;
static double     g_ecef[3]={0,0,0}; static bool g_ecef_ok=false;
static gtime_t    g_ref={0,0};       /* tow→週解決の基準(main が rover 時刻を設定) */

/* crc24q は io/bits.c の共有実装(RTCM/Galileoと同一多項式) */
static void count_type(uint16_t t) {
    for (int i=0;i<cN;i++) if (cTypes[i].type==t) { cTypes[i].cnt++; return; }
    if (cN < (int)(sizeof(cTypes)/sizeof(cTypes[0]))) { cTypes[cN].type=t; cTypes[cN].cnt=1; cN++; }
}
static void feed(uint8_t c) {
    cBytes++;
    if (fpos==0) { if (c!=0xD3) return; fr[fpos++]=c; return; }
    fr[fpos++]=c;
    if (fpos==3) {
        int len = ((fr[1]&0x03)<<8) | fr[2];
        flen = 3 + len + 3;
        if (flen > (int)sizeof(fr)) fpos=0;      /* 異常長=リセット */
        return;
    }
    if (fpos>=3 && fpos==flen) {
        int len = flen - 6;
        uint32_t crc = crc24q(fr, 3+len);
        uint32_t rc  = ((uint32_t)fr[3+len]<<16)|((uint32_t)fr[3+len+1]<<8)|fr[3+len+2];
        if (crc==rc) {
            cFrames++;
            uint16_t type = (uint16_t)((fr[3]<<4)|(fr[4]>>4));
            count_type(type);
            if (type==1005 || type==1006) {                     /* 基準局ARP座標 */
                if (rtcm_decode_sta(fr, flen, g_ecef)) g_ecef_ok=true;
            } else {                                            /* MSM4(1074/1094/1114) */
                if (rtcm_decode_msm4(fr, flen, g_ref, &g_st, &g_base) == 1) {
                    g_base_nsat = g_base.n; g_base_fresh = true;
                }
            }
        }
        else cCrcErr++;
        fpos=0;
    }
}

static bool caster_connect(void) {
    int port = NTRIP_PORT;
    bool ok = ntrip.reqRaw((char*)NTRIP_HOST, port, (char*)NTRIP_MOUNT,
                           (char*)NTRIP_USER, (char*)NTRIP_PASS);
    if (ok) Serial.printf("NTRIP接続OK: %s:%d/%s\n", NTRIP_HOST, NTRIP_PORT, NTRIP_MOUNT);
    else    Serial.printf("NTRIP接続失敗: %s:%d/%s\n", NTRIP_HOST, NTRIP_PORT, NTRIP_MOUNT);
    return ok;
}

void corr_begin(void) {
    pinMode(BTN_PIN, INPUT_PULLUP);
    wm.setConfigPortalBlocking(false);             /* ノンブロッキング: rover等を止めない */
    bool force = (digitalRead(BTN_PIN)==LOW);      /* 起動時ボタン押下で強制再設定 */
    if (force) { Serial.println("WiFi設定ポータル起動(ボタン押下): AP 'esp32-tiny-rtk'");
                 wm.startConfigPortal("esp32-tiny-rtk"); }
    else {       Serial.println("WiFi接続(未設定なら AP 'esp32-tiny-rtk' でポータル)...");
                 wm.autoConnect("esp32-tiny-rtk"); }
}

void corr_service(void) {
    wm.process();                                  /* ポータル/接続処理を駆動 */
    if (WiFi.status()!=WL_CONNECTED) { linkUp=false; return; }
    if (!ntrip.connected()) {                      /* 未接続/切断時は5s間隔で(再)接続 */
        linkUp=false;
        uint32_t now=millis();
        if (now-lastTry > 5000) { lastTry=now; fpos=0; linkUp=caster_connect(); }
        return;
    }
    linkUp=true;
    while (ntrip.available()) feed((uint8_t)ntrip.read());
}

void corr_get_stat(corr_stat_t *o, bool reset) {
    o->link_up = linkUp;
    strncpy(o->ip, WiFi.localIP().toString().c_str(), sizeof(o->ip)-1); o->ip[sizeof(o->ip)-1]=0;
    o->bytes=cBytes; o->frames=cFrames; o->crc_err=cCrcErr;
    o->ntypes = cN; for (int i=0;i<cN;i++) o->types[i]=cTypes[i];
    o->base_nsat = g_base_nsat; o->ecef_ok = g_ecef_ok;
    o->ecef[0]=g_ecef[0]; o->ecef[1]=g_ecef[1]; o->ecef[2]=g_ecef[2];
    if (reset) { cBytes=cFrames=cCrcErr=0; cN=0; }
}

void corr_set_ref_time(gtime_t t) { g_ref = t; }

int corr_get_obs(obs_t *out, double ecef[3]) {
    if (!g_base_fresh) return 0;
    *out = g_base;
    ecef[0]=g_ecef[0]; ecef[1]=g_ecef[1]; ecef[2]=g_ecef[2];
    g_base_fresh = false;
    return 1;
}

#endif /* CORR_NTRIP */
