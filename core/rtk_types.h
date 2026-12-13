/* rtk_types.h : esp32-tiny-rtk コアの基本型・定数
 *
 * 方針: 動的確保なし・固定サイズ配列・移植性C99。ホストPCでもESP32でもそのまま。
 * 精度: 距離/位相残差はmm精度が要るので double を基本とする。
 *       （ESP32のFPUは単精度のみ=doubleはソフト実装で重い。軽量化は研究課題で、
 *        どこを単精度/固定小数に落とせるかは後工程。骨格では正しさを優先。）
 */
#ifndef RTK_TYPES_H
#define RTK_TYPES_H

#include <stdint.h>

/* ---- 混合精度の型 fp_t ----
 * 【検証結果(2026-12-12)】EKF共分散/Kalman行列を float にすると FIX 0% に崩壊。
 *   観測共分散 S=HPH^T+R の条件数が大きく(位相σ²1e-5 vs 符号σ²0.2、アンビ分散
 *   初期900〜収束1e-4 で ~1e7-1e9)、float(7桁)では逆行列が破綻するため。
 *   → 共分散は double 必須。既定 fp_t=double。-DRTK_FP_FLOAT で float(実験/反証用)。
 *   メモリ削減は float ではなく次元削減(MAXAMB)とUD/平方根フィルタで行う。 */
#ifdef RTK_FP_FLOAT
typedef float  fp_t;
#else
typedef double fp_t;
#endif

/* ---- 物理/測地定数 ---- */
#define CLIGHT      299792458.0            /* 光速 [m/s] */
#define PI          3.1415926535897932
#define D2R         (PI/180.0)
#define R2D         (180.0/PI)
#define RE_WGS84    6378137.0              /* 地球長半径 [m] */
#define FE_WGS84    (1.0/298.257223563)    /* 扁平率 */
#define OMGE        7.2921151467e-5        /* 地球自転角速度 [rad/s] (WGS84) */
#define MU_GPS      3.9860050e14           /* 地心重力定数 [m^3/s^2] (GPS) */
#define MU_GAL      3.986004418e14         /* (Galileo/BeiDou) */

/* ---- 周波数 [Hz] ---- band0=L1系, band1=L2/E5b系, band2=L5/E5a系(1176.45MHz) ---- */
#define FREQ_L1     1.57542e9              /* GPS L1 / GAL E1 / QZS L1 */
#define FREQ_L2     1.22760e9              /* GPS L2 / QZS L2 */
#define FREQ_L5     1.17645e9              /* GPS L5 / GAL E5a / QZS L5 (=115·f0) */
#define FREQ_E5B    1.20714e9              /* GAL E5b */
#define FREQ_B1I    1.561098e9             /* BeiDou B1I */
#define FREQ_B2I    1.20714e9              /* BeiDou B2I */

/* ---- GNSSシステム (基準局<mount>に合わせGLONASSは無し) ---- */
#define SYS_NONE    0x00
#define SYS_GPS     0x01
#define SYS_GAL     0x02
#define SYS_QZS     0x04
#define SYS_BDS     0x08

/* 各システムの最大PRN数とsatno連番の割当て */
#define NSAT_GPS    32
#define NSAT_GAL    36
#define NSAT_QZS    10
#define NSAT_BDS    63
#define MAXSAT      (NSAT_GPS+NSAT_GAL+NSAT_QZS+NSAT_BDS)   /* =141 */

#define NFREQ       3                      /* 使用周波数数 (L1 + L2/E5b + L5/E5a) */
#ifndef MAXOBS
#define MAXOBS      MAXSAT                 /* 1エポック最大観測数。メモリ制約機では -DMAXOBS=60 等に下げる
                                             (実観測~30sat。obs_t∝MAXOBS で常駐数面分効く) */
#endif

/* EKF状態: [rover ECEF x,y,z] + [DD整数アンビギュイティ(フロート)] */
#define NP          3                      /* 位置状態数 */
#ifndef MAXAMB
#define MAXAMB      32                     /* SDアンビ状態最大数(実測max_nw~20に余裕)。静的bss~295KBで
                                              ESP32内蔵RAMに収まる。良好な空では-DMAXAMB=40等に上げる */
#endif
#define NX          (NP+MAXAMB)            /* 状態ベクトル最大次元 */

/* 解ステータス */
#define SOLQ_NONE   0
#define SOLQ_FIX    1
#define SOLQ_FLOAT  2
#define SOLQ_SINGLE 5

/* ---- 時刻: GPS週番号+週内秒 (GPST) ---- */
typedef struct {
    int    week;      /* GPS週番号 */
    double tow;       /* 週内秒 [s] */
} gtime_t;

/* ---- 1衛星の観測 ---- */
typedef struct {
    gtime_t time;
    int     sat;              /* 連番 satno() 1..MAXSAT */
    double  P[NFREQ];         /* 擬似距離 [m] (0=無効) */
    double  L[NFREQ];         /* 搬送波位相 [cycle] (0=無効) */
    float   D[NFREQ];         /* ドップラ [Hz] */
    uint8_t SNR[NFREQ];       /* C/N0 [dBHz] */
    uint8_t LLI[NFREQ];       /* ロック喪失指標 (bit0=サイクルスリップ) */
} obsd_t;

typedef struct {
    gtime_t time;
    int     n;                /* 有効観測数 */
    obsd_t  data[MAXOBS];
} obs_t;

/* ---- 放送暦 (Keplerian; GPS/GAL/QZS/BDS共通構造) ---- */
typedef struct {
    int     sat;              /* satno */
    int     iode, iodc;
    int     sva, svh;         /* 精度/健全性 */
    int     week;             /* 暦の週番号 */
    gtime_t toe, toc;         /* 軌道/時計 元期 */
    double  A, e, i0, OMG0, omg, M0;     /* 軌道6要素 (A=sqrtA^2) */
    double  deln, OMGd, idot;            /* 摂動 */
    double  crc, crs, cuc, cus, cic, cis;/* 調和補正 */
    double  f0, f1, f2;       /* 時計多項式 af0,af1,af2 */
    double  tgd;              /* 群遅延 [s] */
} eph_t;

/* ---- 航法データ: 衛星ごとに最新の暦1つ ---- */
typedef struct {
    eph_t eph[MAXSAT];        /* eph[sat-1]; sat==0なら未取得 */
} nav_t;

/* ---- 測位解 ---- */
typedef struct {
    gtime_t time;
    double  rr[3];            /* rover位置 ECEF [m] */
    float   qr[6];            /* 位置共分散(上三角) xx,yy,zz,xy,yz,zx */
    uint8_t stat;             /* SOLQ_* */
    uint8_t ns;              /* 使用衛星数 */
    uint16_t nslip;           /* このエポックでGF/MW検出した(衛星×周波数)スリップ数 */
    float   ratio;            /* アンビギュイティ比検定値 */
    float   age;              /* 補正データ遅延 [s] */
} sol_t;

/* ---- 処理設定 ---- */
typedef struct {
    double elmin;             /* 仰角マスク [rad] */
    double ratio_min;         /* 比検定しきい値 (例 3.0) */
    double err_phase;         /* 位相観測ノイズ標準偏差 [m] (例 0.003) */
    double err_code;          /* 符号観測ノイズ標準偏差 [m] (例 0.3) */
    double proc_pos;          /* 位置プロセスノイズ [m/sqrt(s)] (kinematic大) */
    double proc_amb;          /* アンビプロセスノイズ [cycle/sqrt(s)] (≈0) */
    int    navsys;            /* 使用システム bitmask */
    int    nfreq;             /* 使用周波数数 (1..NFREQ=3) */
    int    dynamic;           /* 0=static,1=kinematic */
    int    slip_gfmw;         /* 0=LLIのみ, 1=GF/MW独立スリップ検出も有効(既定0) */
    int    hold_ar;           /* 1=FIXホールド(検証済み整数を保持しLAMBDAを低レート化)。既定1。0で毎epochフルAR */
} rtkopt_t;

#endif /* RTK_TYPES_H */
