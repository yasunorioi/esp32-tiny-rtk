/* rinex.h : RINEX 3.04 OBS/NAV リーダ (ホスト評価用・core非依存の外部)
 * 目的: convbin が出す RINEX を core の obs_t/nav_t に流し込む。
 * 限定: GLONASS/BeiDou時系は未対応(第一評価は G/E/J)。観測型は1行(≤13型)前提。
 */
#ifndef EVAL_RINEX_H
#define EVAL_RINEX_H

#include <stdio.h>
#include "../core/rtk_types.h"

/* 暦格納(複数エポック分の放送暦) */
#define MAXEPH 2048
typedef struct {
    eph_t eph[MAXEPH];
    int   n;
} ephstore_t;

/* 暦時刻の整合用: 暦ストアから各satのt付近の最良暦を選び nav_t を構築 */
void rinex_build_nav(const ephstore_t *st, gtime_t t, nav_t *nav);

/* RINEX NAV 読み込み。成功0 */
int  rinex_read_nav(const char *path, ephstore_t *st);

/* OBS ファイルハンドル(ヘッダ解析済み。エポックを逐次読む) */
typedef struct {
    FILE *fp;
    /* システム(0=G,1=E,2=J,3=C)ごとの code/phase フィールド添字 (-1=無) */
    int   ci[4][NFREQ];
    int   li[4][NFREQ];
    double apprpos[3];   /* APPROX POSITION XYZ */
} robs_t;

/* OBS を開きヘッダ解析。成功0 */
int  rinex_open_obs(const char *path, robs_t *o);
void rinex_close_obs(robs_t *o);
/* 次の1エポックを obs に読む。1=読めた / 0=EOF */
int  rinex_read_epoch(robs_t *o, obs_t *obs);

/* 暦日→GPST */
gtime_t cal2gpst(int y, int mo, int d, int h, int mi, double s);

#endif /* EVAL_RINEX_H */
