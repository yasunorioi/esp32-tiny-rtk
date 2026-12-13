# eval/ : coreエンジンをRINEX実データで評価するホストドライバ
CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra
LDLIBS  := -lm
CORE    := $(wildcard ../core/*.c)

all: eval_rtk diag_dd

eval_rtk: eval_rtk.c rinex.c $(CORE)
	$(CC) $(CFLAGS) eval_rtk.c rinex.c $(CORE) $(LDLIBS) -o eval_rtk

# RAWX復号(io/ubx_rawx)を convbin の RINEX と差分検証
test_rawx: test_rawx.c rinex.c ../io/ubx_rawx.c ../core/rtk_sat.c ../core/rtk_math.c
	$(CC) $(CFLAGS) -I../core -I../io test_rawx.c rinex.c ../io/ubx_rawx.c \
		../core/rtk_sat.c ../core/rtk_math.c $(LDLIBS) -o test_rawx

# SFRBX復号(io/ubx_sfrbx)を convbin の RINEX NAV と差分検証
test_sfrbx: test_sfrbx.c rinex.c ../io/ubx_sfrbx.c ../io/bits.c ../core/rtk_sat.c ../core/rtk_math.c
	$(CC) $(CFLAGS) -I../core -I../io test_sfrbx.c rinex.c ../io/ubx_sfrbx.c ../io/bits.c \
		../core/rtk_sat.c ../core/rtk_math.c $(LDLIBS) -o test_sfrbx

# MSM4復号(io/rtcm_msm)を convbin の 基準局RINEX と差分検証
test_msm: test_msm.c rinex.c ../io/rtcm_msm.c ../io/bits.c ../core/rtk_sat.c ../core/rtk_math.c
	$(CC) $(CFLAGS) -I../core -I../io test_msm.c rinex.c ../io/rtcm_msm.c ../io/bits.c \
		../core/rtk_sat.c ../core/rtk_math.c $(LDLIBS) -o test_msm

# エンドツーエンド: 生データ(ubx+rtcm3)のみ→復号→時刻マッチング→rtk_process
IO := $(wildcard ../io/*.c)
test_e2e: test_e2e.c $(IO) $(CORE)
	$(CC) $(CFLAGS) -I../core -I../io test_e2e.c $(IO) $(CORE) $(LDLIBS) -o test_e2e

# 幾何モデル単体診断(真値位置でのDD残差。モデルバグの切り分け用)
diag_dd: diag_dd.c rinex.c ../core/rtk_math.c ../core/rtk_sat.c
	$(CC) $(CFLAGS) diag_dd.c rinex.c ../core/rtk_math.c ../core/rtk_sat.c $(LDLIBS) -o diag_dd

clean:
	rm -f eval_rtk diag_dd

.PHONY: all clean

# 基準局遅延/欠測に対する base観測外挿層の試作ベンチ
test_basegap: test_basegap.c $(IO) $(CORE)
	$(CC) $(CFLAGS) -I../core -I../io test_basegap.c $(IO) $(CORE) $(LDLIBS) -o test_basegap

# stage2: 長断時のrover単独coast(TDCP)試作
test_coast: test_coast.c $(IO) $(CORE)
	$(CC) $(CFLAGS) -I../core -I../io test_coast.c $(IO) $(CORE) $(LDLIBS) -o test_coast

# RTCM暦復号(io/rtcm_nav)を convbin の RINEX NAV と差分検証
test_rtcmnav: test_rtcmnav.c rinex.c ../io/rtcm_nav.c ../io/bits.c ../core/rtk_sat.c ../core/rtk_math.c
	$(CC) $(CFLAGS) -I../core -I../io test_rtcmnav.c rinex.c ../io/rtcm_nav.c ../io/bits.c \
		../core/rtk_sat.c ../core/rtk_math.c $(LDLIBS) -o test_rtcmnav
