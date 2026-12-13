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

# 幾何モデル単体診断(真値位置でのDD残差。モデルバグの切り分け用)
diag_dd: diag_dd.c rinex.c ../core/rtk_math.c ../core/rtk_sat.c
	$(CC) $(CFLAGS) diag_dd.c rinex.c ../core/rtk_math.c ../core/rtk_sat.c $(LDLIBS) -o diag_dd

clean:
	rm -f eval_rtk diag_dd

.PHONY: all clean
