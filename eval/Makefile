# eval/ : coreエンジンをRINEX実データで評価するホストドライバ
CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra
LDLIBS  := -lm
CORE    := $(wildcard ../core/*.c)

eval_rtk: eval_rtk.c rinex.c $(CORE)
	$(CC) $(CFLAGS) eval_rtk.c rinex.c $(CORE) $(LDLIBS) -o eval_rtk

clean:
	rm -f eval_rtk

.PHONY: clean
