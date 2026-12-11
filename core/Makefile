# core/ ホストビルド (ESP32とは独立に単体テストするため)
CC      ?= cc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -I.
LDLIBS  := -lm
SRC     := $(wildcard *.c)
OBJ     := $(SRC:.c=.o)

# 静的ライブラリ(firmwareからもリンクできる形)
libcore.a: $(OBJ)
	$(AR) rcs $@ $(OBJ)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# ホストスモークテスト
test: $(SRC) ../tests/test_core.c
	$(CC) $(CFLAGS) $(SRC) ../tests/test_core.c $(LDLIBS) -o ../tests/test_core
	../tests/test_core

clean:
	rm -f *.o *.a ../tests/test_core

.PHONY: test clean
