# Build + chạy unit test trên PC:   make -C test -f test.mk
# Cần gcc (Linux/macOS, hoặc MSYS2/WSL trên Windows).

SDK      := ../sdk
CC       ?= gcc
CFLAGS   := -std=c99 -O1 -g -Wall -Wextra -Wshadow -Wdouble-promotion \
            -Wfloat-conversion -Wno-unused-parameter -Werror \
            -fsanitize=address,undefined -fno-omit-frame-pointer
INC      := -I$(SDK)/utils -I$(SDK)/hal -I$(SDK)/fc -I$(SDK)/ctrl -I$(SDK)/drivers \
            -I$(SDK)/platforms/host/hal -I.
SRC      := $(wildcard $(SDK)/utils/*.c) $(wildcard $(SDK)/fc/*.c) $(wildcard $(SDK)/ctrl/*.c) \
            $(wildcard $(SDK)/drivers/*.c) $(SDK)/platforms/host/hal/sm_hal_host.c \
            sim_devices.c test_main.c

all: run

fc_test: $(SRC)
	$(CC) $(CFLAGS) $(INC) $^ -lm -o $@

run: fc_test
	./fc_test

clean:
	rm -f fc_test

.PHONY: all run clean
