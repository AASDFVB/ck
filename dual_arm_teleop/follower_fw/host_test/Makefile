# 主机单元测试（x86 gcc）：make -C host_test run
CC      := gcc
CFLAGS  := -std=gnu11 -O0 -g -Wall -Wextra -I. -I../app -I../bsp
LDFLAGS := -lm

SRCS := test_runner.c mock_bsp.c \
        ../app/joint_config.c ../app/dm_motor.c ../app/joint_ctrl.c \
        ../app/serial_protocol.c ../app/safety.c ../app/app.c

OBJS := $(patsubst %.c,%.o,$(notdir $(SRCS)))
vpath %.c $(sort $(dir $(SRCS)))

test_runner: $(OBJS)
	$(CC) -o $@ $(OBJS) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

run: test_runner
	./test_runner

clean:
	rm -f *.o test_runner

.PHONY: run clean
