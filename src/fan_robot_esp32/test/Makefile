# 宿主侧测试：只编译不依赖 ESP-IDF 的纯 C 逻辑
CC ?= gcc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -O1 -g
INCLUDES := -I../components/fan_protocol/include -I../components/fan_pwm/include \
            -I../components/fan_control/include -I../components/fan_debug/include
SRCS := test_host.c ../components/fan_protocol/fan_protocol.c \
        ../components/fan_pwm/fan_pwm_map.c ../components/fan_control/fan_control.c \
        ../components/fan_debug/fan_debug.c

.PHONY: test clean
test: build/test_host
	./build/test_host

build/test_host: $(SRCS)
	@mkdir -p build
	$(CC) $(CFLAGS) $(INCLUDES) $(SRCS) -o $@ -lm

clean:
	rm -rf build
