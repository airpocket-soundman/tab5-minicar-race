CC ?= gcc
CFLAGS ?= -O2 -std=c11 -Wall -Wextra -D_GNU_SOURCE
SRC = test_main.c ../firmware/main/race_core.c ../firmware/main/render.c \
      ../firmware/main/link_proto.c ../firmware/main/hid_gamepad.c

test_runner: $(SRC)
	$(CC) $(CFLAGS) -o $@ $(SRC) -lm

run: test_runner
	./test_runner

clean:
	rm -f test_runner
