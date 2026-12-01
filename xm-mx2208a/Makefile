# MX2208A pan/tilt + IR-cut tool for XM cameras (XmMotor's MX2208A mode),
# driven over sysfs GPIO. musl / OpenIPC.
CFLAGS ?= -Os
CFLAGS += -std=gnu99 -Wall -Wextra -Werror

all: mx2208a-openipc

mx2208a-openipc: CC=arm-openipc-linux-musleabi-gcc
mx2208a-openipc: main.c
	$(CC) $(CFLAGS) -o $@ $<

# Host test: run the tool against a fake sysfs and decode the GPIO writes
# back into the words the chip would latch.
test: main.c test.sh decode.py
	./test.sh

clean:
	-rm -rf mx2208a-* build-test
