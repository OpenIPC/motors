# MS41909 lens tool for the Dahua IPC-HFW4431R-Z / IPC-HFW5431R-Z (Hi3516DV100).
# SPI over /dev/spidev1.0 + PL061 GPIO via /dev/mem, no SDK. musl / OpenIPC.
CFLAGS ?= -Os
CFLAGS += -std=gnu99 -Wall -Wextra -Werror

all: lensctl-openipc

lensctl-openipc: CC=arm-openipc-linux-musleabi-gcc
lensctl-openipc: main.c
	$(CC) $(CFLAGS) -static -s -o $@ $<

# Host test: the tool against a simulated chip and lens.
test: main.c fake.h test.sh
	./test.sh

clean:
	-rm -rf lensctl-openipc build-test
