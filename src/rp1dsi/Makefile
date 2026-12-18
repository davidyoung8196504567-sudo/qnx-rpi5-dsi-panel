# Cross-build on the host: source <your QNX SDP 8.0>/qnxsdp-env.sh && make
CC = qcc -Vgcc_ntoaarch64le
CFLAGS = -O2 -Wall -Wextra
rp1dsi: rp1dsi.c mirror.c mirror.h stream.c stream.h touch.c touch.h osk.c osk.h osk_font.h
	$(CC) $(CFLAGS) -o $@ rp1dsi.c mirror.c stream.c touch.c osk.c -lscreen
clean:
	rm -f rp1dsi
