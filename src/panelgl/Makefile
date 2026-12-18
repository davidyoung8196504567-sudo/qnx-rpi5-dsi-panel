# Cross-build on the host: source <your QNX SDP 8.0>/qnxsdp-env.sh && make
CC = qcc -Vgcc_ntoaarch64le
CFLAGS = -O2 -Wall -Wextra
panelgl: panelgl.c
	$(CC) $(CFLAGS) -o $@ panelgl.c -lEGL -lGLESv2 -lscreen -lm
clean:
	rm -f panelgl
