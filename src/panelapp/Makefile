# Cross-build on the host: source <your QNX SDP 8.0>/qnxsdp-env.sh && make
CC = qcc -Vgcc_ntoaarch64le
CFLAGS = -O2 -Wall -Wextra
panelapp: panelapp.c
	$(CC) $(CFLAGS) -o $@ $< -lscreen
clean:
	rm -f panelapp
