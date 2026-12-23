CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra
SRC = src/sim.c src/cfg.c src/replay.c src/cli.c

dronesim: $(SRC) src/sim.h
	$(CC) -std=c99 $(CFLAGS) -o $@ $(SRC) -lm

clean:
	rm -f dronesim flight.csv flight.png
