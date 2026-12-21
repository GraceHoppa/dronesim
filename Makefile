CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra

dronesim: src/dronesim.c
	$(CC) $(CFLAGS) -o $@ $< -lm

clean:
	rm -f dronesim flight.csv flight.png
