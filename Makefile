CC = gcc
CFLAGS = -O2 -Wall -Wextra -std=c11
LDLIBS = -lm

all: orbit_determination

orbit_determination: orbit_determination.c
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

run: orbit_determination
	./orbit_determination Obs.Dat OD_Result.Dat

clean:
	rm -f orbit_determination

.PHONY: all run clean
