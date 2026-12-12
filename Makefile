CC := gcc
CFLAGS  := -O3 -Wall -Wextra -std=c11 -D_POSIX_C_SOURCE=200809L -Iinclude
LDFLAGS := -pthread -lm

SRCS_COMMON := src/main.c src/traffic.c src/rl.c src/scenario.c
OBJS_COMMON := $(SRCS_COMMON:.c=.o)

all: bin/sim_seq bin/sim_par

bin/sim_seq: $(OBJS_COMMON) src/engine_seq.o
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

bin/sim_par: $(OBJS_COMMON) src/engine_par.o
	@mkdir -p bin
	$(CC) $(CFLAGS) -o $@ $^ $(LDFLAGS)

tsan: CFLAGS := -O1 -g -Wall -Wextra -std=c11 -Iinclude -fsanitize=thread
tsan: LDFLAGS := -pthread -lm -fsanitize=thread
tsan: clean bin/sim_par

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f src/*.o bin/sim_seq bin/sim_par

.PHONY: all tsan clean