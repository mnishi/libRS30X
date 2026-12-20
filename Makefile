CC = gcc
AR = ar
ARFLAGS = rcs
CFLAGS = -Wall -Wextra -std=c99 -O2 -I.
PTHREAD_FLAGS = -pthread
LIBRARY = libRS30X.a
SAMPLE_MOVE = sample/move
SAMPLE_CHANGE_ID = sample/change_servo_id
SAMPLE_STEP_RESPONSE = sample/step_response
SAMPLE_GET_STATUS = sample/get_status
SAMPLE_INTERPOLATE = sample/interpolate
EVDSPTC_DIR = sample/ext/evdsptc
EVDSPTC_OBJECT = build/evdsptc.o
EVDSPTC_LIBRARY = build/libevdsptc.a
EVDSPTC_CFLAGS = -D_POSIX_C_SOURCE=200809L -I$(EVDSPTC_DIR)/src

.DEFAULT_GOAL := $(LIBRARY)

all: $(LIBRARY) $(SAMPLE_MOVE) $(SAMPLE_CHANGE_ID) $(SAMPLE_STEP_RESPONSE) $(SAMPLE_GET_STATUS) $(SAMPLE_INTERPOLATE)

$(LIBRARY): rs30x.o
	$(AR) $(ARFLAGS) $@ $^

sample/move: sample/move.o $(LIBRARY)
	$(CC) $(CFLAGS) -o $@ sample/move.o $(LIBRARY)

sample/change_servo_id: sample/change_servo_id.o $(LIBRARY)
	$(CC) $(CFLAGS) -o $@ sample/change_servo_id.o $(LIBRARY)

sample/step_response: sample/step_response.o $(LIBRARY) $(EVDSPTC_LIBRARY)
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) -o $@ sample/step_response.o $(LIBRARY) $(EVDSPTC_LIBRARY) -lm

sample/get_status: sample/get_status.o $(LIBRARY)
	$(CC) $(CFLAGS) -o $@ sample/get_status.o $(LIBRARY)

sample/interpolate: sample/interpolate.o $(LIBRARY) $(EVDSPTC_LIBRARY)
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) -o $@ sample/interpolate.o $(LIBRARY) $(EVDSPTC_LIBRARY) -lm

sample/step_response.o: sample/step_response.c rs30x.h $(EVDSPTC_DIR)/src/evdsptc.h
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) $(EVDSPTC_CFLAGS) -c $< -o $@

sample/interpolate.o: sample/interpolate.c rs30x.h $(EVDSPTC_DIR)/src/evdsptc.h
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) $(EVDSPTC_CFLAGS) -c $< -o $@

$(EVDSPTC_OBJECT): $(EVDSPTC_DIR)/src/evdsptc.c $(EVDSPTC_DIR)/src/evdsptc.h
	mkdir -p $(@D)
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) $(EVDSPTC_CFLAGS) -c $< -o $@

$(EVDSPTC_LIBRARY): $(EVDSPTC_OBJECT)
	$(AR) $(ARFLAGS) $@ $^

%.o: %.c rs30x.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f rs30x.o $(LIBRARY) sample/move.o sample/move sample/change_servo_id.o sample/change_servo_id sample/step_response.o sample/step_response sample/get_status.o sample/get_status sample/interpolate.o sample/interpolate $(EVDSPTC_OBJECT) $(EVDSPTC_LIBRARY)

.PHONY: all clean
