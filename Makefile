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

all: $(LIBRARY) $(SAMPLE_MOVE) $(SAMPLE_CHANGE_ID) $(SAMPLE_STEP_RESPONSE) $(SAMPLE_GET_STATUS)

$(LIBRARY): rs30x.o
	$(AR) $(ARFLAGS) $@ $^

sample/move: sample/move.o $(LIBRARY)
	$(CC) $(CFLAGS) -o $@ sample/move.o $(LIBRARY)

sample/change_servo_id: sample/change_servo_id.o $(LIBRARY)
	$(CC) $(CFLAGS) -o $@ sample/change_servo_id.o $(LIBRARY)

sample/step_response: sample/step_response.o $(LIBRARY)
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) -o $@ sample/step_response.o $(LIBRARY) -lm

sample/get_status: sample/get_status.o $(LIBRARY)
	$(CC) $(CFLAGS) -o $@ sample/get_status.o $(LIBRARY)

sample/step_response.o: sample/step_response.c rs30x.h
	$(CC) $(CFLAGS) $(PTHREAD_FLAGS) -c $< -o $@

%.o: %.c rs30x.h
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f rs30x.o $(LIBRARY) sample/move.o sample/move sample/change_servo_id.o sample/change_servo_id sample/step_response.o sample/step_response sample/get_status.o sample/get_status sample/interpolate.o sample/interpolate

.PHONY: all clean
