#define _POSIX_C_SOURCE 200809L
#include "rs30x.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

int main(int argc, char *argv[]) {
    char *end = NULL;
    long parsed_id = 1;
    uint8_t id;
    int16_t current_position;
    rs30x_controller_t con;

    if (argc > 2) {
        fprintf(stderr, "Usage: %s [servo_id]\n", argv[0]);
        return 2;
    }
    if (argc == 2) {
        errno = 0;
        parsed_id = strtol(argv[1], &end, 10);
        if (errno != 0 || end == argv[1] || *end != '\0' ||
            parsed_id < 0 || parsed_id > 255) {
            fprintf(stderr, "Invalid servo ID: %s (expected 0-255)\n", argv[1]);
            return 2;
        }
    }
    id = (uint8_t)parsed_id;

    if (rs30x_init(&con, NULL) < 0) {
        perror("Failed to initialize RS30X controller");
        return 1;
    }

    if (rs30x_get_position(&con, id) < 0) {
        perror("Failed to send position request");
        rs30x_close(&con);
        return 1;
    }

    int receive_result;
    do {
        receive_result = rs30x_receive_position(&con, &current_position);
        if (receive_result == RS30X_RECEIVE_PENDING) {
            const struct timespec pause = {0, 100000L};
            nanosleep(&pause, NULL);
        }
    } while (receive_result == RS30X_RECEIVE_PENDING);

    if (receive_result != RS30X_RECEIVE_COMPLETE) {
        int saved_errno = errno;
        fprintf(stderr, "Failed to read servo position: received %zu/10 reply bytes",
                con.status_bytes_received);
        if (saved_errno != 0) {
            fprintf(stderr, " (%s)", strerror(saved_errno));
        }
        fputc('\n', stderr);
        rs30x_close(&con);
        return 1;
    }

    printf("servo_id,current_tenth_deg\n");
    printf("%u,%d\n", id, current_position);
    rs30x_close(&con);
    return 0;
}
