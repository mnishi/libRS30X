#define _POSIX_C_SOURCE 200809L
#include "rs30x.h"
#include "evdsptc.h"
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define CONTROL_PERIOD_MS 10
#define CONTROL_PERIOD_NS (CONTROL_PERIOD_MS * 1000 * 1000)
#define STEP_HOLD_MS 500
#define NANOSECONDS_PER_SECOND 1000000000LL
#define MAX_LOG_ENTRIES 10000
#define RT_SCHED_POLICY SCHED_RR
#define RT_SCHED_PRIORITY 40
#define SERVO_REPLY_DELAY_DEFAULT_VALUE 8
#define SERVO_COMPLIANCE_SLOPE 0x06

typedef struct {
    uint64_t elapsed_us;
    uint64_t command_elapsed_us;
    uint64_t receive_poll_duration_us;
    size_t received_bytes;
    size_t received_data_size;
    uint8_t received_data[RS30X_DIAGNOSTIC_RX_CAPACITY];
    uint8_t received_data_truncated;
    uint32_t step;
    int16_t command_pos;
    int16_t current_pos;
    uint8_t status_ok;
    int error_number;
} log_entry_t;

typedef struct {
    rs30x_controller_t *controller;
    uint8_t servo_id;
    int result;
    int error_code;
    uint32_t failed_step;
    int torque_off_error;
} experiment_t;

static struct timespec interval;
static pthread_t th;
static pthread_mutexattr_t mutexattr;
static struct sched_param param;
static evdsptc_context_t ctx;
static evdsptc_event_t ev;

static const int16_t command_targets[] = {
    0, 300, -300, 0
};

static log_entry_t log_buffer[MAX_LOG_ENTRIES];
static size_t log_count;
static size_t dropped_log_entries;
static struct timespec timeline_start;
static uint64_t command_elapsed_us;
static int16_t pending_command_pos;
static uint64_t pending_command_elapsed_us;

static size_t get_total_periods(void) {
    size_t phase_count = sizeof(command_targets) / sizeof(command_targets[0]);
    return phase_count * (STEP_HOLD_MS / CONTROL_PERIOD_MS);
}

static int sleep_seconds(long seconds) {
    struct timespec remaining = {seconds, 0};
    while (nanosleep(&remaining, &remaining) != 0) {
        if (errno != EINTR) {
            return -1;
        }
    }
    return 0;
}

static uint64_t elapsed_microseconds(const struct timespec *start,
                                     const struct timespec *end) {
    int64_t seconds = (int64_t)end->tv_sec - (int64_t)start->tv_sec;
    int64_t nanoseconds = (int64_t)end->tv_nsec - (int64_t)start->tv_nsec;
    int64_t elapsed = seconds * 1000000LL + nanoseconds / 1000LL;
    return elapsed > 0 ? (uint64_t)elapsed : 0;
}

static void append_log_entry(uint32_t step, uint64_t elapsed_us,
                             uint64_t sent_us, uint64_t receive_poll_us,
                             const rs30x_controller_t *controller,
                             int16_t command_pos, int status_ok,
                             int16_t current_pos, int error_number) {
    if (log_count >= MAX_LOG_ENTRIES) {
        dropped_log_entries++;
        return;
    }

    log_entry_t *entry = &log_buffer[log_count++];
    entry->elapsed_us = elapsed_us;
    entry->command_elapsed_us = sent_us;
    entry->receive_poll_duration_us = receive_poll_us;
    entry->received_bytes = controller->last_transaction_bytes_received;
    entry->received_data_size = status_ok
        ? 0 : controller->last_transaction_rx_data_size;
    if (entry->received_data_size > 0) {
        memcpy(entry->received_data, controller->last_transaction_rx_data,
               entry->received_data_size);
    }
    entry->received_data_truncated = status_ok
        ? 0 : (uint8_t)controller->last_transaction_rx_data_truncated;
    entry->step = step;
    entry->command_pos = command_pos;
    entry->current_pos = current_pos;
    entry->status_ok = (uint8_t)(status_ok != 0);
    entry->error_number = error_number;
}

static void set_experiment_error(experiment_t *experiment, int error_code, uint32_t failed_step) {
    if (experiment->result == 0) {
        experiment->result = -1;
        experiment->error_code = error_code;
        experiment->failed_step = failed_step;
    }
}

static uint32_t step_number = 0;
static size_t periods_per_phase;
static bool run_experiment(evdsptc_event_t *arg) {
    experiment_t *experiment = (experiment_t *)evdsptc_event_getparam(arg);
    rs30x_controller_t *con = experiment->controller;

    periods_per_phase = STEP_HOLD_MS / CONTROL_PERIOD_MS;

    step_number++;
    int status_ok = 0;
    int16_t current_pos = 0;
    int error_number = 0;
    struct timespec receive_start;
    if (clock_gettime(CLOCK_MONOTONIC, &receive_start) != 0) {
        set_experiment_error(experiment, errno, step_number);
        return true;
    }
    int receive_result = rs30x_receive_position(con, &current_pos);
    if (receive_result == RS30X_RECEIVE_COMPLETE) {
        status_ok = 1;
    } else if (receive_result == RS30X_RECEIVE_ERROR) {
        error_number = errno;
    } else {
        error_number = EAGAIN;
    }
    struct timespec receive_end;
    if (clock_gettime(CLOCK_MONOTONIC, &receive_end) != 0) {
        set_experiment_error(experiment, errno, step_number);
        return true;
    }

    struct timespec sample_time;
    if (clock_gettime(CLOCK_MONOTONIC, &sample_time) != 0) {
        set_experiment_error(experiment, errno, step_number);
        return true;
    }
    append_log_entry(step_number,
                     elapsed_microseconds(&timeline_start, &sample_time),
                     pending_command_elapsed_us,
                     elapsed_microseconds(&receive_start, &receive_end),
                     con, pending_command_pos, status_ok, current_pos,
                     error_number);

    if (step_number < get_total_periods()) {
        size_t next_phase = step_number / periods_per_phase;
        int16_t next_command = command_targets[next_phase];
        if (step_number % periods_per_phase == 0) {
            if (rs30x_move_single(con, experiment->servo_id,
                                  next_command, -1) < 0) {
                set_experiment_error(experiment, errno, step_number + 1);
                return true;
            }
            struct timespec command_time;
            if (clock_gettime(CLOCK_MONOTONIC, &command_time) != 0) {
                set_experiment_error(experiment, errno, step_number + 1);
                return true;
            }
            command_elapsed_us = elapsed_microseconds(&timeline_start,
                                                       &command_time);
        }

        if (rs30x_get_position(con, experiment->servo_id) < 0) {
            set_experiment_error(experiment, errno, step_number + 1);
            return true;
        }
        pending_command_pos = next_command;
        pending_command_elapsed_us = command_elapsed_us;
    }

    return step_number >= get_total_periods();
}

static void write_csv(uint8_t servo_id) {
    printf("elapsed_ms,command_sent_elapsed_ms,step,servo_id,"
           "receive_poll_duration_ms,received_bytes,errno,"
           "received_data_hex,received_data_truncated,"
           "command_tenth_deg,current_tenth_deg,status_ok\n");
    for (size_t i = 0; i < log_count; i++) {
        const log_entry_t *entry = &log_buffer[i];
        printf("%.3f,%.3f,%" PRIu32 ",%u,%.3f,%zu,%d,",
               (double)entry->elapsed_us / 1000.0,
               (double)entry->command_elapsed_us / 1000.0,
               entry->step, (unsigned int)servo_id,
               (double)entry->receive_poll_duration_us / 1000.0,
               entry->received_bytes, entry->error_number);
        for (size_t byte = 0; byte < entry->received_data_size; byte++) {
            printf("%02x", entry->received_data[byte]);
        }
        if (entry->received_data_truncated) {
            printf("...");
        }
        printf(",%u,%d,", (unsigned int)entry->received_data_truncated,
               entry->command_pos);
        if (entry->status_ok) {
            printf("%d,1\n", entry->current_pos);
        } else {
            printf("nan,0\n");
        }
    }
    fflush(stdout);
}

int main(int argc, char *argv[]) {
    uint8_t servo_id = 1;

    if (argc > 2) {
        fprintf(stderr, "Usage: %s [servo_id]\n", argv[0]);
        return 1;
    }
    if (argc == 2) {
        char *end = NULL;
        long value = strtol(argv[1], &end, 10);
        if (end == argv[1] || *end != '\0' || value < 0 || value > 255) {
            fprintf(stderr, "Invalid servo ID: %s\n", argv[1]);
            return 1;
        }
        servo_id = (uint8_t)value;
    }

    size_t planned_log_entries = get_total_periods();
    if (planned_log_entries > MAX_LOG_ENTRIES) {
        fprintf(stderr,
                "Trajectory needs %zu log entries, exceeding buffer capacity %d.\n",
                planned_log_entries, MAX_LOG_ENTRIES);
        return 1;
    }

    rs30x_controller_t con;
    if (rs30x_init(&con, NULL) < 0) {
        fprintf(stderr, "Failed to initialize RS30X controller\n");
        return 1;
    }

    experiment_t experiment = {
        .controller = &con,
        .servo_id = servo_id,
        .result = 0,
        .error_code = 0,
        .failed_step = 0,
        .torque_off_error = 0
    };

    interval.tv_sec = 0;
    interval.tv_nsec = CONTROL_PERIOD_NS;

    pthread_mutexattr_init(&mutexattr);
    pthread_mutexattr_setprotocol(&mutexattr, PTHREAD_PRIO_INHERIT);
    evdsptc_setmutexattrinitializer(&mutexattr);
    if(evdsptc_create_periodic(&ctx, NULL, NULL, NULL, &interval) < 0){
        return 1;
    }

    th = evdsptc_getthreads(&ctx)[0];
    param.sched_priority = RT_SCHED_PRIORITY;
    pthread_setschedparam(th, SCHED_RR, &param);

    if (rs30x_set_compliance_slope(&con, experiment.servo_id,
                                   SERVO_COMPLIANCE_SLOPE,
                                   SERVO_COMPLIANCE_SLOPE) < 0) {
        set_experiment_error(&experiment, errno, 0);
        goto cleanup;
    }

    if (rs30x_set_reply_delay(&con, experiment.servo_id,
                              SERVO_REPLY_DELAY_DEFAULT_VALUE) < 0)
    {
        set_experiment_error(&experiment, errno, 0);
        goto cleanup;
    }

    if (rs30x_torque_on(&con, experiment.servo_id) < 0) {
        set_experiment_error(&experiment, errno, 0);
        goto cleanup;
    }
    if (rs30x_move_single(&con, experiment.servo_id, 0, 0) < 0) {
        set_experiment_error(&experiment, errno, 0);
        goto cleanup;
    }
    if (sleep_seconds(3) != 0) {
        set_experiment_error(&experiment, errno, 0);
        goto cleanup;
    }

cleanup:
    if (experiment.result == 0) {
        if (con.serial_fd >= 0 && tcflush(con.serial_fd, TCIFLUSH) != 0) {
            set_experiment_error(&experiment, errno, 0);
        } else if (clock_gettime(CLOCK_MONOTONIC, &timeline_start) != 0) {
            set_experiment_error(&experiment, errno, 0);
        } else if (rs30x_get_position(&con, experiment.servo_id) < 0) {
            set_experiment_error(&experiment, errno, 1);
        } else {
            pending_command_pos = command_targets[0];
            pending_command_elapsed_us = 0;
            evdsptc_event_init(&ev, run_experiment, (void *)&experiment,
                               false, NULL);
            evdsptc_post(&ctx, &ev);
            evdsptc_event_waitdone(&ev);
        }
    }
    evdsptc_destroy(&ctx, true);

    if (rs30x_torque_off(&con, experiment.servo_id) < 0) {
        experiment.torque_off_error = errno;
    }

    rs30x_close(&con);
    write_csv(servo_id);

    if (experiment.result != 0) {
        fprintf(stderr, "Interpolation failed at step %" PRIu32 ": %s\n",
                experiment.failed_step, strerror(experiment.error_code));
    }
    if (experiment.torque_off_error != 0) {
        fprintf(stderr, "Failed to disable torque: %s\n",
                strerror(experiment.torque_off_error));
    }
    if (dropped_log_entries != 0) {
        fprintf(stderr, "Warning: dropped %zu log entries (buffer capacity %d).\n",
                dropped_log_entries, MAX_LOG_ENTRIES);
    }
    if (experiment.result == 0 && experiment.torque_off_error == 0) {
        fprintf(stderr, "Interpolation sample completed successfully.\n");
        return 0;
    }

    return 1;
}
