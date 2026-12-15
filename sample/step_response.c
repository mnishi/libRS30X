#define _POSIX_C_SOURCE 200809L
#include "rs30x.h"
#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CONTROL_PERIOD_MS 10
#define STEP_HOLD_MS 500
#define NANOSECONDS_PER_SECOND 1000000000LL
#define MAX_LOG_ENTRIES 10000
#define RT_SCHED_POLICY SCHED_RR
#define RT_SCHED_PRIORITY 40

typedef struct {
    uint32_t elapsed_us;
    uint32_t command_elapsed_us;
    uint32_t step;
    uint32_t start_lateness_us;
    int16_t command_pos;
    int16_t current_pos;
    uint8_t status_ok;
} log_entry_t;

typedef struct {
    rs30x_controller_t *controller;
    uint8_t servo_id;
    int result;
    int error_code;
    uint32_t failed_step;
    int torque_off_error;
} experiment_t;

static const int16_t command_targets[] = {
    0, 300, -300, 0
};

static log_entry_t log_buffer[MAX_LOG_ENTRIES];
static size_t log_count;
static size_t dropped_log_entries;

static size_t get_total_periods(void) {
    size_t phase_count = sizeof(command_targets) / sizeof(command_targets[0]);
    return phase_count * (STEP_HOLD_MS / CONTROL_PERIOD_MS);
}

static void add_period(struct timespec *time) {
    time->tv_nsec += CONTROL_PERIOD_MS * 1000000L;
    if (time->tv_nsec >= NANOSECONDS_PER_SECOND) {
        time->tv_sec++;
        time->tv_nsec -= NANOSECONDS_PER_SECOND;
    }
}

static long long diff_nanoseconds(const struct timespec *later,
                                 const struct timespec *earlier) {
    return ((long long)later->tv_sec - (long long)earlier->tv_sec) *
               NANOSECONDS_PER_SECOND +
           ((long long)later->tv_nsec - (long long)earlier->tv_nsec);
}

static uint32_t nanoseconds_to_microseconds(long long nanoseconds) {
    if (nanoseconds <= 0) {
        return 0;
    }
    unsigned long long microseconds =
        (unsigned long long)nanoseconds / 1000ULL;
    return microseconds > UINT32_MAX ? UINT32_MAX : (uint32_t)microseconds;
}

static int sleep_until(const struct timespec *deadline) {
    int result;
    do {
        result = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME,
                                 deadline, NULL);
    } while (result == EINTR);
    return result;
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

static void append_log_entry(uint32_t step, uint32_t elapsed_us,
                             uint32_t command_elapsed_us,
                             uint32_t start_lateness_us, int16_t command_pos,
                             int status_ok, int16_t current_pos) {
    if (log_count >= MAX_LOG_ENTRIES) {
        dropped_log_entries++;
        return;
    }

    log_entry_t *entry = &log_buffer[log_count++];
    entry->elapsed_us = elapsed_us;
    entry->command_elapsed_us = command_elapsed_us;
    entry->step = step;
    entry->start_lateness_us = start_lateness_us;
    entry->command_pos = command_pos;
    entry->current_pos = current_pos;
    entry->status_ok = (uint8_t)(status_ok != 0);
}

static void set_experiment_error(experiment_t *experiment, int error_code,
                                 uint32_t failed_step) {
    if (experiment->result == 0) {
        experiment->result = -1;
        experiment->error_code = error_code;
        experiment->failed_step = failed_step;
    }
}

static void *run_experiment(void *arg) {
    experiment_t *experiment = (experiment_t *)arg;
    rs30x_controller_t *con = experiment->controller;
    struct timespec timeline_start;
    struct timespec deadline;
    uint32_t step_number = 0;

    if (rs30x_torque_on(con, experiment->servo_id) < 0) {
        set_experiment_error(experiment, errno, 0);
        goto cleanup;
    }
    if (rs30x_move_single(con, experiment->servo_id, 0, 0) < 0) {
        set_experiment_error(experiment, errno, 0);
        goto cleanup;
    }
    if (sleep_seconds(3) != 0) {
        set_experiment_error(experiment, errno, 0);
        goto cleanup;
    }

    if (clock_gettime(CLOCK_MONOTONIC, &timeline_start) != 0) {
        set_experiment_error(experiment, errno, 0);
        goto cleanup;
    }
    deadline = timeline_start;

    size_t phase_count = sizeof(command_targets) / sizeof(command_targets[0]);
    size_t periods_per_phase = STEP_HOLD_MS / CONTROL_PERIOD_MS;
    uint32_t command_elapsed_us = 0;
    for (size_t phase = 0; phase < phase_count; phase++) {
        int16_t command_pos = command_targets[phase];

        for (size_t period = 0; period < periods_per_phase; period++) {
            add_period(&deadline);
            step_number++;
            int wait_result = sleep_until(&deadline);
            if (wait_result != 0) {
                set_experiment_error(experiment, wait_result, step_number);
                goto cleanup;
            }

            struct timespec cycle_start;
            if (clock_gettime(CLOCK_MONOTONIC, &cycle_start) != 0) {
                set_experiment_error(experiment, errno, step_number);
                goto cleanup;
            }
            uint32_t start_lateness_us = nanoseconds_to_microseconds(
                diff_nanoseconds(&cycle_start, &deadline));

            if (period == 0 &&
                rs30x_move_single(con, experiment->servo_id, command_pos,
                                  -1) < 0) {
                set_experiment_error(experiment, errno, step_number);
                goto cleanup;
            }
            if (period == 0) {
                struct timespec command_sent_time;
                if (clock_gettime(CLOCK_MONOTONIC, &command_sent_time) != 0) {
                    set_experiment_error(experiment, errno, step_number);
                    goto cleanup;
                }
                command_elapsed_us = nanoseconds_to_microseconds(
                    diff_nanoseconds(&command_sent_time, &timeline_start));
            }

            int status_ok = 0;
            int16_t current_pos = 0;
            if (rs30x_get_position(con, experiment->servo_id,
                                   &current_pos) == 0) {
                status_ok = 1;
            }

            struct timespec sample_time;
            if (clock_gettime(CLOCK_MONOTONIC, &sample_time) != 0) {
                set_experiment_error(experiment, errno, step_number);
                goto cleanup;
            }
            uint32_t elapsed_us = nanoseconds_to_microseconds(
                diff_nanoseconds(&sample_time, &timeline_start));

            append_log_entry(step_number, elapsed_us, command_elapsed_us,
                             start_lateness_us, command_pos, status_ok,
                             current_pos);
        }
    }

    sleep_seconds(1);

cleanup:
    if (rs30x_torque_off(con, experiment->servo_id) < 0) {
        experiment->torque_off_error = errno;
    }
    return NULL;
}

static int create_realtime_thread(pthread_t *thread, experiment_t *experiment) {
    pthread_attr_t attr;
    int attr_result = pthread_attr_init(&attr);
    int realtime_ready = (attr_result == 0);

    if (realtime_ready) {
        struct sched_param sched_param;
        memset(&sched_param, 0, sizeof(sched_param));
        sched_param.sched_priority = RT_SCHED_PRIORITY;

        int min_priority = sched_get_priority_min(RT_SCHED_POLICY);
        int max_priority = sched_get_priority_max(RT_SCHED_POLICY);
        if (min_priority < 0 || max_priority < 0 ||
            RT_SCHED_PRIORITY < min_priority ||
            RT_SCHED_PRIORITY > max_priority) {
            realtime_ready = 0;
        }
        if (realtime_ready &&
            pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED) != 0) {
            realtime_ready = 0;
        }
        if (realtime_ready &&
            pthread_attr_setschedpolicy(&attr, RT_SCHED_POLICY) != 0) {
            realtime_ready = 0;
        }
        if (realtime_ready &&
            pthread_attr_setschedparam(&attr, &sched_param) != 0) {
            realtime_ready = 0;
        }
    }

    int result;
    if (realtime_ready) {
        result = pthread_create(thread, &attr, run_experiment, experiment);
    } else {
        result = attr_result != 0 ? attr_result : EINVAL;
    }

    if (!realtime_ready || result != 0) {
        fprintf(stderr,
                "Warning: could not create SCHED_RR priority %d thread (%s); "
                "continuing with default scheduling.\n",
                RT_SCHED_PRIORITY, strerror(result));
        result = pthread_create(thread, NULL, run_experiment, experiment);
    }

    if (attr_result == 0) {
        pthread_attr_destroy(&attr);
    }
    return result;
}

static void write_csv(uint8_t servo_id) {
    printf("elapsed_ms,command_sent_elapsed_ms,step,servo_id,"
           "command_tenth_deg,current_tenth_deg,status_ok,start_lateness_us\n");
    for (size_t i = 0; i < log_count; i++) {
        const log_entry_t *entry = &log_buffer[i];
        printf("%.3f,%.3f,%" PRIu32 ",%u,%d,",
               (double)entry->elapsed_us / 1000.0,
               (double)entry->command_elapsed_us / 1000.0,
               entry->step, (unsigned int)servo_id, entry->command_pos);
        if (entry->status_ok) {
            printf("%d,1,%" PRIu32 "\n", entry->current_pos,
                   entry->start_lateness_us);
        } else {
            printf("nan,nan,0,%" PRIu32 "\n", entry->start_lateness_us);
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
    pthread_t thread;
    int thread_result = create_realtime_thread(&thread, &experiment);
    if (thread_result != 0) {
        fprintf(stderr, "Failed to create interpolation thread: %s\n",
                strerror(thread_result));
        rs30x_close(&con);
        return 1;
    }

    int join_result = pthread_join(thread, NULL);
    if (join_result != 0) {
        fprintf(stderr, "Failed to join interpolation thread: %s\n",
                strerror(join_result));
        rs30x_close(&con);
        return 1;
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
