#define _POSIX_C_SOURCE 200809L
#include "rs30x.h"
#include "evdsptc.h"
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define CONTROL_PERIOD_MS 10
#define CONTROL_PERIOD_NS (CONTROL_PERIOD_MS * 1000000L)
#define MAX_SPEED_DEG_PER_MS 0.240
#define REPLY_DELAY_VALUE 8
#define COMPLIANCE_SLOPE_VALUE 0x06
#define RT_SCHED_PRIORITY 40
#define MAX_LOG_ENTRIES 4096

typedef struct {
    uint32_t step;
    size_t trajectory_period;
    size_t trajectory_periods;
    int16_t command_tenth_deg;
    int16_t current_tenth_deg;
    int status_ok;
} log_entry_t;

typedef struct {
    rs30x_controller_t *controller;
    uint8_t servo_id;
    size_t segment;
    size_t period;
    size_t period_count;
    double source_deg;
    uint32_t step;
    int result;
    int error_code;
} experiment_t;

static const double targets_deg[] = {
    30.0, -60.0, 90.0, -120.0, 150.0,
    -120.0, 90.0, -60.0, 30.0, 0.0
};

static evdsptc_context_t ctx;
static evdsptc_event_t event;
static pthread_t periodic_thread;
static struct timespec interval = {0, CONTROL_PERIOD_NS};
static log_entry_t log_buffer[MAX_LOG_ENTRIES];
static size_t log_count;

static size_t required_periods(double src, double dest) {
    double periods = fabs(15.0 * (dest - src) /
                         (8.0 * MAX_SPEED_DEG_PER_MS * CONTROL_PERIOD_MS));
    return (size_t)ceil(periods);
}

static double trajectory_position(double src, double dest,
                                  size_t period, size_t period_count) {
    double u = (double)period / (double)period_count;
    double u2 = u * u;
    double u3 = u2 * u;
    return src + (dest - src) * u3 * (10.0 - 15.0 * u + 6.0 * u2);
}

static void set_error(experiment_t *experiment, int error_code) {
    if (experiment->result == 0) {
        experiment->result = -1;
        experiment->error_code = error_code;
    }
}

static bool run_interpolation_period(evdsptc_event_t *arg) {
    experiment_t *experiment = (experiment_t *)evdsptc_event_getparam(arg);
    rs30x_controller_t *controller = experiment->controller;
    const size_t segment_count = sizeof(targets_deg) / sizeof(targets_deg[0]);

    if (experiment->segment >= segment_count) {
        return true;
    }
    if (log_count >= MAX_LOG_ENTRIES) {
        set_error(experiment, ENOSPC);
        return true;
    }

    int16_t current_tenth_deg = 0;
    int receive_result = rs30x_receive_position(controller, &current_tenth_deg);
    if (receive_result == RS30X_RECEIVE_ERROR) {
        set_error(experiment, errno);
        return true;
    }

    double destination_deg = targets_deg[experiment->segment];
    experiment->period++;
    double command_deg = trajectory_position(experiment->source_deg,
                                             destination_deg,
                                             experiment->period,
                                             experiment->period_count);
    int16_t command_tenth_deg = (int16_t)lround(command_deg * 10.0);
    int16_t movement_time_ms = experiment->period < experiment->period_count
        ? 2 * CONTROL_PERIOD_MS : CONTROL_PERIOD_MS;

    if (rs30x_move_single(controller, experiment->servo_id,
                          command_tenth_deg, movement_time_ms) < 0 ||
        rs30x_get_position(controller, experiment->servo_id) < 0) {
        set_error(experiment, errno);
        return true;
    }

    log_entry_t *entry = &log_buffer[log_count++];
    entry->step = ++experiment->step;
    entry->trajectory_period = experiment->period;
    entry->trajectory_periods = experiment->period_count;
    entry->command_tenth_deg = command_tenth_deg;
    entry->current_tenth_deg = current_tenth_deg;
    entry->status_ok = receive_result == RS30X_RECEIVE_COMPLETE;

    if (experiment->period >= experiment->period_count) {
        experiment->source_deg = destination_deg;
        experiment->segment++;
        experiment->period = 0;
        if (experiment->segment < segment_count) {
            experiment->period_count = required_periods(
                experiment->source_deg, targets_deg[experiment->segment]);
        }
    }

    return experiment->segment >= segment_count;
}

static void write_csv(uint8_t servo_id) {
    puts("step,servo_id,trajectory_period,trajectory_periods,command_tenth_deg,current_tenth_deg,status_ok");
    for (size_t i = 0; i < log_count; i++) {
        const log_entry_t *entry = &log_buffer[i];
        printf("%" PRIu32 ",%u,%zu,%zu,%d,", entry->step,
               (unsigned int)servo_id, entry->trajectory_period,
               entry->trajectory_periods, entry->command_tenth_deg);
        if (entry->status_ok) {
            printf("%d,1\n", entry->current_tenth_deg);
        } else {
            puts("nan,0");
        }
    }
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

    rs30x_controller_t controller;
    if (rs30x_init(&controller, NULL) < 0) {
        return 1;
    }
    experiment_t experiment = {
        .controller = &controller,
        .servo_id = servo_id,
        .segment = 0,
        .period = 0,
        .period_count = required_periods(0.0, targets_deg[0]),
        .source_deg = 0.0,
        .step = 0,
        .result = 0,
        .error_code = 0
    };

    if (rs30x_set_compliance_slope(&controller, servo_id,
                                   COMPLIANCE_SLOPE_VALUE,
                                   COMPLIANCE_SLOPE_VALUE) < 0 ||
        rs30x_set_reply_delay(&controller, servo_id, REPLY_DELAY_VALUE) < 0 ||
        rs30x_torque_on(&controller, servo_id) < 0 ||
        rs30x_move_single(&controller, servo_id, 0, 0) < 0) {
        experiment.result = -1;
        experiment.error_code = errno;
        goto cleanup_controller;
    }

    struct timespec startup_wait = {3, 0};
    int sleep_result;
    do {
        sleep_result = nanosleep(&startup_wait, &startup_wait);
    } while (sleep_result < 0 && errno == EINTR);
    if (sleep_result < 0) {
        experiment.result = -1;
        experiment.error_code = errno;
        goto cleanup_controller;
    }

    if (evdsptc_create_periodic(&ctx, NULL, NULL, NULL, &interval) < 0) {
        experiment.result = -1;
        experiment.error_code = errno;
        goto cleanup_controller;
    }
    periodic_thread = evdsptc_getthreads(&ctx)[0];
    struct sched_param scheduling = {.sched_priority = RT_SCHED_PRIORITY};
    int sched_result = pthread_setschedparam(periodic_thread, SCHED_RR,
                                             &scheduling);
    if (sched_result != 0) {
        fprintf(stderr, "Warning: failed to set SCHED_RR priority %d: %s\n",
                RT_SCHED_PRIORITY, strerror(sched_result));
    }

    if (rs30x_get_position(&controller, servo_id) < 0) {
        experiment.result = -1;
        experiment.error_code = errno;
    } else {
        evdsptc_event_init(&event, run_interpolation_period,
                           (void *)&experiment, false, NULL);
        evdsptc_post(&ctx, &event);
        evdsptc_event_waitdone(&event);
    }
    evdsptc_destroy(&ctx, true);

cleanup_controller:
    if (rs30x_torque_off(&controller, servo_id) < 0) {
        fprintf(stderr, "Failed to disable torque: %s\n", strerror(errno));
        if (experiment.result == 0) {
            experiment.result = -1;
            experiment.error_code = errno;
        }
    }
    rs30x_close(&controller);
    write_csv(servo_id);
    if (experiment.result != 0) {
        fprintf(stderr, "Interpolation failed: %s\n",
                strerror(experiment.error_code));
        return 1;
    }
    return 0;
}
