#define _POSIX_C_SOURCE 200809L
#include "rs30x.h"
#include "evdsptc.h"
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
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
#define RECEIVE_PENDING_FLAG 0x01u
#define RECEIVE_ERROR_FLAG 0x02u
#define MOVE_ERROR_FLAG 0x04u
#define INITIAL_MOVE_ERROR_FLAG 0x10u
#define OPERATION_NOT_ATTEMPTED (-2)

typedef struct {
    uint32_t step;
    size_t trajectory_period;
    size_t trajectory_periods;
    int16_t command_tenth_deg;
    int16_t current_tenth_deg;
    int status_ok;
    int receive_result;
    int receive_errno;
    uint8_t reply_flags;
    int move_result;
    int move_errno;
    uint32_t error_stage_flags;
    int initial_move_result;
    int initial_move_errno;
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
    size_t communication_error_count;
    int initial_move_result;
    int initial_move_errno;
    uint32_t initial_error_stage_flags;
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
static bool debug_enabled;
static struct timespec last_move_sent_ts;
static bool has_last_move_sent_ts;
static uint32_t last_move_sent_step;
static struct timespec last_rx_start_ts;
static bool has_last_rx_start_ts;

static double elapsed_ms(const struct timespec *start,
                                 const struct timespec *end) {
        return (double)(end->tv_sec - start->tv_sec) * 1000.0 +
                       (double)(end->tv_nsec - start->tv_nsec) / 1000000.0;
}

static void append_log_entry(const experiment_t *experiment,
                             int16_t command_tenth_deg,
                             int16_t current_tenth_deg,
                             int status_ok, int receive_result,
                             int receive_errno, uint8_t reply_flags,
                             int move_result,
                             int move_errno,
                             uint32_t error_stage_flags) {
    if (log_count >= MAX_LOG_ENTRIES) return;
    log_entry_t *entry = &log_buffer[log_count++];
    entry->step = experiment->step;
    entry->trajectory_period = experiment->period;
    entry->trajectory_periods = experiment->period_count;
    entry->command_tenth_deg = command_tenth_deg;
    entry->current_tenth_deg = current_tenth_deg;
    entry->status_ok = status_ok;
    entry->receive_result = receive_result;
    entry->receive_errno = receive_errno;
    entry->reply_flags = reply_flags;
    entry->move_result = move_result;
    entry->move_errno = move_errno;
    entry->error_stage_flags = error_stage_flags;
    entry->initial_move_result = experiment->initial_move_result;
    entry->initial_move_errno = experiment->initial_move_errno;
}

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

static void dump_receive_diagnostics(const rs30x_controller_t *controller,
                                    bool debug, const char *stage,
                                    uint32_t step, int rc, int error_number,
                                    uint8_t reply_flags) {
    if (!debug && error_number == 0 && rc == RS30X_RECEIVE_COMPLETE) return;

    size_t data_size = controller->last_transaction_rx_data_size;
    if (data_size > sizeof(controller->last_transaction_rx_data)) {
        data_size = sizeof(controller->last_transaction_rx_data);
    }
    size_t first_count = data_size;
    if (first_count > 8) first_count = 8;
    fprintf(stderr,
            "interpolate: %s step=%" PRIu32 " rc=%d errno=%d (%s) "
            "reply_flags=0x%02x rx_bytes=%zu rx_size=%zu truncated=%d "
            "first_hex=",
            stage, step, rc, error_number,
            error_number != 0 ? strerror(error_number) : "none",
            reply_flags, controller->last_transaction_bytes_received,
            controller->last_transaction_rx_data_size,
            controller->last_transaction_rx_data_truncated);
    if (first_count == 0) {
        fputs("(none)", stderr);
    } else {
        for (size_t i = 0; i < first_count; i++) {
            fprintf(stderr, "%02x", controller->last_transaction_rx_data[i]);
        }
    }
    fprintf(stderr, " echo_found=%d reply_bytes=%zu/%zu status_bytes=%zu",
            controller->pending_echo_found, controller->pending_reply_bytes,
            controller->pending_reply_size, controller->status_bytes_received);
    if (debug) {
        fputs(" rx_hex=", stderr);
        for (size_t i = 0; i < data_size; i++) {
            fprintf(stderr, "%02x", controller->last_transaction_rx_data[i]);
        }
        if (data_size == 0) {
            fputs("(none)", stderr);
        }
    }
    fputc('\n', stderr);
}

static bool run_interpolation_period(evdsptc_event_t *arg) {
    experiment_t *experiment = (experiment_t *)evdsptc_event_getparam(arg);
    rs30x_controller_t *controller = experiment->controller;
    const size_t segment_count = sizeof(targets_deg) / sizeof(targets_deg[0]);

    if (log_count >= MAX_LOG_ENTRIES) {
        set_error(experiment, ENOSPC);
        return true;
    }

    int16_t current_tenth_deg = 0;
    uint8_t reply_flags = 0;
    uint8_t reply_data[RS30X_REPLY_PACKET_CAPACITY];
    size_t reply_data_len = sizeof(reply_data);
    /* run_interpolation_period(): rs30x_receive_move_reply() の直前 */
    struct timespec rx_start_ts;
    clock_gettime(CLOCK_MONOTONIC, &rx_start_ts);
    if (debug_enabled && has_last_move_sent_ts) {
        fprintf(stderr,
                "interpolate: gap step=%" PRIu32 "<-%" PRIu32 " dt=%.3fms\n",
                experiment->step + 1, last_move_sent_step,
                elapsed_ms(&last_move_sent_ts, &rx_start_ts));
    }
    if (debug_enabled && has_last_rx_start_ts) {
        fprintf(stderr,
                "interpolate: period step=%" PRIu32 "<-%" PRIu32 " dt=%.3fms\n",
                experiment->step + 1, experiment->step,
                elapsed_ms(&last_rx_start_ts, &rx_start_ts));
    }
    last_rx_start_ts = rx_start_ts;
    has_last_rx_start_ts = true;

    int receive_result = rs30x_receive_move_reply(
            controller, &reply_flags, reply_data, &reply_data_len);
    int receive_errno = receive_result == RS30X_RECEIVE_ERROR
        ? (errno != 0 ? errno : EIO)
        : (receive_result == RS30X_RECEIVE_PENDING ? EAGAIN
           : (receive_result == RS30X_RECEIVE_COMPLETE ? 0 : EPROTO));
    int status_ok = 0;
    uint32_t error_stage_flags = experiment->initial_error_stage_flags;
    if (debug_enabled || receive_result != RS30X_RECEIVE_COMPLETE) {
        dump_receive_diagnostics(controller, debug_enabled, "receive",
                                 experiment->step + 1, receive_result,
                                 receive_errno, reply_flags);
    }
    if (receive_result == RS30X_RECEIVE_PENDING) {
        /* PENDING is incomplete data and is fatal in this fail-fast sample. */
        error_stage_flags |= RECEIVE_PENDING_FLAG;
    } else if (receive_result == RS30X_RECEIVE_ERROR) {
        error_stage_flags |= RECEIVE_ERROR_FLAG;
    } else if (receive_result != RS30X_RECEIVE_COMPLETE) {
        receive_errno = EPROTO;
        error_stage_flags |= RECEIVE_ERROR_FLAG;
    }
    if (receive_result != RS30X_RECEIVE_COMPLETE) {
        experiment->communication_error_count++;
        experiment->step++;
        append_log_entry(experiment, 0, current_tenth_deg, 0,
                         receive_result, receive_errno, reply_flags,
                         OPERATION_NOT_ATTEMPTED, 0,
                         error_stage_flags);
        set_error(experiment, receive_errno);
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

    int move_result = rs30x_move_single_with_reply(
        controller, experiment->servo_id, command_tenth_deg, movement_time_ms,
        RS30X_REPLY_MEM_42_59);
    
    if (move_result >= 0) {
        clock_gettime(CLOCK_MONOTONIC, &last_move_sent_ts);
        last_move_sent_step = experiment->step + 1;
        has_last_move_sent_ts = true;
    }
    int move_errno = 0;
    int invalid_reply = 0;
    if (move_result < 0) {
        move_errno = errno != 0 ? errno : EIO;
        error_stage_flags |= MOVE_ERROR_FLAG;
        experiment->communication_error_count++;
        dump_receive_diagnostics(controller, debug_enabled, "move_send",
                                 experiment->step + 1, move_result,
                                 move_errno, RS30X_REPLY_MEM_42_59);
    }
    if (receive_result == RS30X_RECEIVE_COMPLETE) {
        if (reply_data_len >= 2) {
            current_tenth_deg = (int16_t)((uint16_t)reply_data[0]
                                  | ((uint16_t)reply_data[1] << 8));
            status_ok = 1;
        } else {
            receive_result = RS30X_RECEIVE_ERROR;
            receive_errno = EPROTO;
            error_stage_flags |= RECEIVE_ERROR_FLAG;
            experiment->communication_error_count++;
            invalid_reply = 1;
            dump_receive_diagnostics(controller, debug_enabled,
                                     "receive_invalid_reply", experiment->step + 1,
                                     receive_result, receive_errno, reply_flags);
        }
    }
    experiment->step++;
    append_log_entry(experiment, command_tenth_deg, current_tenth_deg,
                     status_ok, receive_result, receive_errno, reply_flags,
                     move_result,
                     move_errno, error_stage_flags);
    experiment->initial_move_result = OPERATION_NOT_ATTEMPTED;
    experiment->initial_move_errno = 0;
    experiment->initial_error_stage_flags = 0;

    if (move_result < 0) {
        set_error(experiment, move_errno);
        return true;
    }
    if (invalid_reply) {
        set_error(experiment, EPROTO);
        return true;
    }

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
    puts("step,servo_id,trajectory_period,trajectory_periods,command_tenth_deg,current_tenth_deg,status_ok,"
         "receive_result,receive_errno,reply_flags,move_result,move_errno,error_stage_flags,"
         "initial_move_result,initial_move_errno");
    for (size_t i = 0; i < log_count; i++) {
        const log_entry_t *entry = &log_buffer[i];
        printf("%" PRIu32 ",%u,%zu,%zu,%d,", entry->step,
               (unsigned int)servo_id, entry->trajectory_period,
               entry->trajectory_periods, entry->command_tenth_deg);
        if (entry->status_ok) {
            printf("%d,1", entry->current_tenth_deg);
        } else {
            printf("nan,0");
        }
        printf(",%d,%d,%u,%d,%d,%" PRIu32 ",%d,%d\n",
               entry->receive_result, entry->receive_errno,
               entry->reply_flags, entry->move_result, entry->move_errno,
               entry->error_stage_flags, entry->initial_move_result,
               entry->initial_move_errno);
    }
}

int main(int argc, char *argv[]) {
    uint8_t servo_id = 1;
    int servo_id_seen = 0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--debug") == 0) {
            if (debug_enabled) {
                fprintf(stderr, "Usage: %s [servo_id] [--debug] "
                                "(either order)\n", argv[0]);
                return 1;
            }
            debug_enabled = true;
            continue;
        }
        if (servo_id_seen) {
            fprintf(stderr, "Usage: %s [servo_id] [--debug] "
                            "(either order)\n", argv[0]);
            return 1;
        }
        char *end = NULL;
        long value = strtol(argv[i], &end, 10);
        if (end == argv[i] || *end != '\0' || value < 0 || value > 255) {
            fprintf(stderr, "Invalid argument: %s\n", argv[i]);
            fprintf(stderr, "Usage: %s [servo_id] [--debug] "
                            "(either order)\n", argv[0]);
            return 1;
        }
        servo_id = (uint8_t)value;
        servo_id_seen = 1;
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
        .error_code = 0,
        .communication_error_count = 0,
        .initial_move_result = OPERATION_NOT_ATTEMPTED,
        .initial_move_errno = 0,
        .initial_error_stage_flags = 0
    };

    if (rs30x_set_compliance_slope(&controller, servo_id,
                                   COMPLIANCE_SLOPE_VALUE,
                                   COMPLIANCE_SLOPE_VALUE) < 0) {
        int error_number = errno != 0 ? errno : EIO;
        dump_receive_diagnostics(&controller, debug_enabled, "set_slope",
                                 0, -1, error_number, 0);
        set_error(&experiment, error_number);
        goto cleanup_controller;
    }
    if (rs30x_set_reply_delay(&controller, servo_id, REPLY_DELAY_VALUE) < 0) {
        int error_number = errno != 0 ? errno : EIO;
        dump_receive_diagnostics(&controller, debug_enabled, "set_reply_delay",
                                 0, -1, error_number, 0);
        set_error(&experiment, error_number);
        goto cleanup_controller;
    }
    if (rs30x_torque_on(&controller, servo_id) < 0) {
        int error_number = errno != 0 ? errno : EIO;
        dump_receive_diagnostics(&controller, debug_enabled, "torque_on",
                                 0, -1, error_number, 0);
        set_error(&experiment, error_number);
        goto cleanup_controller;
    }
    experiment.initial_move_result = rs30x_move_single_with_reply(
        &controller, servo_id, 0, 0, RS30X_REPLY_MEM_42_59);
    if (experiment.initial_move_result < 0) {
        experiment.initial_move_errno = errno != 0 ? errno : EIO;
        experiment.initial_error_stage_flags |= INITIAL_MOVE_ERROR_FLAG;
        experiment.communication_error_count++;
        dump_receive_diagnostics(&controller, debug_enabled, "initial_move_send",
                                 0, experiment.initial_move_result,
                                 experiment.initial_move_errno,
                                 RS30X_REPLY_MEM_42_59);
        experiment.step++;
        append_log_entry(&experiment, 0, 0, 0, OPERATION_NOT_ATTEMPTED,
                         experiment.initial_move_errno,
                         RS30X_REPLY_MEM_42_59,
                         experiment.initial_move_result,
                         experiment.initial_move_errno,
                         experiment.initial_error_stage_flags);
        set_error(&experiment, experiment.initial_move_errno);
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

    if (experiment.result == 0) {
        evdsptc_event_init(&event, run_interpolation_period,
                           (void *)&experiment, false, NULL);
        evdsptc_post(&ctx, &event);
        evdsptc_event_waitdone(&event);
    }
    evdsptc_destroy(&ctx, true);

cleanup_controller:
    /* Give the final serial reply time to arrive before one nonblocking check. */
    if (controller.pending_reply_active && controller.pending_address == 0x1E) {
        struct timespec final_reply_wait = {0, 3000000L};
        while (nanosleep(&final_reply_wait, &final_reply_wait) < 0 &&
               errno == EINTR) {
        }
        uint8_t final_flags = 0;
        uint8_t final_data[RS30X_REPLY_PACKET_CAPACITY];
        size_t final_data_len = sizeof(final_data);
        int final_rc = rs30x_receive_move_reply(
            &controller, &final_flags, final_data, &final_data_len);
        int final_errno = final_rc == RS30X_RECEIVE_ERROR
            ? (errno != 0 ? errno : EIO)
            : (final_rc == RS30X_RECEIVE_PENDING ? EAGAIN
               : (final_rc == RS30X_RECEIVE_COMPLETE ? 0 : EPROTO));
        dump_receive_diagnostics(&controller, debug_enabled,
                                 "cleanup_final_receive", experiment.step,
                                 final_rc, final_errno, final_flags);
        if (final_rc != RS30X_RECEIVE_COMPLETE) {
            if (experiment.result == 0) set_error(&experiment, final_errno);
            experiment.communication_error_count++;
        } else if (final_data_len < 2) {
            if (experiment.result == 0) set_error(&experiment, EPROTO);
            experiment.communication_error_count++;
            dump_receive_diagnostics(&controller, debug_enabled,
                                     "cleanup_invalid_reply", experiment.step,
                                     RS30X_RECEIVE_ERROR, EPROTO, final_flags);
        }
    }
    if (rs30x_torque_off(&controller, servo_id) < 0) {
        int error_number = errno != 0 ? errno : EIO;
        dump_receive_diagnostics(&controller, debug_enabled, "torque_off",
                                 experiment.step, -1, error_number, 0);
        if (experiment.result == 0) {
            set_error(&experiment, error_number);
        }
    }
    rs30x_close(&controller);
    write_csv(servo_id);
    if (experiment.communication_error_count != 0) {
        fprintf(stderr, "Communication failure: %zu operation(s) failed; "
                        "interpolation stopped and cleanup completed.\n",
                experiment.communication_error_count);
    }
    if (experiment.result != 0) {
        fprintf(stderr, "Interpolation failed: %s\n",
                strerror(experiment.error_code));
        return 1;
    }
    return 0;
}
