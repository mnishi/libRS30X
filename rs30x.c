#define _POSIX_C_SOURCE 200809L
#define _DEFAULT_SOURCE
#include "rs30x.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <errno.h>
#include <poll.h>
#include <time.h>

#ifndef CRTSCTS
#ifdef CNEW_RTSCTS
#define CRTSCTS CNEW_RTSCTS
#else
#define CRTSCTS 020000000000
#endif
#endif

#define RS30X_REQUEST_SIZE 8
#define RS30X_STATUS_DATA_ADDRESS 0x1E
#define RS30X_STATUS_DATA_SIZE 14
#define RS30X_STATUS_REPLY_SIZE (7 + RS30X_STATUS_DATA_SIZE + 1)
#define RS30X_POSITION_DATA_ADDRESS 0x2A
#define RS30X_POSITION_DATA_SIZE 2
#define RS30X_POSITION_REPLY_SIZE (7 + RS30X_POSITION_DATA_SIZE + 1)
#define RS30X_REPLY_TIMEOUT_NS 6000000LL

/* Internal function: Calculate checksum */
static uint8_t rs30x_calc_checksum(const uint8_t *data, size_t len) {
    if (len < 3) return 0;
    uint8_t sum = data[2];
    for (size_t i = 3; i < len; i++) {
        sum ^= data[i];
    }
    return sum;
}

static uint32_t rs30x_elapsed_us(const struct timespec *start,
                                 const struct timespec *end) {
    long long elapsed_ns =
        ((long long)end->tv_sec - (long long)start->tv_sec) * 1000000000LL +
        ((long long)end->tv_nsec - (long long)start->tv_nsec);
    if (elapsed_ns <= 0) {
        return 0;
    }
    unsigned long long elapsed_us = (unsigned long long)elapsed_ns / 1000ULL;
    return elapsed_us > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed_us;
}

/* Internal function: Send packet */
static int rs30x_send(rs30x_controller_t *con, const uint8_t *data, size_t len) {
    if (con->serial_fd < 0) {
        // If the serial port is not open, return success as a mock
        return 0;
    }
    if (tcflush(con->serial_fd, TCIFLUSH) != 0) {
        return -1;
    }

    size_t total_written = 0;
    while (total_written < len) {
        ssize_t written = write(con->serial_fd, data + total_written,
                                len - total_written);
        if (written < 0 && errno == EINTR) {
            continue;
        }
        if (written <= 0) {
            if (written == 0) {
                errno = EIO;
            }
            return -1;
        }
        total_written += (size_t)written;
    }

    return 0;
}

int rs30x_init(rs30x_controller_t *con, const char *device) {
    memset(con, 0, sizeof(rs30x_controller_t));
    con->serial_fd = -1;

    const char *dev = device;
    if (dev == NULL) {
        dev = getenv("RS30X_SERIAL_DEVICE");
    }

    if (dev != NULL) {
        strncpy(con->device_path, dev, sizeof(con->device_path) - 1);
        con->serial_fd = open(con->device_path, O_RDWR | O_NOCTTY | O_SYNC);
        if (con->serial_fd < 0) {
            fprintf(stderr, "Failed to open serial device %s: %s\n", con->device_path, strerror(errno));
            return -1;
        }

        struct termios tty;
        if (tcgetattr(con->serial_fd, &tty) != 0) {
            perror("tcgetattr error");
            close(con->serial_fd);
            con->serial_fd = -1;
            return -1;
        }

        cfsetospeed(&tty, B115200);
        cfsetispeed(&tty, B115200);

        tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;     // 8-bit chars
        tty.c_iflag &= ~IGNBRK;         // disable break processing
        tty.c_lflag = 0;                // no signaling chars, no echo, no canonical processing
        tty.c_oflag = 0;                // no remapping, no delays
        tty.c_cc[VMIN]  = 0;            // read doesn't block
        tty.c_cc[VTIME] = 0;            // Status reads use poll with a bounded timeout.

        tty.c_cflag |= (CLOCAL | CREAD);// ignore modem controls, enable reading
        tty.c_cflag &= ~(PARENB | PARODD); // 0 parity
        tty.c_cflag &= ~CSTOPB;         // 1 stop bit
        tty.c_cflag &= ~CRTSCTS;        // no hardware flow control

        if (tcsetattr(con->serial_fd, TCSANOW, &tty) != 0) {
            perror("tcsetattr error");
            close(con->serial_fd);
            con->serial_fd = -1;
            return -1;
        }

    }
    return 0;
}

void rs30x_close(rs30x_controller_t *con) {
    if (con->serial_fd >= 0) {
        close(con->serial_fd);
        con->serial_fd = -1;
    }
}

int rs30x_init_mem_map(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[8];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x10;
    packet[4] = 0xFF;
    packet[5] = 0xFF;
    packet[6] = 0x00;
    packet[7] = rs30x_calc_checksum(packet, 7);
    return rs30x_send(con, packet, 8);
}

int rs30x_set_reply_delay(rs30x_controller_t *con, uint8_t id, uint8_t delay) {
    uint8_t packet[9];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x00;
    packet[4] = 0x07;
    packet[5] = 0x01;
    packet[6] = 0x01;
    packet[7] = delay;
    packet[8] = rs30x_calc_checksum(packet, 8);
    return rs30x_send(con, packet, 9);
}

int rs30x_set_servo_id(rs30x_controller_t *con, uint8_t id, uint8_t dest) {
    uint8_t packet[9];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x00;
    packet[4] = 0x04;
    packet[5] = 0x01;
    packet[6] = 0x01;
    packet[7] = dest;
    packet[8] = rs30x_calc_checksum(packet, 8);
    return rs30x_send(con, packet, 9);
}

int rs30x_commit_to_flash(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[8];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x40;
    packet[4] = 0xFF;
    packet[5] = 0x00;
    packet[6] = 0x00;
    packet[7] = rs30x_calc_checksum(packet, 7);
    return rs30x_send(con, packet, 8);
}

int rs30x_restart(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[8];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x20;
    packet[4] = 0xFF;
    packet[5] = 0x00;
    packet[6] = 0x00;
    packet[7] = rs30x_calc_checksum(packet, 7);
    return rs30x_send(con, packet, 8);
}

int rs30x_torque_on(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[9];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x00;
    packet[4] = 0x24;
    packet[5] = 0x01;
    packet[6] = 0x01;
    packet[7] = 0x01; // ON
    packet[8] = rs30x_calc_checksum(packet, 8);
    return rs30x_send(con, packet, 9);
}

int rs30x_torque_off(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[9];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x00;
    packet[4] = 0x24;
    packet[5] = 0x01;
    packet[6] = 0x01;
    packet[7] = 0x00; // OFF
    packet[8] = rs30x_calc_checksum(packet, 8);
    return rs30x_send(con, packet, 9);
}

int rs30x_move_single(rs30x_controller_t *con, uint8_t id, int16_t pos, int16_t time) {
    uint8_t datlen = (time != -1) ? 4 : 2;

    uint8_t packet[16];
    size_t idx = 0;
    packet[idx++] = 0xFA;
    packet[idx++] = 0xAF;
    packet[idx++] = id;
    packet[idx++] = 0x00;
    packet[idx++] = 0x1E;
    packet[idx++] = datlen;
    packet[idx++] = 0x01; // count

    packet[idx++] = (uint8_t)(pos & 0xFF);
    packet[idx++] = (uint8_t)((pos >> 8) & 0xFF);

    if (time != -1) {
        packet[idx++] = (uint8_t)(time & 0xFF);
        packet[idx++] = (uint8_t)((time >> 8) & 0xFF);
    }

    packet[idx] = rs30x_calc_checksum(packet, idx);
    idx++;

    return rs30x_send(con, packet, idx);
}

int rs30x_move_multi(rs30x_controller_t *con, const rs30x_param_t *params, size_t count) {
    if (count == 0) return 0;

    int has_time = (params[0].time != -1);
    uint8_t datlen = has_time ? 5 : 3;

    uint8_t packet[256];
    size_t idx = 0;
    packet[idx++] = 0xFA;
    packet[idx++] = 0xAF;
    packet[idx++] = 0x00; // long packet ID = 0
    packet[idx++] = 0x00; // long packet flags/reserved = 0
    packet[idx++] = 0x1E; // address
    packet[idx++] = datlen;
    packet[idx++] = (uint8_t)count;

    for (size_t i = 0; i < count; i++) {
        packet[idx++] = params[i].id;
        packet[idx++] = (uint8_t)(params[i].pos & 0xFF);
        packet[idx++] = (uint8_t)((params[i].pos >> 8) & 0xFF);

        if (has_time) {
            packet[idx++] = (uint8_t)(params[i].time & 0xFF);
            packet[idx++] = (uint8_t)((params[i].time >> 8) & 0xFF);
        }
    }

    packet[idx] = rs30x_calc_checksum(packet, idx);
    idx++;

    return rs30x_send(con, packet, idx);
}

static int rs30x_receive_reply(rs30x_controller_t *con, uint8_t id,
                               const uint8_t *request, size_t request_size,
                               uint8_t *reply, size_t reply_size,
                               size_t reply_data_size) {
    con->status_bytes_received = 0;
    con->last_transaction_bytes_received = 0;
    con->last_transaction_rx_data_size = 0;
    con->last_transaction_rx_data_truncated = 0;
    if (con->serial_fd < 0) {
        memset(reply, 0, reply_size);
        reply[0] = 0xFD;
        reply[1] = 0xDF;
        reply[2] = id;
        reply[4] = request[4];
        reply[5] = (uint8_t)reply_data_size;
        reply[6] = 0x01;
        reply[reply_size - 1] = rs30x_calc_checksum(reply, reply_size - 1);
        con->status_bytes_received = reply_size;
        con->last_transaction_bytes_received = request_size + reply_size;
        return 0;
    }

    uint8_t echo_window[request_size];
    size_t echo_window_size = 0;
    size_t reply_bytes_received = 0;
    int request_echo_found = 0;
    struct timespec read_start;
    if (clock_gettime(CLOCK_MONOTONIC, &read_start) != 0) {
        return -1;
    }

    while (!request_echo_found || reply_bytes_received < reply_size) {
        struct timespec now;
        if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
            return -1;
        }
        long long elapsed_ns =
            ((long long)now.tv_sec - (long long)read_start.tv_sec) * 1000000000LL +
            ((long long)now.tv_nsec - (long long)read_start.tv_nsec);
        long long remaining_ns = RS30X_REPLY_TIMEOUT_NS - elapsed_ns;
        if (remaining_ns <= 0) {
            break;
        }

        int timeout_ms = (int)((remaining_ns + 999999LL) / 1000000LL);
        struct pollfd pfd;
        pfd.fd = con->serial_fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int ready = poll(&pfd, 1, timeout_ms);
        if (ready < 0 && errno == EINTR) {
            continue;
        }
        if (ready < 0) {
            return -1;
        }
        if (ready == 0) {
            break;
        }

        uint8_t incoming[64];
        ssize_t received = read(con->serial_fd, incoming, sizeof(incoming));
        if (received < 0 && errno == EINTR) {
            continue;
        }
        if (received < 0) {
            return -1;
        }
        if (received == 0) {
            break;
        }

        con->last_transaction_bytes_received += (size_t)received;
        size_t rx_available = RS30X_DIAGNOSTIC_RX_CAPACITY -
                              con->last_transaction_rx_data_size;
        size_t rx_to_copy = (size_t)received < rx_available
            ? (size_t)received : rx_available;
        memcpy(con->last_transaction_rx_data +
                   con->last_transaction_rx_data_size,
               incoming, rx_to_copy);
        con->last_transaction_rx_data_size += rx_to_copy;
        if (rx_to_copy < (size_t)received) {
            con->last_transaction_rx_data_truncated = 1;
        }
        for (ssize_t i = 0; i < received; i++) {
            if (!request_echo_found) {
                if (echo_window_size == request_size) {
                    memmove(echo_window, echo_window + 1, request_size - 1);
                    echo_window_size--;
                }
                echo_window[echo_window_size++] = incoming[i];
                if (echo_window_size == request_size &&
                    memcmp(echo_window, request, request_size) == 0) {
                    request_echo_found = 1;
                    echo_window_size = 0;
                }
            } else if (reply_bytes_received < reply_size) {
                reply[reply_bytes_received++] = incoming[i];
                con->status_bytes_received = reply_bytes_received;
            }
        }
    }

    if (!request_echo_found || reply_bytes_received < reply_size) {
        errno = ETIMEDOUT;
        return -1;
    }
    if (reply[0] != 0xFD || reply[1] != 0xDF || reply[2] != id ||
        reply[5] != reply_data_size || reply[6] != 0x01 ||
        rs30x_calc_checksum(reply, reply_size - 1) != reply[reply_size - 1]) {
        errno = EPROTO;
        return -1;
    }
    return 0;
}

int rs30x_get_status(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[RS30X_REQUEST_SIZE];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x0F;
    packet[4] = RS30X_STATUS_DATA_ADDRESS;
    packet[5] = RS30X_STATUS_DATA_SIZE;
    packet[6] = 0x00;
    packet[7] = rs30x_calc_checksum(packet, 7);

    if (rs30x_send(con, packet, sizeof(packet)) < 0) {
        return -1;
    }

    uint8_t reply[RS30X_STATUS_REPLY_SIZE];
    if (rs30x_receive_reply(con, id, packet, sizeof(packet), reply,
                            sizeof(reply), RS30X_STATUS_DATA_SIZE) < 0) {
        return -1;
    }
    if (reply[4] != RS30X_STATUS_DATA_ADDRESS) {
        errno = EPROTO;
        return -1;
    }

    memcpy(con->status[id], reply + 7, RS30X_STATUS_DATA_SIZE);
    con->has_status[id] = 1;
    return 0;
}

int rs30x_get_position(rs30x_controller_t *con, uint8_t id,
                       int16_t *pos_current) {
    con->last_transaction_bytes_received = 0;
    con->last_transaction_rx_data_size = 0;
    con->last_transaction_rx_data_truncated = 0;
    con->last_position_send_us = 0;
    con->last_position_reply_us = 0;
    uint8_t packet[RS30X_REQUEST_SIZE];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x0F;
    packet[4] = RS30X_POSITION_DATA_ADDRESS;
    packet[5] = RS30X_POSITION_DATA_SIZE;
    packet[6] = 0x00;
    packet[7] = rs30x_calc_checksum(packet, 7);

    struct timespec stage_start;
    struct timespec stage_end;
    if (clock_gettime(CLOCK_MONOTONIC, &stage_start) != 0) {
        return -1;
    }
    int send_result = rs30x_send(con, packet, sizeof(packet));
    if (clock_gettime(CLOCK_MONOTONIC, &stage_end) != 0) {
        return -1;
    }
    con->last_position_send_us = rs30x_elapsed_us(&stage_start, &stage_end);
    if (send_result < 0) {
        return -1;
    }

    uint8_t reply[RS30X_POSITION_REPLY_SIZE];
    if (clock_gettime(CLOCK_MONOTONIC, &stage_start) != 0) {
        return -1;
    }
    int receive_result = rs30x_receive_reply(
        con, id, packet, sizeof(packet), reply, sizeof(reply),
        RS30X_POSITION_DATA_SIZE);
    if (clock_gettime(CLOCK_MONOTONIC, &stage_end) != 0) {
        return -1;
    }
    con->last_position_reply_us = rs30x_elapsed_us(&stage_start, &stage_end);
    if (receive_result < 0) {
        return -1;
    }
    if (reply[4] != RS30X_POSITION_DATA_ADDRESS) {
        errno = EPROTO;
        return -1;
    }

    uint16_t raw_position = (uint16_t)reply[7] |
                            ((uint16_t)reply[8] << 8);
    if (pos_current != NULL) {
        *pos_current = (int16_t)raw_position;
    }
    return 0;
}
