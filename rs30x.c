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

#ifndef CRTSCTS
#ifdef CNEW_RTSCTS
#define CRTSCTS CNEW_RTSCTS
#else
#define CRTSCTS 020000000000
#endif
#endif

#define RS30X_REQUEST_SIZE 8
#define RS30X_STATUS_DATA_ADDRESS 0x2A
#define RS30X_STATUS_DATA_SIZE 12
#define RS30X_STATUS_REPLY_SIZE (7 + RS30X_STATUS_DATA_SIZE + 1)
#define RS30X_POSITION_DATA_ADDRESS 0x2A
#define RS30X_POSITION_DATA_SIZE 2
#define RS30X_POSITION_REPLY_SIZE (7 + RS30X_POSITION_DATA_SIZE + 1)
#define RS30X_MOVE_REPLY_TYPE 3

/* Internal function: Calculate checksum */
static uint8_t rs30x_calc_checksum(const uint8_t *data, size_t len) {
    if (len < 3) return 0;
    uint8_t sum = data[2];
    for (size_t i = 3; i < len; i++) {
        sum ^= data[i];
    }
    return sum;
}

static int rs30x_begin_reply(rs30x_controller_t *con, uint8_t id,
                             const uint8_t *request, size_t request_size,
                             size_t reply_size, size_t reply_data_size,
                             int reply_type);
static int rs30x_reply_data_size(uint8_t reply_flags, size_t *data_size);

/* Internal function: Send packet */
static int rs30x_send(rs30x_controller_t *con, const uint8_t *data, size_t len) {
    if (con->serial_fd < 0) {
        // If the serial port is not open, return success as a mock
        return 0;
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
        tty.c_cc[VTIME] = 0;            // Reads return immediately when no bytes are available.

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

static int rs30x_write_memory_map(rs30x_controller_t *con, uint8_t id,
                                  uint8_t address, const uint8_t *data,
                                  size_t data_size) {
    uint8_t packet[12];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x00;
    packet[4] = address;
    packet[5] = (uint8_t)data_size;
    packet[6] = 0x01;
    memcpy(packet + 7, data, data_size);
    packet[7 + data_size] = rs30x_calc_checksum(packet, 7 + data_size);
    return rs30x_send(con, packet, 8 + data_size);
}

int rs30x_set_compliance_slope(rs30x_controller_t *con, uint8_t id,
                               uint8_t cw, uint8_t ccw) {
    const uint8_t data[] = {cw, ccw};
    return rs30x_write_memory_map(con, id, 0x1A, data, sizeof(data));
}

int rs30x_set_punch(rs30x_controller_t *con, uint8_t id, uint16_t punch) {
    if (punch > 10000) {
        errno = ERANGE;
        return -1;
    }
    const uint8_t data[] = {
        (uint8_t)(punch & 0xFF), (uint8_t)(punch >> 8)
    };
    return rs30x_write_memory_map(con, id, 0x1C, data, sizeof(data));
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
    return rs30x_move_single_with_reply(con, id, pos, time, RS30X_REPLY_NONE);
}

int rs30x_move_single_with_reply(rs30x_controller_t *con, uint8_t id,
                                 int16_t pos, int16_t time,
                                 uint8_t reply_flags) {
    size_t reply_data_size = 0;
    if (reply_flags != RS30X_REPLY_NONE &&
        rs30x_reply_data_size(reply_flags, &reply_data_size) < 0) {
        return -1;
    }

    uint8_t datlen = (time != -1) ? 4 : 2;

    uint8_t packet[16];
    size_t idx = 0;
    packet[idx++] = 0xFA;
    packet[idx++] = 0xAF;
    packet[idx++] = id;
    packet[idx++] = reply_flags;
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

    if (rs30x_send(con, packet, idx) < 0) {
        con->pending_reply_active = 0;
        return -1;
    }

    if (reply_flags == RS30X_REPLY_NONE) {
        con->pending_reply_active = 0;
        return 0;
    }

    if (rs30x_begin_reply(con, id, packet, idx, 8 + reply_data_size,
                          reply_data_size, RS30X_MOVE_REPLY_TYPE) < 0) {
        con->pending_reply_active = 0;
        return -1;
    }

    if (con->serial_fd < 0) {
        size_t position_offset;
        int has_position = 1;
        switch (reply_flags) {
        case RS30X_REPLY_MEM_00_29: has_position = 0; position_offset = 0; break;
        case RS30X_REPLY_MEM_30_59: position_offset = 12; break;
        case RS30X_REPLY_MEM_42_59: position_offset = 0; break;
        default: has_position = 0; position_offset = 0; break;
        }
        if (has_position && position_offset + 1 < reply_data_size) {
            con->pending_reply[7 + position_offset] = (uint8_t)(pos & 0xFF);
            con->pending_reply[8 + position_offset] = (uint8_t)((pos >> 8) & 0xFF);
            con->pending_reply[con->pending_reply_size - 1] =
                rs30x_calc_checksum(con->pending_reply,
                                    con->pending_reply_size - 1);
        }
    }
    return 0;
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

static int rs30x_begin_reply(rs30x_controller_t *con, uint8_t id,
                             const uint8_t *request, size_t request_size,
                             size_t reply_size, size_t reply_data_size,
                             int reply_type) {
    if (request_size > sizeof(con->pending_request) ||
        reply_size > sizeof(con->pending_reply)) {
        errno = ENOSPC;
        return -1;
    }
    memcpy(con->pending_request, request, request_size);
    con->pending_request_size = request_size;
    con->pending_reply_size = reply_size;
    con->pending_reply_data_size = reply_data_size;
    con->pending_reply_bytes = 0;
    con->pending_echo_window_size = 0;
    memset(con->pending_echo_window, 0, sizeof(con->pending_echo_window));
    con->pending_id = id;
    con->pending_address = request[4];
    con->pending_echo_found = 0;
    con->pending_reply_type = reply_type;
    con->pending_reply_active = 1;
    con->status_bytes_received = 0;
    con->last_transaction_bytes_received = 0;
    con->last_transaction_rx_data_size = 0;
    con->last_transaction_rx_data_truncated = 0;
    if (con->serial_fd < 0) {
        memset(con->pending_reply, 0, reply_size);
        con->pending_reply[0] = 0xFD;
        con->pending_reply[1] = 0xDF;
        con->pending_reply[2] = id;
        con->pending_reply[3] = 0x00;
        con->pending_reply[4] = request[4];
        con->pending_reply[5] = (uint8_t)reply_data_size;
        con->pending_reply[6] = 0x01;
        con->pending_reply[reply_size - 1] =
            rs30x_calc_checksum(con->pending_reply, reply_size - 1);
        con->status_bytes_received = reply_size;
        con->last_transaction_bytes_received =
            request_size + reply_size;
        con->pending_echo_found = 1;
        con->pending_reply_bytes = reply_size;
    }
    return 0;
}

static int rs30x_reply_data_size(uint8_t reply_flags, size_t *data_size) {
    switch (reply_flags) {
    case RS30X_REPLY_ACK: *data_size = 1; return 0;
    case RS30X_REPLY_MEM_00_29: *data_size = 30; return 0;
    case RS30X_REPLY_MEM_30_59: *data_size = 30; return 0;
    case RS30X_REPLY_MEM_20_29: *data_size = 10; return 0;
    case RS30X_REPLY_MEM_42_59: *data_size = 18; return 0;
    case RS30X_REPLY_MEM_30_41: *data_size = 12; return 0;
    case RS30X_REPLY_MEM_60_127: *data_size = 68; return 0;
    default:
        errno = EINVAL;
        return -1;
    }
}

static int rs30x_receive_pending(rs30x_controller_t *con, int expected_type) {
    if (!con->pending_reply_active ||
        con->pending_reply_type != expected_type) {
        errno = ENODATA;
        return RS30X_RECEIVE_ERROR;
    }

    if (con->serial_fd >= 0) {
        for (;;) {
            struct pollfd pfd = {
                .fd = con->serial_fd,
                .events = POLLIN,
                .revents = 0
            };
            int ready = poll(&pfd, 1, 0);
            if (ready < 0 && errno == EINTR) {
                continue;
            }
            if (ready < 0) {
                con->pending_reply_active = 0;
                return RS30X_RECEIVE_ERROR;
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
                con->pending_reply_active = 0;
                return RS30X_RECEIVE_ERROR;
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
                if (!con->pending_echo_found) {
                    if (con->pending_echo_window_size ==
                        con->pending_request_size) {
                        memmove(con->pending_echo_window,
                                con->pending_echo_window + 1,
                                con->pending_request_size - 1);
                        con->pending_echo_window_size--;
                    }
                    con->pending_echo_window[con->pending_echo_window_size++] =
                        incoming[i];
                    if (con->pending_echo_window_size ==
                            con->pending_request_size &&
                        memcmp(con->pending_echo_window,
                               con->pending_request,
                               con->pending_request_size) == 0) {
                        con->pending_echo_found = 1;
                        con->pending_echo_window_size = 0;
                    }
                } else if (con->pending_reply_bytes == 0) {
                    if (incoming[i] == 0xFD) {
                        con->pending_reply[0] = incoming[i];
                        con->pending_reply_bytes = 1;
                    }
                } else if (con->pending_reply_bytes == 1) {
                    if (incoming[i] == 0xDF) {
                        con->pending_reply[1] = incoming[i];
                        con->pending_reply_bytes = 2;
                    } else if (incoming[i] == 0xFD) {
                        con->pending_reply[0] = incoming[i];
                    } else {
                        con->pending_reply_bytes = 0;
                    }
                    con->status_bytes_received = con->pending_reply_bytes;
                } else if (con->pending_reply_bytes <
                           con->pending_reply_size) {
                    con->pending_reply[con->pending_reply_bytes++] =
                        incoming[i];
                    con->status_bytes_received = con->pending_reply_bytes;
                }
            }

            if (con->pending_echo_found &&
                con->pending_reply_bytes >= con->pending_reply_size) {
                break;
            }
        }
    }

    if (con->pending_echo_found &&
        con->pending_reply_bytes >= con->pending_reply_size) {
        uint8_t *reply = con->pending_reply;
        if (reply[0] != 0xFD || reply[1] != 0xDF ||
            reply[2] != con->pending_id ||
            reply[4] != con->pending_address ||
            reply[5] != con->pending_reply_data_size || reply[6] != 0x01 ||
            rs30x_calc_checksum(reply, con->pending_reply_size - 1) !=
                reply[con->pending_reply_size - 1]) {
            con->pending_reply_active = 0;
            errno = EPROTO;
            return RS30X_RECEIVE_ERROR;
        }
        con->pending_reply_active = 0;
        return RS30X_RECEIVE_COMPLETE;
    }

    /* Keep partial bytes so another receive call can continue parsing them. */
    return RS30X_RECEIVE_PENDING;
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
    return rs30x_begin_reply(con, id, packet, sizeof(packet),
                             RS30X_STATUS_REPLY_SIZE,
                             RS30X_STATUS_DATA_SIZE, 2);
}

int rs30x_get_position(rs30x_controller_t *con, uint8_t id) {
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

    if (rs30x_send(con, packet, sizeof(packet)) < 0) {
        return -1;
    }
    if (rs30x_begin_reply(con, id, packet, sizeof(packet),
                          RS30X_POSITION_REPLY_SIZE,
                          RS30X_POSITION_DATA_SIZE, 1) < 0) {
        return -1;
    }
    con->last_position_send_us = 0;
    return 0;
}

int rs30x_receive_position(rs30x_controller_t *con, int16_t *pos_current) {
    int result = rs30x_receive_pending(con, 1);
    if (result != RS30X_RECEIVE_COMPLETE) {
        return result;
    }
    uint16_t raw_position = (uint16_t)con->pending_reply[7] |
                            ((uint16_t)con->pending_reply[8] << 8);
    if (pos_current != NULL) {
        *pos_current = (int16_t)raw_position;
    }
    return result;
}

int rs30x_receive_move_reply(rs30x_controller_t *con, uint8_t *out_flags,
                             uint8_t *out_data, size_t *inout_data_len) {
    if (inout_data_len == NULL) {
        errno = EINVAL;
        return RS30X_RECEIVE_ERROR;
    }

    size_t capacity = *inout_data_len;
    if (con->pending_reply_active &&
        con->pending_reply_type == RS30X_MOVE_REPLY_TYPE) {
        *inout_data_len = con->pending_reply_data_size;
        if (capacity < con->pending_reply_data_size) {
            errno = ENOSPC;
            return RS30X_RECEIVE_ERROR;
        }
        if (con->pending_reply_data_size > 0 && out_data == NULL) {
            errno = EINVAL;
            return RS30X_RECEIVE_ERROR;
        }
    }

    int result = rs30x_receive_pending(con, RS30X_MOVE_REPLY_TYPE);
    if (result != RS30X_RECEIVE_COMPLETE) {
        return result;
    }

    size_t data_size = con->pending_reply_data_size;
    *inout_data_len = data_size;

    if (out_flags != NULL) {
        *out_flags = con->pending_reply[3];
    }
    memcpy(out_data, con->pending_reply + 7, data_size);
    return RS30X_RECEIVE_COMPLETE;
}

int rs30x_receive_status(rs30x_controller_t *con) {
    int result = rs30x_receive_pending(con, 2);
    if (result != RS30X_RECEIVE_COMPLETE) {
        return result;
    }
    memcpy(con->status[con->pending_id], con->pending_reply + 7,
           RS30X_STATUS_DATA_SIZE);
    con->has_status[con->pending_id] = 1;
    return result;
}
