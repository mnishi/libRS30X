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
#include <limits.h>
#include <strings.h>
#include <sys/mman.h>
#include <poll.h>
#include <time.h>

#define RS30X_GPIOMEM_PATH "/dev/gpiomem"
#define RS30X_GPIO_MAP_SIZE 4096
#define RS30X_GPIO_FSEL0 0
#define RS30X_GPIO_GPSET0 7
#define RS30X_GPIO_GPCLR0 10

#ifndef CRTSCTS
#ifdef CNEW_RTSCTS
#define CRTSCTS CNEW_RTSCTS
#else
#define CRTSCTS 020000000000
#endif
#endif

/* Internal function: Calculate checksum */
static uint8_t rs30x_calc_checksum(const uint8_t *data, size_t len) {
    if (len < 3) return 0;
    uint8_t sum = data[2];
    for (size_t i = 3; i < len; i++) {
        sum ^= data[i];
    }
    return sum;
}

static void rs30x_gpio_write(rs30x_controller_t *con, int high) {
    uint32_t mask = 1u << con->direction_gpio;
    con->gpio_regs[high ? RS30X_GPIO_GPSET0 : RS30X_GPIO_GPCLR0] = mask;
}

static void rs30x_gpio_close(rs30x_controller_t *con) {
    if (con->gpio_regs != NULL) {
        rs30x_gpio_write(con, 1);

        unsigned int pin = (unsigned int)con->direction_gpio;
        unsigned int reg = RS30X_GPIO_FSEL0 + pin / 10;
        unsigned int shift = (pin % 10) * 3;
        uint32_t mask = 7u << shift;
        uint32_t value = con->gpio_regs[reg];
        con->gpio_regs[reg] = (value & ~mask) |
                              (con->direction_original_function << shift);
        munmap((void *)con->gpio_regs, RS30X_GPIO_MAP_SIZE);
        con->gpio_regs = NULL;
    }
    if (con->gpio_mem_fd >= 0) {
        close(con->gpio_mem_fd);
        con->gpio_mem_fd = -1;
    }
    con->direction_gpio_enabled = 0;
}

static int rs30x_gpio_open(rs30x_controller_t *con, int pin) {
    if (pin < 0 || pin > 31) {
        fprintf(stderr, "RS30X_DIRECTION_GPIO must be a BCM GPIO from 0 to 31\n");
        return -1;
    }

    con->gpio_mem_fd = open(RS30X_GPIOMEM_PATH, O_RDWR | O_SYNC);
    if (con->gpio_mem_fd < 0) {
        fprintf(stderr, "Failed to open %s: %s\n",
                RS30X_GPIOMEM_PATH, strerror(errno));
        return -1;
    }

    void *mapping = mmap(NULL, RS30X_GPIO_MAP_SIZE, PROT_READ | PROT_WRITE,
                         MAP_SHARED, con->gpio_mem_fd, 0);
    if (mapping == MAP_FAILED) {
        fprintf(stderr, "Failed to map %s: %s\n",
                RS30X_GPIOMEM_PATH, strerror(errno));
        close(con->gpio_mem_fd);
        con->gpio_mem_fd = -1;
        return -1;
    }

    con->gpio_regs = (volatile uint32_t *)mapping;
    con->direction_gpio = pin;

    unsigned int reg = RS30X_GPIO_FSEL0 + (unsigned int)pin / 10;
    unsigned int shift = ((unsigned int)pin % 10) * 3;
    uint32_t mask = 7u << shift;
    con->direction_original_function = (con->gpio_regs[reg] >> shift) & 7u;

    rs30x_gpio_write(con, 1);
    __sync_synchronize();
    con->gpio_regs[reg] = (con->gpio_regs[reg] & ~mask) | (1u << shift);
    __sync_synchronize();
    con->direction_gpio_enabled = 1;
    return 0;
}

static int rs30x_get_direction_gpio(const char *device, int *pin) {
    const char *setting = getenv("RS30X_DIRECTION_GPIO");
    if (setting != NULL) {
        if (*setting == '\0' || strcasecmp(setting, "off") == 0 ||
            strcasecmp(setting, "none") == 0 ||
            strcasecmp(setting, "disabled") == 0) {
            return 0;
        }

        char *end = NULL;
        errno = 0;
        long value = strtol(setting, &end, 10);
        if (errno != 0 || end == setting || *end != '\0' ||
            value < 0 || value > 31) {
            fprintf(stderr, "Invalid RS30X_DIRECTION_GPIO value: %s\n", setting);
            return -1;
        }
        *pin = (int)value;
        return 1;
    }

    char resolved[PATH_MAX];
    if (realpath(device, resolved) != NULL &&
        strcmp(resolved, "/dev/ttyAMA0") == 0) {
        *pin = 18;
        return 1;
    }
    return 0;
}

/* Internal function: Send packet */
static int rs30x_send(rs30x_controller_t *con, const uint8_t *data, size_t len) {
    if (con->serial_fd < 0) {
        // If the serial port is not open, return success as a mock
        return 0;
    }
    tcflush(con->serial_fd, TCIOFLUSH);

    if (con->direction_gpio_enabled) {
        rs30x_gpio_write(con, 0);
        __sync_synchronize();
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
            if (con->direction_gpio_enabled) {
                rs30x_gpio_write(con, 1);
            }
            return -1;
        }
        total_written += (size_t)written;
    }

    if (tcdrain(con->serial_fd) != 0) {
        if (con->direction_gpio_enabled) {
            rs30x_gpio_write(con, 1);
        }
        return -1;
    }

    if (con->direction_gpio_enabled) {
        rs30x_gpio_write(con, 1);
        __sync_synchronize();
    }
    return 0;
}

int rs30x_init(rs30x_controller_t *con, const char *device) {
    memset(con, 0, sizeof(rs30x_controller_t));
    con->serial_fd = -1;
    con->gpio_mem_fd = -1;
    con->direction_gpio = -1;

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

        int direction_gpio = -1;
        int direction_setting = rs30x_get_direction_gpio(con->device_path,
                                                          &direction_gpio);
        if (direction_setting < 0 ||
            (direction_setting > 0 && rs30x_gpio_open(con, direction_gpio) < 0)) {
            close(con->serial_fd);
            con->serial_fd = -1;
            rs30x_gpio_close(con);
            return -1;
        }
    }
    return 0;
}

void rs30x_close(rs30x_controller_t *con) {
    rs30x_gpio_close(con);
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
    packet[3] = 0x60;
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

int rs30x_get_status(rs30x_controller_t *con, uint8_t id) {
    uint8_t packet[8];
    packet[0] = 0xFA;
    packet[1] = 0xAF;
    packet[2] = id;
    packet[3] = 0x09;
    packet[4] = 0x00;
    packet[5] = 0x00;
    packet[6] = 0x01;
    packet[7] = rs30x_calc_checksum(packet, 7);

    if (rs30x_send(con, packet, 8) < 0) {
        return -1;
    }

    uint8_t buf[26];
    if (con->serial_fd >= 0) {
        ssize_t total_read = 0;
        struct timespec read_start;
        if (clock_gettime(CLOCK_MONOTONIC, &read_start) != 0) {
            return -1;
        }

        while (total_read < 26) {
            struct timespec now;
            if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
                return -1;
            }
            long long elapsed_ns =
                ((long long)now.tv_sec - (long long)read_start.tv_sec) * 1000000000LL +
                ((long long)now.tv_nsec - (long long)read_start.tv_nsec);
            long long remaining_ns = 8000000LL - elapsed_ns;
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
            if (ready <= 0) {
                break;
            }

            ssize_t r = read(con->serial_fd, buf + total_read, 26 - total_read);
            if (r < 0 && errno == EINTR) {
                continue;
            }
            if (r <= 0) break;
            total_read += r;
        }
        if (total_read < 26) {
            errno = ETIMEDOUT;
            return -1;
        }
    } else {
        for (int i = 0; i < 26; i++) {
            buf[i] = (uint8_t)i;
        }
    }

    memcpy(con->status[id], &buf[7], 18);
    con->has_status[id] = 1;

    return 0;
}

int rs30x_get_position(const rs30x_controller_t *con, uint8_t id, int16_t *pos_current, int16_t *pos_target) {
    if (!con->has_status[id]) {
        return -1;
    }
    const uint8_t *p = con->status[id];
    if (pos_current) {
        *pos_current = (int16_t)(p[0] | (p[1] << 8));
    }
    if (pos_target) {
        *pos_target = (int16_t)(p[2] | (p[3] << 8));
    }
    return 0;
}
