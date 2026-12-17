# libRS30X

A C library and command-line examples for controlling Kondo RS30x servos, including RS303MR and RS304MD models, over a serial connection.

## Requirements

- GCC or another C99 compiler
- GNU Make
- POSIX-compatible operating system with serial port support

There are no Python runtime or package dependencies.

## Build

```sh
make
```

This builds `libRS30X.a` and four sample programs. To remove generated binaries and object files:

```sh
make clean
```

## Serial device

Set `RS30X_SERIAL_DEVICE` to the serial device used by the servo controller. For example:

```sh
export RS30X_SERIAL_DEVICE=/dev/ttyUSB0
```

The library configures the port for 115200 baud, 8 data bits, no parity, and one stop bit. If the environment variable is unset, the library runs in mock mode: commands are accepted without transmission and status reads return sample data.

The library does not control GPIO pins or switch the half-duplex bus direction. The interface circuit must handle transmit/receive direction automatically. A manually controlled SN74HC125N direction pin, such as `/1OE` wired to GPIO18, is not supported by the library.

`rs30x_get_position()` and `rs30x_get_status()` only send their requests. Call `rs30x_receive_position()` or `rs30x_receive_status()` separately to process bytes already available; these functions do not wait for data and have no reply timeout. They return `RS30X_RECEIVE_PENDING` when the reply is incomplete and retain the partial data, so the receive call can be repeated. Sending another request replaces any unfinished reply, allowing a periodic loop to continue with its next request. The receive parser discards the matching 8-byte request echo and validates the return packet. Position requests return memory-map addresses No.42/43 (a 10-byte reply), while status requests cover No.30–43 (a 22-byte reply).

## Examples

```sh
./sample/move
./sample/change_servo_id 2 [src_id]
./sample/step_response [servo_id]
./sample/get_status [servo_id]
```

The movement samples can move hardware. Connect the intended device and verify the servo IDs and movement ranges before running them. `get_status` only requests and prints the selected servo's current and target positions; it does not send a movement command. The default servo ID is 1.

The step-response sample runs a sequence (`0°`, `+30°`, `-30°`, `0°`), holding each setpoint for 500 ms. It samples one servo every 10 ms on an absolute `CLOCK_MONOTONIC` schedule in a pthread, producing 200 log records. A movement command is sent at each phase transition; the held setpoint is recorded on every sample row. The thread requests `SCHED_RR` priority 40; if the system does not allow that priority, it prints a warning and continues with the default scheduler. It stores up to 10,000 log records in a static buffer and performs no log-file output. CSV is written by the main thread after the periodic thread exits. The default servo ID is 1. For example, select servo 3 and save its log with:

```sh
./sample/step_response 3 > step_response.csv
```

The CSV records monotonic sample time, the time the movement command finished transmitting, step number, servo ID, commanded position, measured current position, status success, scheduler start lateness, and separate position-request send and reply-read durations. The commanded position is the experiment setpoint; communication and status-read delay are reflected by the difference between command-send and sample timestamps. Timed-out position reads are marked with `nan` and `status_ok=0`.

## Use the library

Include `rs30x.h` and link `libRS30X.a` into your program. The API provides controller initialization and cleanup, torque control, single and multi-servo movement, status and position reads, and servo configuration commands.

```c
#include "rs30x.h"

int main(void) {
    rs30x_controller_t controller;
    if (rs30x_init(&controller, NULL) < 0) {
        return 1;
    }

    rs30x_torque_on(&controller, 1);
    rs30x_move_single(&controller, 1, 900, 500);
    rs30x_torque_off(&controller, 1);
    rs30x_close(&controller);
    return 0;
}
```

Compile with:

```sh
cc -std=c99 -I. your_program.c -L. -lRS30X -o your_program
```

Servo positions and movement times are passed in tenths of a degree and milliseconds, respectively. A movement time of `-1` uses the servo's default timing.
