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

This builds `libRS30X.a` and three sample programs. To remove generated binaries and object files:

```sh
make clean
```

## Serial device

Set `RS30X_SERIAL_DEVICE` to the serial device used by the servo controller. For example:

```sh
export RS30X_SERIAL_DEVICE=/dev/ttyUSB0
```

The library configures the port for 115200 baud, 8 data bits, no parity, and one stop bit. If the environment variable is unset, the library runs in mock mode: commands are accepted without transmission and status reads return sample data.

When `RS30X_SERIAL_DEVICE` resolves to `/dev/ttyAMA0`, the library automatically uses BCM GPIO18 to control the SN74HC125N transmit buffer. GPIO18 is driven low while sending and high after transmission completes so the servo can reply. This requires `/dev/gpiomem` access; add the user to the `gpio` group if needed. Set `RS30X_DIRECTION_GPIO` to another BCM GPIO number to select a different pin, or set it to `off` to disable direction control. Disabling it is only appropriate when another circuit handles bus direction.

## Examples

```sh
./sample/move
./sample/change_servo_id 2 [src_id]
./sample/step_response [servo_id]
```

The samples operate servos and can move hardware. Connect the intended device and verify the servo IDs and movement ranges before running them.

The step-response sample runs a sequence (`0°`, `+30°`, `-30°`, `0°`), holding each setpoint for 500 ms. It samples one servo every 10 ms on an absolute `CLOCK_MONOTONIC` schedule in a pthread, producing 200 log records. A movement command is sent at each phase transition; the held setpoint is recorded on every sample row. The thread requests `SCHED_RR` priority 40; if the system does not allow that priority, it prints a warning and continues with the default scheduler. It stores up to 10,000 log records in a static buffer and performs no log-file output. CSV is written by the main thread after the periodic thread exits. The default servo ID is 1. For example, select servo 3 and save its log with:

```sh
./sample/step_response 3 > step_response.csv
```

The CSV contains monotonic elapsed time, step number, servo ID, commanded position, measured current and target positions from `rs30x_get_status`, status success, and scheduler start lateness. Timed-out status reads are marked with `nan` and `status_ok=0`.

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
