# libRS30X

A C library and command-line examples for controlling Kondo RS30x servos, including RS303MR and RS304MD models, over a serial connection.

## Requirements

- GCC or another C99 compiler
- GNU Make
- POSIX-compatible operating system with serial port support

The C library has no Python runtime or package dependencies. The optional MuJoCo comparison sample requires the `mujoco` Python package.

## Build

```sh
make
```

This builds `libRS30X.a`. Build the sample programs with `make all`. To remove generated binaries and object files:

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

`rs30x_get_position()` and `rs30x_get_status()` only send their requests. Call `rs30x_receive_position()` or `rs30x_receive_status()` separately to process bytes already available; these functions do not wait for data and have no reply timeout. They return `RS30X_RECEIVE_PENDING` when the reply is incomplete and retain the partial data, so the receive call can be repeated. Sending another request replaces any unfinished reply, allowing a periodic loop to continue with its next request. The receive parser discards the echo matching the full transmitted request packet and validates the return packet. Position requests return memory-map addresses No.42/43 (a 10-byte reply), while status requests cover No.42–53 (a 20-byte reply).

`rs30x_move_single_with_reply()` combines a target-position write to address `0x1E` and a reply-mode request in one packet. Use `rs30x_receive_move_reply()` to nonblockingly collect the reply payload and reply flags. The reply modes are `RS30X_REPLY_NONE` (`0x00`), `RS30X_REPLY_ACK` (`0x01`), `RS30X_REPLY_MEM_00_29` (`0x03`), `RS30X_REPLY_MEM_30_59` (`0x05`), `RS30X_REPLY_MEM_20_29` (`0x07`), `RS30X_REPLY_MEM_42_59` (`0x09`), `RS30X_REPLY_MEM_30_41` (`0x0B`), and `RS30X_REPLY_MEM_60_127` (`0x0D`). The memory modes return the selected inclusive address range; for example, `RS30X_REPLY_MEM_42_59` returns 18 payload bytes.

## Examples

```sh
./sample/move
./sample/change_servo_id 2 [src_id]
./sample/step_response [servo_id]
./sample/get_status [servo_id]
./sample/interpolate [servo_id]
```

The movement samples can move hardware. Connect the intended device and verify the servo IDs and movement ranges before running them. `get_status` only requests and prints the selected servo's current and target positions; it does not send a movement command. The default servo ID is 1.

The step-response sample runs a sequence (`0°`, `+3°`, `-3°`, `0°`), holding each setpoint for 500 ms. It samples one servo every 10 ms on an absolute `CLOCK_MONOTONIC` schedule in a pthread, producing 200 log records. A movement command is sent at each phase transition; the held setpoint is recorded on every sample row. The thread requests `SCHED_RR` priority 40; if the system does not allow that priority, it prints a warning and continues with the default scheduler. It stores up to 10,000 log records in a static buffer and performs no log-file output. CSV is written by the main thread after the periodic thread exits. The default servo ID is 1. For example, select servo 3 and save its log with:

```sh
./sample/step_response 3 > step_response.csv
```

The CSV records monotonic sample time, the last movement-command time, step number, servo ID, receive polling duration, received byte count and error number, optional received-data diagnostics, commanded position, measured current position, and status success. A pending or invalid response is marked with `nan` and `status_ok=0`.

Before the measurement starts, the step-response sample writes compliance slope `0x06` to both CW and CCW settings. The setting remains in the servo's working memory and is not committed to Flash ROM. The library also provides `rs30x_set_compliance_slope()` and `rs30x_set_punch()` for changing these parameters explicitly.

The interpolation sample follows the Python profile at a 10 ms control period for one servo. Each cycle collects the previous move reply, sends the next interpolated movement command with `RS30X_REPLY_MEM_42_59`, then extracts the current position from reply data bytes for addresses No.42/43. It does not send a separate position request. A pending or failed receive is logged with `current_tenth_deg=nan` and `status_ok=0`, but the trajectory continues and the next combined move/reply request replaces any unfinished reply. The CSV appends receive and move results, their error numbers, reply flags, and error-stage flags after the original columns. The sample uses the same startup settings as `step_response`: compliance slope `0x06`, reply delay value `8`, and torque on. The target sequence reaches ±150°; check that the selected servo and attached mechanism can safely travel through that range before running it.

## Compare a MuJoCo step response

`sample/mujoco_step_response.py` runs the same four 500 ms phases (`0°`, `+3°`, `-3°`, `0°`) and samples the selected hinge joint every 10 ms. It writes a CSV with the same core columns as the hardware log, so the two files can be plotted or analyzed together. The bundled `sample/mujoco_step_response.xml` is a minimal model using the `roll` joint and geometry shown in the project model. Its position actuator gains are supplied on the command line rather than fixed in the XML.

Install the Python binding into the existing virtual environment, then run with candidate MuJoCo actuator gains:

```sh
.venv/bin/pip install mujoco
.venv/bin/python sample/mujoco_step_response.py --kp 0.75 --kv 0.017 > mujoco_step_response.csv
```

The gains are in MuJoCo's actuator units. To use the full robot model, pass its XML and the corresponding joint and position actuator names with `--model`, `--joint`, and `--actuator`. An optional `--command-delay-ms` delays setpoint changes in 10 ms increments; it defaults to zero. This represents an explicit command delay and is separate from the position actuator's `kp` and `kv`.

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
