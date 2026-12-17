# RS30x Wiring Guide (Raspberry Pi and SN74HC125N)

This interface uses the UART TXD signal to control a tri-state buffer, so the library does not need a separate GPIO direction signal. Pin assignments follow the [Texas Instruments SN74HC125 datasheet](https://www.ti.com/lit/ds/symlink/sn74hc125.pdf).

## SN74HC125N connections

The diagram is the top view of the 14-pin DIP package, with the notch at the top.

```text
                         notch
                       .-------.
3.3V ───────────────── /1OE  1  ┌─────┐ 14  VCC ───── 3.3V
GND ────────────────── 1A   2  │     │ 13  /4OE ──── Pi TXD (GPIO14)
NC ─────────────────── 1Y   3  │     │ 12  4A ────── GND
3.3V ───────────────── /2OE 4  │     │ 11  4Y ────── Servo DATA bus
GND ────────────────── 2A   5  │     │ 10  /3OE ──── GND
NC ─────────────────── 2Y   6  │     │  9  3A ────── Servo DATA bus via 100 Ω
GND ────────────────── GND  7  └─────┘  8  3Y ────── Pi RXD (GPIO15)
                       '-------'
```

Also connect a 1 kΩ pull-up from the Servo DATA bus to 3.3 V. Connect Raspberry Pi ground, IC ground, and servo ground together.

| SN74HC125N pin | Signal | Connection |
| --- | --- | --- |
| 1 (`/1OE`) | Active-low enable for unused channel 1 | 3.3 V |
| 2 (`1A`) | Unused channel 1 input | GND |
| 3 (`1Y`) | Unused channel 1 output | Not connected |
| 4 (`/2OE`) | Active-low enable for unused channel 2 | 3.3 V |
| 5 (`2A`) | Unused channel 2 input | GND |
| 6 (`2Y`) | Unused channel 2 output | Not connected |
| 7 (`GND`) | Ground | Common ground |
| 8 (`3Y`) | Channel 3 output | Raspberry Pi RXD (GPIO15) |
| 9 (`3A`) | Channel 3 input | Servo DATA bus through 100 Ω |
| 10 (`/3OE`) | Active-low enable for receiver channel | GND (always enabled) |
| 11 (`4Y`) | Channel 4 output | Servo DATA bus |
| 12 (`4A`) | Channel 4 data input | GND |
| 13 (`/4OE`) | Active-low enable for transmitter channel | Raspberry Pi TXD (GPIO14) |
| 14 (`VCC`) | Supply | 3.3 V |

## How direction switching works

The UART TXD line idles high. Since pin 13 (`/4OE`) is active-low, a high TXD disables channel 4 and leaves pin 11 in the high-impedance state. The 1 kΩ pull-up then holds the shared DATA bus high.

When TXD goes low, channel 4 is enabled. Pin 12 is tied to GND, so pin 11 drives the DATA bus low. When TXD returns high, channel 4 is disabled and the pull-up returns the bus high. This lets TXD send low bits while releasing the bus for high bits and for servo replies, without a separate direction GPIO.

Channel 3 is always enabled, so Pi RXD reads the shared DATA bus during transmission and receives an echo of the outgoing request. `rs30x_get_position()` sends a request for the two present-position bytes; a separate call to `rs30x_receive_position()` discards the matching 8-byte request echo and processes the 10-byte return packet without waiting. `rs30x_get_status()` sends a request for the larger No.30–43 range, which is handled by `rs30x_receive_status()`.

## Servo power and signal

```text
External regulated 4.8–7.4 V ─── Servo VCC (red)
Common ground ────────────────── Servo GND (black)
Servo DATA bus ───────────────── Servo signal (white)
```

Do not power the servo from the Raspberry Pi 3.3 V pin. Verify that the servo's DATA output voltage is safe for Raspberry Pi RXD; do not connect a signal that can exceed the GPIO input limit.

Place a 0.1 µF bypass capacitor between IC pin 14 (VCC) and pin 7 (GND), close to the IC.
