# Ultrasonic Parking Sensor

Arduino library for transmitting and decoding the four-channel ultrasonic
parking sensor protocol. `ParkingDisplay` drives the display, while
`ParkingController` decodes the original controller signal.

![Ultrasonic parking sensor controller and display connected for testing](images/actual_device.png)

## Hardware reference

| Kit contents | Display and operating ranges |
| --- | --- |
| ![Ultrasonic parking sensor kit contents](images/kit_parts.png) | ![Ultrasonic parking sensor display and operating ranges](images/complete.png) |
| Ultrasonic sensor dimensions and detection angles | Recommended sensor placement |
| ![Ultrasonic sensor dimensions and detection angles](images/sensors.png) | ![Recommended ultrasonic sensor installation dimensions and placement](images/installation.png) |

## Controller and connectors

The ultrasonic parking sensor controller used for this project is model
**A43** and operates from **12 V**. With the controller connector side facing
up, the ports are arranged as follows (not to scale):

```text
LEFT                                                               RIGHT
+----------------------+----------+--------------------+------------------+
| 4 ultrasonic sensors |  Buzzer  |   Display output   |   Power input    |
|                      |          | S | 12V | 5V | GND | 12V | NC | GND  |
+----------------------+----------+--------------------+------------------+
```

The supplied display cable has only three populated wires: `S`, `12V`, and
`GND`. The `5V` position on the controller's display connector is not used by
the display cable. Its output current rating is unknown, so do not use it to
power a microcontroller or other hardware unless the controller is measured
and verified first.

Keep the 12 V connections away from microcontroller GPIO pins. Connect only
the display signal through an appropriate interface and share ground. Measure
the signal voltage first and use a level shifter or resistor divider if it
exceeds the microcontroller's GPIO voltage rating.

## Driving the display

```cpp
#include <ParkingDisplay.h>

ParkingDisplay display(32);

void setup() {
    display.begin();

    // Sensor order: A left outer, B left mid, C right mid, D right outer.
    display.setDistancesMeters(1.2f, 0.8f, 2.0f, 1.5f);
}

void loop() {
    display.update();
}
```

Call `update()` frequently; the library handles the refresh interval.

`setDistancesMeters()` accepts readings from `0.0` to `2.5` metres. Readings
up to `0.2` select the display's close-object indication instead of numeric
digits. Negative values, `NaN`, and readings above `2.5` are sent as no
reading.

For already-quantized data, use `setDistancesTenths()`. Values `0` through
`2` mean close, `3` through `25` represent `0.3` through `2.5` metres, and
`ParkingDisplay::NO_READING` disables one sensor reading.

Individual readings use the labels printed on the controller:
`ParkingDisplay::SENSOR_A` is left outer, `SENSOR_B` is left mid, `SENSOR_C`
is right mid, and `SENSOR_D` is right outer.

The project's example sketch also accepts four readings from the serial
monitor at 115200 baud:

```text
v 1.6 1.2 1.1 1.0
```

The serial input order follows the controller labels from left to right:
A left outer, B left mid, C right mid, D right outer. The library handles the
display's unusual wire order internally.

## Decoding the controller

`ParkingController` decodes the controller signal using an edge
interrupt. The `ControllerDecoder` example prints complete frames using the
controller labels from left to right: A left outer, B left mid, C right mid,
D right outer.

```cpp
#include <ParkingController.h>

ParkingController controller(32);

void setup() {
    controller.begin();
}

void loop() {
    ParkingControllerFrame frame;
    if (controller.read(frame)) {
        // sensorA = left outer, sensorB = left mid,
        // sensorC = right mid, sensorD = right outer.
    }
}
```

The controller receives distance data from its four ultrasonic sensors before
encoding the readings on the display signal.

### Snapshots and capture statistics (2.1.0)

`read()` consumes the unread-frame flag. Use `snapshot()` to retain access to
the latest frame and its capture metadata without consuming anything:

```cpp
const ParkingControllerSnapshot capture = controller.snapshot();
if (capture.hasFrame) {
    const uint32_t ageMs = static_cast<uint32_t>(millis() - capture.lastFrameMs);
    // capture.frame.sensorA / sensorB / sensorC / sensorD: raw tenths of a metre
    // capture.receivedFrames: every complete frame, including unread overwrites
    // capture.invalidFrames: rejected decoding candidates
}
```

The readings, counters, timestamp, and `hasFrame` are copied together under one
lock. `available()`, `read()`, and `invalidFrameCount()` use the same lock.
An unread frame may be overwritten by a newer one; reception does not queue
frames. `snapshot()` remains valid after `read()` consumes that frame. The
timestamp is `millis()` at capture in the ISR, and zero is a valid timestamp:
use `hasFrame`, rather than testing the timestamp, to detect the first capture.
Take the snapshot before reading the current time when calculating age.
Timestamps and counters are wrapping `uint32_t` values.

Before the first start, readings are `NO_READING`, counters and timestamp are
zero, and `hasFrame` is false. Active `begin()` is idempotent. `end()` clears
unread availability but retains the last snapshot for inspection. Each
successful restart clears readings, timestamp, and `hasFrame`; both counters
survive stop/start. `resetStatistics()` clears only the two counters and returns
`false` while running. See [ControllerSnapshot](examples/ControllerSnapshot/ControllerSnapshot.ino).

For live pin changes, call `end()`, `setPin(newPin)`, optionally
`resetStatistics()`, and then `begin()`, checking each Boolean result. `setPin()`
only succeeds while stopped and validates the pin; conflicts with other active
receivers are checked by `begin()`. `isRunning()` reports reception lifecycle
state. `begin(inputMode)` still takes an input mode, not a pin number.

On ESP32, a per-instance spinlock protects publication and task access across
cores. A separate dispatch lock drains in-flight callbacks during teardown;
no lock is held while detaching the interrupt. ESP32 pins are checked against
the chip's actual GPIO mask, accounting for Arduino board pin remapping.
`begin()` still uses Arduino's void `attachInterrupt()` API, so a successful
result validates configuration and reserves a slot but cannot report a GPIO
interrupt-service installation failure.

AVR, ARM, ESP8266, and RISC-V receivers preserve the prior interrupt mask for
single-core access. Other targets fall back to local interrupt masking in task
accessors and must call them with interrupts enabled. Cross-core synchronization
is provided specifically for ESP32. All controller lifecycle methods, including
`isRunning()`, must be serialized in one owner task; other tasks may read
snapshots while the object is alive. Stop those task accesses before destroying
the object. Signal timing, stale thresholds, sensor mapping, power control,
persistent settings, and transports remain application responsibilities.

## Multiple controllers or displays

Create one object per device, using a separate signal pin for each. Up to
`ParkingController::MAX_INSTANCES` (8) controllers can receive at once, limited
by the board's available interrupt-capable pins. Each controller has its own
decoder, unread frame, and invalid-frame counter. Call `read()` on each
controller in `loop()`; see [MultipleControllers](examples/MultipleControllers/MultipleControllers.ino).

`begin()` returns `false` if the pin does not support interrupts, another active
controller uses the same interrupt, or all eight receiver slots are occupied.
Calling `begin()` again on an active controller is harmless. `end()` or
destruction releases only that controller's interrupt and slot; it can then be
started again. Controller objects cannot be copied or moved because their
interrupt callbacks refer to their addresses. Call lifecycle methods from
`setup()`/`loop()`, rather than concurrently from different tasks or interrupts.

Displays already keep their readings, enable flag, and refresh interval per
object. Call `begin()` and `update()` for each display; see
[MultipleDisplays](examples/MultipleDisplays/MultipleDisplays.ino). There is no
fixed display-instance limit in the library. Transmissions run sequentially,
and each `update()` that sends a frame blocks for about 12.6 ms, so adding
displays increases the time spent refreshing them.

Controllers and displays can also be declared in the same sketch on separate
pins, but display transmission disables interrupts for the entire frame to
preserve pulse timing. Incoming controller edges during that time are lost,
which can cause discarded or missed controller frames. Continuous reception
while transmitting requires hardware-assisted transmission or a separate MCU;
this library's blocking transmitter does not provide that guarantee.

## Protocol

The protocol is a one-wire, pulse-width-encoded signal. The line is normally
LOW. A frame contains a sync sequence, one leading pulse, and four sensor
bytes:

| Part | Level | Nominal duration |
| --- | --- | ---: |
| Sync | HIGH | 1900 us |
| Sync gap | LOW | 1000 us |
| Data lead-in | HIGH | 100 us |
| Sensor data | alternating LOW/HIGH | 32 bits total |

Each data bit takes approximately 300 us. The LOW and HIGH widths identify
the bit value:

| Bit | LOW duration | HIGH duration |
| ---: | ---: | ---: |
| `0` | 200 us | 100 us |
| `1` | 100 us | 200 us |

Bits are sent most-significant bit first. After the lead-in, the 32 data bits
form four bytes in this physical wire order:

| Byte | Sensor |
| ---: | --- |
| 0 | A left outer |
| 1 | D right outer |
| 2 | C right mid |
| 3 | B left mid |

The public library API rearranges these into controller-label order:
A left outer, B left mid, C right mid, D right outer.

### Distance values

Each byte is the distance in tenths of a metre:

| Byte value | Meaning |
| ---: | --- |
| `0x00`-`0x02` | Close object; the display shows its close warning instead of a number |
| `0x03`-`0x19` | `0.3`-`2.5` metres |
| `0xFF` | No sensor reading |

Values above `0x19` do not produce a numeric distance. The display calculates
the left and right bar graphs from their respective sensor pairs and shows
the closest active sensor on the centre digits.

For example, these logical readings:

```text
A left outer=1.6, B left mid=1.2, C right mid=1.1, D right outer=1.0
```

are encoded on the wire as:

```text
0x10 0x0A 0x0B 0x0C
  A    D    C    B
```

The active portion of a frame is about 12.6 ms long. The transmitter then
holds the line LOW before sending the next frame. This library uses a 20 ms
LOW gap between transmitted frames.

The receiver accepts some timing variation: 1500-2400 us for sync HIGH,
700-1300 us for sync LOW, 50-150 us for a short pulse, and 151-280 us for a
long pulse. A frame with an invalid pulse pair is discarded. If its rejecting
falling edge also ends a valid sync HIGH, that edge starts the next candidate
immediately. Idle noise before a sync HIGH is not counted as invalid. Invalid
counts measure rejected decoding candidates, rather than physical frames.
