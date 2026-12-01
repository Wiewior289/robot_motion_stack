# CZAR V1 protocol module and STM32 integration

CZAR V1 is the transport contract in `protocol/CZAR_V1.md`. The application-level
Robot Motion message contract is separate: `protocol/ROBOT_MOTION_PAYLOAD_V1.md`.
They are independently versioned and must not be merged into one parser.

## Firmware integration

- `Core/Inc/czar_protocol.h` and `Core/Src/czar_protocol.c` implement CZAR framing,
  CRC-32/ISO-HDLC, incremental stream parsing and response serialization. PAYLOAD is
  opaque to this layer; application validation belongs in a separate codec/dispatcher.
- `USB_DEVICE/App/usbd_cdc_if.c` uses a 4096-byte RX ring. Because the ring keeps
  one slot empty to distinguish full from empty, usable capacity is 4095 bytes.
- RX overflow latches a discontinuity. Once a byte is lost, subsequent incoming
  bytes are dropped and counted until main context handles the event. Each
  overflow episode increments `rx_overflow_events`; all lost bytes increment
  `rx_lost_bytes`.
- `CDC_TakeRxOverflow()` atomically flushes the ambiguous ring contents and
  acknowledges the event. Main then calls
  `CzarParser_NotifyDiscontinuity()` before feeding post-overflow bytes.
- RX/parser work continues independently of USB IN completion. The TX buffer
  remains immutable while a CDC transfer is in flight.
- The single stop-and-wait response slot follows
  `CZAR_TX_IDLE -> CZAR_TX_PENDING -> CZAR_TX_IN_FLIGHT -> CZAR_TX_IDLE`.
  `USBD_BUSY` leaves the response pending for a later retry.
- The parser callback copies the payload before returning because the parser's
  payload pointer refers to its internal working buffer.
- TIM2 is initialized directly in `main.c` as a 32-bit free-running 1 MHz
  counter. Its prescaler is derived from the live APB1 timer clock. With the
  current clock tree (PCLK1=42 MHz, APB1 timer clock=84 MHz), PSC=83. Wraparound
  occurs every 2^32 microseconds (about 71.6 minutes).

### Current diagnostic behavior versus transport capability

The current STM32 bench handler still echoes a valid request payload for its USB
diagnostic benchmark. That is an application policy, not a CZAR V1 requirement.
The generic response builder accepts a caller-selected response payload that may
differ in content and length from the request. This is required for MOTION_RESULT.

The current firmware emits empty payloads for non-OK diagnostic statuses. The planned
application adapter must map malformed application payloads to PAYLOAD_ERROR and
unsupported application message types to UNSUPPORTED_TYPE. That dispatcher is not
implemented in the current main.c yet.

## Host-side synthetic tests

The tests use the C standard library and the same protocol module:

```sh
cc -std=c99 -Wall -Wextra -Werror \
  -Iintegrations/STM32_firmware/STM32F405_USB_CDC/Core/Inc \
  integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/czar_protocol.c \
  docs/STM32_INTEGRATIONS/test_czar_protocol.c \
  -o /tmp/test_czar_protocol
/tmp/test_czar_protocol
```

Expected output:

```
CZAR V1 protocol tests: PASS
```

The suite covers byte-exact shared request/response vectors, CRC-32/ISO-HDLC,
test-local diagnostic pattern generation, arbitrary opaque payloads, fragmented and
concatenated frames, CRC errors, zero-length requests, unsupported type/version, MAGIC
inside payload, malformed-length resynchronization, MAGIC split across chunks,
discontinuity reset, and response serialization with a payload different from the request.

## Contract notes retained by the implementation

- Request header: 24 bytes; response header: 25 bytes.
- Integer fields are little-endian.
- CRC coverage starts at VERSION and ends at the final payload byte. MAGIC and
  the CRC field itself are excluded.
- Request payload size is 1..2048 bytes; zero is accepted only for the diagnostic
  LENGTH_ERROR case.
- A declared request length above 2048 is rejected without a response.
- A CRC-invalid, structurally plausible candidate emits CRC_ERROR.
- A CRC-valid unsupported version is silently discarded.
- The transport parser never validates application payload contents.
- An OK response carries the application-selected response payload; echo is not required.
- The current main.c handler remains an echo diagnostic until the application dispatcher
  is integrated.

## ROBOT MOTION payload V1 C codec (Step A)

The transport-independent C application codec is in:

- `integrations/STM32_firmware/STM32F405_USB_CDC/Core/Inc/robot_motion_payload_v1.h`
- `integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/robot_motion_payload_v1.c`

Host-side tests are independent of CubeIDE and use only the C standard library:

```sh
cc -std=c99 -Wall -Wextra -Werror -pedantic \
  -Iintegrations/STM32_firmware/STM32F405_USB_CDC/Core/Inc \
  integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/robot_motion_payload_v1.c \
  docs/STM32_INTEGRATIONS/test_robot_motion_payload_v1.c \
  -o /tmp/test_robot_motion_payload_v1
/tmp/test_robot_motion_payload_v1
```

Expected output:

```
ROBOT MOTION payload V1 codec tests: PASS
```

The codec decodes IMU_BATCH, encodes IMU_BATCH byte-for-byte, decodes MOTION_RESULT,
and encodes MOTION_RESULT. It has no HAL, USB CDC or CZAR dependency. The main-loop
dispatcher, detector and LED pattern state machine remain a separate Step B.


## Step B: STM32 bench dispatcher and LED integration

The main-loop adapter now owns the CZAR/application boundary. The CZAR callback copies
parser-owned payload bytes into `RobotMotionBench` before returning. Decode, detector,
MOTION_RESULT serialization and LED scheduling run later in main context. The application
codec remains transport-independent; only `robot_motion_bench.c` includes both CZAR and
Robot Motion APIs.

New firmware modules:

- `Core/Inc/robot_motion_bench.h`, `Core/Src/robot_motion_bench.c`: bounded single-request
  dispatcher, synthetic threshold detector, CZAR status mapping and response payload.
- `Core/Inc/robot_motion_led.h`, `Core/Src/robot_motion_led.c`: non-blocking PB2 active-high
  single/double/triple pulse state machine for the WeAct Blackpill V1.1 user LED.

Bench detector starting parameters (not protocol fields): impact vector magnitude >= 25 m/s^2;
impact re-arm <= 15 m/s^2; sustained positive/negative Z >= 14 m/s^2 for 60 ms; Z re-arm
inside +/-10 m/s^2. These values are deliberately exposed in `robot_motion_bench.h` and must
be tuned against measured Exynos traces. They are not validated safety thresholds.

Detector timing is measured only around the detector function using the existing TIM2 1 MHz
counter. Decode, LED scheduling, serialization and USB transfer are excluded. The response
reports LED scheduling acceptance, not completion of the physical pulse pattern.

Host integration test command:

```sh
cc -std=c99 -Wall -Wextra -Werror -pedantic \\
  -Iintegrations/STM32_firmware/STM32F405_USB_CDC/Core/Inc \\
  integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/robot_motion_payload_v1.c \\
  integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/robot_motion_bench.c \\
  integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/czar_protocol.c \\
  docs/STM32_INTEGRATIONS/test_robot_motion_bench.c \\
  -o /tmp/test_robot_motion_bench
/tmp/test_robot_motion_bench
```

Expected output: `ROBOT MOTION bench dispatcher tests: PASS`.


## Runtime motion configuration payload V1

The temporary STM32 detector configuration is a separate application payload:
- `robot_motion_config_v1.h/.c`: fixed-size CONFIG_COMMAND / CONFIG_RESPONSE codec.
- `RobotMotionBench` owns the active configuration in RAM and initializes it to
  firmware defaults on MCU startup.
- GET returns the active configuration; SET validates all fields and applies the
  complete structure atomically. Invalid SET does not alter the previous config.
- The accepted CONFIG_ID is assigned by STM32 and increments on every successful SET.
- No Flash/EEPROM persistence is used. USB disconnect alone does not reset MCU RAM;
  MCU reset restores defaults.
- CZAR V1 framing, CRC, sequence and response envelope are unchanged.

Host test:

```sh
cc -std=c99 -Wall -Wextra -Werror -pedantic \
  -Iintegrations/STM32_firmware/STM32F405_USB_CDC/Core/Inc \
  integrations/STM32_firmware/STM32F405_USB_CDC/Core/Src/robot_motion_config_v1.c \
  docs/STM32_INTEGRATIONS/test_robot_motion_config_v1.c \
  -o /tmp/test_robot_motion_config_v1
/tmp/test_robot_motion_config_v1
```

Expected output: `ROBOT MOTION CONFIG V1 tests: PASS`.

Runtime behavior:
- BENCH_THRESHOLD_V1 remains the default after MCU startup and emits the frozen
  MOTION_RESULT application message (type 0x02).
- A valid CONFIG_SET activates BENCH_ADAPTIVE_V2 for the current CZAR SESSION_ID.
  CONFIG_GET only reports the active configuration and does not activate V2.
- A different CZAR SESSION_ID restores DEFAULT parameters, clears detector state
  and returns to BENCH_THRESHOLD_V1. A physical cable disconnect without a new
  session ID cannot be observed by this application layer.
- BENCH_ADAPTIVE_V2 uses a rolling per-axis accelerometer baseline, residual thresholds,
  vector impact threshold, trigger sample count, shared latch/rearm/cooldown and
  Game Rotation Vector orientation change. The baseline is frozen while a candidate
  exceeds the rearm band and is rebuilt after successful rearm.
- V2 emits the separate MOTION_RESULT_V2 application message (type 0x32), with
  generic event type and AXIS_ID. Frozen MOTION_RESULT V1 fields and enum values
  remain unchanged.
- Config commands use CONFIG_COMMAND 0x30 and CONFIG_RESPONSE 0x31. CZAR V1 framing,
  CRC, sequence and response envelope are unchanged.
- This remains a laboratory detector. Defaults and bounds are not calibrated mower
  safety limits; hardware-mounted vibration and impact tests are still required.

Additional modules:
- `robot_motion_config_v1.h/.c`: temporary runtime configuration codec and validation.
- `robot_motion_detector_v2.h/.c`: stateful adaptive baseline and orientation detector.
- `robot_motion_result_v2.h/.c`: additive V2 result encoder; V1 codec stays frozen.
- `robot_motion_led.c`: PB2 active-high LED feedback, one/two/three pulses for impact/X/Y/Z-axis class.
