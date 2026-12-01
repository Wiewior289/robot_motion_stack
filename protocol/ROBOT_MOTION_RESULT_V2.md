# ROBOT MOTION RESULT V2

Additive application payload carried inside an unchanged CZAR V1 response.
This message does not modify or reinterpret the frozen ROBOT MOTION PAYLOAD V1
MOTION_RESULT (type 0x02).

## Message registry

| Type | Value | Direction |
|---|---:|---|
| MOTION_RESULT_V2 | 0x32 | STM32 -> Android |

The common 12-byte application header is unchanged. The body is exactly 44 bytes.
All integers are little-endian. The final body byte is AXIS_ID; unlike V1, it is
not reserved in this new message type.

## Body layout

| Body offset | Size | Type | Field |
|---:|---:|---|---|
| 0 | 4 | u32 | IN_REPLY_TO_MESSAGE_ID |
| 4 | 4 | u32 | EVENT_ID |
| 8 | 2 | u16 | DETECTOR_ID |
| 10 | 2 | u16 | EVENT_TYPE |
| 12 | 2 | u16 | TRIGGER_SENSOR_ID |
| 14 | 2 | u16 | RESULT_FLAGS |
| 16 | 4 | u32 | TRIGGER_SAMPLE_SEQUENCE |
| 20 | 8 | u64 | TRIGGER_EVENT_TIMESTAMP_NS |
| 28 | 4 | u32 | ANALYSIS_DURATION_US |
| 32 | 2 | u16 | RECORDS_RECEIVED |
| 34 | 2 | u16 | RECORDS_USED |
| 36 | 2 | u16 | RECORDS_REJECTED |
| 38 | 1 | u8 | LED_ACTION |
| 39 | 1 | u8 | AXIS_ID |
| 40 | 4 | u32 | CONFIG_ID | Active STM32 detector configuration used for this decision |

## Detector and event IDs

- DETECTOR_ID 0x0002 = BENCH_ADAPTIVE_V2.
- EVENT_TYPE 0 = NONE.
- EVENT_TYPE 1 = IMPACT.
- EVENT_TYPE 2 = AXIS_DEVIATION.
- EVENT_TYPE 3 = TILT.

AXIS_ID:
- 0 = NONE / not applicable.
- 1 = X.
- 2 = Y.
- 3 = Z.

IMPACT uses AXIS_ID=0. AXIS_DEVIATION and TILT use AXIS_ID 1..3.

## LED_ACTION

- 0 = NONE.
- 1 = one pulse.
- 2 = two pulses.
- 3 = three pulses.

Mapping: IMPACT -> one pulse; X -> one; Y -> two; Z -> three.
The LED scheduling flag means the non-blocking pulse pattern was accepted, not
that the pulse has completed.

## Flags and counters

RESULT_FLAGS bit 0 is DECISION_VALID; bit 1 is LED_ACTION_SCHEDULED. Other bits
must be zero. EVENT_ID is zero for NONE and nonzero for events. The trigger
timestamp is zero for NONE and nonzero for events. RECORDS_RECEIVED must equal
RECORDS_USED + RECORDS_REJECTED.

MOTION_RESULT_V2 is emitted only after a valid temporary CONFIG_SET activates
BENCH_ADAPTIVE_V2. Before that, the STM32 continues to emit the frozen
MOTION_RESULT V1 message (type 0x02) from BENCH_THRESHOLD_V1.

`CONFIG_ID` is nonzero for both NONE and event results, so every batch result identifies the configuration used by STM32.
