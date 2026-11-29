# CZAR V1 wire contract

Status: frozen. This file is the canonical repository-level contract. Android and STM32 implementations must match it exactly.

## Frame constants

- MAGIC: ASCII `CZAR`, bytes `43 5A 41 52`.
- VERSION: `0x01`.
- REQUEST: `0x01`.
- RESPONSE: `0x02`.
- Maximum payload: 2,048 bytes.
- Multi-byte integers: little-endian.
- CRC: CRC-32/ISO-HDLC, reflected polynomial `0xEDB88320`, initial value `0xFFFFFFFF`, final XOR `0xFFFFFFFF`. Stored little-endian.
- CRC coverage: VERSION through the last payload byte. Excludes MAGIC and the CRC field.

## Request layout

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | MAGIC |
| 4 | 1 | VERSION |
| 5 | 1 | TYPE = REQUEST |
| 6 | 4 | SESSION_ID |
| 10 | 4 | SEQUENCE |
| 14 | 2 | PAYLOAD_LEN |
| 16 | 8 | ANDROID_TX_NS |
| 24 | N | PAYLOAD |
| 24 + N | 4 | CRC32 |

Total request size: 28 + N bytes.

## Response layout

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | MAGIC |
| 4 | 1 | VERSION |
| 5 | 1 | TYPE = RESPONSE |
| 6 | 4 | SESSION_ID |
| 10 | 4 | SEQUENCE |
| 14 | 2 | PAYLOAD_LEN |
| 16 | 4 | STM32_RX_US |
| 20 | 4 | STM32_TX_US |
| 24 | 1 | STATUS |
| 25 | N | PAYLOAD |
| 25 + N | 4 | CRC32 |

Total response size: 29 + N bytes.

## Reference vectors

CRC input ASCII `123456789` produces numeric CRC `0xCBF43926`, wire bytes `26 39 F4 CB`.

Golden request:

```
43 5A 41 52 01 01 12 34 56 78 09 0A 0B 0C
02 00 01 02 03 04 05 06 07 08 29 3A B9 9E B1 38
```

Golden response:

```
43 5A 41 52 01 02 12 34 56 78 09 0A 0B 0C
02 00 44 33 22 11 99 33 22 11 00 29 3A 07 DA 90 10
```

## Timing interpretation

- Android captures `ANDROID_TX_NS` immediately before sending.
- STM32 captures `STM32_RX_US` after receiving a complete request.
- STM32 captures `STM32_TX_US` immediately before submitting the response to USB CDC.
- Android captures response arrival time when the bulk-IN read completes.
- STM32 processing time is unsigned modulo-2^32 `STM32_TX_US - STM32_RX_US`, valid for intervals shorter than one TIM2 wrap.
- Android RTT minus STM32 processing time is not pure USB wire time. It includes Android scheduling, USB stack and device transport effects.

## Transport rules

USB bulk transfer boundaries are arbitrary stream fragments, not CZAR frame boundaries. Decoders must tolerate fragmented and concatenated frames and MAGIC bytes inside payloads.

The current diagnostic benchmark is stop-and-wait: one outstanding request. This is not a contract for concurrent full-duplex streaming.

## IMU boundary

CZAR V1 remains unchanged. No IMU payload is standardized here yet. A future IMU payload must be specified separately, with explicit units, scales, timestamps, validity flags, sequence/loss handling and golden vectors before firmware integration.
