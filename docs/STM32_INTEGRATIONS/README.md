# CZAR V1 protocol module and STM32 integration

The protocol module is transport-independent. The shared wire contract is mirrored
in `docs/CZAR_V1.md` from Android's reference
`stm32_usb_probe/CZAR_V1.md`.

## Firmware integration

- `Core/Inc/czar_protocol.h` and `Core/Src/czar_protocol.c` implement framing,
  CRC-32/ISO-HDLC, payload validation, incremental stream parsing and response
  serialization.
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

### Diagnostic response payload policy

The shared contract explicitly requires an empty payload for CRC_ERROR. The
STM32 firmware also emits empty payloads for the other non-OK diagnostic statuses.
This is a firmware policy, not an additional normative rule in
`docs/CZAR_V1.md`. STATUS=OK always echoes the request payload byte-for-byte.

## Host-side synthetic tests

The tests use the C standard library and the same protocol module:

```sh
cc -std=c99 -Wall -Wextra -Werror \
  -ICore/Inc \
  Core/Src/czar_protocol.c tests/test_czar_protocol.c \
  -o /tmp/test_czar_protocol
/tmp/test_czar_protocol
```

Expected output:

```
CZAR V1 protocol tests: PASS
```

The suite covers byte-exact shared request/response vectors, CRC-32/ISO-HDLC,
payload pattern, fragmented and concatenated frames, CRC errors, zero-length
requests, unsupported type/version, MAGIC inside payload, malformed-length
resynchronization, MAGIC split across chunks, discontinuity reset and response
serialization.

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
- An OK response must echo the complete request payload.
