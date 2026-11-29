# Module contract: android_imu_probe

Status: initial implementation, hardware validation pending.

## Responsibility

Acquire Android sensor events and expose immutable raw samples, timestamped ring-buffer snapshots and an optional count-based rolling average for the first three vector components.

The module does not:
- define the future USB IMU wire format;
- send motor commands;
- perform attitude fusion or dead-reckoning;
- assume the requested sensor rate is the actual rate;
- convert pressure into altitude;
- own UI or application lifecycle.

## Input

- Android `SensorManager` sensors selected by Android sensor type.
- A `SensorRequest` per sensor: requested sampling period in microseconds and maximum report latency in microseconds.
- Ring capacity and moving-average window size supplied by the application.

## Output

- `ImuSample`: sensor type/name/vendor, accuracy, copied raw values, event timestamp and callback timestamp.
- `ImuRingBuffer.snapshot()`: chronological immutable list of the most recent raw samples for one sensor type.
- `MovingAverageFilter.Result`: mean of the latest N three-axis vectors, sample count and first/last event timestamps.
- Listener callbacks delivered on the module's dedicated sensor callback thread, except unavailable/registration errors reported synchronously during `start()`.

## Time contract

- `eventTimestampNs` is copied from `SensorEvent.timestamp`.
- `callbackTimestampNs` is sampled with `SystemClock.elapsedRealtimeNanos()` when the callback is handled.
- Both use the Android elapsed-realtime time base. Their difference is callback delivery delay, not sensor conversion latency alone.
- Inter-sample periods must be calculated from event timestamps, not callback arrival times.

## Data contract

Raw values are copied without unit conversion. Their meaning and unit depend on the sensor type. A pressure event normally contains one value; vector sensors contain multiple values. The rolling average is applied only when at least three values are present and uses values[0..2].

The raw ring buffer and rolling average are separate. Filtered values never replace raw samples.

## Error handling

- Missing sensor: `onSensorUnavailable(type)`.
- Registration failure: `onRegistrationFailed(type)`.
- Invalid request parameters or duplicate sensor types: `IllegalArgumentException`.
- Starting after `close()`: `IllegalStateException`.
- Ring buffer overwrite: counted cumulatively by `getOverwrittenCount()`.

## Resource ownership

The module owns its HandlerThread and registered SensorManager listeners. The application owns the module instance and must call `stop()` or `close()`.

## Initial acceptance tests

- Ring buffer preserves insertion order after wraparound.
- Overwrite count increments when capacity is exceeded.
- Filter output matches the arithmetic mean of the latest N vectors.
- Filter reports the timestamp span represented by its current window.
- Raw sample arrays are defensively copied.

Hardware acceptance still requires checking actual frequencies, jitter, event-to-callback delay, dropped/overwritten samples and battery/thermal impact on the target phone.
