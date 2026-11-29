# Android IMU acquisition pipeline

Status: first diagnostic implementation. Sensor behavior and timing must still be measured on the target phone.

## Data path

```text
Android SensorManager
        |
        v
SensorEvent callback (dedicated HandlerThread)
        |
        +--> ImuSample (raw values + event timestamp + callback timestamp)
        |       |
        |       +--> per-sensor ImuRingBuffer
        |       |
        |       +--> MovingAverageFilter (physical XYZ sensor types only)
        |                    |
        |                    v
        +--------------> Listener
                             |
                             +--> CSV logger (bounded asynchronous queue)
                             +--> diagnostic UI
```

Raw and filtered streams are kept separately. The filter output is diagnostic data; it does not overwrite the raw sample and is not yet a robot control estimate.

## Time handling

Android documents `SensorEvent.timestamp` as event time in nanoseconds, monotonically increasing per sensor and using the same time base as `SystemClock.elapsedRealtimeNanos()`.

The module stores:
- `event_timestamp_ns`: the original SensorEvent timestamp;
- `callback_timestamp_ns`: elapsed-realtime time sampled when the callback is handled;
- `delivery_delay_ns`: callback timestamp minus event timestamp.

Compute sampling period and jitter from successive event timestamps of the same sensor. Callback delay is a separate diagnostic. It includes time after event timestamping and before callback handling, so do not label it pure sensor or USB latency.

Reference: [Android SensorEvent API](https://developer.android.com/reference/android/hardware/SensorEvent).

## Initial requests in the APK

| Sensor type | Requested period | Nominal request |
|---|---:|---:|
| Accelerometer | 10,000 us | 100 Hz |
| Uncalibrated accelerometer | 10,000 us | 100 Hz |
| Gyroscope | 10,000 us | 100 Hz |
| Uncalibrated gyroscope | 10,000 us | 100 Hz |
| Linear acceleration | 10,000 us | 100 Hz |
| Magnetic field | 20,000 us | 50 Hz |
| Uncalibrated magnetic field | 20,000 us | 50 Hz |
| Gravity | 20,000 us | 50 Hz |
| Rotation vector | 20,000 us | 50 Hz |
| Game rotation vector | 20,000 us | 50 Hz |
| Pressure | 100,000 us | 10 Hz |

These are requested periods, not guaranteed output frequencies. Actual cadence is device/HAL/scheduler dependent and must be calculated from captured timestamps.

## Buffer and filter

The first APK configuration uses:
- 2,048 raw samples per sensor ring buffer;
- an 8-sample rolling arithmetic mean for the first three values of physical three-axis sensors;
- zero requested batching latency.

The ring buffer stores raw samples in chronological order and counts overwrites. The filter is count-based, so its actual time span changes with event cadence. Each filtered result therefore includes its first and last event timestamps and the represented window span.

Rotation-vector and game-rotation-vector values are captured but not passed through the component-wise average. Their components encode orientation and are not independent Cartesian axes; averaging them this way would not be an attitude estimator. Pressure is captured as raw pressure and is not converted to altitude.

Uncalibrated accelerometer, gyroscope and magnetic-field events retain their full reported value array, including the extra bias components. Only the first three physical measurement components feed the diagnostic rolling mean.

This first filter is for noise/latency experiments only. It cannot remove sustained linear acceleration or recover gravity during arbitrary dynamic motion.

## CSV format

The APK writes to its app-specific external files directory under `imu/`. Each row contains raw values, event/callback timestamps, callback delay, accuracy, and the rolling-average result when a supported 3-axis vector is available. Six raw values are retained, so uncalibrated sensors also preserve their reported bias components.

Retrieve logs with ADB, for example:

```sh
adb shell ls /sdcard/Android/data/io.github.wiewior289.robotmotion.motionprobe/files/imu/
adb pull /sdcard/Android/data/io.github.wiewior289.robotmotion.motionprobe/files/imu/
```

## Deliberately deferred

- Sensor fusion / quaternion estimator.
- Calibration and bias compensation.
- Pressure-to-altitude conversion.
- Resampling and synchronization between sensors with different rates.
- IMU_DATA_V1 wire contract and binary scaling.
- USB streaming or changes to CZAR V1.
- JNI/NDK. Current acquisition and initial filtering are Java-only.
