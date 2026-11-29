# Repository layout

The repository is one source-control unit, not one executable or one build system.

```text
robot_motion_stack/
├── android/
│   ├── settings.gradle.kts
│   ├── build.gradle.kts
│   └── gradle.properties
├── modules/
│   └── android_imu_probe/
│       ├── src/main/java/...
│       ├── src/test/java/...
│       └── MODULE_CONTRACT.md
├── integrations/
│   ├── ANDROID_USB_CDC_PROBE/stm32_usb_probe/
│   ├── ANDROID_MOTION_PROBE/app/
│   └── STM32_firmware/STM32F405_USB_CDC/
├── protocol/
│   └── CZAR_V1.md
├── tests/
│   └── README.md
├── docs/
│   ├── architecture/
│   ├── decisions/
│   └── measurements/
└── info/
    └── raw sensor and hardware logs
```

## Boundaries

- `modules/android_imu_probe` is a reusable Android library. It owns SensorManager registration, immutable sample copies, timestamped ring buffers and a rolling average.
- `integrations/ANDROID_MOTION_PROBE/app` is the first concrete APK using the IMU module. It owns UI and CSV file output.
- `integrations/ANDROID_USB_CDC_PROBE/stm32_usb_probe` remains a separate USB diagnostic APK. Its CZAR V1 implementation and stop-and-wait benchmark are not merged into the IMU application yet.
- `integrations/STM32_firmware/STM32F405_USB_CDC` remains a CubeIDE project. The firmware sources are not moved until an extraction can preserve the CubeIDE project configuration.
- `protocol/` holds canonical wire contracts and cross-platform golden vectors.
- `info/` contains original observations. New interpretations belong in `docs/measurements/`, leaving evidence unchanged.

## Why the Gradle root is under android/

This lets the Android projects share plugin/dependency configuration while keeping the STM32 toolchain independent. Gradle includes the existing USB app, the new IMU library and the new Motion Probe app through explicit project directories. The physical source folders remain where their integration/module role is visible.

## Not done yet

- No final IMU-to-CZAR payload layout is declared.
- No motor-control protocol or control law is added.
- STM32 protocol source extraction into a portable module is deferred until CubeIDE linkage is verified.
- No NDK/JNI module is created before there is native code to compile.
