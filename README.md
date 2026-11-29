# robot_motion_stack

A modular Android + STM32 motion-control workspace. The repository keeps independently testable modules separate from hardware-specific applications and firmware integrations.

## Current state

- `integrations/ANDROID_USB_CDC_PROBE/stm32_usb_probe`: existing Android USB Host / CZAR V1 diagnostic application.
- `integrations/STM32_firmware/STM32F405_USB_CDC`: STM32F405 USB CDC firmware and frozen CZAR V1 implementation.
- `modules/android_imu_probe`: Android sensor acquisition, timestamp preservation, per-sensor ring buffers and rolling vector averages.
- `integrations/ANDROID_MOTION_PROBE/app`: standalone Android APK for uncalibrated accelerometer/gyroscope + game-rotation-vector capture and CSV export.
- `protocol/`: canonical protocol contracts and golden vectors.
- `info/`: raw hardware observations and sensor logs. These files are retained as evidence, not treated as protocol specifications.

The existing USB and STM32 implementations are preserved as integrations. The IMU capture profile is limited to confirmed uncalibrated accelerometer/gyroscope channels and the game rotation vector. The new control architecture is documented separately; it does not modify the frozen CZAR V1 wire format or claim that motor-control safety logic is already implemented.

## Android build

Open the `android/` directory in Android Studio, or use a local Gradle 9.6.0 installation with JDK 17:

```sh
gradle -p android projects
gradle -p android testDebugUnitTest
gradle -p android assembleDebug
```

Build one target:

```sh
gradle -p android :android_imu_probe:testDebugUnitTest
gradle -p android :motion_probe:assembleDebug
gradle -p android :usb_probe:assembleDebug
```

APK outputs:

- Motion Probe: `integrations/ANDROID_MOTION_PROBE/app/build/outputs/apk/debug/app-debug.apk`
- USB Probe: `integrations/ANDROID_USB_CDC_PROBE/stm32_usb_probe/build/outputs/apk/debug/stm32_usb_probe-debug.apk`

The Android build uses compile SDK 36, minimum SDK 24 and Java 11 source compatibility. The build tool itself runs on JDK 17. No NDK is configured yet because the current IMU acquisition/filter path is Java-only; add native code only when a measured requirement justifies JNI/C++.

## STM32 build

Open `integrations/STM32_firmware/STM32F405_USB_CDC/STM32F405_USB_CDC.ioc` or the Eclipse project in STM32CubeIDE. Android Gradle and STM32CubeIDE are deliberately separate build systems.

## Architecture rules

1. `modules/` contains reusable logic; `integrations/` contains applications and firmware assembled for a concrete target.
2. Android and STM32 do not share a runtime or build system.
3. `protocol/CZAR_V1.md` is the canonical CZAR V1 contract. Do not silently change its wire format.
4. Raw sensor samples retain their Android event timestamp and are stored separately from filtered values.
5. Requested sensor sampling periods are requests, not timing guarantees. Measure event timestamp deltas and callback latency.
6. Do not infer a final IMU-to-STM32 payload layout until units, scales, filtering and timing are measured.

See [repository layout](docs/architecture/REPOSITORY_LAYOUT.md), [Android IMU pipeline](docs/architecture/ANDROID_IMU_PIPELINE.md), [robot control/link architecture](docs/architecture/ROBOT_CONTROL_LINK_AND_SAFETY.md) and the [module contract](modules/android_imu_probe/MODULE_CONTRACT.md).
