# Changelog

## 2.1.0

- Add non-consuming `ParkingControllerSnapshot` captures with valid-frame
  counts, rejected-candidate counts, and ISR capture timestamps.
- Add stopped-only `resetStatistics()` and `setPin()`, plus `isRunning()`.
  Keep `begin(inputMode)` and consuming `read()` compatible.
- Protect ESP32 frame publication and reads across cores with per-instance
  spinlocks, and drain active callbacks before releasing receiver objects.
- Preserve interrupt masks on supported single-core architectures and validate
  actual ESP32 GPIOs, including board pin remapping.
- Recover immediately when a rejected candidate's edge is also a sync HIGH.
- Preserve counters across stop/start, retain stopped snapshots, and clear
  capture freshness on successful restart. Add examples and regression tests.
