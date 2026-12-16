# Vendored: tarang-lora core

The driver for the Melange TarangConnect-LN (LoRaNET) modules that carry the LoRa backup link.

| | |
|---|---|
| Upstream | <https://github.com/D33panshuDR/tarang-lora> |
| Commit | `7505fed26ed8af98cc0c363467d7f1481c042b36` |
| Copied | `core/` (the `tarang_core` library) and `tools/tarang_cli.cpp` (bench tool) |
| Not copied | the FTXUI app, the ROS 2 bridge, the upstream tests |
| Local changes | none |

Do not edit these files here. Change them upstream, then copy the new commit over and update this table.

Who uses it:

- `rs_core` (GCS): `gcs/core/libs/lora` links `tarang::core` (the `TarangRadio` class).
- `rs_air` (drone): `uav/rs_air/lora/native/tarang_c.cpp` wraps `tarang_core` in a small C API that Python loads with `ctypes`. Build it on the companion computer with `pixi run -e air lora-native`.
- `tarang_cli`: built with the GCS (`build/debug/third_party/tarang/tarang_cli`), to configure and range-test modules on the bench.
