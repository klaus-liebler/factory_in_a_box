# Host tests of the application code

GoogleTest tests of the Factory Control Unit's own code (`src/`), on the PC with GCC 16. rto5s is
built as a subproject for its host libraries; hardware is replaced by simulations in `sim/`:

| Simulation | Replaces | What it is |
|---|---|---|
| `sim/storage_sim.cpp`, `sim/storage_device.hpp` | `src/storage.cpp` and the HAL's `storage_device.hpp` (SDMMC + `rtos::storage::SdCard`) | the file volume (`rtos::fs::Fat`) on a FAT-formatted RAM card; the test inserts, removes and swaps cards (`fcu::storage::sim`) |

`stubs/` replaces headers the code under test includes but does not use on the host
(`board/fcu.hpp`, `system.hpp`).

Run (from this directory, PowerShell or cmd):

```
cmake --preset host
cmake --build --preset host
ctest --preset host
```

Needs the generated `../../generated/ws_protocol.hh` (`dotnet run --project builder --
GenerateBestBinaryBufferFiles` in `firmware_factory_control_unit/`).

New tests: one `*_test.cpp` per unit, listed in `CMakeLists.txt` together with the `src/` files
under test.
