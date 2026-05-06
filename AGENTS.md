# AGENTS.md — EspCANDriver

## Project Overview

`EspCANDriver` is an ESP-IDF **component** (not a standalone app) that wraps the ESP32 TWAI/CAN peripheral into a `CANInterface` abstract interface. Two external dependencies are pulled in at build time:

| Dependency | Source | Role |
|---|---|---|
| `CANInterface` | GitHub (FetchContent, branch `adapt-canFrame-to-v2-driver`) | Abstract CAN interface implemented by this driver |
| `EspOSInterface` | GitHub (idf_component.yml, `v0.3.1`) | OS abstraction for queues and logging |

## Architecture

```
CANInterface (abstract, fetched via CMake FetchContent)
    └── EspCANDriver (this repo)  ←→  ESP-IDF esp_driver_twai (TWAI v2 API)
            |
            └── EspOSInterface (queue & logging abstraction)
```

- ISR callbacks (`isrOnTxDone`, `isrOnRxDone`, `isrOnStateChange`, `isrOnError`) push `CANInternalEvent` variants into an `OSInterface_Queue`.
- `getEvent()` dequeues and **merges** the separate `CANTxErrorEvent` + `CANTXDoneEvent` that the TWAI ISR fires independently into a single unified `CANTXDoneEvent` exposed to callers via `CANEvent` (`std::variant`).
- All ISR functions are marked `IRAM_ATTR`.

## Critical Build Requirement

`CONFIG_TWAI_ISR_CACHE_SAFE=y` **must** be set — the header enforces this via `#error`. It is pre-configured in `test-project/sdkconfig.defaults`.

## Key Files

| File | Purpose |
|---|---|
| `Source/include/EspCANDriver.h` | Public API and internal event types |
| `Source/EspCANDriver.cpp` | Full implementation |
| `CMakeLists.txt` | Component registration + FetchContent for `CANInterface` |
| `idf_component.yml` | Component manifest; declares `EspOSInterface` dependency |
| `test/test.cpp` | Unity test cases (run on-device or via QEMU) |
| `test-project/main/test-project.cpp` | Manual integration example (loopback, two FreeRTOS tasks) |

## Developer Workflows

### Build the test project
```bash
cd test-project
idf.py build
```
Requires `IDF_PATH` to be set (`. /path/to/esp-idf/export.sh`).

### Run tests via QEMU (CI method)
```bash
cd test-project
idf.py build
pytest .   # uses pytest.ini: --embedded-services idf,qemu
```

### Flash & monitor (real hardware)
```bash
cd test-project
idf.py flash monitor
```

## Conventions

- **Constructor checks success via out-param**: `EspCANDriver(config, queueSize, osInterface, esp_err_t& success)` — always check `success` after construction; `nodeHandle == nullptr` signals invalid state.
- **`isValidCANDriver()` guard**: every public method calls this before interacting with the TWAI handle.
- **Logging**: use `OSInterfaceLogError/Warning/Info/Debug(TAG, ...)` macros from `EspOSInterface`, never `ESP_LOG*` directly.
- **No copies or moves**: all copy/move constructors and assignment operators are `= delete`.
- **`CANInternalEvent` is private**: only `CANEvent` (from `CANInterface`) is exposed to users; the internal split between `CANTxErrorEvent` and `CANTXDoneEvent` is an implementation detail.
- Frame conversion helpers (`copyTwaiFrameToCANFrame`, `reinterpretCANFrameToTwaiFrame`) must also be `IRAM_ATTR` if called from ISR context.

## Integration Notes

- `CANInterface` is fetched via CMake `FetchContent` (not idf_component.yml) because it is a pure CMake library, not an IDF component.
- The `GIT_TAG` in `CMakeLists.txt` currently points to a development branch; switch to a versioned tag before releasing.
- Tests use `pytest-embedded-qemu`; ensure the QEMU ESP32 binary and `pytest-embedded` extras are installed in the Python environment.

