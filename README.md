# flight-stack

A C++ flight software stack for a model launch vehicle. Includes a deterministic SITL simulator, a table-driven FSM with full FMEA coverage, a binary telemetry protocol, a Django + React ground station, and a hardware port to RP2040.

> **Status:** in progress. Currently at **Step 1 of 16** (repo scaffold). See [docs/PLAN.md](docs/PLAN.md) for the full design and build order.

## Quickstart

```bash
cmake -B build -DFLIGHT_BUILD_TESTS=ON
cmake --build build
./build/flight_fc                       # prints: flight-stack: initialized
ctest --test-dir build --output-on-failure
```

Sanitizer build:

```bash
cmake -B build-asan -DFLIGHT_BUILD_TESTS=ON -DFLIGHT_ENABLE_ASAN=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build-asan
ctest --test-dir build-asan --output-on-failure
```

## What this will demonstrate

- Table-driven FSM spanning pre-launch through recovery, with 12 documented fault modes (FMEA) each backed by an integration test
- Software-in-the-loop physics simulator with lockstep, deterministic time — same seed produces byte-identical telemetry logs
- Schema-driven binary telemetry: a single `telemetry-schema.yaml` generates both the C++ codec and the Python decoder, making drift structurally impossible
- Clean HAL boundary: identical flight code runs on a Linux host (for SITL) and on an RP2040 with real BMI270 IMU + BMP388 baro
- Hard memory discipline: no heap after `flight_init()`, no exceptions, no RTTI, all time as `int64_t` microseconds

## Repo layout

```
CMakeLists.txt                # Top-level build
cmake/                        # Warning/sanitizer/coverage/codegen modules
include/flight/               # Public headers (HAL, FSM, estimators, telemetry)
src/flight/                   # Flight code implementation
platforms/host/               # Host main + HAL (SITL target)
platforms/rp2040/             # Pico SDK main + HAL (hardware target, Step 15)
sim/                          # SITL simulator (Step 10)
ground-station/               # Django backend + React frontend (Steps 12–14)
tests/                        # GoogleTest unit + integration + fuzz suites
docs/                         # MkDocs site source; PLAN.md is the spec
.github/workflows/            # CI: host build, sanitizers, embedded, docs
```

## Build order

1. **Repo scaffold** (this commit)
2. HAL interfaces
3. Scheduler
4. Result type, logging, CRC32, SipHash
5. Telemetry codec (schema-driven codegen)
6. Mission config loader
7. FSM core
8. Fault monitor + mode demoter
9. Estimators (Madgwick, complementary filter, apogee detector)
10. 3-DOF SITL
11. Integration tests for every FMEA row
12. Ground station backend (Django + Channels)
13. Ground station frontend (React + Vite)
14. Log writer + replay tooling
15. RP2040 port
16. Docs site (MkDocs → GitHub Pages)

Full details, hard invariants, and the FMEA table are in [docs/PLAN.md](docs/PLAN.md).

## License

TBD.
