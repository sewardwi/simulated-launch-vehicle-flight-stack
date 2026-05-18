# Flight Stack — Project Plan

A C++ flight software stack for a model launch vehicle. Includes:

- A flight computer with a finite state machine spanning pre-launch → ascent → coast → recovery
- A software-in-the-loop (SITL) simulator with deterministic, replayable physics
- A binary telemetry protocol over UDP with CRC and nonce-protected uplink commands
- A Django + React ground station for live operation, replay, and config verification
- A hardware port to RP2040 (Pico) with real IMU + baro
- CMake build, GoogleTest unit + integration tests, CI with coverage and sanitizers
- MkDocs documentation site auto-deployed to GitHub Pages

This document is the single source of truth for the build. It is intended to be read by an agentic coding assistant and used to drive implementation top-to-bottom.

---

## 1. Build order (dependency graph)

Build in this order. Each item should be working and tested before the next begins.

1. **Repo scaffold** — CMake top-level, `cmake/` modules, GoogleTest fetched, host build of a hello-world `flight_main()` that prints and exits, CI green.
2. **HAL interfaces** — pure-virtual or function-pointer interfaces for `Imu`, `Baro`, `Gpio`, `Uart`, `Timer`, `Watchdog`, `Flash`. Host implementation with fakeable time.
3. **Scheduler** — fixed-rate cooperative scheduler, deterministic, task-deadline tracking.
4. **Result type, logging primitives, CRC32, SipHash** — utility layer.
5. **Telemetry codec** — packet header/body/CRC, encode/decode, generated from `telemetry-schema.yaml` for both C++ and Python.
6. **Mission config loader** — YAML parse, schema validation, cross-field consistency, CRC32 of canonical form.
7. **FSM core** — table-driven FSM with all states, events, guards, actions. No hardware dependencies; pure logic.
8. **Fault monitor + mode demoter** — fault flag bitset, escalation rules, integration with FSM.
9. **Estimators** — Madgwick attitude estimator, complementary-filter altitude estimator, dual-signal apogee detector.
10. **3-DOF SITL** — physics, atmosphere, motor file parser, sensor models with noise/bias/fault injection, lockstep time bridge, scenario YAML runner.
11. **Integration tests** — every FMEA row gets a sim scenario and an integration test asserting expected outcome.
12. **Ground station backend** — Django + Channels, UDP listener, packet decoder, WebSocket consumers, command tx.
13. **Ground station frontend** — React + Vite + TS, Live page, Config page, Health page.
14. **Log writer + replay tooling** — binary log on the FC side, Python parser, Replay page in frontend.
15. **RP2040 port** — Pico SDK HAL, BMI270 SPI driver, BMP388 I²C driver, USB-CDC telemetry, flash log writer, linker script with heap-after-init guard.
16. **Docs site** — MkDocs Material, all `docs/` content authored, GitHub Pages deployment workflow.

Stretch (only after 1–16 are solid):

17. 6-DOF physics with full quaternion attitude and aero moments.
18. Offline post-flight RL analyzer — purely advisory, never in the safety path.

---

## 2. Hard invariants

These are non-negotiable. Violating any of them is a bug.

1. **HAL boundary is absolute.** No `#ifdef HOST` or `#ifdef EMBEDDED` anywhere in `include/flight/` or `src/flight/` outside of `flight/hal/`. The same translation units link against either the host HAL or the embedded HAL.
2. **No heap after `flight_init()` returns.** Enforced by linker `--wrap=malloc --wrap=calloc --wrap=realloc --wrap=free` with wrappers that `abort()` if called post-init. CI greps the embedded `.elf` for malloc references in flight TUs and fails the build if any are present.
3. **No exceptions, no RTTI.** `-fno-exceptions -fno-rtti` on both host and target. Fallible operations return `Result<T, E>`.
4. **All time is `int64_t` microseconds.** Never `float`, never `double`, never `time_t`. The flight loop never reads wall-clock; only monotonic time from the HAL.
5. **All quantities are SI internally.** Conversion to display units happens only at the UI layer. Constants carry units in their names (e.g. `kApogeeDebounceMs`, `kMaxTiltDeg`).
6. **All vector/quaternion variables name their frame.** `a_body_mps2`, `v_ned_mps`, `q_body_from_ned`. No bare `Vector3` variables.
7. **The telemetry schema is the single source of truth.** Both the C++ codec and the Python decoder are generated from `telemetry-schema.yaml`. Drift is impossible by construction.
8. **The FSM is table-driven.** Transitions live in a `constexpr` array. No `switch` statement on state inside business logic.
9. **Every FMEA row has a test.** No fault detector lands without a sim scenario and an integration test asserting the documented action.
10. **CI is the gate.** Merging to `main` requires green host build, sanitizers, embedded cross-compile, clang-tidy, fuzz smoke, and the full integration suite.

---

## 3. Repository layout

```
flight-stack/
├── CMakeLists.txt
├── PLAN.md                       # This document
├── README.md                     # Tagline, demo gif, badges, quickstart
├── LICENSE
├── telemetry-schema.yaml         # Single source of truth for packet formats
├── docs/                         # MkDocs site source
│   ├── index.md
│   ├── architecture/
│   │   ├── overview.md
│   │   ├── fsm.md
│   │   ├── scheduler.md
│   │   ├── hal.md
│   │   └── units-and-frames.md
│   ├── protocols/
│   │   ├── telemetry.md
│   │   └── commands.md
│   ├── safety/
│   │   ├── fault-model.md        # The FMEA
│   │   ├── watchdogs.md
│   │   └── verification.md
│   ├── operations/
│   │   ├── ground-station.md
│   │   ├── replay.md
│   │   └── post-flight-analysis.md
│   ├── hardware/
│   │   ├── rp2040.md
│   │   └── wiring.md
│   └── development/
│       ├── building.md
│       ├── testing.md
│       └── contributing.md
├── mkdocs.yml
├── cmake/
│   ├── toolchain-arm-none-eabi.cmake
│   ├── warnings.cmake
│   ├── sanitizers.cmake
│   ├── coverage.cmake
│   └── codegen.cmake             # Drives telemetry codegen
├── include/flight/
│   ├── core/
│   │   ├── fsm.hpp
│   │   ├── state.hpp
│   │   ├── event.hpp
│   │   ├── scheduler.hpp
│   │   ├── result.hpp
│   │   └── types.hpp             # Strong types: TimeUs, AltM, etc.
│   ├── hal/
│   │   ├── imu.hpp
│   │   ├── baro.hpp
│   │   ├── gpio.hpp
│   │   ├── uart.hpp
│   │   ├── timer.hpp
│   │   ├── watchdog.hpp
│   │   └── flash.hpp
│   ├── nav/
│   │   ├── attitude_estimator.hpp
│   │   ├── altitude_estimator.hpp
│   │   └── apogee_detector.hpp
│   ├── guidance/
│   │   └── recovery_planner.hpp
│   ├── control/
│   │   ├── recovery_deploy.hpp
│   │   └── abort_handler.hpp
│   ├── telemetry/
│   │   ├── packet.hpp            # Generated
│   │   ├── codec.hpp             # Generated
│   │   ├── downlink.hpp
│   │   ├── uplink.hpp
│   │   └── crc.hpp
│   ├── safety/
│   │   ├── fault_monitor.hpp
│   │   ├── fault_flags.hpp
│   │   ├── mode_demoter.hpp
│   │   └── watchdog_mgr.hpp
│   ├── config/
│   │   ├── mission_config.hpp
│   │   ├── config_loader.hpp
│   │   └── schema.hpp
│   └── util/
│       ├── crc32.hpp
│       ├── siphash.hpp
│       └── log.hpp
├── src/flight/                   # Parallel implementation tree
├── platforms/
│   ├── host/
│   │   ├── hal_host.cpp
│   │   ├── sim_bridge.cpp
│   │   ├── udp_io.cpp
│   │   └── main.cpp
│   └── rp2040/
│       ├── hal_rp2040.cpp
│       ├── drivers/
│       │   ├── bmi270.cpp
│       │   └── bmp388.cpp
│       ├── pico_sdk_import.cmake
│       ├── memmap.ld
│       └── main.cpp
├── sim/
│   ├── physics_3dof.cpp
│   ├── atmosphere.cpp
│   ├── thrust_curve.cpp
│   ├── sensor_models.cpp
│   ├── wind.cpp
│   ├── scenario_runner.cpp
│   ├── sim_main.cpp
│   ├── scenarios/                # YAML scenarios; one per FMEA row + nominals
│   │   ├── nominal.yaml
│   │   ├── imu_dropout_during_ascent.yaml
│   │   ├── imu_stuck.yaml
│   │   ├── baro_disagreement.yaml
│   │   ├── tilt_abort.yaml
│   │   ├── late_ignition.yaml
│   │   ├── deadline_miss.yaml
│   │   ├── config_crc_mismatch.yaml
│   │   ├── battery_low.yaml
│   │   ├── apogee_disagreement.yaml
│   │   ├── operator_abort_armed.yaml
│   │   ├── operator_abort_ascent.yaml
│   │   └── replay_attack.yaml
│   └── motors/
│       └── AT_H128W.eng
├── ground-station/
│   ├── backend/
│   │   ├── manage.py
│   │   ├── telemetry/
│   │   │   ├── listener.py
│   │   │   ├── decoder.py        # Generated
│   │   │   ├── consumers.py
│   │   │   ├── commander.py
│   │   │   ├── session.py
│   │   │   └── models.py
│   │   ├── api/
│   │   │   ├── views.py
│   │   │   └── serializers.py
│   │   └── settings.py
│   ├── frontend/
│   │   ├── src/
│   │   │   ├── App.tsx
│   │   │   ├── pages/
│   │   │   │   ├── Live.tsx
│   │   │   │   ├── Replay.tsx
│   │   │   │   ├── Config.tsx
│   │   │   │   └── Health.tsx
│   │   │   ├── components/
│   │   │   │   ├── StateBadge.tsx
│   │   │   │   ├── AltitudeChart.tsx
│   │   │   │   ├── AttitudeIndicator.tsx
│   │   │   │   ├── TiltGauge.tsx
│   │   │   │   ├── FaultPanel.tsx
│   │   │   │   ├── CommandPanel.tsx
│   │   │   │   └── TelemetryTable.tsx
│   │   │   ├── ws.ts
│   │   │   └── store.ts
│   │   ├── package.json
│   │   └── vite.config.ts
│   └── docker-compose.yml
├── tests/
│   ├── unit/
│   │   ├── test_fsm_transitions.cpp
│   │   ├── test_fsm_guards.cpp
│   │   ├── test_scheduler.cpp
│   │   ├── test_attitude_estimator.cpp
│   │   ├── test_altitude_estimator.cpp
│   │   ├── test_apogee_detector.cpp
│   │   ├── test_fault_monitor.cpp
│   │   ├── test_mode_demoter.cpp
│   │   ├── test_telemetry_codec.cpp
│   │   ├── test_crc.cpp
│   │   ├── test_siphash.cpp
│   │   └── test_config_validator.cpp
│   ├── integration/
│   │   ├── test_nominal_flight.cpp
│   │   ├── test_imu_dropout.cpp
│   │   ├── test_imu_stuck.cpp
│   │   ├── test_baro_disagreement.cpp
│   │   ├── test_tilt_abort.cpp
│   │   ├── test_late_ignition.cpp
│   │   ├── test_deadline_miss.cpp
│   │   ├── test_config_crc_mismatch.cpp
│   │   ├── test_battery_low.cpp
│   │   ├── test_apogee_disagreement.cpp
│   │   ├── test_operator_abort.cpp
│   │   └── test_replay_protection.cpp
│   └── fuzz/
│       └── fuzz_telemetry_decoder.cpp
├── config/
│   ├── default.yaml
│   └── missions/
│       ├── nominal_h_motor.yaml
│       ├── high_apogee.yaml
│       └── windy_day.yaml
├── tools/
│   ├── codegen/
│   │   └── gen_telemetry.py      # Reads schema, emits C++ + Python
│   ├── log_parser/
│   │   └── parse.py
│   ├── telemetry_replay/
│   │   └── replay.py
│   └── packet_inspector/
│       └── inspect.py
├── scripts/
│   ├── run_sim.sh
│   ├── flash_pico.sh
│   ├── plot_last_flight.py
│   └── ci_smoke.sh
└── .github/workflows/
    ├── ci.yml
    ├── embedded.yml
    └── deploy-docs.yml
```

---

## 4. Units, frames, and time

### Units

SI internally, everywhere. Operator UI may convert at the display boundary.

- Length: meters
- Time: microseconds (`int64_t`)
- Velocity: m/s
- Acceleration: m/s²
- Angle: radians (degrees only at the UI layer)
- Pressure: Pa
- Temperature: K
- Mass: kg
- Voltage: V

Constants name their unit: `kApogeeDebounceMs`, `kMaxTiltDeg`, `kBatteryMinV`.

### Frames

- **NED** — north-east-down, local tangent plane originating at the launch pad. The world frame.
- **Body** — x-forward (up the rocket axis), y-right, z-down. Right-handed FRD convention. IMU readings are native to this frame.
- **ECEF** — not used unless GPS is added.

Every vector and quaternion variable carries its frame:
- `a_body_mps2`, `w_body_radps`
- `v_ned_mps`, `p_ned_m`
- `q_body_from_ned`

### Time

- `t_mono_us` — monotonic microseconds since FC boot. Used for scheduling, timestamps, deadlines.
- `t_mission_us` — monotonic microseconds since liftoff. Negative before liftoff. Used in logs and telemetry for human reading.

No wall-clock in the flight loop. Ground station correlates wall-clock to received packet timestamps if needed.

---

## 5. Language and memory discipline

### Compiler flags (both host and target)

```
-std=c++20            (host)
-std=c++17            (target — Pico SDK)
-Wall -Wextra -Wpedantic -Werror
-Wconversion -Wshadow -Wnon-virtual-dtor -Wold-style-cast
-Wcast-align -Wunused -Woverloaded-virtual -Wnull-dereference
-Wdouble-promotion -Wformat=2
-fno-exceptions -fno-rtti
-ffunction-sections -fdata-sections
```

Target adds: `-mcpu=cortex-m0plus -mthumb -nostdlib++ -Os`.

Host sanitizer build adds: `-fsanitize=address,undefined -fno-omit-frame-pointer`.

### Memory rules

- All flight-layer containers are fixed-size: `etl::array`, `etl::vector<T, N>`, `etl::queue<T, N>`. Use the ETL (header-only embedded template library).
- No `std::string` in flight code. Use `etl::string<N>` or `std::string_view` against static literals.
- No `new`, no `delete`, no `malloc`. `flight_init()` may allocate; nothing after may.
- Linker wraps `malloc`/`calloc`/`realloc`/`free`; the wrappers `abort()` if the post-init flag is set.
- CI grep on the embedded `.elf`: `arm-none-eabi-nm flight.elf | grep -E '\bmalloc\b|\bfree\b'` must return empty from flight TU symbols.

### Error handling

```cpp
template <typename T, typename E>
class Result {
public:
  static Result ok(T value);
  static Result err(E error);
  bool is_ok() const;
  T const& value() const;       // precondition: is_ok()
  E const& error() const;       // precondition: !is_ok()
};
```

No exceptions cross any function boundary in flight code. HAL operations that can fail return `Result`.

---

## 6. Scheduler

Cooperative, fixed-rate, single-threaded. 1 kHz master tick. Tasks declare period and deadline; the scheduler runs each task when due and records jitter, max latency, and deadline misses.

```cpp
// include/flight/core/scheduler.hpp
struct Task {
  char const* name;
  uint32_t period_us;
  uint32_t deadline_us;
  void (*run)(int64_t t_mono_us);
};

struct TaskStats {
  uint64_t runs;
  uint64_t deadline_misses;
  uint32_t last_duration_us;
  uint32_t max_duration_us;
  int32_t  max_jitter_us;
};

class Scheduler {
public:
  void register_task(Task const&);
  void tick(int64_t t_mono_us);
  TaskStats const& stats(size_t i) const;
private:
  etl::array<Task, kMaxTasks> tasks_;
  etl::array<TaskStats, kMaxTasks> stats_;
  etl::array<int64_t, kMaxTasks> next_due_us_;
};
```

### Task table

| Task | Rate | Deadline | Responsibility |
|---|---|---|---|
| `imu_sample` | 200 Hz | 1.0 ms | SPI read of BMI270 (or sim IMU); push to estimator |
| `baro_sample` | 50 Hz | 2.0 ms | I²C read of BMP388 (or sim baro); push to estimator |
| `attitude_step` | 200 Hz | 1.0 ms | Madgwick update with latest IMU sample |
| `altitude_step` | 50 Hz | 1.0 ms | Complementary filter on baro + integrated accel |
| `fsm_step` | 100 Hz | 0.5 ms | Pure logic; no I/O |
| `fault_monitor` | 100 Hz | 0.5 ms | Evaluate all fault detectors |
| `telemetry_tx` | 10 Hz | 2.0 ms | Pack STATUS + NAV packets; tx |
| `imu_dump_tx` | 50 Hz | 1.0 ms | Only when armed/in-flight |
| `log_write` | 50 Hz | 3.0 ms | Append packets to flash log |
| `watchdog_kick` | 50 Hz | 0.1 ms | Pet hardware WDT |
| `health_stats` | 1 Hz | 5.0 ms | Pack scheduler stats into telemetry |

---

## 7. Watchdog design (three layers)

1. **Hardware watchdog.** RP2040 WDT (or STM32 IWDG). 100 ms timeout. Kicked from `watchdog_kick` task. If the main loop hangs, the chip resets.
2. **Task-deadline watchdog.** The scheduler tracks per-task deadlines. N consecutive misses on a critical task raises a fault flag (F-006).
3. **Link watchdog.** If no uplink heartbeat or downlink ACK has been seen in T seconds while in `Armed`, the FSM demotes to `Idle`. Post-ignition, link loss does not abort — flight is autonomous — but raises a fault flag for post-flight review.

---

## 8. Finite state machine

### 8.1 States

```
Boot → SelfTest → Idle ⇄ Armed → Ignition → PoweredAscent → Meco
                                                              ↓
                                                            Coast
                                                              ↓
                                                            Apogee (drogue deploy)
                                                              ↓
                                                            Descent
                                                              ↓
                                                            MainDeploy
                                                              ↓
                                                            Recovery
                                                              ↓
                                                            Safe (terminal)

Off-nominal: FaultMinor, FaultMajor, FaultCritical
```

### 8.2 Types

```cpp
enum class State : uint8_t {
  Boot, SelfTest, Idle, Armed, Ignition,
  PoweredAscent, Meco, Coast, Apogee,
  Descent, MainDeploy, Recovery, Safe,
  FaultMinor, FaultMajor, FaultCritical
};

enum class Event : uint8_t {
  Tick, OperatorArm, OperatorDisarm, OperatorIgnite, OperatorAbort,
  SelfTestPassed, SelfTestFailed,
  LiftoffDetected, MecoDetected, ApogeeDetected,
  MainDeployAlt, LandedDetected,
  FaultRaisedMinor, FaultRaisedMajor, FaultRaisedCritical,
  OperatorClearFault
};

struct Context {
  int64_t t_mono_us;
  int64_t t_mission_us;
  NavState nav;
  FaultFlags faults;
  MissionConfig const& cfg;
  CommandLatch& cmds;
};

using Guard  = bool (*)(Context const&);
using Action = void (*)(Context&);

struct Transition {
  State  from;
  Event  on;
  Guard  guard;   // nullptr ⇒ always passes
  Action action;  // nullptr ⇒ no-op
  State  to;
};

extern const etl::array<Transition, kNumTransitions> kTransitionTable;

class Fsm {
public:
  void step(Event e, Context& ctx);
  State current() const { return state_; }
private:
  State state_ = State::Boot;
};
```

### 8.3 Guards

- **arm_guard** — config CRC matches expected; self-test passed; battery > `cfg.safety.battery_min_v`; IMU and baro report stationary (variance below threshold for `cfg.safety.arm_requires_stationary_s` seconds); no active faults.
- **ignite_guard** — `state == Armed`; command nonce strictly > last accepted nonce; command timestamp within 5 s of FC clock.
- **liftoff_detector** — body-frame |a| > 2g for 200 ms AND altitude derivative > 1 m/s.
- **meco_detector** — body-frame |a| < 1.2g sustained 100 ms (free-fall plus drag).
- **apogee_detector** — TWO independent signals must agree within 500 ms:
  1. Baro-derived vertical velocity crosses zero (debounced).
  2. Integrated-accel vertical velocity crosses zero.
  If they disagree by more than 500 ms, raise F-011 (apogee disagreement, MINOR) and use the earlier of the two.
- **tilt_abort** — during `PoweredAscent`, estimated tilt from vertical > `cfg.mission.max_tilt_deg`. Raises F-004 / MAJOR.
- **main_deploy** — altitude_agl < `cfg.recovery.main_deploy_alt_m_agl`.
- **landed** — altitude_agl < `cfg.recovery.landed_threshold_m_agl` AND |a| < 1.5g for 2 s.

### 8.4 Mode demotion rule

A fault never advances the state machine forward. Once past `Ignition`, the only transitions allowed are forward through the recovery spine, or sideways into a `Fault*` state that itself routes back into the recovery spine. The transition table enforces this structurally.

---

## 9. Fault model (FMEA)

This table is the contract. Every row has a sim scenario and an integration test.

| ID | Fault | Detector | Severity | Action | Test |
|---|---|---|---|---|---|
| F-001 | IMU not responding | SPI/I²C read timeout, 3 consecutive | MAJOR | Demote to coast-and-recover if past ignition; refuse arm otherwise | `test_imu_dropout.cpp` |
| F-002 | IMU stuck (constant reading) | Variance < ε for N samples | MAJOR | Same as F-001 | `test_imu_stuck.cpp` |
| F-003 | Baro / IMU altitude disagreement | \|baro_alt − accel_int_alt\| > 50 m for 500 ms | MINOR | Log; refuse arm; in-flight use baro | `test_baro_disagreement.cpp` |
| F-004 | Tilt over limit during ascent | Estimated tilt > `cfg.mission.max_tilt_deg` | MAJOR | Force coast; await apogee logic for recovery | `test_tilt_abort.cpp` |
| F-005 | Late liftoff after ignite cmd | t > `cfg.mission.max_t_to_liftoff_ms` post-ignite | MAJOR | Abort, demote to idle, require operator clear | `test_late_ignition.cpp` |
| F-006 | Task deadline miss | Scheduler counter > `cfg.safety.task_deadline_miss_threshold` | MINOR → MAJOR escalation | Log; escalate on continued misses | `test_deadline_miss.cpp` |
| F-007 | Mission config CRC mismatch at boot | Computed CRC ≠ stored CRC | CRITICAL | Refuse to leave SelfTest | `test_config_crc_mismatch.cpp` |
| F-008 | Telemetry packet decode failure (rx) | CRC fail or length mismatch | per-packet | Drop, increment counter | `fuzz_telemetry_decoder.cpp` |
| F-009 | Operator abort received | CMD `ABORT` decoded with valid nonce | varies by state | Idle: no-op; Armed: disarm; ascent: force coast | `test_operator_abort.cpp` |
| F-010 | Battery undervoltage | ADC reading < `cfg.safety.battery_min_v` for 1 s | MAJOR pre-flight, MINOR in flight | Refuse arm pre-flight | `test_battery_low.cpp` |
| F-011 | Apogee detectors disagree | Baro-apogee vs accel-apogee > 500 ms apart | MINOR | Log; use earlier of the two | `test_apogee_disagreement.cpp` |
| F-012 | Uplink command replay | Nonce ≤ last seen, or stale timestamp | per-cmd | Drop, log, increment counter | `test_replay_protection.cpp` |

---

## 10. Mission configuration

### 10.1 Schema (example)

```yaml
# config/missions/nominal_h_motor.yaml
mission:
  name: "Nominal H-class flight"
  expected_apogee_m: 350
  max_tilt_deg: 30
  max_t_to_liftoff_ms: 3000

motor:
  designation: "AeroTech H128W"
  thrust_curve_file: "motors/AT_H128W.eng"

recovery:
  drogue_at_apogee: true
  main_deploy_alt_m_agl: 150
  landed_threshold_m_agl: 5

safety:
  arm_requires_stationary_s: 2
  battery_min_v: 7.2
  imu_dropout_max_consec: 3
  task_deadline_miss_threshold: 50

telemetry:
  downlink_rate_hz: 10
  imu_dump_rate_hz: 50
  ground_station_addr: "192.168.1.42:9000"
```

### 10.2 Validation rules

- Every field present, correct type, in range.
- Cross-field: `main_deploy_alt_m_agl > landed_threshold_m_agl`.
- Cross-field: `expected_apogee_m > main_deploy_alt_m_agl * 2`.
- CRC32 over the canonical serialized form (keys sorted, no whitespace).
- The computed CRC is reported in every `STATUS` telemetry packet.
- The ground station compares it to the CRC of the YAML the operator believes is loaded and raises a banner on mismatch.

---

## 11. Telemetry protocol

### 11.1 Wire format

Little-endian. All packets share this header and trailer:

```cpp
struct PacketHeader {
  uint16_t magic;     // 0xA5C3
  uint8_t  version;   // 1
  uint8_t  type;      // enum PacketType
  uint32_t seq;       // monotonic from FC boot
  int64_t  t_mono_us;
  uint16_t body_len;
  uint16_t flags;     // bit 0: in-flight, bit 1: fault-active, ...
} __attribute__((packed));

// body_len bytes of body

uint32_t crc32;       // over header + body
```

### 11.2 Packet types

**Downlink (FC → GS):**

| Type | Rate | Body fields |
|---|---|---|
| `STATUS` | 10 Hz | state, fault_flags, battery_v, config_crc, scheduler_summary |
| `NAV` | 20 Hz | altitude_agl_m, vertical_velocity_mps, q_body_from_ned, tilt_deg |
| `IMU` | 50 Hz (armed+) | a_body_mps2[3], w_body_radps[3], temperature_k |
| `EVENT` | on change | event_id, prev_state, new_state, payload — RELIABLE (re-sent until ACKed) |
| `LOG` | best-effort | severity, key, value |

**Uplink (GS → FC):**

| Type | Body fields |
|---|---|
| `CMD` | cmd_id (ARM/DISARM/IGNITE/ABORT/CLEAR_FAULT), nonce, t_ground_us, payload, mac32 |
| `HEARTBEAT` | session_id, nonce, mac32 |
| `ACK` | acked_seq |

### 11.3 Schema-driven codegen

`telemetry-schema.yaml` declares every packet type with field names, types, and units. `tools/codegen/gen_telemetry.py` reads it and emits:

- `include/flight/telemetry/packet.hpp` (C++ structs)
- `include/flight/telemetry/codec.hpp` and `src/flight/telemetry/codec.cpp` (C++ encode/decode)
- `ground-station/backend/telemetry/decoder.py` (Python decode)

Drift between sides is impossible because both come from the same source. Codegen runs in CMake (`cmake/codegen.cmake`) before any compilation.

### 11.4 Command authentication

Pre-shared 16-byte session key. Each command carries `(nonce, t_ground_us, payload, mac32)` where `mac32` is the low 32 bits of SipHash-2-4 over `(type, nonce, t_ground_us, payload)` keyed by the session key.

Acceptance:
1. `nonce > last_accepted_nonce`
2. `|t_ground_us − session_offset − t_mono_us| < 5 s`
3. `mac32` verifies

This is not authenticated encryption. Document it as "appropriate for a LAN-local hobby project; not suitable for actual flight." For real flight you would use a proper AEAD with key rotation.

---

## 12. SITL simulator

### 12.1 Lockstep time

The simulator owns time. The host HAL's `now_us()` returns `SimBridge::instance().now_us()`. The simulator advances physics, samples sensors, then calls `flight_tick()` an integer number of times, advancing the bridge's clock each call.

```cpp
// sim/sim_main.cpp (sketch)
while (!done) {
  physics.step(kSimDtUs);
  sensors.sample(physics.state(), &imu_meas, &baro_meas);
  sim_bridge.publish(imu_meas, baro_meas);
  for (int i = 0; i < kFcTicksPerSimStep; ++i) {
    flight_tick();
    sim_bridge.advance_fc_time(kFcTickUs);
  }
  if (realtime_mode) sleep_until_next_step();
}
```

**Two modes:**
- **Batch** — no wall-clock sleeping. CI uses this. A 60 s simulated flight runs in ~2 s. Deterministic: same seed produces byte-identical telemetry log.
- **Realtime** — sleeps to match wall-clock. Used for ground-station demos.

The determinism property is enforced by a CI test that runs `nominal.yaml` twice with the same seed and asserts the resulting `.bin` logs are identical.

### 12.2 Physics (planar 3-DOF)

State: `(x, z, theta, vx, vz, omega)` in NED (with y dropped — planar).

Forces:
- Thrust: along body axis, from interpolated motor curve (`.eng` file).
- Gravity: `-g_n` in NED.
- Drag: `Cd · 0.5 · ρ(altitude) · |v|² · A`, opposed to velocity.

Atmosphere: US Standard Atmosphere 1976 (pressure, density, temperature vs. altitude).

Wind: optional horizontal profile, configurable per scenario.

Integrator: RK4 at 1 ms.

Stretch (6-DOF, post-MVP): full quaternion attitude, aerodynamic moment coefficients, inertia tensor.

### 12.3 Sensor models

**IMU:**
- True body-frame `a` and `w` from physics.
- Add per-axis bias sampled once at sim start from `N(0, σ_bias²)`.
- Add per-sample white noise `N(0, σ_noise²)`.
- Quantize to int16.

**Baro:**
- True pressure from altitude via atmosphere model.
- Add white noise.
- Update at 50 Hz (sample-and-hold between).

**Fault injection** per scenario:
- `dropout` — return last value for `duration_s`.
- `stuck` — return constant value forever.
- `bias_spike` — add Nσ for `duration_s`.
- `disagree` — for dual-sensor configs, force one stream to drift.

### 12.4 Scenarios

Each scenario YAML fully specifies a test:

```yaml
# sim/scenarios/imu_dropout_during_ascent.yaml
name: imu_dropout_during_powered_ascent
seed: 42
duration_s: 90
mission_config: config/missions/nominal_h_motor.yaml
events:
  - { t: 2.0, op: operator_cmd, cmd: ARM }
  - { t: 3.0, op: operator_cmd, cmd: IGNITE }
  - { t: 4.5, op: inject_fault, target: imu, fault: dropout, duration_s: 1.0 }
expect:
  final_state: Recovery
  faults_raised: [F-001]
  events_present: [demotion_to_coast]
```

The scenario runner loads the YAML, drives the sim, and asserts on `expect`. Every FMEA row has a scenario file and a corresponding `tests/integration/test_*.cpp` that runs it.

---

## 13. Ground station

### 13.1 Backend

Django + Channels.

```
ground-station/backend/
├── manage.py
├── telemetry/
│   ├── listener.py        # asyncio UDP server; decodes; pushes to channel layer
│   ├── decoder.py         # GENERATED from telemetry-schema.yaml
│   ├── consumers.py       # WebSocket consumers; pushes JSON to browser
│   ├── commander.py       # Receives WS commands; signs; sends UDP uplink
│   ├── session.py         # Session keys, nonce tracking
│   └── models.py          # FlightSession, PacketLog (SQLite ok; Postgres for prod)
├── api/
│   ├── views.py           # REST: list flights, fetch log, fetch config CRC
│   └── serializers.py
└── settings.py
```

### 13.2 Frontend

React + Vite + TypeScript. Zustand for state. recharts for plots. Custom SVG for the attitude indicator.

Pages:

- **Live** — state badge (color-coded), altitude/velocity/accel time-series, attitude ADI, tilt gauge, fault panel, command panel, link health.
- **Replay** — file picker for `.bin` logs; scrub bar; same components as Live, driven by the file. Hosted as a static build under `docs/replay/` so it loads on the public docs site with a bundled sample log.
- **Config** — current FC-reported config CRC vs. expected CRC; big red banner on mismatch; mission YAML side-by-side viewer.
- **Health** — scheduler stats (per-task max jitter, deadline misses), packet rate, sequence gaps, uptime.

### 13.3 Command UX

- **ARM** — 3-second hold button. State must be `Idle`.
- **DISARM** — single click. State must be `Armed`.
- **IGNITE** — state must be `Armed`. 3-second hold, then a confirm modal showing mission name and expected apogee. Two-factor by physical action.
- **ABORT** — always one click, big red, top-right. Behavior depends on FSM state (see F-009).
- **CLEAR_FAULT** — only available when in a `Fault*` state and FSM is back at `Idle`. Requires operator confirmation.

### 13.4 Logs

The FC writes a binary log at 50 Hz to flash (or to a `.bin` file in SITL). Format is identical to telemetry wire format minus UDP framing. Post-flight the operator dumps over USB; the ground station ingests and exposes Replay.

`tools/log_parser/parse.py` loads `.bin` files and yields a `pandas.DataFrame` per packet type for analysis notebooks.

---

## 14. Build system

### 14.1 CMake options

- `-DFLIGHT_TARGET=host|rp2040` (default `host`)
- `-DFLIGHT_ENABLE_COVERAGE=ON|OFF`
- `-DFLIGHT_ENABLE_ASAN=ON|OFF` (host only)
- `-DFLIGHT_BUILD_TESTS=ON|OFF`
- `-DFLIGHT_BUILD_SIM=ON|OFF`

### 14.2 Targets

- `flight_core` — static lib, target-agnostic flight code (everything above the HAL line).
- `flight_hal_host` / `flight_hal_rp2040` — HAL implementations.
- `flight_sim` — the simulator executable (host only).
- `flight_fc` — the flight computer executable for the selected target.
- `flight_tests` — GoogleTest suite (host only).

### 14.3 Codegen step

`cmake/codegen.cmake` adds a custom command that runs `tools/codegen/gen_telemetry.py` whenever `telemetry-schema.yaml` changes, before any compilation depending on `packet.hpp` or `codec.hpp`.

### 14.4 Toolchain

`cmake/toolchain-arm-none-eabi.cmake` sets `arm-none-eabi-gcc`, target flags, and linker script `platforms/rp2040/memmap.ld`. The linker script reserves a `.flight_init_only` region for the heap so post-init allocation can be detected.

---

## 15. CI

### 15.1 Workflows

**`.github/workflows/ci.yml`**

| Job | Runs on | What it does |
|---|---|---|
| `host-build-test` | ubuntu-latest | Configure, build, run all unit + integration tests, upload gcov coverage |
| `host-sanitizers` | ubuntu-latest | Same with `-fsanitize=address,undefined` |
| `host-tidy` | ubuntu-latest | clang-tidy with the checks listed below |
| `embedded-build` | ubuntu-latest | Cross-compile for rp2040; assert `.elf` size; assert no malloc symbols in flight TUs |
| `fuzz-quick` | ubuntu-latest | 60 s libFuzzer run on the telemetry decoder |
| `determinism` | ubuntu-latest | Run `nominal.yaml` twice; diff resulting `.bin` logs; must be byte-identical |

**`.github/workflows/deploy-docs.yml`**
- Build MkDocs site.
- Build Vite frontend with `VITE_REPLAY_ONLY=1` and `--base=/flight-stack/replay/`.
- Copy frontend `dist/` into `docs/replay/`.
- Push `site/` to `gh-pages`.

### 15.2 clang-tidy checks (enabled)

```
bugprone-*, cert-*, cppcoreguidelines-*, performance-*, readability-*,
modernize-*, portability-*, misc-*
```

With these disabled (too noisy or wrong-shape for embedded):
```
-modernize-use-trailing-return-type,
-readability-magic-numbers,
-cppcoreguidelines-avoid-magic-numbers,
-cppcoreguidelines-pro-type-vararg
```

### 15.3 Quality gates (merge-blocking)

- All CI jobs green.
- ≥ 80% line coverage on `src/flight/` (excluding HAL platform code).
- 100% transition coverage in `kTransitionTable` (a unit test walks the table and asserts every row is hit).
- Zero clang-tidy violations.
- Zero ASan/UBSan findings.
- Embedded `.elf` size < 256 KB.
- No malloc symbols in embedded flight TUs.
- All FMEA rows F-001 through F-012 have passing tests.

---

## 16. Documentation site

MkDocs Material with these plugins:

- `mkdocs-material`
- `mkdocs-mermaid2-plugin` (FSM and architecture diagrams)
- `pymdown-extensions` (superfences, snippets, tabbed)

`mkdocs.yml` configures navigation matching the `docs/` tree. The site is auto-deployed to `gh-pages` on every push to `main`.

The Replay frontend is built as a static bundle and copied to `docs/replay/`. A sample `.bin` log is bundled so visitors can scrub through a recorded SITL flight directly on the public docs site — no local setup.

---

## 17. README structure

The README is the surface a reviewer sees in 90 seconds. In order:

1. One-line tagline.
2. Demo gif (≤ 4 MB, autoplay-friendly).
3. Badge row: CI, coverage, docs, license.
4. Architecture diagram (SVG, exported from the MkDocs Mermaid source).
5. "What this demonstrates" — bullet list mapping features to capabilities (FSM, fault injection, SITL, hardware port, replay).
6. Quickstart — three commands to build and run SITL + ground station.
7. Repo layout in a collapsed `<details>`.
8. Link to fault model and CI gates.
9. Hardware section with a photo of the RP2040 + sensors.
10. Links to docs site and writeups.

No paragraph longer than three lines. Treat it as a product README.

---

## 18. Definition of done

The project is "done" when:

1. `git clone && ./scripts/run_sim.sh` produces a flying simulated rocket and a live ground station in under one minute on a fresh Ubuntu box.
2. Every FMEA row has a passing integration test in CI.
3. The RP2040 binary builds in CI, fits within the size budget, and has no malloc references.
4. A real RP2040 board flashes with `./scripts/flash_pico.sh`, boots, runs self-test, and streams telemetry to the ground station over USB-CDC.
5. The docs site is live at `<user>.github.io/flight-stack` with the embedded Replay viewer working against the bundled sample log.
6. The README has a demo gif, green CI badges, and a coverage badge ≥ 80%.
7. `docs/safety/fault-model.md` is complete and every row links to its passing test.
8. `docs/architecture/units-and-frames.md`, `docs/architecture/fsm.md`, `docs/protocols/telemetry.md`, and `docs/safety/watchdogs.md` are written.

When all eight are true, ship it.