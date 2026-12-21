# Design

## Context

See proposal.md, Why. Current state that shapes the approach:

- `CMakeLists.txt` adds `srSimulator` as a subdirectory and links the Robot target against `framework`, `Mercury_Controller`, `dynacore_utils` and `rt`, with `/usr/local/include/DynaCoRE` as a public include directory. No Kuavo source references a Mercury or DynaCoRE symbol; `src/Test1.hpp` includes `<Configuration.h>`, which resolves to the old IJRR_WBLC install's header and uses nothing from it.
- `lib/CMakeLists.txt` fetches libwebsockets, Eigen and nlohmann json with `FetchContent`; the root fetches spdlog the same way. The framework library links `dynacore_yaml-cpp`, used only by `lib/common/Config.cpp` (`LoadFile`, `Node`, `IsSequence`, `as<std::string|int|double|bool>`, errors caught as `std::exception`).
- `src/LieGroup/` and `include/types.h` are srLib sources; `add_subdirectory(src/LieGroup)` is already commented out. Five files under `config/` are read only by `srSimulator/Systems/Mercury` through hard-coded `/home/gabriel_wang/...` paths.
- `services/mercury-controller.service` starts the Mercury test producer with the dedicated-core settings of the CAN-over-SPI plan section 6 (CPU 1, SCHED_FIFO 84, memlock, SYS_NICE and IPC_LOCK, stale segment cleanup). `can-interfaces.service` and `can-rt-tune.service` order themselves `Before=` it; the CPU-affinity drop-in comment names it.
- DracoBip's `make install` places `dracobip_service` in `/usr/local/bin`; its configuration path is compiled in (`THIS_COM`), so the service needs no working directory. DracoBip reads `Kuavo/include/mercury_shm.h` (v7) through `KUAVO_INCLUDE_DIR`.
- The repository has no test runner (`ctest`); verification is by configure, build, `ldd` and a run of the existing tools.

Diagram style: lightweight C4-inspired, ASCII, container and deployment level only, as used throughout the planning conversation. Component and code levels add nothing here.

### Containers and deployment, before

```
  Development VM / robot
  +--------------------------------------------------------------------------+
  |  DynaCoRE install (/usr/local)          Kuavo build tree                  |
  |  +-----------------------------+        +------------------------------+ |
  |  | libMercury_Controller.so    |<-link--| Robot (executable)           | |
  |  | libdynacore_utils.so        |<-link--|   src/, lib/framework        | |
  |  | libdynacore_yaml-cpp.so     |<-link--| framework (library)          | |
  |  | libdynacore_urdf/param..    |<-link--| simulation_mercury (srSim)   | |
  |  | include/DynaCoRE/*.hpp      |<-incl--|   srSimulator/, config/SIM_* | |
  |  +-----------------------------+        | mercury_controller (tool)    | |
  |                                          +------------------------------+ |
  |  systemd: mercury-controller.service --> mercury_controller               |
  |           can-interfaces, can-rt-tune  Before= mercury-controller.service |
  +--------------------------------------------------------------------------+
```

### Containers and deployment, after (topology B)

```
  Robot (Pi, PREEMPT_RT)
  +--------------------------------------------------------------------------+
  |  systemd                                                                 |
  |   can-interfaces.service -> can-rt-tune.service -> dracobip-service      |
  |   system.conf.d: CPUAffinity=0 2 3 (everything but the controller)       |
  |                                                                          |
  |  +------------------------+   /dev/shm/mercury_robot_ipc   +-----------+ |
  |  | dracobip_service       |<------ layout v7 ------------->| Robot     | |
  |  | (IJRR_WBLC_DracoBip,   |  cmd, heartbeat, estimate  --> | (Kuavo)   | |
  |  |  /usr/local/bin)       |  imu, motor_a, motor_b     <-- |           | |
  |  | CPU 1, FIFO 84, mlock  |                                +-----+-----+ |
  |  +------------------------+                                      | CAN   |
  |     unit: Kuavo/services/dracobip-service.service                v       |
  |                                                    Damiao motors x10, IMU|
  +--------------------------------------------------------------------------+

  Build-time coupling, after:
    IJRR_WBLC_DracoBip  --KUAVO_INCLUDE_DIR-->  Kuavo/include/mercury_shm.h
    Kuavo               --FetchContent------->  spdlog, Eigen, json,
                                                libwebsockets, yaml-cpp 0.8.0
    Kuavo               --nothing------------>  DynaCoRE install

  Simulation (unchanged, lives in DracoBip only):
    dracobip_service <--SHM v7--> simulation_dracobiped_mujoco --shm
```

- Boundaries: Kuavo owns the hardware side (`Robot`, CAN units, the deployment units, the shared-memory header); DracoBip owns the controller process and the simulator.
- Responsibilities: `dracobip-service.service` is the only producer on the segment and owns its cleanup; `Robot` is the only consumer that drives hardware.
- Key relationship: the header is the contract and lives in Kuavo; DracoBip compiles against it, never copies it.
- Assumption: the Pi image provides network access at configure time, as the four existing fetched dependencies already require.
- Open question: none that affects this change; see Open Questions for deferred items.

## Goals / Non-Goals

**Goals:**
- Kuavo configures and builds from a clean machine with no DynaCoRE install, no simulator sources and no Mercury artifacts.
- The dependency pattern stays uniform: every third-party library is fetched at configure time with a pinned version.
- The real-time deployment knowledge of the retired unit is preserved in the new unit, byte for byte where it still applies.
- No behavioural change for `Robot`, the tools, or `config/config.yaml` parsing.

**Non-Goals:**
- Installing either repository on the Pi, or exercising the unit on real hardware.
- Any change to the shared-memory layout, to `Robot`, or to the DracoBip repository (its dev-only unit and the stale task wording are follow-ups there).
- Replacing the other fetched dependencies or changing how `config.yaml` is structured.
- Keeping any part of srSimulator for reference; the DracoBip repository's history holds the srLib reference runs.

## Decisions

**D1. Delete the simulator and its leftovers in one commit, not in stages.**
`srSimulator/`, `src/LieGroup/`, `include/types.h` and the five `config/` files have one consumer, each other. Removing them piecemeal would leave the build broken in between. One Kuavo-authored piece hid inside `include/types.h`: the `client_observer_t<T>` callback struct used by `lib/motor` (found during apply on 2026-12-21, the include was by relative path and escaped the first search); it moves to `lib/motor/Common.h`, its only consumer chain, and nothing else from the srLib header is referenced. Alternative considered: keep `src/LieGroup` as a general Lie-group utility. Rejected: it depends on `include/types.h` from srLib, nothing in Kuavo uses it, and DracoBip carries its own kinematics.

**D2. Strip the Robot target to what it uses: `framework` and `rt`.**
`Mercury_Controller` and `dynacore_utils` are linked but unreferenced; the DynaCoRE include directory serves only `Config.cpp` (replaced by D3) and `src/Test1.{hpp,cpp}`, which turned out during apply (2026-12-21) to be a dead port of DynaCoRE's `Test` base class: it includes DynaCoRE's `wrap_eigen.hpp`, `DataManager.hpp` and `Controller.hpp`, and no Kuavo code uses the class (Robot.cpp only included the header). Both files are deleted rather than patched. Proof is the clean-machine build and `ldd` on the binaries. Alternative: keep the include directory "in case". Rejected: it is the last path by which an accidental dependency could return.

**D3. yaml-cpp 0.8.0 through `FetchContent`, aliased exactly like the other dependencies.**
`Config.cpp` changes two lines: `#include <yaml-cpp/yaml.h>` and the removal of `namespace YAML = dynacore_YAML;`. `YAML_CPP_BUILD_TOOLS`, `YAML_CPP_BUILD_CONTRIB` and `YAML_CPP_BUILD_TESTS` are set OFF before `FetchContent_MakeAvailable`, and the framework links the `yaml-cpp::yaml-cpp` target. Alternatives: the system package (adds the first distribution prerequisite and ties the version to the Pi's distribution) or `find_package` with a fetch fallback (two code paths to keep correct). Rejected for the reasons recorded in the planning conversation on 2026-12-21: uniformity and a self-contained Pi build.

**D4. The controller unit lives in `Kuavo/services` and is named `dracobip-service.service`.**
Kuavo already owns every other unit of the robot's core map (CAN units, CPU-affinity drop-ins); the unit is part of that single design. The name matches the dev-only file in the DracoBip repository so operators meet one name. The path is an `Environment="DRACOBIP_SERVICE=/usr/local/bin/dracobip_service"` line and `ExecStart=/bin/sh -c 'exec "$DRACOBIP_SERVICE"'`, so a drop-in can relocate it without a wrapper script. systemd refuses a variable as the program itself (only arguments are expanded; `systemd-analyze verify` on systemd 257 reports the literal `${DRACOBIP_SERVICE}` as not executable), which is why the retired unit carried a wrapper; the shell `exec` gives the same override without a second file, and the service's main process is still the controller binary. The wrapper pattern of the retired unit is not carried over: the DracoBip binary takes its settings from its own compiled-in configuration, so the wrapper would have nothing to translate. Alternative: `kuavo-controller.service`. Rejected by the user on 2026-12-21.

**D5. Carry the real-time settings over unchanged.**
`CPUAffinity=1`, `LimitMEMLOCK=infinity`, `AmbientCapabilities=CAP_SYS_NICE CAP_IPC_LOCK`, the `ExecStartPre`/`ExecStopPost` removal of `/dev/shm/mercury_robot_ipc`, `After=network.target can-rt-tune.service`, `Restart=on-failure`, journal output. `NoNewPrivileges=` is not set, because it would block the ambient capabilities the controller needs for SCHED_FIFO. The controller pins and raises its own thread, so the unit grants but does not itself set the priority. DracoBip's tech debt 4f.5 records that SCHED_FIFO was refused on the development VM for lack of `rtprio`; the unit's capabilities are the fix on the robot.

**D6. Retire the Mercury producer's unit and wrapper; keep the tool for the bench.**
Two producers on one segment is the failure the retired unit's cleanup lines exist to prevent, so nothing may start `mercury_controller` on the robot: the unit and wrapper go and `doc/installation.md` never installs the tool. The tool itself stays because `tools/test_shm_lifecycle.cpp` forks it as the producer for the SIGTERM, kill -9 and restart scenarios (found during apply on 2026-12-21; the user chose to keep it over retargeting the test to DracoBip's `shm_test_producer` or deleting the test). Its CMake target carries a comment stating the bench-only rule. The consumer-side tests `test_shm_lifecycle`, `test_scheduling`, `test_canbus_faults` and `test_socketcan_transport` stay.

**D7. Update the sibling units by name only.**
`can-interfaces.service` and `can-rt-tune.service` change `Before=Kuavo.service mercury-controller.service` to name `dracobip-service.service`; the CPU-affinity drop-in comment is corrected. No other unit content changes.

## Risks / Trade-offs

- [yaml-cpp 0.8.0 parses a value differently from the vendored 0.5.3] → The API surface is scalar reads and one sequence check; the mitigation is a run of `Robot` and `DamiaoMotorTest` against the committed `config/config.yaml` with the logged configuration summary compared before and after.
- [A DynaCoRE dependency survives through the stale `cmake-build-debug` cache] → Verification builds in a fresh directory, and `compile_commands.json` is grepped for `DynaCoRE` and `dynacore`.
- [The development VM still has the DynaCoRE install, so a missing-dependency bug stays hidden] → Moving the install aside needs root, which the VM user lacks, so the proof used (2026-12-21) is the compiler's own record: no dependency file (`*.d`) of the fresh build names a header under `/usr/local`, `compile_commands.json` has no DynaCoRE path, and `ldd`/`readelf -d` of every executable show only system libraries. That is equivalent to a clean machine for headers and libraries alike.
- [The `/bin/sh -c 'exec ...'` indirection hides the binary from `systemd-analyze verify`, so a wrong default path is only found at start] → The unit is exercised with the variable pointed at a real binary (task 6.2); the installation document's status step checks `systemctl status` shows the controller binary as the main process.
- [A robot that already has `mercury-controller.service` installed gets two producers] → The installation document's first step disables and removes the old unit; the new unit's `ExecStartPre` cleanup would otherwise delete a live segment of the other producer.
- [History and reference value of srSimulator lost] → Git history keeps it; DracoBip stores the accepted srLib reference logs under `Simulator/ResultData/reference/`.

## Migration Plan

1. Build Kuavo from a fresh directory on the development VM with the DynaCoRE install hidden; run the existing tools.
2. On the robot, when deployment starts (separate change): `systemctl disable --now mercury-controller`, remove `/usr/local/bin/mercury_controller` and `/usr/local/bin/mercury-controller` and the old unit file; build and `make install` DracoBip; install `dracobip-service.service`, the updated CAN units and the drop-in; `daemon-reload`, enable.
3. Rollback: `git revert` of the single commit restores the sources and the old unit; the robot keeps running whatever unit is installed, since nothing in this change touches `Robot` or the segment layout.

## Open Questions

- Whether DracoBip deletes its own `dracobip-service.service` or marks it dev-only, and the "SHM_VERSION 6" wording in its task 1.1: both are DracoBip-side follow-ups that do not affect this change.
- The exact Pi distribution and its systemd version: only matters for the `${VAR}` expansion note above, and is checked at deployment.
