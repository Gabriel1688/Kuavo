# Proposal

## Why

Kuavo still carries the srLib simulator of the Mercury robot (`srSimulator/`, 767 tracked files with vendored assimp and libpng) and, through it, a build-time dependency on the DynaCoRE install under `/usr/local`: the Robot target links the retired `Mercury_Controller` library, the framework library links `dynacore_yaml-cpp`, and `installation.md` installs a Mercury test tool as "the controller service". None of this reflects the robot as it runs today. The decision taken on 2026-12-21 is topology B: the robot runs the DracoBip controller (`dracobip_service` from `../IJRR_WBLC_DracoBip`) as the shared-memory producer and Kuavo's `Robot` as the hardware side, simulation stays in DracoBip's MuJoCo plant mode, and the shared-memory layout stays at v7 with `Kuavo/include/mercury_shm.h` as its single source. Kuavo must therefore build with no simulator and no DynaCoRE install present, and its services must start the real controller.

## What Changes

- **Remove srSimulator**: delete `srSimulator/`, its vendored third-party sources, `src/LieGroup/`, `include/types.h`, and the five configuration files only the simulator read (`config/SIM_sr_sim_setting.yaml`, `config/mercury_srlib.urdf`, `config/ESTIMATOR_com_state.yaml`, `config/ESTIMATOR_simple_average.yaml`, `config/Configuration.h`). `config/config.yaml` is untouched.
- **Cut the DynaCoRE dependency**: drop `add_subdirectory(srSimulator)`, the commented Mercury environment sources, the `Mercury_Controller` and `dynacore_utils` links and the `/usr/local/include/DynaCoRE` include directory from the Robot target; remove the unused `#include <Configuration.h>` from `src/Test1.hpp`. After this Kuavo configures and builds on a machine with no DynaCoRE install.
- **Replace dynacore_yaml-cpp with yaml-cpp 0.8.0** fetched with `FetchContent`, the pattern the repository already uses for spdlog, Eigen, nlohmann json and libwebsockets. `lib/common/Config.cpp` switches its include and namespace alias; the API it uses (`LoadFile`, `Node`, `IsSequence`, `as<T>`) is unchanged.
- **Retire mercury-controller.service**: delete the unit and the `services/mercury-controller` wrapper. The `tools/mercury_controller` target stays as a bench-only test producer (it is the child process of `test_shm_lifecycle`), marked in its CMake target as never to be installed on the robot, where `dracobip_service` is the only producer.
- **Add dracobip-service.service to Kuavo/services**: the unit that starts `/usr/local/bin/dracobip_service` on the robot, carrying over the real-time settings of the retired unit: CPU 1 affinity, SCHED_FIFO 84 by capability, unlimited memlock, SYS_NICE and IPC_LOCK capabilities, removal of a stale `/dev/shm/mercury_robot_ipc` before start and after stop, ordering after `can-rt-tune.service`. The binary path is overridable through an `Environment=` line. `can-interfaces.service`, `can-rt-tune.service` and the CPU-affinity drop-in comment are updated to name the new unit.
- **Rewrite `doc/installation.md`** around the new unit, stating that DracoBip is built and installed on the robot first and that Kuavo's own build needs nothing from it.
- **BREAKING**: a robot that still has `mercury-controller.service` installed must disable and remove it before installing `dracobip-service.service`; the two are both producers on the same segment.

## Capabilities

### New Capabilities
- `controller-service-deployment`: how the whole-body controller runs on the robot as the shared-memory producer: which binary, its real-time scheduling and memory settings, ownership and cleanup of the shared-memory segment, and start ordering against the CAN units.

### Modified Capabilities
<!-- none: the project has no existing specs -->

## Impact

- **Code removed**: `srSimulator/` (including `assimp/`, `libpng/`, `srDyn/`, `LieGroup/`, `common/`, `srSysGenerator/`, `srTerrain/`, `Renderer/`, `srg/`, `Systems/Mercury/`), `src/LieGroup/`, `include/types.h`, five files under `config/`, `services/mercury-controller`, `services/mercury-controller.service`.
- **Code changed**: `CMakeLists.txt`, `lib/CMakeLists.txt`, `tools/CMakeLists.txt`, `lib/common/Config.cpp`, `src/Test1.hpp`, `services/can-interfaces.service`, `services/can-rt-tune.service`, `services/system.conf.d/50-kuavo-cpuaffinity.conf`, `doc/installation.md`.
- **Code added**: `services/dracobip-service.service`.
- **Dependencies**: `dynacore_yaml-cpp`, `Mercury_Controller`, `dynacore_utils` and the DynaCoRE headers are no longer needed to build Kuavo; yaml-cpp 0.8.0 is fetched at configure time like the other four dependencies. The coupling between the repositories becomes one-directional: DracoBip reads `Kuavo/include/mercury_shm.h` through its `KUAVO_INCLUDE_DIR`; Kuavo reads nothing from DracoBip.
- **Runtime**: on the robot, `dracobip_service` (installed by DracoBip's `make install`) is the only shared-memory producer. `DamiaoSimulator` and `ImuSimulator` stay as bench tools for the CAN path; they do not touch the segment. `mercury_controller` stays as the bench producer for `test_shm_lifecycle` and is never installed on the robot.
- **Not in this change**: deploying either repository to the Pi, TD-001 motor renumbering, the stage 3 gate items (`enabled[k] = 0` semantics, emergency stop), and two DracoBip-side follow-ups: its own `dracobip-service.service` becomes dev-only or is deleted, and task 1.1 of its `controller-kuavo-interface` change still says "SHM_VERSION 6" although both repositories are at v7.
