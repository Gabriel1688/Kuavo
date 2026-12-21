# Tasks

## 1. Baseline before any deletion

- [x] 1.1 Record the baseline: from a fresh build directory, configure and build the current tree, run `Robot --help` (or its usage path) and `DamiaoMotorTest --config config/config.yaml` far enough to print the loaded configuration summary, and save the console output and `ldd` of `Robot` and `DamiaoMotorTest` under `/tmp/claude-1000/s/712483588633/scratchpad/baseline/`; verify the saved files exist and name every linked `libdynacore_*` and `libMercury_*` library.

## 2. Remove srSimulator and its leftovers (design D1)

- [x] 2.1 `git rm -r srSimulator src/LieGroup include/types.h config/SIM_sr_sim_setting.yaml config/mercury_srlib.urdf config/ESTIMATOR_com_state.yaml config/ESTIMATOR_simple_average.yaml config/Configuration.h`; verify `git ls-files | grep -ciE 'srSimulator|LieGroup|types\.h|SIM_sr|srlib|ESTIMATOR_|config/Configuration\.h'` prints 0 and `config/config.yaml` is still tracked; move the Kuavo-authored `client_observer_t<T>` struct from the deleted `include/types.h` into `lib/motor/Common.h` (its only consumer) and verify `lib/motor` compiles.
- [x] 2.2 In `CMakeLists.txt` remove `add_subdirectory(srSimulator)`, the commented `add_subdirectory(src/LieGroup)` and the commented `Mercury_Dyn_environment` sources; verify `grep -n 'srSimulator\|LieGroup\|Mercury_Dyn' CMakeLists.txt` prints nothing.

## 3. Cut the DynaCoRE dependency from the Robot target (design D2)

- [x] 3.1 In `CMakeLists.txt` drop `Mercury_Controller` and `dynacore_utils` from the Robot target's link list and `/usr/local/include/DynaCoRE` from its include directories; delete `src/Test1.hpp` and `src/Test1.cpp` (dead DynaCoRE `Test` port, unused) from the tree, the Robot target and the include in `src/Robot.cpp`; verify `grep -rn 'DynaCoRE\|Mercury_Controller\|dynacore_utils\|Configuration.h' CMakeLists.txt src include` prints nothing.
- [x] 3.2 In `lib/CMakeLists.txt` remove `/usr/local/include/DynaCoRE` from the framework include directories; verify `grep -n DynaCoRE lib/CMakeLists.txt` prints nothing.

## 4. Replace dynacore_yaml-cpp with fetched yaml-cpp 0.8.0 (design D3)

- [x] 4.1 In `lib/CMakeLists.txt` add a `FetchContent_Declare(yaml-cpp URL https://github.com/jbeder/yaml-cpp/archive/refs/tags/0.8.0.tar.gz)` block next to the json fetch, set `YAML_CPP_BUILD_TOOLS`, `YAML_CPP_BUILD_CONTRIB` and `YAML_CPP_BUILD_TESTS` to OFF as cache internals before `FetchContent_MakeAvailable(yaml-cpp)`, and replace `dynacore_yaml-cpp` in the framework link list with `yaml-cpp::yaml-cpp`; verify a fresh configure prints the yaml-cpp fetch and `grep -n dynacore lib/CMakeLists.txt` prints nothing.
- [x] 4.2 In `lib/common/Config.cpp` change the include to `<yaml-cpp/yaml.h>` and delete the `namespace YAML = dynacore_YAML;` alias; verify `grep -rn 'dynacore' lib src include tools` prints nothing and the framework library compiles.
- [x] 4.3 Rebuild `Robot` and `DamiaoMotorTest`, rerun the configuration summary step of task 1.1 with the committed `config/config.yaml`, and diff the loaded values against the baseline; verify the diff is empty apart from timestamps and paths.

## 5. Retire the Mercury producer (design D6, D7)

- [x] 5.1 `git rm services/mercury-controller services/mercury-controller.service`; keep `tools/mercury_controller.cpp` and its target, adding a comment on the target that it is the bench producer for `test_shm_lifecycle` and is never installed on the robot; verify `grep -rn 'mercury-controller' services CMakeLists.txt` prints nothing, `test_shm_lifecycle` still finds `./mercury_controller`, and every tool target builds.
- [x] 5.2 Update `services/can-interfaces.service` and `services/can-rt-tune.service` so their `Before=` lines name `dracobip-service.service` instead of `mercury-controller.service`, and correct the comment in `services/system.conf.d/50-kuavo-cpuaffinity.conf`; verify `grep -rn 'mercury-controller' services` prints nothing.

## 6. Add dracobip-service.service (design D4, D5; spec controller-service-deployment)

- [x] 6.1 Create `services/dracobip-service.service` with: `Description`, `After=network.target can-rt-tune.service`, `Type=simple`, `Environment="DRACOBIP_SERVICE=/usr/local/bin/dracobip_service"`, `ExecStart=${DRACOBIP_SERVICE}`, the `ExecStartPre` and `ExecStopPost` lines that remove `/dev/shm/mercury_robot_ipc` if present, `Restart=on-failure`, `RestartSec=2`, `CPUAffinity=1`, `LimitMEMLOCK=infinity`, `AmbientCapabilities=CAP_SYS_NICE CAP_IPC_LOCK`, journal output, `WantedBy=multi-user.target`, and the section 6 core-map comment carried over from the retired unit; verify `systemd-analyze verify services/dracobip-service.service` reports no error other than the binary being absent on the development VM.
- [x] 6.2 Exercise the unit on the development VM as a user service with `DRACOBIP_SERVICE` pointed at `../IJRR_WBLC_DracoBip/build/dracobip_service`. Done 2026-12-21 with two dev-VM-only overrides, both recorded in `doc/installation.md`: `AmbientCapabilities=` cleared (a user manager cannot grant them; left in, the unit fails with `status=218/CAPABILITIES`) and the controller run inside a private `/dev/shm` (`unshare -Urm`), because this VM still runs the old root-owned `mercury-controller.service` holding the real segment. Verified: the unit's main process is `dracobip_service` itself (the `sh -c exec` indirection works), its affinity is CPU 1, the segment exists while running and is gone after `stop` with no process left; SCHED_FIFO was refused as expected (`CLS TS`, DracoBip tech debt 4f.5). `shm_inspect` in the same namespace reported `version 6`, 6656 bytes: the binaries in `../IJRR_WBLC_DracoBip/build` (built 2026-12-20 12:57) predate that repository's v7 commit 869d447 (23:13), so the v7 check was repeated after the user removed the old root service and DracoBip was rebuilt (2026-12-21 12:27): on the real `/dev/shm`, `shm_inspect` reports `version 7, 10 joints, control_freq_hz 400, layout 3008 bytes`, lifecycle RUNNING with a live heartbeat, and the controller unlinks the segment on SIGINT.
## 7. Documentation

- [x] 7.1 Rewrite `doc/installation.md`: a prerequisites section stating that DracoBip is built and installed (`make install`) on the robot first and that Kuavo's own build needs nothing from it; a first step that disables and removes `mercury-controller.service`, `/usr/local/bin/mercury_controller` and `/usr/local/bin/mercury-controller` on a robot that has them; installation of `dracobip-service.service`, the CAN units and the CPU-affinity drop-in; the `DRACOBIP_SERVICE` override via drop-in; status, journal and restart commands; verify every command in the document is spelled against the files that now exist in `services/` and no `mercury` string remains.
- [x] 7.2 Add a resolved entry to `doc/tech-debt.md` recording the removal of srSimulator and the DynaCoRE build dependency, the yaml-cpp source, and the producer handoff, dated and pointing at this change; verify the entry sits under `## Resolved` and the "(none yet)" placeholder is gone.

## 8. Integration check (spec scenario "Clean machine build")

- [x] 8.1 Prove the clean-machine build without sudo (hiding `/usr/local/include/DynaCoRE` and the libraries needs root, and no container with a toolchain is available): configure and build from a new empty build directory, then verify `ldd` of every produced executable lists no `libdynacore_*`, `libMercury_*` or `/usr/local` library, `readelf -d` NEEDED of `Kuavo` names only system libraries, `grep -c 'DynaCoRE\|dynacore' <build>/compile_commands.json` prints 0, and no compiler dependency file (`*.d`) under the build directory names any header under `/usr/local` (the compiler records every header it actually opened, so this is the clean-machine proof).
- [x] 8.2 Run `openspec validate remove-srsimulator --strict`; verify it passes, and record in the design's Risks section which clean-machine method task 8.1 used.

## Workflow follow-up

- In `../IJRR_WBLC_DracoBip`: decide whether its `dracobip-service.service` is deleted or marked dev-only, and reword task 1.1 of `controller-kuavo-interface` from "SHM_VERSION 6" to the v7 state that already holds.
- Archive this change after the clean-machine build is accepted.
