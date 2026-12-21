# controller-service-deployment Specification

## Purpose

Defines how the whole-body controller runs on the robot as the single shared-memory producer: which process is started, with what real-time scheduling and memory settings, who owns the shared-memory segment, and how it is ordered against the CAN units.

## Requirements

### Requirement: The DracoBip controller is the only shared-memory producer on the robot
The robot SHALL run exactly one controller unit, `dracobip-service.service`, which starts the DracoBip controller binary as the producer on the `mercury_robot_ipc` shared-memory segment. No other installed unit SHALL create or write that segment.

#### Scenario: Controller unit starts the DracoBip binary
- **WHEN** `dracobip-service.service` is started on the robot
- **THEN** the process running is the DracoBip controller binary, by default `/usr/local/bin/dracobip_service`, and it creates `/dev/shm/mercury_robot_ipc` with layout version 7

#### Scenario: Binary path is overridable without editing the unit body
- **WHEN** a systemd drop-in sets the controller binary path variable to another location
- **THEN** the unit starts the binary at that location and nothing else in the unit changes

#### Scenario: No Mercury producer remains installed
- **WHEN** the robot's installed units are listed after installation
- **THEN** no `mercury-controller.service` unit and no `mercury_controller` binary are present

### Requirement: Controller unit applies the dedicated-core real-time settings
The controller unit SHALL confine the service to CPU 1, grant it the capabilities needed for SCHED_FIFO scheduling and memory locking, and remove the memlock limit, so the controller's own CPU pinning, priority 84 and `mlockall` succeed.

#### Scenario: Service runs on the dedicated core with real-time privilege
- **WHEN** `dracobip-service.service` is running
- **THEN** its allowed CPU set is CPU 1 only, its control thread runs under SCHED_FIFO priority 84, and its memory lock limit is unlimited

#### Scenario: Other services stay off the controller core
- **WHEN** any other service managed by systemd starts on the robot
- **THEN** its CPU affinity excludes CPU 1 unless its own unit sets a CPU affinity

### Requirement: Controller unit owns the shared-memory segment lifecycle
The controller unit SHALL remove a stale `/dev/shm/mercury_robot_ipc` before the controller starts and after it stops, so that a consumer never attaches to a segment left by a previous run.

#### Scenario: Stale segment from a crashed run
- **GIVEN** `/dev/shm/mercury_robot_ipc` exists from a controller that did not shut down cleanly
- **WHEN** `dracobip-service.service` starts
- **THEN** the stale file is removed before the controller creates a fresh segment

#### Scenario: Segment removed after stop
- **WHEN** `dracobip-service.service` is stopped
- **THEN** `/dev/shm/mercury_robot_ipc` no longer exists

### Requirement: Controller unit starts after the CAN tuning units
The controller unit SHALL be ordered after `can-rt-tune.service`, and the CAN units SHALL be ordered before `dracobip-service.service`, so interrupt routing and the core map are in place before the controller's first tick.

#### Scenario: Boot ordering
- **WHEN** the robot boots with `can-interfaces.service`, `can-rt-tune.service` and `dracobip-service.service` enabled
- **THEN** `dracobip-service.service` becomes active only after `can-rt-tune.service` has completed

### Requirement: Kuavo builds without the DynaCoRE install and without a simulator
The Kuavo software SHALL configure and build on a machine that has no DynaCoRE headers or libraries installed, and SHALL contain no simulator of the robot; simulation is provided by the DracoBip repository.

#### Scenario: Clean machine build
- **GIVEN** a machine with no `/usr/local/include/DynaCoRE` directory and no `libdynacore_*` or `libMercury_*` libraries
- **WHEN** Kuavo is configured and built from a fresh build directory
- **THEN** the configure and build succeed and the produced binaries link no DynaCoRE or Mercury library

#### Scenario: Configuration file loading is unchanged
- **WHEN** `Robot` or a Kuavo tool starts with the existing `config/config.yaml`
- **THEN** every configuration value is read with the same result as before the change
