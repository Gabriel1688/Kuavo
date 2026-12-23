# Spec Delta

## Purpose

Defines the per-tick contract between the leg tick and the controller over shared memory: when the tick publishes and signals, how a command is tied to the frame it was computed from, what the robot refuses, and where the layout header comes from, so that the two 400 Hz loops hold a fixed phase and every deviation is countable.

## ADDED Requirements

### Requirement: The tick signals frame readiness once per tick
After both leg staging blocks have been published in a tick, the robot SHALL record the tick's grid time and its actual wake time in the shared-memory header, increment the header's tick counter exactly once, and wake any process waiting on that counter. No other thread of the robot SHALL touch the counter or the wake.

#### Scenario: Counter advances by one per tick
- **WHEN** the robot runs with both legs attached for 60 seconds at 400 Hz
- **THEN** the header's tick counter increases by exactly one per tick and ends within the overrun count of 24000

#### Scenario: Counter advances after both legs published
- **WHEN** a reader observes the tick counter change
- **THEN** both leg staging blocks already carry a sequence one higher than at the previous counter value

#### Scenario: Grid time and wake time are recorded
- **WHEN** a tick completes
- **THEN** the header's grid time is a multiple of the period on `CLOCK_MONOTONIC`, the wake time is at or after it, and the difference is the tick's lateness plus its sample-and-publish time

#### Scenario: Wake can be disabled by configuration
- **WHEN** `control.wake_controller` is false
- **THEN** the counter and the timestamps are still written every tick and no wake is issued

#### Scenario: Missing IMU sample does not delay the signal
- **WHEN** the IMU reader has published nothing for a tick
- **THEN** the tick still records, increments and wakes at its normal time

### Requirement: Each leg samples before it dispatches
Each leg's periodic step SHALL sample its motors and publish its staging block before it reads the command and dispatches to the bus, so that the published frame does not depend on the current tick's dispatch.

#### Scenario: Frame precedes dispatch
- **WHEN** a tick runs with the legs enabled
- **THEN** the leg staging blocks' timestamps precede the first command frame of that tick on the bus

#### Scenario: Frame carries the previous exchange
- **WHEN** motor replies to the previous tick's commands have all arrived before the grid point
- **THEN** the staging block published at the grid point holds those replies and the reply mask has every motor's bit set

### Requirement: Dispatch is tied to the frame it was computed from
Each leg staging block SHALL carry the controller command sequence the leg dispatched in that tick, 0 when it dispatched nothing, and a per-motor mask of which motors replied since the previous dispatch. The leg SHALL count, per second, commands dispatched twice, commands skipped, commands whose frame tag is older than the previous tick, and ticks with an incomplete reply mask.

#### Scenario: Steady state is one command per tick
- **WHEN** the controller publishes one command per tick for 60 seconds
- **THEN** the applied command sequence in each staging block increases by exactly one per tick and the per-second log reports zero repeats, zero skips and zero late commands

#### Scenario: Late controller is counted
- **WHEN** the controller is stopped with SIGSTOP for 100 milliseconds and resumed
- **THEN** the legs report repeated command sequences for the stopped interval, the existing heartbeat timeout disables the motors, and after resume the counters stop increasing

#### Scenario: Partial exchange is visible
- **WHEN** one motor's reply arrives after the grid point
- **THEN** that tick's reply mask has the motor's bit clear and the per-second log counts one incomplete exchange

### Requirement: Legs refuse to enable on a rate mismatch
The robot SHALL compare the controller's published control rate with `control.leg_hz` at attach time and, when they differ, SHALL log an error naming both values and keep both legs from enabling; staging, heartbeat observation and the tick itself continue.

#### Scenario: Matching rates
- **WHEN** the controller publishes 400 and `control.leg_hz` is 400
- **THEN** the legs can be enabled and no rate message is logged

#### Scenario: Mismatched rates
- **WHEN** the controller publishes 400 and `control.leg_hz` is 200
- **THEN** an error naming 400 and 200 is logged once, an enable request leaves both legs disabled, and the staging blocks keep publishing

### Requirement: The layout header has one owner
The robot SHALL build against the shared-memory layout header fetched from the controller repository at a pinned revision, and SHALL carry no copy of that header in its own tree.

#### Scenario: Pinned header
- **WHEN** Kuavo is configured with CMake
- **THEN** the layout header is fetched from the controller repository at the revision named in the build file, and no `mercury_shm.h` exists under `include/`

#### Scenario: Layout version check
- **WHEN** the robot attaches to a segment whose version differs from the fetched header's
- **THEN** the attach is refused with a message naming both versions, as today
