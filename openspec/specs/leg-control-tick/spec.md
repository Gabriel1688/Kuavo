# leg-control-tick Specification

## Purpose

Defines how the leg subsystems are scheduled: one real-time tick at a configured rate drives both legs in a fixed order with absolute-time pacing, so the controller receives both legs' samples from the same tick and the bus sees one deterministic burst per tick.

## Requirements

### Requirement: One tick drives both legs
The robot SHALL run both leg subsystems from one real-time scheduler thread that calls each leg's periodic control step once per tick, left leg first and then right leg, with no second leg thread.

#### Scenario: Both legs step once per tick in order
- **WHEN** the Robot runs with both legs attached to the leg tick
- **THEN** each tick runs the left leg's periodic step to completion, then the right leg's, and `ps -T` shows one `legs` thread and no `left` or `right` thread

#### Scenario: Both staging blocks advance together
- **WHEN** the leg tick runs
- **THEN** `motor_group_a_stage` and `motor_group_b_stage` publish within the same tick, and the two `sequence` counters differ by at most one at any moment

#### Scenario: A paused leg is skipped, the other still steps
- **WHEN** one leg subsystem is paused
- **THEN** the tick skips that leg's periodic step and still runs the other leg's step every tick

### Requirement: Leg rate is configured and paced on the absolute clock
The leg tick rate SHALL be read from `control.leg_hz` in the robot configuration, default 400, accepted in the range 100 to 1000, and the tick SHALL be paced with `clock_nanosleep` on `CLOCK_MONOTONIC` with `TIMER_ABSTIME`, so the achieved period equals the configured period on average and does not alternate between whole-millisecond values.

#### Scenario: Default rate
- **WHEN** `config.yaml` has no `control.leg_hz` key
- **THEN** the leg tick runs at 400 Hz and the startup log states the period in microseconds

#### Scenario: Rate out of range is refused
- **WHEN** `control.leg_hz` is set to 50 or to 2000
- **THEN** configuration loading fails with a message naming the key and the accepted range, and the Robot does not start

#### Scenario: Achieved period matches the configured one
- **WHEN** the tick runs for 60 seconds at 400 Hz on an idle machine
- **THEN** the mean interval between tick starts is within 1 percent of 2500 microseconds and no interval pattern of alternating 2 and 3 millisecond values appears

### Requirement: Tick timing is observable
The scheduler SHALL count tick overruns and record the worst lateness, and each leg's staging block SHALL carry that leg's step duration and the tick interval, so that an overrun can be attributed to a leg.

#### Scenario: Per-leg duration in the staging block
- **WHEN** a tick completes
- **THEN** each leg's `controller_duration_us` holds the duration of that leg's own step and `controller_interval_us` holds the time since the previous tick start

#### Scenario: Late tick re-bases and never double-steps
- **WHEN** a tick starts more than one period after its scheduled time
- **THEN** the missed slot is skipped, the next deadline is one period after the late start, the overrun counter increments once, and the motors receive one burst, not two

#### Scenario: Rate mismatch with the controller
- **WHEN** the legs attach to a controller whose published rate differs from `control.leg_hz`
- **THEN** one warning naming both rates is logged and the tick runs at `control.leg_hz`

#### Scenario: Overruns are reported once per second
- **WHEN** a tick starts later than its scheduled time
- **THEN** the overrun counter increments, the worst lateness is kept, and the per-second timing log line reports both
