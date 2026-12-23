# Spec Delta

## MODIFIED Requirements

### Requirement: Leg rate is configured and paced on the absolute clock
The leg tick rate SHALL be read from `control.leg_hz` in the robot configuration, default 400, accepted in the range 100 to 1000, and the tick SHALL be paced with `clock_nanosleep` on `CLOCK_MONOTONIC` with `TIMER_ABSTIME` on grid points that are whole multiples of the period, so the achieved period equals the configured period on average, does not alternate between whole-millisecond values, and the phase of the tick is set by the clock rather than by when the thread started.

#### Scenario: Default rate
- **WHEN** `config.yaml` has no `control.leg_hz` key
- **THEN** the leg tick runs at 400 Hz and the startup log states the period in microseconds

#### Scenario: Rate out of range is refused
- **WHEN** `control.leg_hz` is set to 50 or to 2000
- **THEN** configuration loading fails with a message naming the key and the accepted range, and the Robot does not start

#### Scenario: Achieved period matches the configured one
- **WHEN** the tick runs for 60 seconds at 400 Hz on an idle machine
- **THEN** the mean interval between tick starts is within 1 percent of 2500 microseconds and no interval pattern of alternating 2 and 3 millisecond values appears

#### Scenario: Wake times lie on the grid
- **WHEN** the tick is started at an arbitrary moment
- **THEN** every scheduled wake time is a whole multiple of the period on `CLOCK_MONOTONIC`, and two ticks started at different moments schedule the same wake times

### Requirement: Tick timing is observable
The scheduler SHALL count tick overruns and record the worst lateness, and each leg's staging block SHALL carry that leg's step duration and the tick interval, so that an overrun can be attributed to a leg.

#### Scenario: Per-leg duration in the staging block
- **WHEN** a tick completes
- **THEN** each leg's `controller_duration_us` holds the duration of that leg's own step and `controller_interval_us` holds the time since the previous tick start

#### Scenario: Late tick re-bases and never double-steps
- **WHEN** a tick starts more than one period after its scheduled time
- **THEN** the missed slot is skipped, the next deadline is the next grid point after the late start, the overrun counter increments once, and the motors receive one burst, not two

#### Scenario: Rate mismatch with the controller
- **WHEN** the legs attach to a controller whose published rate differs from `control.leg_hz`
- **THEN** one error naming both rates is logged, the tick runs at `control.leg_hz`, and the legs cannot be enabled until the rates agree

#### Scenario: Overruns are reported once per second
- **WHEN** a tick starts later than its scheduled time
- **THEN** the overrun counter increments, the worst lateness is kept, and the per-second timing log line reports both
