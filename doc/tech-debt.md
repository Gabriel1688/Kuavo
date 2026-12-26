# Tech debt

Known gaps between what the code does today and what the current robot or the target design needs.
One entry per item. Close an entry by moving it to the *Resolved* section with the commit that fixed it.

## Open

### TD-001 Motor numbering order does not match the controller joint-array order

**Logged:** 2026-12-17  **Status:** decided, not started  **Area:** Legged subsystem, SHM layout, DracoBip controller interface  **Severity:** high
(silent left/right swap if any layer assumes the other convention)

**The mismatch.** Three different orderings exist for the same 10 actuators and nothing in the code states
which one a given array follows.

| Layer | Order | Source |
|---|---|---|
| Hardware motor IDs (CAN) | **Right leg first**: R 1-5, then L 6-10, proximal to distal | current robot spec |
| DracoBip controller arrays (`jpos`, `jvel`, `torque`, `jtorque_cmd`, ...) | **Left leg first**: index 0-4 = lHipYaw..lAnkle, 5-9 = rHipYaw..rAnkle | `IJRR_WBLC_DracoBip/RobotSystems/DracoBip/DracoBip_Definition.h` |
| Kuavo SHM (`mercury_shm.h`) | Left group first, `MOTORS_PER_GROUP = 6`, `NUM_ACT_JOINT = 12` | `mercury_shm.h:31` (then `include/`, since 2026-12-23 fetched from Controller_Bip), `src/Robot.cpp:250` |
| Kuavo motor config and leg subsystem | **Assumes left leg first**: `base_id: 1`, `device_ids [1..6]` = left, `base_id: 7` = right; `Legged.cpp:26` sets the SHM group offset from `baseId == 1` | `config/config.yaml` `motor.legs`, `src/subsystems/Legged.cpp:20-38` |

Within a leg all three agree on proximal to distal: hip yaw, hip roll, hip pitch, knee, ankle
(`L_hip_y, L_hip_r, L_hip_p, L_knee_p, L_ankle_p`). The disagreement is only which leg comes first.

**Current state in the code.**
- `Legged.cpp:174` fills `joint_jpos[i]` from `motors[i]` in whatever order the motor list was constructed for
  that leg, with no explicit CAN-ID-to-index table. The left/right split is implied by which `Legged` instance
  writes which half of the array.
- The SHM arrays are still sized for the old 12-motor Mercury layout (6 per leg); the current robot has 10
  (5 per leg). `config/mercury_srlib.urdf` is the old 4-joint-per-leg model and matches neither.
- (Done 2026-12-26) `Robot.cpp` now sweeps `Motor::IDENTITY_REGISTERS` over the motors both legs actually hold, and the result gates dispatch (Controller_Bip tech_debt 5.4).
- The software side is therefore internally consistent at **left first**: config, `Legged`, SHM and the DracoBip
  controller all agree. The only odd one out is the robot's physical CAN numbering, which is right first.
  With the current wiring the code would treat motor IDs 1-5 (right leg) as the left leg.

**Risk.** A layer that indexes by motor ID (ID 1 = index 0) will put the right leg into the controller's left
slots and vice versa. The robot would still "work" in a symmetric standing test and fail only when the
controller commands an asymmetric motion, which makes this hard to catch late.

**Decision (2026-12-17): Option A.** Renumber the CAN IDs on the robot so the left leg comes first. This changes
one thing, on the hardware, and leaves every software layer in its current left-first convention. Option B is
kept below only as a record of the alternative that was considered; do not implement it.

**Plan.**

*Option A (chosen): renumber the CAN IDs on the robot so the left leg comes first.*

| Joint | Current CAN ID | New CAN ID |
|---|---|---|
| L_hip_y, L_hip_r, L_hip_p, L_knee_p, L_ankle_p | 6, 7, 8, 9, 10 | **1, 2, 3, 4, 5** |
| R_hip_y, R_hip_r, R_hip_p, R_knee_p, R_ankle_p | 1, 2, 3, 4, 5 | **6, 7, 8, 9, 10** |

1. Reassign each Damiao motor's CAN ID and master ID with the Damiao configuration tool, one motor at a time on
   the bench, and label each motor with its new ID. Keep the proximal-to-distal order within the leg.
2. Update `config/config.yaml` `motor.legs`: left `base_id: 1`, `device_ids: [1,2,3,4,5]`; right `base_id: 6`,
   `device_ids: [6,7,8,9,10]`; `motors_per_leg: 5`; `max_can_device: 6` (the left/right server split at
   `device_id < max_can_device`).
3. Update `mercury_shm.h`: `NUM_ACT_JOINT = 10`, `MOTORS_PER_GROUP = 5`, or derive both from
   `dracobip::num_act_joint` and `dracobip::num_leg_joint` so the two sides cannot drift.
4. Fix the hardcoded right-leg test in `Legged.cpp:26` (`baseId == 1`) to use the configured base IDs, so a
   future renumbering does not silently break the split again.
5. Record the new numbering in `doc/5dof_linefoot_commissioning_sop.md` and on the wiring diagram.

*Option B (rejected): map in software.*

1. Add one explicit table, e.g. `constexpr std::array<uint8_t, 10> kMotorIdByJointIndex`, in the leg subsystem
   header, documented as "controller joint index -> CAN motor ID", and use it everywhere the two meet
   (feedback fill in `Legged.cpp:174`, command fan-out, parameter queries in `Robot.cpp:250`, logging).
2. Same SHM resize as A.3.

*Also part of the plan:*

- Add a startup self-check that commands a small offset on one named joint and verifies the matching encoder
  moves, so the mapping is validated on the hardware, not by inspection.
- Replace `config/mercury_srlib.urdf` with the 5-DoF line-foot model in the same left-first, yaw-first joint
  order the controller uses.

**Related.** The Hunter reference stack (`hunter_bipedal_control`) uses a different per-leg chain (hip roll
before hip yaw), so its joint order must not be copied when porting; see the sim-to-sim notes in
`~/work/hunter_docker/README.md` on the robot VM.

### TD-002 RBDL URDF reader treats a link named `base_link` as the world

**Logged:** 2026-12-17  **Status:** decided 2026-12-18, rename rule (see Decision); the Mevita working URDF (`~/work/mevita/urdf/models`) was renamed to `torso_link` on 2026-12-17, the reader stays unchanged  **Area:** DracoBip controller model (`ExternalSource/rbdl/urdfreader.cc`), Kuavo URDF naming  **Severity:** high
(silent: the model loads, the legs are attached to the ground, every dynamics quantity is wrong)

**The problem.** `construct_model()` in the DracoBip RBDL fork has a hard-coded special case:

```cpp
if (urdf_parent->name != "base_link") {
  rbdl_parent_id = rbdl_model->GetBodyId (urdf_parent->name.c_str());
}
```

A joint whose parent link is literally called `base_link` is attached to body 0 (the world) instead of the
floating root body. For a floating-base URDF whose root link is `base_link`, the hip-yaw joints are bolted to
the ground, the floating base carries only the torso mass, and `InverseDynamics`, `CompositeRigidBodyAlgorithm`
and `CalcBodyToBaseCoordinates` all return wrong values with no warning. DracoBip never hit this because its
root link is named `torso`. The Kuavo naming convention (`base_link`, `L_hip1_link`, ...) hits it directly.

**Evidence.** `~/work/mevita/urdf/validation` (see its README): on `mevita_stl.urdf` RBDL reports a base
gravity force of 79 N for a 19.7 kg robot and disagrees with MuJoCo by up to 2 m in body positions; renaming
the root link to `torso_link` makes RBDL and MuJoCo agree to 1e-13 on positions, mass matrix, gravity forces
and foot Jacobians.

**Decision (2026-12-18): rename rule.** No URDF loaded by the DracoBip stack may have a link named `base_link`.
The root link is named `torso_link` for Mevita and for Kuavo; this supersedes the `base_link` root in the
Kuavo naming spec (links `L_hip1_link` ... `L_foot_link` are unchanged). The RBDL reader is not modified, so
the validation suite keeps targeting the controller's fork at its pinned commit. The rule is enforced, not
assumed: layer 1 of `~/work/mevita/urdf/validation` fails on a root named `base_link`, and layer 2 fails on
a child attached to body 0, so a violating URDF cannot pass the suite.

Follow-ups under this decision:
1. Apply the rename to the Mevita package copy `~/work/mevita/models` (currently still `base_link`) or drop
   that copy, so the two copies stop drifting.
2. Write the rule into `kuavo_urdf.md` (root link `torso_link`) and into the SolidWorks export notes in
   `hardware/mechanical/solidworks/README.md`, since the exporter defaults the root to `base_link`.
3. Keep the mesh file `base_link.STL` and the MJCF asset and site names as they are; only the link and body
   names matter to the reader.

**Fix, options considered.**
- (chosen) Rename the root link in the Kuavo URDF (`torso_link`), and keep `base_link` out of every URDF
  the DracoBip stack loads. Zero code change; the naming rule is enforced by the validation suite.
- (rejected) Remove the special case from `urdfreader.cc` (always `GetBodyId(parent)`; the root body is already created
  by `AppendBody` when the root link has an `<inertial>`). One-line change in the fork, fixes it for every
  URDF; rebuild and reinstall `libdynacore_rbdl`.

**Either way.** Run layer 2 of the validation project (`verify_rbdl`) on any new URDF before it is used by
the controller; its tree-attachment check catches this class of error.

### TD-004 400 Hz leg control on one CAN FD motor bus is unverified on hardware

**Logged:** 2026-12-22  **Status:** software done 2026-12-22 in OpenSpec change `one-tick-leg-control-canfd` (one leg tick for both `Legged` objects, FD single motor bus, IMU alone on `can1`, hardware-free rehearsal in plan 7.5); bench items 1 to 3 stay open until the HAT arrives on the Pi
(nothing is wrong today at 200 Hz on two classic buses; this records what the 400 Hz option assumes and has not measured)

**The option.** Leg control at 400 Hz (2.5 ms tick) with all 10 motors on `can0` / SPI0 as CAN FD, 1 Mbit/s
arbitration and 5 Mbit/s data phase, and the IMU alone on `can1` / SPI1 at classic 1 Mbit/s. Budget as
estimated on 2026-12-22 (not measured): 20 frames per tick at about 48 to 55 µs each is 1.0 to 1.1 ms of
wire, plus TX-ring refills and SPI handler rounds (0.15 to 0.3 ms) and motor turnaround (0.1 to 0.3 ms),
so the last reply lands 1.3 to 1.7 ms into the tick and 0.8 to 1.2 ms of slack remains. Bus utilisation
about 40 to 45 % on `can0`, 8 to 10 % on `can1`. The cost moves from the wire to SPI0: 8000 frames per
second, more than three times the plan's 2400 frames per second design point, and in FD mode every receive
object is about 76 bytes (64-byte payload slot plus header) instead of 22, so the 2 KiB object RAM holds
about 26 objects in total and the classic-mode ring sizes in `doc/spi_dma_settings.md` (rx 32, tx 16) do
not fit.

**Bench items that must pass before the option is believed.** All need the HAT and the robot harness.

1. Signal integrity at a 5 Mbit/s data phase with the HAT as the eleventh node. Ten motors on one harness at
   5 Mbit/s is already proven (Damiao PC tool run, confirmed 2026-12-22); what remains is the HAT's stub and
   transceiver: `ip -details -statistics link show can0` error counters stay at zero over a one-hour run with
   the real stub lengths, and the motors' feedback arrives with the BRS flag set.
2. Measured timing at 8000 frames per second on `can0`: last-reply latency per tick (send time in
   `setMitControl` versus `rx_ns` of the tenth reply), p99 and max over an hour, against the 1.3 to 1.7 ms
   estimate; and the SPI0 and GPIO interrupt rate on CPU 3 (`/proc/interrupts` deltas, `can-rx` and the
   IRQ thread CPU share), against the 20 % of the tick estimated for SPI wire time.
3. Transceiver rating of the Waveshare 2-CH CAN FD HAT Rev2.1 for the 5 Mbit/s data phase, from its
   datasheet, when the board arrives. The motor half is resolved: the fitted Damiao motors have run at a
   5 Mbit/s data phase (confirmed 2026-12-22); `can_br` is set per motor with Damiao's PC tool before the
   first hardware run.

**2026-12-23, change `leg-tick-controller-sync`:** the configuration-only fallback of the archived design
(D13: `can.buses[0].fd false` and `control.leg_hz 200` on the same wiring) is retired. The controller
publishes its compile-time 400 Hz and the legs refuse to enable on a rate mismatch, so CAN FD at 400 Hz
on `can0` is required, not preferred. If the bench items above show the 5 Mbit/s data phase is not viable,
the remedy is a controller rebuild at a lower rate together with `control.leg_hz`, not a config edit. The
IMU moves to 500 Hz on `can1` (1500 frames/s, 17 to 20 % load, 6 to 12 % of CPU 3 in SPI1 rounds).

**Software work the option implied, all implemented 2026-12-22 (kept as the record of what changed).**

- `SocketCanTransport` is classic only (`can_frame`, no `CAN_RAW_FD_FRAMES`); FD needs the FD frame
  struct, the socket option, the BRS flag on sent frames, and the link brought up with `fd on dbitrate
  5000000`. `DamiaoSimulator` needs the same change, and `vcan` needs MTU 72 for the hardware-free path.
- `ControlledSubsystemBase::Run` sleeps with `poll()` and a whole-millisecond timeout rounded up. At 5 ms
  it settles into a steady cadence; at 2.5 ms the timeout alternates between 2 and 3 ms and the interval
  wanders between about 2.3 and 3.0 ms, outside the SOP's 0.3 ms jitter spec. Replace with
  `clock_nanosleep(TIMER_ABSTIME)` or a `timerfd` before any 400 Hz run, whatever the bus layout.
- Thread layout, decided 2026-12-22: one scheduler tick (`ControlTick`, thread `legs`) calls the left then the
  right `Legged` step every period; the two `Legged` objects, their staging blocks and the SHM v7 layout stay.
  Rationale in the change's design.md (D1 to D3). Safety model (D10): a fault on the single motor bus disables
  both legs explicitly, accepted 2026-12-22. Fallback (D13): same wiring, classic 1 Mbit/s, 200 Hz, two keys. `txqueuelen 32` from the plan is required, because a full qdisc makes
  the transport's `write()` fail and that command is dropped, not delayed.
- The CANBed probe (`tools/canbed_probe`, MCP2515) is classic only and cannot capture an FD bus; in
  listen-only mode it stays silent, so it may remain on `can1` (IMU) but it is blind on `can0`.

## Resolved

### TD-003 srSimulator and the DynaCoRE build dependency (resolved 2026-12-21)

Kuavo carried the srLib simulator of the Mercury robot (`srSimulator/`, 767 files with vendored assimp and libpng), the srLib `src/LieGroup/` and `include/types.h`, five simulator-only files under `config/`, and through them a build-time dependency on the DynaCoRE install under `/usr/local`: the Robot target linked `Mercury_Controller` and `dynacore_utils` without using them, `src/Test1.hpp` included the old IJRR_WBLC `Configuration.h`, and the framework library linked `dynacore_yaml-cpp` for `Config.cpp`. `installation.md` installed the Mercury test producer as "the controller service".

Resolved by OpenSpec change `remove-srsimulator`: all of the above is deleted, `client_observer_t<T>` (the one Kuavo-authored piece in `types.h`) moved to `lib/motor/Common.h`, yaml-cpp 0.8.0 is fetched with `FetchContent` like the other dependencies, and Kuavo builds with no DynaCoRE install present. The robot's controller is `dracobip_service` from `../IJRR_WBLC_DracoBip`, started by `services/dracobip-service.service` with the dedicated-core settings carried over from the retired `mercury-controller.service`; `tools/mercury_controller` stays as the bench producer for `test_shm_lifecycle` and is never installed on the robot. Simulation lives only in DracoBip (MuJoCo plant mode over the same v7 segment).
