# 20 Linked devices, fusors and actuator groups

Status: **draft for JB's review**, spec version `0.1`, 2027-01-02 (JB, thread "Draft LinkedDevice and sensor fusion spec"), revised the same day with JB's answers (§10). Spec only: nothing here is built yet. Builds on specs [02](02_Actions.md) (actions, `A_MAP`, `A_FN`), [03](03_Tasks_and_Execution.md) (executor), [04](04_Devices_and_Ports.md) (devices, complex nodes), [05](05_Worldview.md) (worldview, processors, source selection, sensor health), [08](08_Robot_and_Flight.md) (flight control unit, pause and resume §3.1b) and [16](16_Device_Discovery_and_Bench.md) (bench mode, timeouts).

## 1. Scope

Closed-loop control today has no common form (checked at spatial-3d b89b9131):

* Every actuator is an `Actuator`. Open-loop ones (motor, LED, gimbal, camera) write their port in `Apply`. Sensor-checked ones (latch, sling hook) read their own port or a sibling sensor. The only real closed loop is the flight control unit, whose cascade runs in `Update` every tick (spec 08 §2.3).
* The `fcu` reads 13 worldview fields through a state source that `RobotController` wires by hand to the node named `fcu` (spec 08 §2.1). No other device can say which fields it needs, or report "target reached" except through its own `Apply` reply.
* A task can close a loop around any actuator with a behaviour that repeats an action until a condition holds, or with a parametric action (`A_FN`, spec 02 §6) whose argument is recomputed from worldview fields each tick. Either runs at one action per tick, only while the task is active.
* Everything runs at the tick rate; there are no threads in core or the platforms.

This spec adds three algorithms and the two forms each takes (JB 2027-01-02):

| Algorithm | What it does | World-loop form (stage A) | Device form (stage B) |
|---|---|---|---|
| **Loop controller** | setpoint + feedback + limits → actuator command | `ControlProcessor` (§4.1) | `LinkedDevice` (§5.1) |
| **Fusor** | several measurements of one quantity → one estimate | `FusionProcessor` (§4.2) | `FusedSensor` (§5.2) |
| **Group sync** | one group command → commands for actuators that must act together | `GroupProcessor` (§4.3) | `ActuatorGroup` (§5.3) |

It also adds **sample batches** (§6): a fast sensor moves every sample since the last update into the world, so the worldview gets the curve and not only the value at update time.

Order (JB): each algorithm is first verified in the world-loop form, as an available processor working on world fields, and only then added as a complex device type for uses where higher rates are needed. The same algorithm object is used in both forms (§3), so what was verified in stage A is what runs in stage B.

## 2. Terms

* **World loop**: the robot controller's tick (spec 08 §3.1): sample sensors, update the worldview, run the executor, `Update` the actuators. Its rate is the platform step (8 ms in the Webots worlds).
* **Fast loop**: a control step that a device runs at its own `rate_hz`, between or inside world ticks (§5.4).
* **Setpoint**: what the loop should reach. It comes from a task (an action, or a target field).
* **Feedback**: the measured value the loop compares with the setpoint.
* **Reference value**: the latest estimate a fusor keeps inside itself, which other devices read directly without going through the worldview (JB).
* **Linked actuator group**: actuators that must act in sync toward one shared result, such as a drone's four rotors, instead of each optimising its own value (JB).

## 3. Algorithm interfaces

All three are plain classes: no ports, no worldview, no clock of their own. Each form (processor or device) feeds them and moves their outputs. They live in `MRS::Control` and are created by name from an `AlgorithmRegistry`, as processors are from the `ProcessorRegistry` (spec 05 §5.5), so a program can add its own.

```cpp
namespace MRS::Control {
  using Vec = std::vector<double>;     // small, fixed per algorithm instance

  struct Limits {                      // per output channel
    Vec min, max;                      // saturation
    Vec rate;                          // max change per second; empty: none
  };

  // ---- loop controller ----------------------------------------------------------------
  struct LoopInput {
    Vec setpoint;                      // n_sp values
    Vec feedback;                      // n_fb values
    Vec feedback_rate;                 // optional: derivative of the feedback, if measured (gyro)
    Limits limits;                     // on the output
    double dt;                         // s since the last step
  };
  struct LoopOutput {
    Vec command;                       // n_out values, already clamped to limits
    bool saturated = false;            // a channel hit a limit (anti-windup is the algorithm's job)
    double error = 0;                  // a norm of setpoint - feedback, for "reached"
  };
  class ILoopController {
  public:
    virtual ~ILoopController() = default;
    virtual std::size_t Setpoints() const = 0;
    virtual std::size_t Feedbacks() const = 0;
    virtual std::size_t Outputs() const = 0;
    virtual LoopOutput Step(const LoopInput& in) = 0;
    virtual void Reset() = 0;                           // clear integrators and history
    virtual Vec HoldSetpoint(const Vec& feedback) const = 0;  // the setpoint that holds where it is
  };

  // ---- fusor ----------------------------------------------------------------------------
  struct Measurement {
    std::string source;                // child sensor or field source
    double stamp;
    Vec value;
    Vec variance;                      // empty: the fusor's configured default for that source
  };
  struct Estimate {
    double stamp;
    Vec value;
    Vec variance;
    bool valid = false;
    std::vector<std::string> used;     // sources that contributed since the last estimate
  };
  class IFusor {
  public:
    virtual ~IFusor() = default;
    virtual void Add(const Measurement& m) = 0;         // in stamp order per source
    virtual Estimate At(double t) = 0;                  // predicted to t when the algorithm can
    virtual void Reset() = 0;
  };

  // ---- group sync -----------------------------------------------------------------------
  struct MemberState {
    bool available = true;
    Vec feedback;                      // optional, such as measured rotor speed
    Limits limits;                     // the member's own K limits
  };
  struct GroupOutput {
    std::vector<Vec> commands;         // one per member, all for the same instant
    bool saturated = false;
    Vec achieved;                      // the group command the clamped outputs really give
  };
  class IGroupSync {
  public:
    virtual ~IGroupSync() = default;
    virtual std::size_t Axes() const = 0;               // size of the group command
    virtual std::size_t Members() const = 0;
    virtual GroupOutput Step(const Vec& command, const std::vector<MemberState>& members, double dt) = 0;
    // What the group does when a member is unavailable: a reduced mix, or nothing (then the
    // group is unavailable). Default: nothing.
    virtual bool CanDegrade(const std::vector<MemberState>& members) const { return false; }
  };
}
```

Version 0.1 algorithms:

| Registry key | Kind | Notes |
|---|---|---|
| `pid` | loop | per channel: P, I (clamped, frozen while saturated), D on the feedback (or on `feedback_rate` when given), output low-pass. Parameters `kp`, `ki`, `kd`, `i_max`, `d_tau`, per channel |
| `cascade` | loop | two loops in series, outer output = inner setpoint; each stage any loop key. The fcu's attitude stage (spec 08 §2.3 step 5) is `pid` with `kd` on the gyro rate |
| `complementary` | fusor | one fast source integrated (gyro) corrected toward one slow source (accelerometer/attitude), `tau` s. The IMU case (§7.2) |
| `weighted` | fusor | inverse-variance mean of the fresh sources, each with a `max_age`; invalid when none is fresh |
| `alpha_beta` | fusor | the `KinematicsEstimator` filter (spec 05 §5.3) as a fusor, so it can take more than one position source |
| `mixer` | group | a fixed matrix `M` (members × axes), command = `M · u`. Saturation: scale the lower-priority axes first (`priority`, default the axis order), then clamp, and report `achieved`. The quadrotor mixer of spec 08 §2.3 step 6 is a `mixer` with 4 axes (thrust, roll, pitch, yaw) |
| `lockstep` | group | every member gets the same command, limited to what the slowest member can do this step (`rate` limits), so they stay together: a pair of drive wheels, a gantry's two motors |

Algorithms are deterministic: the same inputs in the same order give the same outputs. That is what lets §8 compare the two forms sample by sample.

## 4. Stage A: processors on world fields

Each algorithm gets a generic processor that reads world fields and writes world fields. They are normal processors of spec 05 §5: they declare `Needs`, `Provides` and `Offers`, are ordered by the chain, pruned when their inputs are missing, and listed in the catalog so the self model knows what they provide. A program adds the instances it needs through the `ProcessorRegistry` (spec 05 §5.5), each with its parameters (§4.4).

### 4.1 `ControlProcessor`

| | |
|---|---|
| Needs | `setpoint` field(s), `feedback` field(s), optional `feedback_rate` field(s) |
| Provides | `ctl.<name>.u` (the command; components `u0…` or named by `outputs`), `ctl.<name>.error`, `ctl.<name>.saturated`, `ctl.<name>.reached` |
| Runs | in `Tick`, once per update, with `dt` = time since its last step |

* The setpoint is any field path, most often a task's target field (spec 05 §4.3), so a task sets it by binding its target as it does today.
* **Driving the actuator.** The processor does not dispatch. A behaviour drives the actuator with a parametric action that reads the command: `A_FN A_MOT F_1` with `F_1: F_L 1 1 0 ctl.wheel_l.u/`. The task ends on `C_W`/condition `ctl.wheel_l.reached`. So stage A needs no new action or executor rule.
* **Only while the task or behaviour runs** (JB 2027-01-02). There is no standing binding between a processor and an actuator. Once the endpoint is reached and the task ends, what the actuator does next is its driver's job, as for any action today: hold the last command, stop, or its class's `OnTaskWithdrawn` rule. The same holds in stage B (§5.1).
* `reached`: TRUE when `error ≤ tol` for `dwell` s (parameters, defaults 0 and 0, i.e. immediately). It is a predicate like `airborne`, so conditions can use it.
* If a needed field is missing or stale, the outputs are invalidated and the integrators reset; the `A_FN` then fails the task with `MISSING_FIELD` (spec 02 §6), the existing behaviour.
* Known limits, which are why stage B exists: one command per tick; only while a task runs its `A_FN`; feedback is at least one tick old when it is used (sampled, processed, then dispatched in step 4 and written in step 5).

### 4.2 `FusionProcessor`

| | |
|---|---|
| Subscriptions / Needs | the views or fields of its `inputs` (each with a source name) |
| Offers | `<field>`/`fused`, where `<field>` is the quantity it estimates (`att`, `pose.enu`, …) |
| Provides | `fuse.<name>.value`, `.variance`, `.used` (the sources that contributed), `.stamp` |

* The raw inputs stay in the worldview as they are today, each under its own source (spec 05 §5.1). The fused value is offered as one more source, `fused`. This is JB's "the world gets the raw data from each, and the fused value".
* **Routing is the reader's choice** (JB 2027-01-02). The default source orders do not change: `fused` ranks where the robot's source order puts it, and after the named sources when the order does not name it (spec 05 §5.1). A controller that wants the fused value reads it explicitly, from `fuse.<name>.value` or by naming the `fused` source; a linked device whose feedback is a fused sensor reads the fused value by default (§5.1).
* A field that is **provided** rather than offered today (`att`, `rate.body`) has to become offered before it can be fused. §7.2 lists that change for the IMU.
* `Process` adds a `Measurement` per view in stamp order, so batches (§6) feed the fusor every sample, not one per tick. `Tick` writes `At(t)`.

### 4.3 `GroupProcessor`

| | |
|---|---|
| Needs | the group command fields (`axes`, such as `ctl.att.u` or `target.thrust`…), optional member feedback fields |
| Provides | `grp.<name>.<member>` (one command per member), `grp.<name>.saturated`, `grp.<name>.achieved` |

* Members are driven together by **one** `A_MAP` of `A_FN` entries, one per member: `A_MAP m_fl A_1 m_fr A_2 m_rl A_3 m_rr A_4/` with `A_1: A_FN A_MOT F_1/`, `F_1: F_L 1 1 0 grp.rotors.m_fl/`, and so on. `A_MAP` already dispatches every entry in the same tick (spec 02 §5), so members never see commands from different steps.
* Member availability comes from the self model: a member that is unavailable makes the group's outputs invalid unless the algorithm `CanDegrade`.

### 4.4 Parameters and state (no new record kind)

JB 2027-01-02: loops, fusors and groups are processors, so they get **no record kind of their own**. Records stay with the world and the tasks.

* **Stage A instances** are created by the program through the `ProcessorRegistry` (spec 05 §5.5), with a `Params` set (the same key/value form as device parameters), for example name `ctl.wheel_l`, algorithm `pid`, `setpoint target.wheel_l feedback wheel.l.speed kp 0.8 ki 2 min -20 max 20`. The exact registry call is fixed with the first implementation. The registry's catalog lists them, so the self model knows their fields.
* **Stage B instances** are device nodes, so their parameters are ordinary `D` record parameters (§5.5).
* **State lives in world fields.** Each processor writes only the values of the current step (`ctl.<name>.*`, `fuse.<name>.*`, `grp.<name>.*`); their time series give the history. Internal state (integrators, filter history) is recomputed from the stream and is not recorded.
* **Recording only when it cannot be recalculated.** A value that a restart cannot recompute from the sensors, such as a calibrated gyro bias or a learned hover-thrust offset, MAY be kept: as a device parameter when it is fixed per airframe, or as a journal entry (spec 08 §7) when it must survive a battery swap. Nothing else from a processor is recorded.

## 5. Stage B: complex device types

Each algorithm gets a `ComplexDevice` subclass that owns its children and runs the algorithm itself, at its own rate, without the worldview in the loop. Stage B for an algorithm starts only after its stage A form passed the comparison of §8.

### 5.1 `LinkedDevice` (`linked.<key>`)

A complex device made of a **feedback** child (a sensor, a `FusedSensor`, or several sensors), an **output** child (an actuator or an `ActuatorGroup`) and a loop controller.

```cpp
// Its own node is dispatched as one actuator: the block builder adds it to the actuator block.
class LinkedDevice : public ComplexDevice {
public:
  // What tasks see: one actuator with the setpoint action codes in its capabilities.
  ActionStatus Apply(const Action& a, double t);   // stores the setpoint; DONE or RUNNING (below)
  void Update(double t);                           // runs the due fast steps (§5.4)
  void ControlStep(double t);                      // read feedback -> Step -> write the output child
  void OnPause(double t);  void OnResume(double t);
  bool HandlesPause() const { return true; }
  void Safe(double t);     void OnTimeout(double t);  void OnTaskWithdrawn(double t);
  // For other devices in the tree (a group above, a second loop): the latest LoopOutput.
  const Control::LoopOutput& Last() const;
};
```

* **To tasks it is one actuator.** Its capability is the setpoint action (`A_MOT` for a wheel speed loop, `A_GMB` for a gimbal angle loop, or an extension code, spec 02 §4.6). Its children are hidden from dispatch (§5.6).
* **Feedback selection** (JB 2027-01-02). The `feedback` parameter names the feedback child. When that child is a `FusedSensor`, the default feedback is its fused value. When the child returns several values (a channel list, §5.7), `feedback` names the channel: `feedback imu.rate`; a child with several channels and no channel named is a build error.
* **After the endpoint.** The fast loop runs while the task or behaviour that set the setpoint is active. When the task ends, the linked device's driver decides what follows (by default it keeps holding the last setpoint, as the fcu does between tasks); no task-level binding keeps it running.
* **Reply.** `report accept` (default): `DONE` when the setpoint is stored, as the fcu does for position setpoints. `report reached`: `RUNNING` until `error ≤ tol` for `dwell` s, then `DONE`; `FAILED` with `TIMEOUT` after `reach_timeout` s if set.
* **One reader of the sensor.** The sensor block does not sample a linked device's feedback child. The device samples it in each fast step, uses the newest sample, and passes **every** sample up as a batch (§6) at the next world update. The world sees the same data it saw in stage A, and the two loops never compete for samples.
* **Output to the world.** It also writes its state as views, so stage-A conditions keep working: `V_LOOP` (new, §6.3) with the command, error and saturated flag, read by a `LoopStateProcessor` that writes the same `ctl.<name>.*` fields as §4.1. A task that waited on `ctl.wheel_l.reached` in stage A works unchanged in stage B.

### 5.2 `FusedSensor` (`fusor.<key>`)

A complex device whose children are sensors measuring one quantity.

* It samples its children and adds each sample to its fusor. It keeps the **reference value**, `Reference(t)` → `Estimate`, which a `LinkedDevice` in the same tree reads directly (parameter `feedback <fusor name>`), at fast-loop speed. The fused value is the default feedback; a raw child can still be named as a channel (`feedback att_fusor.imu`).
* At each world update it passes up **both** the raw views of every child (their normal codes, as batches) and the fused estimate as `V_FUS` (new, §6.3: quantity path in `text`, value and variance in the slots). A generic `FusedViewProcessor` offers `V_FUS` as source `fused` of that path: the same field and source as stage A (§4.2).
* A child that fails (spec 05 §7 health) is left out of the estimate; the estimate is invalid when the fusor has no fresh input. Reading an invalid reference is a missing feedback for the linked device (§5.6).

### 5.3 `ActuatorGroup` (`group.<key>`)

A complex device whose children are the member actuators (virtual, or explicit children, spec 04 §3).

* It takes one group command and applies the members' commands **in one step**: all members are written from the same `Step` before any port is flushed. No member is written alone while the group owns it.
* **Commanding it.** The group command has `Axes()` values, often more than one action's 64 bits hold (the quadrotor: thrust, roll, pitch, yaw). Following JB's rule that actions stay small and larger data goes as an action list, the group exposes one **axis node** per axis (`rotors.thrust`, `rotors.roll`, …), each accepting a one-value action, and a task sends them as one `A_MAP` (dispatched in the same tick). No multi-value action layout is added (JB 2027-01-02: single action map). The group runs its `Step` once per tick after dispatch, with the axes it has, so a partial map keeps the other axes' last values. A `LinkedDevice` above it bypasses actions and calls `SetCommand(Vec, t)` directly.
* **Member lost.** Without `CanDegrade`, the group is unavailable when any member is (as the fcu is today, spec 04 §3) and, if it was running, every member gets `Safe`. With it, the algorithm computes a reduced mix and the group reports the fault.

### 5.4 Rates and threads

`rate_hz` on a linked device sets its fast loop. Version 0.1 runs it **inside the world tick**: `Update(t)` runs `floor` of the steps that are due since the last tick, each with its own `dt` and the newest feedback sample it can read. This gains speed only where a port can be read faster than the tick:

| Platform | Fast loop gain |
|---|---|
| Webots | none: a controller only sees new sensor data once per `step()`, and the worlds step every 8 ms, the same as the tick. Use `rate_hz` ≤ the step rate |
| QuadSim | possible: the simulator can sub-step (a platform option) |
| Real hardware, one process | yes, when the port is read faster than the tick (I²C/SPI IMU at 1 kHz with a 50 Hz world loop) |
| Microcontroller / autopilot | the loop runs there; the linked device only sends setpoints and limits and reads back the state (ArduPilot is already this case, spec 14) |

Multithreading is its own later work (JB 2027-01-02): it needs the port, the reference value and the batch buffer to be safe to share, and the device to own its children completely, which §5.6 already requires.

A **microcontroller-based device** is a custom device driver, like any platform device: the driver sends setpoints and limits and reads the state back. It may use the same `LinkedDevice` interface, but it is free to change what runs on the microcontroller and how, as long as its capabilities, replies and safety rules (§5.6) hold at the robot side.

### 5.5 Definition

The device node carries the algorithm and its parameters; its children are the feedback and output.

```
# illustrative: a wheel speed loop on a motor with an encoder
D_4: D_X wheel_l linked.pid 7 feedback enc kp 0.8 ki 2 max 20 rate_hz 200 report reached tol 0.2 D_4..5/
D_4: D_S enc encoder.serial 1 device "/dev/ttyUSB0"/
D_5: D_A motor motor.pwm 1 device "pwm0"/
```

### 5.6 Safety, pause and missing feedback

A linked device's fast commands bypass the safety supervisor (spec 08 §5), so the device enforces its limits itself:

* **Setpoints** arrive as normal actions and go through the supervisor (clamping by capability limits, geofence where it applies), as today.
* **Outputs** are clamped to the output child's `K` limits, and rate-limited by `Limits::rate`. A group clamps each member to its own limits.
* **Children are owned.** The output child and feedback child of a linked device, and the members of a group, are left out of the actuator block's dispatch and the sensor block's sampling. An action addressed to one of them is rejected as for an unknown target. Bench mode (spec 16 §8) may still address them one by one, with the owner stopped.
* **Missing feedback.** If no fresh feedback arrives for `feedback_timeout` s (default: 5 fast steps, at least 0.1 s), the device stops stepping the controller, resets it, and calls its `OnTimeout`: by default the output child's `OnTimeout`, which errs on caution (spec 16 §8.4). The fault is raised like a sensor fault, following the sensor-health rules (JB 2027-01-02, spec 05 §7): late alone never faults; stuck drops the task only after the longer timeout; a rescan that finds the sensor clears the state.
* **Pause (spec 08 §3.1b).** `OnPause`: set the setpoint to `HoldSetpoint(feedback)` and keep the fast loop running, so it holds where it is. `OnResume`: restore the task's setpoint. A linked device or group is `HIGH` risk when any child actuator is, and must return true from `HandlesPause()`.
* **Withdrawn task** (`OnTaskWithdrawn`): hold, as on pause. **Safe**: call `Safe` on the output child (a group: on every member) and stop the loop.

### 5.7 Sensors with several return values: channels, not a group

JB asked (2027-01-02) whether a sensor with several return values should be treated as a sensor group. Many sensors are like that: the IMU gives attitude, body rates and, with an accelerometer, acceleration (`V_ATT`, `V_RATE`, `V_ACC`); GNSS gives position and, on some receivers, velocity; the sling gives load and tag.

**Recommendation: one sensor with named channels. A group is for several devices.**

| | One sensor, several channels | Sensor group |
|---|---|---|
| Devices | one device, one port | several devices, each with its own port |
| Sample clock | one: every channel has the same stamp | one per member |
| Health (spec 05 §7) | one state: a dead port kills every channel | per member: one can fail alone |
| Identity (spec 16) | one identity | one per member |
| Example | IMU (attitude + rates), GNSS (position + velocity) | two GNSS antennas; IMU + magnetometer + barometer on separate buses |
| In this spec | `feedback imu.rate` selects a channel | a `FusedSensor` (§5.2), or `group.default` when nothing is fused |

Reasons: treating one device as a group would split what is really one reading into members that can disagree on stamp and health, and would need virtual member nodes for every multi-value sensor in the library. Channels match what exists: a sensor already appends several view codes per sample, and the channel name is the view it returns (`imu.att` = its `V_ATT`, `imu.rate` = its `V_RATE`).

So:

* A sensor lists its channels from its capabilities (one per view code it produces; a view code it produces more than once per sample, such as `V_REL3` per peer, is one channel with several values).
* A linked device, fusor input or group feedback names `<sensor>.<channel>`; a single-channel sensor may be named alone.
* A group, or a `FusedSensor`, is used when there are several **devices**, whether or not they measure the same quantity.

## 6. Sample batches: the curve, not the value at update time

### 6.1 What exists

`Sensor::Sample(t, out)` already appends a vector of views, each with its own `stamp`. Processors get them one by one in order, and every scalar write goes into the field's `TimeSeries` (spec 05 §5.4), which keeps samples whose stamps increase and offers `At(t)` and `Window(t0, t1)`. So several samples per update already fit the data model; what is missing is a way for a device to collect them between updates, and rules for order, size and health.

### 6.2 Rules

* A sensor MAY append several views of the same code per `Sample`, one per measurement since its last call, **in increasing stamp order**. A view older than one already given for that code and source is dropped and counted.
* **Sensor side** (JB 2027-01-02). Whether a sensor passes every sample, and which, is decided by the sensor (its driver and its parameters), not by the controller or the processors. The rest of the system takes what arrives.
* A sensor with `batch T` keeps a ring buffer of up to `batch_max` samples (default `ceil(2 × rate_hz / world rate)`). If the buffer fills before the next update, the oldest are dropped and counted; the count is reported in its health (`Problem()` text when any were dropped in the last second). Sensors without `batch` keep today's behaviour: one view per code, the value at sample time.
* **Sending only part of the curve.** To fit the bandwidth available (the robot's processing budget, a bus, or a link to another computer), a batching sensor has a `batch_mode`:

| `batch_mode` | Sends | Parameters |
|---|---|---|
| `all` (default) | every sample | |
| `every` | every n-th sample, and always the newest | `batch_n` |
| `rate` | at most `batch_hz` samples per second, evenly spaced | `batch_hz` |
| `changes` | a sample when it differs from the last one sent by more than `batch_tol` (dead band), and the newest | `batch_tol` |
| `curve` | compressed: the fewest samples whose linear interpolation stays within `batch_tol` of every sample (the same interpolation as `TimeSeries::At`), and the newest | `batch_tol` |

* **Compression for high rates.** `curve` is the compression of version 0.1: it is lossy within a stated tolerance, needs no decoder (the worldview's interpolation reconstructs the curve), and keeps the batch small when the signal is smooth. A sensor MAY also compress on its own port side (a microcontroller sending deltas); that is its driver's business (§5.4).
* A linked device or fused sensor uses `all` for its own loop in any case; `batch_mode` only limits what it passes up to the world.
* A linked device or fused sensor always batches its children toward the world (§5.1, §5.2), with their `batch_mode`.
* Processors: `Process` gets every view of the batch in order; `Tick` runs once after all of them, so predicates and fused estimates see the final state. A processor that only needs the newest value (most of the UAV ones) needs no change, since the last write wins.
* Time series capacity: a field fed by a batched sensor gets capacity for at least `history_s × rate_hz` samples (parameter `history_s` on the sensor, default 2 s), instead of the fixed 256.
* Sensor health (spec 05 §7) takes the newest stamp of the batch for "late", and counts a batch whose values are all identical as one repeated sample for "stuck".
* Sync (spec 15) and the journal send only the newest value of a batched field, as now. The curve stays on the robot.
* Taps (spec 05 §5.6) see every view of a batch, so loggers and the replay tools get the full curve.

### 6.3 New view codes

| Code | Slots | From | Read by |
|---|---|---|---|
| `V_FUS` | `num stamp`, value components, variance components; `text` = quantity path | `FusedSensor` | `FusedViewProcessor` → offers `<path>`/`fused` |
| `V_LOOP` | `num stamp`, `num error`, `bool saturated`, `bool reached`, command components; `text` = loop name | `LinkedDevice` | `LoopStateProcessor` → `ctl.<name>.*` |

Both follow spec 05 §6 and go into its view table when built.

## 7. Effect on the drone drivers

### 7.1 Summary

| Part | Stage A | Stage B | Recommendation |
|---|---|---|---|
| Position and velocity loops (spec 08 §2.3 steps 1–2) | could be rewritten as `ControlProcessor`s, but they need fused `pose.enu`/`vel.enu` and mode logic (takeoff, landing, failsafe) | no gain: position comes at GNSS/totem rate | keep in the fcu |
| Attitude and rate loop (steps 4–5) | `ControlProcessor` `cascade` on `att` and `rate.body` | `LinkedDevice` on IMU + gyro with the rotor group: gains most from speed, needs only onboard sensors | first candidate, when a real airframe needs it |
| Mixer (step 6) | `GroupProcessor` `mixer quad_x` | `ActuatorGroup` of the four rotors | move with the attitude loop |
| Takeoff, landing, failsafe, hold | stays in the fcu | stays | keep |
| ArduPilot (spec 14) | no change | no gain: the autopilot runs the fast loop; at most a linked device that forwards setpoints | keep |
| Webots | the tests run as now | no speed gain (§5.4) | use for behaviour checks only |

So the framework would not complicate the current drivers, because nothing forces them to change: the fcu keeps working as it is. It helps a new airframe whose attitude loop runs in libmrs on real hardware. Moving the Mavic's attitude loop into a linked device means retuning (`kp_att 20`, `defaultDamping 0.5` today) and repeating the WP4–WP6 flight tests, so it waits until a real airframe needs it (JB 2027-01-02).

### 7.2 The IMU case

The IMU gives `V_ATT` and `V_RATE`; `AttitudeProcessor` and `RateProcessor` **provide** `att` and `rate.body`, and `AttitudeHeadingProcessor` offers `heading` from the same view. For a closed loop this is more than it needs: the fcu gets attitude via views → processors → fields → its state source, one tick late, and a fusion of gyro and accelerometer has nowhere to go without a new field. In this spec:

* Stage A: `att` becomes an **offered** field with sources `imu` (today's processor) and `fused` (a `complementary` fusor of `rate.body` and the accelerometer, when the robot has one). The default order keeps `imu` first; a robot that wants the fused attitude names `fused` in its source order, and a controller can read `fuse.att.value` directly (§4.2).
* Stage B: the IMU becomes the feedback of the attitude linked device, or a child of a `FusedSensor` that the linked device reads by reference. Its views still reach the world as batches, so `att`, `rate.body` and `heading` stay as they are for the rest of the robot.
* The fcu, its cascade and its hand-wired state source (spec 08 §2.1) stay as they are (JB 2027-01-02). A later step can describe it with the same feedback parameters (`feedback pose.enu vel.enu att rate.body alt.agl`) so the controller wires any closed-loop actuator from its definition instead of by node name.

### 7.3 The rotor group

The quadrotor shows the second case JB named: the four rotors are one linked actuator group. No rotor has its own target; the mixer turns one command (thrust, roll, pitch, yaw) into four speeds, and saturation must be resolved for the group (keep attitude authority, give up thrust first), not per rotor. Today's fcu clamps each motor on its own after mixing (spec 08 §2.3 step 6), which can change the attitude it asked for when one motor saturates; the `mixer` algorithm's priority scaling fixes that, and `achieved` tells the loop above what it really got.

## 8. Verification (stage A → stage B)

An algorithm moves to stage B when:

1. **Unit tests** of the algorithm on fixed input sequences (step response, saturation, anti-windup, reset, hold; fusor with a stale and a lost source; group with a saturated and an unavailable member).
2. **Stage A in simulation**: the processor form drives a device in QuadSim (and Webots where the device exists) in a test scenario, with the task ending on `ctl.<name>.reached` or the group's outputs checked against the expected mix.
3. **Equivalence**: the stage B device, run at the world rate (`rate_hz` = tick rate) on the same recorded views, gives the same outputs as the stage A processor, sample for sample within floating-point tolerance, shifted by the one-tick delay of §4.1. This is possible because the algorithm object and its inputs are the same (§3).
4. **Rate test**: stage B at a higher `rate_hz` in QuadSim with sub-stepping is at least as good (error, overshoot, settling time) as stage A.

## 9. Implementation order

1. `MRS::Control` interfaces, `AlgorithmRegistry`, `pid`, `cascade`, `complementary`, `weighted`, `alpha_beta`, `mixer`, `lockstep`, with unit tests (§8.1).
2. Sample batches (§6): sensor buffer, ordering, capacity, health, taps, `batch_mode` including `curve`; sensor channels (§5.7). Useful on their own.
3. The three processors (§4) through the `ProcessorRegistry`, catalog entries, a QuadSim wheel or gimbal scenario, and `att` as an offered field with the `fused` source (§7.2).
4. `LinkedDevice`, `FusedSensor`, `ActuatorGroup`, child ownership, `V_FUS`/`V_LOOP` and their processors, safety and pause rules (§5).
5. Equivalence and rate tests (§8.3–8.4); QuadSim sub-stepping.
6. Not planned: the quadrotor attitude loop and mixer as a linked device with a rotor group (§7.1), until a real airframe needs it.

## 10. Decisions (JB 2027-01-02)

| # | Question | Answer | Where |
|---|---|---|---|
| 1 | Should stage A loops also drive actuators between tasks? | No: only while the task or behaviour runs; after the endpoint the driver handles the actuator | §4.1, §5.1 |
| 2 | Group commands: action map or a multi-value action? | Single action map | §5.3 |
| 3 | Should `fused` rank first by default? | Routing the fused value is the controllers' job. A linked device with a fusor as feedback uses the fused value by default; feedback is configurable for sensors with several return values (sensor group? assessed: channels, §5.7) | §4.2, §5.1, §5.7 |
| 4 | A record kind `L`? | No. All three are processors that leave their information in world fields for the current step; records stay with world and tasks; processor data is recorded only when it cannot be recalculated | §4.4 |
| 5 | In-tick sub-stepping enough for 0.1? | Yes. Multithreading is its own challenge; microcontroller devices are custom device drivers with some freedom to change | §5.4 |
| 6 | Keep the Mavic attitude loop as it is? | Yes | §7 |
| 7 | Batching opt-in or automatic? | Sensor side, with configuration to send only parts for the available bandwidth; high rates may need compression | §6.2 |

### 10.1 Still open

1. **Channels, not groups (§5.7).** The recommendation for multi-value sensors is one sensor with named channels, and a group only for several devices. Is that what you meant?
2. **`curve` compression (§6.2).** Is a tolerance-bounded, interpolation-based reduction the right first compression, or do you have a specific scheme in mind (deltas, a fixed-rate codec)?
