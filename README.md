# ESP32 AMR firmware and ROS 2 bridge

## Manual Mapping and Teleop

The Laptop chooses one local source, Keyboard or Dashboard. It forwards
each original `TwistStamped` through `/amr/manual_cmd_vel`. The Pi checks
the approved writer, command age and local LiDAR sweep before driving the
shared V3.3 UART path. A release or fault retires the current press.
Verified stationary STOP and a new press allow the next move.
[Manual bringup and acceptance](https://github.com/lolrrphagame/RobotAMR_WebDashboard/blob/main/MASTER_ACCEPTANCE.md)

## PBL4 Humble navigation deployment

The Pi runs `amr_navigation_bridge.py` and the LiDAR. On the Laptop,
Humble Nav2 sends velocity through `amr_navigation_velocity.py`, which
checks feedback and controls admission for RViz or a live Web goal owner.
Both hosts use one DDS domain. The Pi checks the DDS writer, original
command stamp and current command epoch, and uses the existing V3.3 UART
startup, 230 ms deadman, measured STOP and 5 RPM floor. Recoverable
feedback loss retires the current task and permits a new native Goal
when data and STOP verification return.

See the [AMR quick start](https://github.com/lolrrphagame/my_amr/blob/phase6f1-bringup/QUICK_START.md)
and the [master acceptance report](https://github.com/lolrrphagame/my_amr/blob/phase6f1-bringup/docs/MASTER_ACCEPTANCE.md).
The [Pi-local adapter guide](docs/pi-local-nav2.md) describes the
legacy commissioning and rollback path.

For the current firmware and Bridge V3.3, follow [Phase 4L.7B UART safe
startup](#phase-4l7b-uart-safe-startup). The V3.1 and V3.2 procedures below
document the previous release and are also used for rollback.

## Phase 4L.6A firmware V3.1 and guarded bench protocol

ESP32-S3 UART1 uses 57600 baud, 8N1 and 3.3 V logic with a common ground.
Connect Pi pin 8 (GPIO14 TX) to ESP GPIO18 RX and Pi pin 10 (GPIO15 RX) to
ESP GPIO17 TX. The Pi device is `/dev/serial0`. The firmware starts with motor
outputs disabled. Bench operation requires both wheels securely raised and a
verified physical motor-power cutoff. Bridge confirmation depends on the operator
having performed those checks.

## UART requests

Send printable ASCII lines terminated by CR or LF. Replies end in CRLF. Use one
request at a time and read its reply before sending another. Commands are
case-sensitive.

| Request | Successful reply | Behavior |
| --- | --- | --- |
| `VER` | `VERSION PV=3 CAP=ARM_CONT,STICKY_FAULT,STATIONARY,BOOT_ID` | Identifies the baseline protocol. V3.1 preserves the exact reply for Bridge V3. |
| `CAPS` | `CAPS PV=3.1 CAP=ARM_LOW,LOW_FIXED_PAIR,LOW_SESSION_15S` | Identifies the extension. Send it only after `Q` advertises `PV=3.1`. A build with characterization disabled reports `CAP=NONE`. |
| `Q` | `STATUS key=value ...` | Reads firmware state and normalized wheel feedback. |
| `T 012345` | `ACK 012345` | Echoes exactly six decimal digits. |
| `ARM` | `OK ARMED 5S` | Legacy arming. Motion must end within five seconds of arming, regardless of velocity renewals. |
| `ARM_CONT` | `OK ARMED CONT` | Arms only while disarmed, stationary and free of latched faults. The first valid motion command must arrive within five seconds. |
| `ARM_LOW <signed_rpm> WHEELS_UP` | `OK ARMED LOW` | Arms a single signed characterization pair while stationary, disarmed and free of faults. |
| `V <left_rpm> <right_rpm>` | `OK V` | Updates signed wheel targets. A valid nonzero frame in an authorized session renews the active heartbeat. Both targets zero stops and disarms. |
| `STOP` | `OK STOP` | Disables both drivers, disarms and preserves any fault latch. |

A continuous session can pass five seconds once motion has started. It must
receive valid authorized velocity frames less than 300 ms apart. `Q`, `T` and
`VER` never renew the heartbeat. An unused arm expires and returns to idle. Loss
of the active heartbeat or expiry of the active legacy motion window latches a
fault. The ESP32 enforces these deadlines independently of the Pi.

In continuous mode each target must be zero or have magnitude 5–40 RPM, the
existing firmware setpoint range. Unsupported nonzero magnitudes below 5 RPM
return `ERR LOW_SPEED`. The legacy near-zero input deadband is still accepted.
The firmware retains each wheel's last nonzero commanded direction through zero
targets and STOP. A reversal requires disarming and verified stationary
feedback, then arming again. Firmware stationary verification requires at least
250 ms with no encoder count changes and both filtered speed magnitudes below
1 RPM. A reversal attempted too early returns `ERR STOP_BEFORE_REVERSE` and
latches a fault. The existing 45% duty cap and forward-straight encoder sync
remain in effect. Continuous mode also trips a stall fault after 800 ms below
1 measured RPM in the commanded direction, even at low duty.

## Status fields

The original `A RUN L R DL DR TL TR UE CF` fields are preserved.

| Field | Meaning |
| --- | --- |
| `A`, `RUN` | Armed and active flags. `RUN=1` reports an accepted motion command. |
| `L`, `R` | Commanded RPM / filtered measured RPM, forward-positive on each wheel. |
| `DL`, `DR` | Applied PWM duty magnitude in percent. Zero while the driver enable is low. |
| `TL`, `TR` | Signed normalized encoder counts at 3960 counts per revolution. |
| `UE`, `CF` | UART and control fault counters since boot. |
| `MODE` | `IDLE`, `LEGACY`, `CONT` or `LOW`. |
| `FL`, `FR` | Sticky fault flag and first fault reason, or `NONE`. |
| `ST` | Firmware stationary verification flag. |
| `BOOT` | Eight-digit hexadecimal boot identifier used to detect resets. |
| `PV` | V3.1 status extension marker, currently `3.1`. |
| `SC` | Current straight-sync correction in RPM, added to left and subtracted from right. Always zero in `LOW`. |

Framing errors, invalid bytes, gaps, overflows and malformed commands latch a
fault. Encoder read failures or disagreement, control timing faults, overspeed,
stall, active deadline expiry and unsafe setpoint changes also latch a fault.
`STOP` remains available after a fault. All arm commands refuse to arm while
`FL=1`.

## Baseline Bridge V3 operation and recovery

By default `amr_ros2_bridge_v3.py` polls telemetry and creates no command
subscription. It can read the legacy status format. It still requests STOP on
shutdown or on a safety failure. The Pi must have ROS 2 Humble and pyserial in
the Python environment that runs the bridge. Stop other UART users first,
including any serial console and earlier bridge. V3 uses pyserial's exclusive
lock and Linux `TIOCEXCL`. A process already holding the device can remain an
owner if it ignores advisory locking.

Enable the bench mode with `--continuous-bench` and confirm `WHEELS_UP`
interactively after securing the stand and testing the physical cutoff.
The only motion input is `geometry_msgs/msg/TwistStamped` on
`/amr_bridge/bench_cmd_vel`. Stamp every sample at publication using the Pi's
system clock. For a remote publisher, synchronize its system clock with the Pi.
The bridge rejects expired, future-dated, repeated and pre-READY stamps.
The subscription uses volatile, best-effort QoS with depth 1. A reliable live
publisher can also connect. The bridge accepts only planar `linear.x` and
`angular.z`, and validates all six components.

The bridge proportionally limits setpoints to 15 RPM, 0.06 m/s and 0.35 rad/s.
From rest each requested active wheel starts at 5 RPM, the smallest supported
nonzero setpoint. Subsequent changes slew at up to 15 RPM/s per wheel. A target
below 5 RPM after limiting is rejected and reported. A change to the commanded
wheel direction or to which wheels are driven requests STOP. During
`STOPPING`, the bridge verifies idle via STOP acknowledgement and a fresh
`Q`. It then requires `ST=1`, measured speeds below 1 RPM and unchanged counts
for at least another 250 ms. `READY` requires a newly stamped nonzero command
to start. Normal zero uses the same stop transition. A 230 ms command gap
during `RUNNING` latches a bridge fault. The 15-second first-arm budget includes
all intervening stops and restarts. The bridge stops accepting motion 400 ms
before the deadline to leave time for UART, the firmware watchdog and the
control loop.

V3 publishes `/joint_states` with the existing joint names, radians and
radians per second. `/amr_bridge/status` reports bridge and verified protocol
versions, state, requested/limited/acknowledged wheel RPM, firmware measurements
and sample age, command age, arm/run flags, and faults and counters. Unknown
measurements and unavailable legacy fields appear as JSON `null`. RPM last
acknowledged by firmware and measured wheel RPM are reported separately.

For recovery, cut motor power physically, stop the command publisher and record
the bridge reason and firmware `FL FR UE CF` fields. Diagnose and correct the
cause with the wheels secured. Restart the ESP32 logic with motor power isolated
to clear a firmware latch, then check `Q` for `A=0 RUN=0 FL=0 ST=1`. A
bridge-only fault also requires closing and restarting V3. Before any later
motion, repeat the supervised setup and interactive confirmation. No automatic
re-arm path is provided. If V3 cannot verify final STOP via an acknowledgement
and fresh idle `Q`, **cut motor power physically**.

## Low-speed characterization

`ARM_LOW` fixes both wheels to the same signed candidate. Select one of
`2`, `3`, `4`, `5`, `-2`, `-3`, `-4` or `-5`. The confirmation token is
an operator attestation. The ESP32 has no stand sensor. After arming, only
the selected pair or two zeros are accepted. For example, a selection of
`-2` accepts `V -2 -2` and `V 0 0`. Changing the candidate, choosing a single
active wheel, or reversing within that selection latches `LOW_SETPOINT`.
Use STOP and complete stationary verification before a new run. The firmware
allows five seconds to send the first motion frame, keeps the independent
300 ms heartbeat, and adds an absolute 15-second limit from arming. An active
run that reaches that limit latches `LOW_SESSION_EXPIRED`. Queries and echo
frames do not renew either deadline.

This mode disables forward straight-wheel sync to make per-wheel behavior
visible. It retains the 20 ms PI loop, 45% output cap, 3 percentage point
duty ramp per control tick, the original high-duty stall check, and the
continuous-mode 800 ms signed-progress check at 1 RPM. It also keeps the
existing encoder, timing and overspeed checks.

At 2–5 RPM the feedforward term is approximately 12.48–13.20% duty, plus the
existing 1.5 percentage point left-forward trim. The proportional and integral
terms add duty if measured speed falls below the target. The integral is
limited to ±15 percentage points, and the signed-progress check can trip
before the PI loop builds enough duty to overcome breakaway friction. The
feedforward bias may also produce a transient overshoot once a wheel breaks
away. Reverse transient asymmetry was observed during Phase 4L.4. Candidate
speeds, tracking and breakaway duty require physical measurement. If the
candidates stall or track poorly, use a separate supervised calibration to
measure breakaway and sustained duty by wheel and direction before changing
feedforward or PI gains.

## Bridge V3.1 and Nav2 preview

`amr_ros2_bridge_v3_1.py` uses the unchanged V3 UART transport and STOP
handshake. It defaults to read-only. Normal continuous bench mode retains
`--continuous-bench`, `WHEELS_UP` and `/amr_bridge/bench_cmd_vel`.
`--low-speed-bench --rpm N --direction forward|reverse` requires a separate
`WHEELS_UP_LOW_SPEED` confirmation and subscribes only to
`/amr_bridge/low_speed_cmd_vel` with `geometry_msgs/msg/TwistStamped`. Send
straight velocity `signed_rpm * 2*pi*0.0435/60` m/s and zero angular velocity.
The selected experiment can start once per bridge invocation. Both ROS bench
modes require fresh system-clock publisher stamps and keep the 230 ms command
deadman and 15-second session budget. Publisher timestamps, command timeouts,
STOP verification, boot identity and fault counters remain part of admission.

V3.1 publishes the existing joint and bridge status topics. `STARTING` means a
velocity frame was acknowledged and the bridge is waiting for a subsequent
`Q` to confirm firmware `RUN=1`. Only that confirmation transitions the bridge
to `RUNNING`. `requested_rpm`, `limited_rpm`, `acknowledged_rpm`,
`measured_rpm` and `pwm_duty_percent` describe different observations. Acknowledged
RPM can retain the last accepted velocity after STOP. Check `stop_verified`,
`firmware_run_confirmed`, feedback age and encoder measurements before
interpreting it as activity. Firmware `RUN=1` indicates an active control
session. Physical wheel movement is established from encoder feedback.

The Nav2 monitor accepts unstamped Twist data for offline evaluation. It
validates all six components, uses the existing differential-drive
kinematics, and applies proportional limiting to 0.06 m/s, 0.35 rad/s and
15 RPM. For a forward pair that could enter firmware sync, it reserves
up to 1 RPM of correction per wheel within that 15 RPM envelope. Monitor
results carry no command timestamp, UART operation or motor authority.

| Input | Proposed near-zero policy |
| --- | --- |
| Exact zero | Request normal STOP and verify idle and stationary feedback. Accept a later fresh nonzero command after READY. |
| Tiny nonzero | Inhibit the pair. If motion is active, request STOP. |
| One nonzero wheel below the supported minimum | Inhibit the entire pair. A wheel requested at exactly zero can stay off if the other wheel is supported. |
| A wheel changes direction or enters or leaves the driven pair | STOP, verify stationary feedback and require fresh input after READY. |
| Invalid, stale or lost input | Inhibit input and STOP active motion. Safety faults require deliberate operator recovery. |

The monitor uses 5 RPM as the current normal firmware threshold. Set any
future ground-control minimum from measured stable results by wheel,
direction and load. Ground-control activation would require explicit
operator enable, exclusive UART ownership and one authorized upstream
command owner or arbiter. Use a volatile depth-one queue and a verifiable
source-age contract across the Nav2 handoff. A trusted adapter could timestamp
on receipt and supervise arrival gaps, but that stamp cannot establish when
Nav2 originally published the command. Treat publisher age and receipt age
separately. On ownership loss, deactivation, stale input or process shutdown,
send STOP and verify acknowledged idle `Q` and stationary feedback. The
firmware watchdog must continue to operate independently.

## Exact verification commands

Run the offline checks from the firmware repository. The Humble integration
tests use mocked UART and do not send motion messages.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -v
PYTHONPYCACHEPREFIX=$(mktemp -d) python3 -m py_compile amr_ros2_bridge_v3_1.py tools/amr_v3_low_speed_test.py tests/test_amr_ros2_bridge_v3_1.py
native_test_dir=$(mktemp -d)
cc -std=c11 -Wall -Wextra -Werror -pedantic -I main tests/test_low_speed_policy.c -o "$native_test_dir/test_low_speed_policy"
"$native_test_dir/test_low_speed_policy"
python3 -B amr_ros2_bridge_v3_1.py --monitor-twist 0.06 0
python3 -B tools/amr_v3_low_speed_test.py --help
```

Build for ESP32-S3 with 16 MB flash configuration using an external build
directory and temporary SDK config. This compiles the image only.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source ~/.espressif/tools/activate_idf_v6.1.sh
idf_build_dir=$(mktemp -d)
printf 'CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y\n' > "$idf_build_dir/sdkconfig.defaults"
idf.py -B "$idf_build_dir/build" -D "SDKCONFIG=$idf_build_dir/sdkconfig" -D "SDKCONFIG_DEFAULTS=$idf_build_dir/sdkconfig.defaults" -D IDF_TARGET=esp32s3 build
```

For a later supervised Pi check, use a separately commissioned board running
V3.1. Start with motor power isolated, a securely raised stand and the physical
cutoff verified. Start the read-only bridge in one terminal.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
python3 -B amr_ros2_bridge_v3_1.py --port /dev/serial0
```

In a second terminal inspect the bridge and status.

```bash
source /opt/ros/humble/setup.bash
ros2 node info /amr_serial_bridge
ros2 topic echo --once /amr_bridge/status
ros2 topic hz /joint_states
```

Confirm `READ_ONLY`, protocol `3.1`, `low_speed_capable=true`, idle state,
zero PWM and a healthy stationary board. Stop the read-only bridge and verify
its final STOP before the characterization tool takes UART ownership. When
separately authorized to energize motors for a supervised raised-wheel run,
select one candidate and a new CSV path for each invocation.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
python3 -B tools/amr_v3_low_speed_test.py --port /dev/serial0 --rpm 5 --direction forward --duration 3 --csv ./low-speed-5rpm-forward.csv
```

The tool owns UART directly through the V3.1 bridge core. Keep other bridges
and the Pi serial console stopped. It accepts durations from 0.5 to 10
seconds, requires `WHEELS_UP_LOW_SPEED`, and verifies STOP plus stationary
feedback before declaring successful completion. CSV includes per-wheel samples
and summaries. Time to start is measured from the initial velocity ACK to the
first sampled encoder advance of at least three ticks in the commanded
direction with PWM applied. Mean and peak absolute tracking errors use
RUN-confirmed samples, including startup. Compare both wheels and directions.
When either wheel has no encoder-confirmed start, the CSV marks that result
instead of estimating a start time. The tool records fault events and ends the
run. A later experiment requires a new invocation and operator confirmation.

On the physical system, verify each candidate and direction, the sticky fault
and heartbeat behaviors in LOW, stop timing and independent wheel response
before deriving a stable minimum. Raised-wheel data alone cannot establish
tracking under floor load or Nav2 compatibility.

## Phase 4L.6C guarded ground commissioning

Bridge V3.2 reuses the V3/V3.1 UART transport, firmware negotiation and STOP
handshake. Firmware V3.1 and the existing PI and feedforward values are the
baseline. Default V3.2 execution is `READ_ONLY`. Its motor-enabled modes are
`--raised-commissioning` and `--ground-control`. Both use the same control path
with `ARM_CONT`. Raised commissioning retains a 15-second budget. Ground starts
with 10 seconds by default and accepts an explicit `--session-seconds` value
between 1 and 120. The budget starts at the first ARM attempt and includes all
normal stops and restarts. The bridge requests STOP 400 ms before the deadline
to leave time for UART, the 300 ms firmware watchdog and a control tick.

Use the physical cutoff and a supervisor for every commissioning run.
Secure the stand for raised-wheel tests or clear and control the floor area
for floor tests. These sessions establish short, human-supervised control.
Firmware V3.1 is required for motion. The operator starts a fresh bridge
process, selects one source, and confirms the setup before UART is opened.
The bridge verifies idle and stationary feedback before READY and requires
fresh input after READY. STOP bypasses the slew limiter. UART, firmware,
authority and timing faults require an operator to end the session and
diagnose the cause before a new activation.

### Command authority and timestamps

The bridge subscribes to `geometry_msgs/msg/TwistStamped` on
`/amr_bridge/ground_cmd_vel` in enabled modes. The laptop adapter subscribes to
one selected raw `geometry_msgs/msg/Twist` source.

| Selection | Raw source topic |
| --- | --- |
| `teleop` | `/amr/teleop_cmd_vel` |
| `nav2` | `/amr/nav2_cmd_vel` |
| `commissioning` | `/amr/commissioning_cmd_vel` |

The operator enters the Pi's random session ID into the adapter and confirms
activation. The adapter binds its own activation ID, which the bridge
accepts once. Ownership and the motion state are reported separately.
Changing sources requires stopping and starting a new bridge and adapter
session. ROS command queues are volatile, best-effort and depth one.
Use one raw publisher on the selected topic. The adapter and bridge pin
the single observed endpoints after short discovery stabilization and
fault on publisher conflicts or changes. The control and clock-probe
responses use `/amr_bridge/ground_control`, separate from velocity data.

The installed Humble `rclpy` 3.3.22 subscription binding provides DDS source
and receipt timestamps through the subscription handle. The standard
executor drops those timestamps from Python callbacks. V3.2 uses a scoped
executor override for these subscriptions. Unavailable or invalid DDS
timestamps inhibit motion. DDS source time is the middleware publication
event on the raw writer. An unstamped Twist still has no application-level
creation timestamp, so any time spent in the source before its DDS publish
remains unknown. Put the original writer and adapter on the laptop and
verify the raw writer's publish behavior. Avoid sources that replay, hold or
periodically republish old commands. The adapter forwards only when it takes
a new eligible raw sample. Its stamped header carries original DDS source
time in the commissioning metadata and raw adapter receipt time as the
header timestamp. This topic is for the bridge and adapter, so its
`frame_id` is control metadata rather than a TF frame.
See the [Humble rclpy subscription binding](https://github.com/ros2/rclpy/blob/humble/rclpy/src/rclpy/subscription.cpp).

Synchronize both hosts' system clocks before activation. The bridge uses a
fresh four-timestamp round trip to bound the possible laptop/Pi offset
within ±20 ms and requires a renewed proof within one second. It budgets
that uncertainty against the 230 ms command deadline and checks original
and receipt ages separately. Marked session/activation IDs and timestamps
before the post-STOP READY boundary cannot start motion. Source silence,
owner disappearance, expiry or cancellation stops the session. The adapter
can send a fault notification, while the bridge deadman and firmware
watchdog remain independent of delivery of that notification.

Use only an isolated, trusted commissioning LAN with known nodes, one raw
writer on the laptop and one adapter. The tested Humble binding exposes
timestamps but does not provide a publisher GID on each received sample.
Discovery endpoint counts and GIDs, process names and session IDs support
accidental-conflict detection. They are not cryptographic authentication,
and discovery can lag transient or spoofed participants. On middleware
that supplies a sample GID, V3.2 also compares it to the pinned endpoint.
Keep the bridge in READ_ONLY if the single-writer topology or source
freshness cannot be established. A shared or adversarial network requires
a separately secured DDS deployment and validation.

### Motion admission and telemetry

The maximum body targets are 0.06 m/s and 0.35 rad/s. One proportional scale
applies both body and wheel limits. Forward pairs reserve up to 1 RPM per
wheel for the firmware's straight synchronization, including setpoints
encountered during slew. The effective wheel target ceiling is 15 RPM.
Lower limits are available through `--max-linear`, `--max-angular` and
`--max-wheel-rpm` within the firmware's 5 RPM startup constraints.

Initial drive uses 5 RPM on each active wheel. Later setpoint changes use a
15 RPM/s maximum slew. The initial step is from zero to the smallest
supported setpoint, so startup can change heading transiently and provides
no smooth-from-zero guarantee. The firmware keeps its existing duty ramp
and PWM cap. A change in wheel sign or which wheels are driven requires a
normal STOP, verified stationary READY and fresh input.

An exact zero requests normal STOP. A pair containing any nonzero wheel
below 5 RPM after limiting is inhibited in full and, while moving, causes a
normal STOP. `LOW_SPEED_INHIBITED` is distinct from a fault. After stationary
READY, clearing the inhibit requires at least three fresh eligible samples
of the same wheel direction/drive pattern spanning at least 120 ms with
each active wheel at or above 5.5 RPM. A fresh exact zero after READY allows
the same dwell at the standard 5 RPM minimum. Any intervening sub-minimum
request resets admission. This policy preserves the requested path ratio
through saturation and avoids converting arbitrarily small commands into
motion.

`/amr_bridge/status` includes requested and limited body velocity
`[m/s, rad/s]`, requested, limited, acknowledged and measured RPM, actual
PWM, source and receipt ages, feedback age, owner and session state, time
remaining, STOP and fault reasons, inhibition, boot ID and encoder continuity.
`STARTING` reports a velocity acknowledgement without confirmed firmware
RUN. `RUNNING` requires a fresh firmware Q with RUN=1. Update-time measurements
missing from firmware remain null. `/joint_states` retains
`left_wheel_joint` and `right_wheel_joint` with radians and radians per second.
If the firmware boot identity changes or counts are discontinuous, V3.2
invalidates continuity, withholds joint samples and latches a fault. Raw
counts remain visible for diagnosis. Before resuming after such an event,
restart odometry and re-establish localization. The existing odometry node
does not consume the bridge continuity field.

### Offline verification

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -v
PYTHONPYCACHEPREFIX=$(mktemp -d) python3 -m py_compile amr_ground_protocol.py amr_ros2_bridge_v3_2.py tools/amr_cmd_vel_adapter.py tools/amr_ground_commissioning.py tests/test_amr_ground_control.py
native_test_dir=$(mktemp -d)
cc -std=c11 -Wall -Wextra -Werror -pedantic -I main tests/test_low_speed_policy.c -o "$native_test_dir/test_low_speed_policy"
"$native_test_dir/test_low_speed_policy"
```

The tests use mocked UART. The installed Humble metadata regression
publishes an isolated localhost String on a non-motion topic.

### Manual commissioning commands for later supervised use

On both hosts, use corresponding repository copies and the same isolated
ROS domain. Check clock synchronization on each host.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
timedatectl status
```

Start read-only on the Pi with motor power isolated. In a separate ROS
terminal run `ros2 topic echo --once /amr_bridge/status` and check firmware
protocol 3.1, valid encoder continuity and healthy idle feedback. Close the
read-only process before starting an enabled bridge.

```bash
python3 -B amr_ros2_bridge_v3_2.py --port /dev/serial0
```

Start a new Pi process for a single raised profile. Confirm
`WHEELS_UP_CUTOFF_READY` when prompted. For a later floor run, use the second
command instead and confirm `CLEAR_AREA_CUTOFF_READY`. Use one command per run.

```bash
python3 -B amr_ros2_bridge_v3_2.py --port /dev/serial0 --raised-commissioning --source commissioning
python3 -B amr_ros2_bridge_v3_2.py --port /dev/serial0 --ground-control --source commissioning --session-seconds 10
```

On the laptop, assign the Pi's printed session ID to `SESSION` in each
terminal. Start a single adapter and confirm `ACTIVATE <session-id>`.

```bash
read -r SESSION
python3 -B tools/amr_cmd_vel_adapter.py --session "$SESSION" --source commissioning
```

In another laptop terminal, run exactly one profile from the table and type
its prompted `RUN <test> <session-id>` confirmation. Use a new CSV path and
new bridge and adapter session for each experiment. These are separate runs.

| Test selection | Pi mode | Profile |
| --- | --- | --- |
| `raised` | Raised | 0.04 m/s for 2 s |
| `forward-3s` | Ground | 0.04 m/s for 3 s |
| `forward-5s` | Ground | 0.05 m/s for 5 s |
| `left` | Ground | +0.25 rad/s for 2 s |
| `right` | Ground | −0.25 rad/s for 2 s |
| `normal-stop` | Raised | 0.04 m/s for 1 s, then verify normal STOP and stationary READY |
| `source-loss` | Raised | 0.04 m/s for 1 s, then silence and verify fault inhibition, STOP and stationary encoders |

```bash
read -r SESSION
read -r TEST
python3 -B tools/amr_ground_commissioning.py --test "$TEST" --session "$SESSION" --csv "./phase46c-${TEST}-${SESSION}.csv"
```

Enter the session ID and one test selection at the two `read` prompts. The
publisher waits for the bridge to confirm stationary readiness and command
authority. Normal profiles continue fresh zeros through the final
stationary check. The source-loss profile stays silent and checks the
inhibited state without sending a second motion command. Closing the
publisher after a normal profile can cause a subsequent owner-loss fault.
Use the CSV's final test result and the Pi's shutdown STOP and stationary
verification. If either remains unverified, cut motor power physically.

### Later Nav2 Humble integration

After floor validation, prepare `nav2_navfn_planner/NavfnPlanner` with
Regulated Pure Pursuit and forward-preferred navigation. Start evaluation
with `desired_linear_vel: 0.05`, `rotate_to_heading_angular_vel: 0.25`,
`allow_reversing: false`, `use_rotate_to_heading: true` and
`use_collision_detection: true`. Keep obstacle and costmap processing
active. Remove backup from the Behavior Server and any referenced
`BackUp` recovery action in the chosen behavior trees until reverse
floor motion is validated. Review the `Twist` publisher topology so a
single final Nav2 writer is remapped to `/amr/nav2_cmd_vel`.
See the [Humble Nav2 configuration](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml),
[RPP parameters](https://github.com/ros-navigation/navigation2/tree/humble/nav2_regulated_pure_pursuit_controller)
and [default recovery tree](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml).

The 5 RPM threshold corresponds to about 0.0228 m/s in straight motion and
0.152 rad/s for a symmetric in-place rotation. In curves the inside wheel
can fall below the minimum even above the straight-line threshold. Approach
deceleration and heading alignment can therefore request inhibited setpoints.
Use measured floor stopping and tracking to select goal tolerances and
rotate-to-heading settings. Allow the progress checker enough time and a
realistic distance for these slow speeds, in-place turns and verified stop
transitions. Humble's SimpleProgressChecker measures translational progress.
Persistent inhibition is a navigation failure. Inspect the requested wheel
pair, odometry, local path and progress state before changing parameters or
accepting any goal result. The raised-wheel 2–5 RPM data and the new offline
tests do not establish floor traction, tracking, reverse performance or
autonomous safety.

## Phase 4L.6D.4 link fault investigation

The failed source-loss CSV records a bridge fault in `WAIT_READY`, before
the first arm. The firmware was idle, had zero PWM and reported no firmware
fault. The CSV has a single status sample from that session, so it does not
show where the preceding status samples or clock replies were delayed.

### Confirmed software failure paths

- **Probe-dependent liveness.** Baseline `318a3b5` returns from the status
  callback before updating liveness when a status lacks a clock probe. A
  controlled replay of valid same-session statuses at 61 ms intervals,
  without probes, reproduces `bridge status stream lost`. Status and probe
  are now validated separately. Fresh, authorized status can maintain
  telemetry liveness. Only a valid four-timestamp exchange can renew
  clock authority.
- **Executor ordering.** On the installed Humble executor, the wait set
  yields ready timers before ready subscriptions on the same node. The
  metadata override preserves that order. An isolated ROS regression
  confirms it with a pending String sample. The baseline watchdog then
  reproduces the false timeout if a valid status arrived at 205 ms and the
  timer runs first at 240 ms. At the deadline boundary the adapter now takes
  at most one pending status before declaring timeout. The bridge uses the
  same bounded check for pending clock replies. A baseline replay also
  reproduced clock expiry when a valid reply arrived about 982 ms after the
  previous proof and was processed 40 ms later. Only a validated DDS
  receipt before the applicable deadline can prevent the fault. Samples
  received after a real gap, expired proofs and stale callback data still
  fail closed. Receipt time is tracked separately from processing time.
- **Repeated graph work.** Each baseline adapter status callback queries
  both the raw source graph and the bridge status graph. Status processing
  now checks the status writer only. The regular adapter timer and the raw
  callback still check both endpoints, including immediately before
  forwarding any motion sample. Commissioning bridge control and velocity
  callbacks retain endpoint checks. The eliminated lookup was redundant.
  No field measurements attribute the fault to graph cost.

The hardware trigger remains unconfirmed. The reliable status writer and
best-effort depth-one reader can communicate, but a matched reader can still
lose a sample or replace a pending sample. Status QoS is preserved to avoid
adding reliable-reader backpressure to the bridge. Bridge timers and
subscriptions share one thread. Commissioning adds graph inspection, clock
handling and, during drive, UART work relative to read-only operation.
A delayed callback, executor or OS scheduling, slow UART transactions
and DDS or network delays must be distinguished using an instrumented
commissioning run. An ICMP ping measures a different path. The reported
healthy read-only timing cannot rule out commissioning stalls.

The 230 ms status deadline, 230 ms motion deadman and command freshness
checks, ±20 ms clock bounds, one-second proof lifetime and independent
300 ms firmware heartbeat are preserved. A real gap or validation failure
still latches a fault. The diagnostic code requires an explicit option on
the live bridge or adapter and never clears a fault.

### Deploy and run the isolated link check

Stop existing test participants, then copy the same updated Python sources
to both hosts. For an existing checkout on `robot1`, run from the laptop's
updated checkout.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
scp amr_ground_protocol.py amr_link_metrics.py amr_ros2_bridge_v3_2.py robot1:~/amr_phase_v3_work/ESP32_AMR/
scp tools/amr_cmd_vel_adapter.py tools/amr_link_diagnostics.py robot1:~/amr_phase_v3_work/ESP32_AMR/tools/
```

Use an unused isolated ROS domain and matching diagnostic session on the
trusted laptop/Pi LAN. Start the bridge side first and launch the adapter
within 15 seconds. Choose a new session and output names for each run.
The diagnostic never opens UART or publishes velocity. It advertises an
unused stamped endpoint inside its diagnostic topic prefix so the real
ownership/discovery checks still run. This test exercises the middleware
link and clock exchange without simulating UART workload. At the end of a healthy run, the adapter sends a
diagnostic-only completion marker so deliberate teardown can be separated
from publisher disappearance during the measurement.

On the Raspberry Pi:

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=0
SESSION=6845d0bd00000000000000000000000d
python3 -B tools/amr_link_diagnostics.py bridge --domain-id 184 --session "$SESSION" --duration 145 --json ./link-pi.json
```

On the laptop:

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=0
SESSION=6845d0bd00000000000000000000000d
python3 -B tools/amr_link_diagnostics.py adapter --domain-id 184 --session "$SESSION" --duration 120 --json ./link-laptop.json
```

To verify that a real gap still faults, repeat on a new diagnostic session
and give the mock bridge `--pause-status-at 10 --pause-status-for .45`.
Once authority is established, expect nonzero exit and the observed fault
in each JSON. This is a deliberately failing diagnostic scenario.

For a separately authorized commissioning investigation, use the existing
raised-wheel commands in this README and append `--link-diagnostics` to
both V3.2 and the adapter. Leave the raw motion publisher off to compare
stationary commissioning against the isolated test. These processes emit
at most one periodic summary per ten seconds through an asynchronous
single-item queue and a final summary after cleanup. Percentiles use the
latest 4,096 samples per metric, while maxima and counts are lifetime
values. Inspect the bridge and adapter reports together.

`status_published` and sequence gaps describe the producer and the samples
visible to Python. `status_taken` counts samples dequeued from DDS,
`status_callbacks` counts callbacks entered, and the adapter reports
accepted, ignored and rejected dispositions. The DDS receipt-to-callback
delay identifies samples that reached the local middleware but waited for
Python. If nothing was taken, comparing the two profiles can narrow the
failure, but a sequence gap alone cannot distinguish delivery loss from
a replaced depth-one sample. Missing metadata is recorded as JSON null.
Timer delay is measured against nominal cadence on the local monotonic
clock. Offset bounds and round-trip measurements use the real clock probe
timestamps.

### Offline verification commands

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -v
PYTHONPYCACHEPREFIX=$(mktemp -d) python3 -m py_compile amr_ground_protocol.py amr_link_metrics.py amr_ros2_bridge_v3_2.py tools/amr_cmd_vel_adapter.py tools/amr_link_diagnostics.py tests/test_amr_link_diagnostics.py
```

Verified locally with Humble. All 83 Python tests passed with zero failures
or skips. Syntax checks and the existing native policy test passed. The
120-second localhost diagnostic accepted all 1,999 taken status samples
and verified 780 clock proofs. The maximum DDS status interval was
61.23 ms, with p95 of 60.34 ms. A separate injected 450 ms status pause
latched the adapter at an observed 262.75 ms timeout age and propagated
the fault to the mock bridge. The localhost runs used no UART or motion
traffic. A cross-host stationary commissioning capture is still needed
to identify the field trigger.

## Phase 4L.7B UART safe startup

Pair firmware protocol V3.3 with `amr_ros2_bridge_v3_3.py`. UART1 still uses
GPIO17 TX, GPIO18 RX, 57600 baud, 8N1. The Pi opens `/dev/serial0` exclusively.
V3.3 defaults to `READ_ONLY`. Ground and raised commissioning use the same
session, source, clock proof, deadman and physical cutoff requirements as V3.2.
Use the updated adapter on the DDS host. Its V3.3 path also requires
`uart_link_ready=true` in the authorized Bridge status.

| Request | V3.3 reply or effect |
| --- | --- |
| `VER` | `VERSION PV=3.3 CAP=ARM_CONT,STICKY_FAULT,STATIONARY,BOOT_ID,SAFE_STARTUP`. A build with paired commissioning disabled omits `ARM_CONT`. |
| `CAPS` | `CAPS PV=3.3 CAP=SAFE_STARTUP,UART_DIAG` with `,ARM_LOW,LOW_FIXED_PAIR,LOW_SESSION_15S` appended when the low-speed bench mode is compiled in. |
| `Q` | `PV=3.3`, `LS=<state>` and `SU=<startup total>` accompany the existing feedback. `UE` is the operational UART total and `CF` is the control fault total. |
| `UART_DIAG` | A read-only snapshot with boot identity, link state and both sets of counters. |
| `STOP` | `OK STOP`. Disables PWM and EN, disarms and preserves fault and error history. |
| `LINK_BEGIN <client_nonce>` | `LINK_BEGIN <boot> <client_nonce> <challenge>`. Starts an attempt with motors off and a fresh ESP32 challenge. |
| `LINK_STEP <boot> <challenge> <n>` | `OK LINK_STEP <boot> <challenge> <n>`. Requires STOP within the current attempt and accepts steps 1 through 5 in order. |
| `LINK_COMMIT <boot> <challenge>` | `OK LINK_COMMIT <boot> <challenge>` after all five steps, 500 ms of clean UART, disarm, zero PWM and stationary encoders. |

Boot IDs are eight lowercase hex digits. Client nonces and ESP32 challenges
are sixteen lowercase hex digits. CR or LF terminates a request. The Bridge
verifies the nonce echo and every step response for the current boot and
challenge. It confirms the post-commit `Q` and `UART_DIAG` snapshots before
recording its boot and fault-counter baseline or offering DDS control.

At boot the ESP32 is in `WAIT_LINK`. `STOP`, `VER`, `CAPS`, `Q`,
`UART_DIAG` and the existing `T` echo work there. ARM variants and velocity
requests require `LINK_READY`. An error during the initial `HANDSHAKE`
cancels the attempt, records the event and leaves the motors disabled. Each
ESP32 attempt expires after 2 seconds. The Bridge has a 5-second startup
budget plus bounded in-flight UART and STOP verification time. If it cannot
verify startup, it publishes a fault and inhibits control for that process.

The first transition to `LINK_READY` is the boundary between startup and
operational UART counters for that boot. A healthy reconnect needs a fresh
handshake with outputs disabled. Errors during that reconnect still count
as operational. Any operational UART or parser error latches the firmware
fault and disables both motors. STOP and reconnect preserve the fault. An
ESP32 reset or boot ID change while the Bridge is running latches the Bridge
fault and invalidates encoder continuity and control authority. Recovery
requires a new Bridge process after diagnosing the fault. The legacy
bridges reject the V3.3 protocol, and V3.3 rejects V3.1 firmware.

### Reading UART diagnostics

A reply has the form
`UART_DIAG BOOT=<id> LS=<state> READY=<0|1> SU=<startup> UE=<operational> LAST=<event|NONE> US=<us> S=<csv> O=<csv>`.
`US` is the firmware detection time in microseconds since ESP32 boot.
`S` and `O` contain startup and operational counts in this order.

```text
UART_BREAK, UART_BUFFER_FULL, UART_FIFO_OVF, UART_FRAME_ERR, UART_PARITY_ERR,
UART_RX, FRAME_GAP, BAD_BYTE, FRAME_OVERFLOW, BAD_ARM_LOW, BAD_V, COMMAND,
LINK_PROTOCOL, UART_QUEUE_FULL
```

Counts saturate at the unsigned 32-bit maximum and persist across STOP and
reconnect until ESP32 reset. The firmware counts events delivered by ESP-IDF.
`UART_QUEUE_FULL` signals that some event detail could have been lost in the
driver queue. The counters cover the period after the UART driver starts.

`/amr_bridge/status` publishes `uart_startup_state`, `uart_link_ready`,
`uart_startup_errors`, `uart_operational_errors`, `uart_last_error_event`
and `uart_last_error_us`. The latest event comes from `UART_DIAG` at startup
and after the Bridge inhibits control on a fault. `Q` carries totals on the
normal control path. A temporarily unavailable diagnostic field is `null`.
For the full per-event counts on the Pi, stop the Bridge to release the port
and query directly.

```bash
python3 -B - <<'PY'
from amr_ros2_bridge_v3_1 import exclusive_uart

with exclusive_uart('/dev/serial0') as uart:
    print(uart.exchange('UART_DIAG', 'UART_DIAG ', prefix=True, drain=True,
                        reply_limit=512, timeout=0.15))
PY
```

### Offline checks and ESP32-S3 build

The Python tests use a fake UART device and clock for the startup and motion
scenarios. The native C tests exercise firmware startup policy and the
existing low-speed policy without peripherals.

```bash
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -v
native_test_dir=$(mktemp -d)
for test in test_low_speed_policy test_uart_startup; do
    cc -std=c11 -Wall -Wextra -Werror -pedantic -I main "tests/$test.c" -o "$native_test_dir/$test" &&
        "$native_test_dir/$test" || exit 1
done
```

Build with ESP-IDF 6.1 for ESP32-S3 with 16 MB flash.

```bash
source ~/.espressif/tools/activate_idf_v6.1.sh
idf.py --version
idf_build_dir=$(mktemp -d)
printf 'CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y\n' > "$idf_build_dir/sdkconfig.defaults"
idf_args=(-B "$idf_build_dir/build" -D "SDKCONFIG=$idf_build_dir/sdkconfig"
          -D "SDKCONFIG_DEFAULTS=$idf_build_dir/sdkconfig.defaults" -D IDF_TARGET=esp32s3)
idf.py "${idf_args[@]}" build
```

### Manual flash and Pi deployment

Physically isolate motor power, verify the cutoff and stop the Bridge and
command sources before flashing. With the logic supply on, set `ESP_USB_PORT`
to the ESP32's USB programming device on the build host and flash the image
manually from the same shell.

```bash
idf.py "${idf_args[@]}" -p "$ESP_USB_PORT" flash
```

Set `PI_HOST` to the Pi SSH destination. Copy the committed branch to a
separate directory on the Pi. Use this same revision of the adapter and
commissioning tools on the DDS host.

```bash
git archive phase4l-uart-startup-v3-3 |
    ssh "$PI_HOST" 'mkdir -p ~/amr_uart_v33 && tar -xf - -C ~/amr_uart_v33'
```

On the Pi, source ROS 2 Humble and use the same isolated ROS domain on each
DDS host. Start in read-only mode with motor power isolated. An optional
`--link-diagnostics` flag emits the existing Link Diagnostics summaries.

```bash
cd ~/amr_uart_v33
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
python3 -B amr_ros2_bridge_v3_3.py --port /dev/serial0 --link-diagnostics
```

### Cold-boot validation with motor power isolated

1. Leave motor power physically isolated and keep command publishers off.
   Verify the E-stop and secure the wheels before powering the logic.
2. Shut down the Pi cleanly, then remove logic power from both devices. Apply
   logic power to the Pi and ESP32 together. Wait for Pi login without
   resetting the ESP32. Ensure only the intended process will open
   `/dev/serial0`, which should resolve to `/dev/ttyAMA0`.
3. Before starting the Bridge, issue `UART_DIAG` on the Pi and record the
   boot ID, `WAIT_LINK`, the startup counts and the latest event. Check
   `READY=0` and `UE=0`.
4. Run Bridge V3.3 in read-only mode. In another terminal, run
   `ros2 topic echo --once /amr_bridge/status`. Confirm `LINK_READY`, the
   same boot ID, `stop_verified=true`, A=0, RUN=0, zero PWM, stationary
   feedback, valid encoder continuity and zero operational/control faults.
   Compare startup counts with the pre-handshake snapshot. Any increase should
   appear in diagnostics. An error during an attempt requires a fresh
   handshake.
5. Repeat the simultaneous power cycle several times and record results per
   boot ID. If the Bridge faults, record its reason and the full `UART_DIAG`
   response. Keep motor power isolated throughout this procedure.

Offline regression and the firmware build do not establish a cold-boot
result on the robot.

### Rollback to firmware V3.1 and Bridge V3.2

Keep motor power isolated and stop the V3.3 Bridge and adapter. Use the
known-good V3.1 image, or build it with ESP-IDF 6.1 from the original HEAD
in a separate worktree.

```bash
git worktree add --detach ../ESP32_AMR_v31_rollback 6f07c6b7add5b2deadd084eca6735658b7b8fea8
cd ../ESP32_AMR_v31_rollback
```

Repeat the build steps with a fresh temporary build directory, then flash
that image manually. On the Pi and DDS host, use the previous deployment
from the same revision. Start `amr_ros2_bridge_v3_2.py --port /dev/serial0`
in read-only mode and confirm protocol 3.1 and verified stationary STOP
with motor power still isolated.

## Phase 6D.3 real Nav2 trial

The laptop retry log recorded a 234.75 ms DDS receipt gap before the first
goal. The late sample's Pi source timestamp was 205.66 ms after the previous
laptop receipt on the two hosts' clocks. Adapter callback delay peaked at
0.304 ms and timer intervals peaked at 40.20 ms. The receipt gap had already
occurred before adapter processing. The Pi retry log requires a Pi login
to distinguish delays in UART, DDS publication and Pi scheduling. On the
next run compare the bridge's `uart_query_ms`,
`status_publish_ms`, `joint_publish_ms`, `timer_execution_ms` and
`timer_interval_ms` with the adapter's DDS receipt intervals.

For Nav2, the bridge defaults to asynchronous publication with Fast DDS.
Status is queued before joint telemetry. Both writers keep only the latest
sample with a 230 ms lifespan and remain compatible with reliable readers.
Fast DDS handles transmission in its own worker. The Humble Python binding
holds the GIL during publication. [Fast DDS publication modes](https://github.com/ros2/rmw_fastrtps/blob/humble/README.md)
[Humble publisher implementation](https://github.com/ros2/rclpy/blob/humble/rclpy/src/rclpy/publisher.cpp#L113-L125)

Disarmed Nav2 sessions tolerate a status gap within the existing one-second
clock-proof lifetime. The adapter suspends forwarding at 230 ms and requires
a new source sample after recovery. Once a nonzero command is forwarded,
the 230 ms status deadline applies until verified stationary feedback covers
that command. The bridge independently enforces the original command's
230 ms movement deadline and firmware independently enforces its 300 ms
heartbeat. A fresh terminal zero triggers verified STOP and allows silence.
Silence after an admitted movement without a terminal stop triggers a fault.

Keep the adapter on the laptop with the sole Nav2 Twist publisher.
Raw Twist DDS timestamps are checked on their host. The bridge and adapter
use the existing Pi–laptop clock proof and pin publisher endpoints. Moving
only the adapter to the Pi would leave the remote raw publisher outside
that proof.

### Deploy and check stationary communication

On the laptop, copy the changed bridge dependencies into the existing V3.3
deployment. Set `PI_HOST` to the working Pi SSH login. The last deployment
used the following address and directory.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
git switch phase6d-nav2-stable
PI_HOST=ubuntu@192.168.50.11
scp amr_ground_protocol.py amr_ros2_bridge_v3.py amr_ros2_bridge_v3_2.py "$PI_HOST:~/amr_uart_v33/"
```

Stop the previous bridge and adapter, cancel any active goal, and isolate
motor power. Keep the existing LiDAR, robot-state publisher, wheel odometry
and AMCL running with the saved map. In each ROS terminal source Humble and
use the robot's existing domain, shown here as 42. If the laptop Nav2 launch
is down, start it in a separate laptop terminal.

```bash
source /opt/ros/humble/setup.bash
source ~/dev_ws/install/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
ros2 launch ~/dev_ws/config/navigation_amr.launch.py \
    params_file:="$HOME/dev_ws/config/nav2_amr_real.yaml" \
    use_sim_time:=False autostart:=True
```

On the Pi, start Bridge V3.3 and type `CLEAR_AREA_CUTOFF_READY`. Keep
this terminal open for STOP verification. The 30-second movement budget
starts at the first arm.

```bash
cd ~/amr_uart_v33
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
RMW_IMPLEMENTATION=rmw_fastrtps_cpp RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS \
    python3 -B amr_ros2_bridge_v3_3.py --port /dev/serial0 --ground-control \
    --source nav2 --session-seconds 30 --link-diagnostics 2>&1 | tee -a ~/nav2_bridge_6d3.log
```

On the laptop, confirm `ros2 topic info -v /amr/nav2_cmd_vel` shows exactly
one local Nav2 publisher. Paste the bridge session ID at `read` and type
`ACTIVATE <session-id>` at the adapter prompt. The stationary check keeps
the status and clock exchange live with velocity forwarding disabled.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
read -r SESSION
python3 -B tools/amr_cmd_vel_adapter.py --session "$SESSION" --source nav2 \
    --stationary-check --link-diagnostics 2>&1 | tee ~/nav2_adapter_6d3_stationary.log
```

In another laptop terminal with the same ROS environment, wait for the
first status to show `OWNED`, `READY`, `stationary_ready=true`, valid encoder
continuity, no firmware or bridge fault and zero PWM with both arm and run
false. Observe for at least 120 seconds and confirm the same healthy state
and session at the end. Check both logs for faults during the interval.

```bash
ros2 topic echo --once /amr_bridge/status
timeout --signal=INT 125s ros2 topic hz /amr_bridge/status
ros2 topic echo --once /amr_bridge/status
```

### Run one short goal and recover

Keep the physical cutoff within reach. After the stationary check, stop
the adapter and bridge with Ctrl+C and confirm the bridge prints
`Final STOP and stationary feedback verified`. Restart the bridge with
the same Pi command and use its new session ID in the laptop command
below. Keep the localization and navigation processes running. Verify
the robot's pose, clear path and healthy `OWNED` / `READY` status before
enabling motor power.

```bash
read -r SESSION
python3 -B tools/amr_cmd_vel_adapter.py --session "$SESSION" --source nav2 \
    --link-diagnostics 2>&1 | tee ~/nav2_adapter_6d3_motion.log
```

In a separate laptop ROS terminal, use the map pose to choose a goal
approximately 0.25 m straight ahead in clear space with the current yaw.
Enter the goal's map-frame X and Y and normalized yaw quaternion Z and W
when prompted by `read`.

```bash
ros2 run tf2_ros tf2_echo map base_link
# Stop tf2_echo with Ctrl+C after obtaining the pose.
read -r X Y QZ QW
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {z: $QZ, w: $QW}}}}" \
    --feedback
ros2 topic echo --once /amr_bridge/status
```

Confirm the action reports `SUCCEEDED`, then wait for `READY` and confirm
verified stationary STOP, zero PWM and disarmed firmware. The 5 RPM floor corresponds to
approximately 0.023 m/s straight or 0.152 rad/s for in-place rotation.
Fresh RPP commands below that floor are inhibited. A change of driven
wheel or direction requires a confirmed stop before a new command can arm.
Check any repeated `LOW_SPEED_INHIBITED` against the requested wheel pair,
particularly on tight curves and during final heading alignment.

Verify physical loss behavior separately with both wheels raised and the
motor cutoff ready. Use the existing `source-loss` commissioning profile
above with `amr_ros2_bridge_v3_3.py --raised-commissioning --source commissioning`.
Confirm `FAULT_LATCHED`, `stop_verified=true`, zero PWM and disarmed
firmware. If any run faults, cut motor power, cancel the active
goal, stop the adapter and bridge, and capture the fault reason. A
host-only fault with healthy firmware can recover by starting those two
processes and confirming a new session. A firmware fault or unverified STOP
requires diagnosis with motor power isolated before another activation.

## Phase 6D.5 Nav2 idle DDS timestamp fault

The physical stationary check reached `READY`, `OWNED` and `VERIFIED`.
At the fault the robot was disarmed, with verified STOP, valid encoder
continuity and no firmware or UART fault.

| Event from the adapter retry log | Timestamp (ns) |
| --- | ---: |
| Last accepted status DDS receipt | 1795807564917181398 |
| Rejected sample DDS source on the Pi | 1795807565037479194 |
| Rejected sample DDS receipt on the laptop | 1795807565248252211 |
| Laptop adapter callback entry | 1795807565248375691 |

The source-to-receipt difference across the host clocks was **210.773 ms**.
Receipt to adapter callback took **0.123 ms**. The source age at callback
entry was **210.896 ms**, or **230.896 ms** with the 20 ms skew margin.
That crossed the 230 ms source freshness limit. The **331.071 ms** gap
between receipts was within the existing one-second idle status deadline.
The bridge's last reported clock offset bounds were **−3.229 to +2.105 ms**,
and the last valid proof was **440.289 ms** old when the bridge latched.

At the first post-fault report the adapter's maximum callback queue delay
was 0.708 ms and its maximum timer interval was 41.379 ms. The bridge's
maximum timer interval was 260.780 ms. Its maximum Q, status publication
and joint publication times were 36.720 ms, 14.841 ms and 226.008 ms,
respectively. These cumulative maxima show bridge-side stalls occurred.
The rejected sample was already late when DDS delivered it to the laptop.
The available reports leave the exact upstream source of that sample's
delay unresolved.
[Adapter diagnostic log](/tmp/amr_6d5/nav2_adapter_6d3_stationary.log:15)
[Bridge diagnostic log](/tmp/amr_6d5/nav2_bridge_6d3.log:39)

After verified disarmed idle, the adapter discards an age-only failure
from the pinned bridge and pauses command admission. Only a fresh verified
idle status can restore admission, and only newly published commands can pass after
that recovery. Discarded samples contribute no receipt, probe or ownership
update. The diagnostic counter is `status_reason:stale_idle_telemetry`.
Invalid clock metadata, publisher conflicts, loss of fresh communication
and stale telemetry during possible motion still fault. The bridge's clock
proof expiry, 230 ms motion deadline and firmware's 300 ms heartbeat still
apply independently.

### Deploy and rerun

Only `amr_ground_protocol.py` and `tools/amr_cmd_vel_adapter.py` need
deployment, both on the laptop. When running from the updated checkout,
the commands below load both files directly. For a separate laptop
deployment directory, run these two commands from the updated checkout
with `ADAPTER_DEPLOY_DIR` set to that directory.

```bash
install -D -m 0644 amr_ground_protocol.py "$ADAPTER_DEPLOY_DIR/amr_ground_protocol.py"
install -D -m 0644 tools/amr_cmd_vel_adapter.py "$ADAPTER_DEPLOY_DIR/tools/amr_cmd_vel_adapter.py"
```

Use the Pi bridge command in Phase 6D.3 to start a new session after the
latched fault. With motor power isolated, use the new session ID and type
`ACTIVATE <session-id>` at the adapter prompt.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0
read -r SESSION
python3 -B tools/amr_cmd_vel_adapter.py --session "$SESSION" --source nav2 \
    --stationary-check --link-diagnostics 2>&1 | tee ~/nav2_adapter_6d5_stationary.log
```

Verify a continuous 120-second stationary run before following the
Phase 6D.3 short-goal procedure. Automated verification passed all 107
Python tests and both native C suites. The new tests replay the
measured delay, exercise fresh-status recovery, and verify that stale
active telemetry, invalid clocks, expired proof and persistent loss
still fault. A local ROS stack with mock UART and synthetic LiDAR stayed
owned and disarmed for 120 seconds across an injected bridge pause.
The adapter discarded one additionally delayed status and recovered.
The mock UART received zero arm or velocity frames. A separate mock-UART
DDS test verified STOP after command loss and no rearm on new samples.
The robot stationary rerun and floor goal remain pending.

## Phase 6D.8 telemetry isolation and real Nav2 launch

The Pi's control timer called `/joint_states` publication inline. Phase
6D.7 recorded **424.182 ms** in that call, **457.853 ms** in the timer and
a **460.025 ms** timer interval. UART Q measured **30.385 ms** median and
**47.205 ms** maximum. Status publication reached **20.561 ms**. Laptop
timer spacing peaked at **40.870 ms** while its DDS status gap reached
**2,821.550 ms**.

The final accepted status had Pi source timestamp `1795810400386468555`
and laptop receipt timestamp `1795810400388927588` ns. The final valid
proof reply reached the Pi at `1795810400391241419` ns, **4.773 ms** after
the status source on the same clock. The bridge faulted when the proof
was **1.043 s** old. The adapter faulted after **1.040 s** without valid
status. The 424 ms maximum first appeared in the Pi summary that
reported the fault. These summaries establish that joint publication
blocked the control timer. They do not resolve the sequence of delays
across the entire 2.822 s DDS gap. [Pi diagnostic log](/home/tanloc/amr_debug/phase6d7/nav2_bridge_6d7.log:51)
[Laptop diagnostic log](/home/tanloc/amr_debug/phase6d7/nav2_adapter_6d7.log:32)

Nav2's bridge now hands each validated encoder measurement to a separate
process through a single shared slot. The control timer skips a contended
handoff. The publisher takes only a newer measurement and drops data
older than 230 ms before calling DDS. It preserves the Q measurement
timestamp in the JointState header. The existing reliable ROS topic and
wheel joint names are retained. The worker has its own Python interpreter
and DDS participant. UART, STOP, command checks and clock proof stay on
the bridge executor. The authority status and clock challenge also stay
on that executor with their existing QoS and deadlines.

On local Humble with `rmw_fastrtps_cpp` 6.2.11, a native probe read the
effective DataWriter QoS for both `/amr_bridge/status` and `/joint_states`
as **ASYNCHRONOUS**. The Pi start command explicitly selects that mode and
disables XML overrides of the writer mode. The effective writer QoS on
the physical Pi still needs confirmation. [Humble Fast DDS publication configuration](https://github.com/ros2/rmw_fastrtps/blob/humble/README.md#change-publication-mode)

### Deploy the two bridge files from the laptop

Use the existing V3.3 deployment directory on the Pi. The commands below
use the Pi address and directory from the previous run. The laptop
adapter uses the same Phase 6D.5 files already in this checkout.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
git switch phase6d-nav2-stable
PI_HOST=ubuntu@192.168.50.11
scp amr_ros2_bridge_v3_2.py amr_joint_telemetry.py "$PI_HOST:~/amr_uart_v33/"
```

### Start from closed terminals

Isolate motor power and keep the physical cutoff within reach. Run this
environment setup in **each terminal** on both hosts. On the laptop,
also source the existing robot workspace.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Laptop only
source ~/dev_ws/install/setup.bash
```

Check synchronized clocks on both hosts with `chronyc tracking`. Keep
the laptop adapter with the single local Nav2 Twist publisher so the
existing Pi–laptop proof continues to cover the remote command path.

**Pi terminal 1 · LiDAR.** If the driver is installed in an overlay, source
that overlay first. These settings match the existing RPLIDAR launcher.

```bash
if [ -f "$HOME/dev_ws/install/setup.bash" ]; then source "$HOME/dev_ws/install/setup.bash"; fi
ros2 run rplidar_ros rplidar_composition --ros-args \
    -p serial_port:=/dev/ttyUSB0 -p serial_baudrate:=115200 \
    -p frame_id:=laser_frame -p scan_mode:=Standard -p angle_compensate:=true
```

**Pi terminal 2 · Bridge and joint publisher.** Type
`CLEAR_AREA_CUTOFF_READY` and copy the printed session ID. This command
starts both bridge processes and logs them together.

```bash
cd ~/amr_uart_v33
RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS RMW_FASTRTPS_USE_QOS_FROM_XML=0 \
    python3 -B amr_ros2_bridge_v3_3.py --port /dev/serial0 --ground-control \
    --source nav2 --session-seconds 30 --link-diagnostics 2>&1 | tee -a ~/nav2_bridge_6d8.log
```

**Laptop terminal 1 · Robot State Publisher.**

```bash
ros2 launch my_amr rsp.launch.py sim_mode:=false use_ros2_control:=false use_sim_time:=false
```

**Laptop terminal 2 · Wheel odometry.**

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
python3 -B amr_odom_from_joints.py
```

**Laptop terminal 3 · Saved map and AMCL.** Use the saved map for the
current floor. This command uses the established home trial map.

```bash
ros2 launch nav2_bringup localization_launch.py \
    map:="$HOME/dev_ws/maps/amr_home_trial_01.yaml" \
    params_file:="$HOME/dev_ws/config/amcl_amr.yaml" use_sim_time:=False autostart:=True
```

**Laptop terminal 4 · RViz.** Select `2D Pose Estimate` and set the robot's
actual map pose. Confirm the scan aligns with the saved map.

```bash
rviz2 -d "$HOME/dev_ws/config/amr_navigation.rviz"
```

**Laptop terminal 5 · Navigation.**

```bash
ros2 launch "$HOME/dev_ws/config/navigation_amr.launch.py" \
    params_file:="$HOME/dev_ws/config/nav2_amr_real.yaml" use_sim_time:=False autostart:=True
```

**Laptop terminal 6 · Stationary adapter.** Paste the bridge session ID at
`read`, then type `ACTIVATE <session-id>` at the prompt. The stationary
mode leaves velocity forwarding disabled.

```bash
cd ~/amr_phase_v3_work/ESP32_AMR
read -r SESSION
python3 -B tools/amr_cmd_vel_adapter.py --session "$SESSION" --source nav2 \
    --stationary-check --link-diagnostics 2>&1 | tee ~/nav2_adapter_6d8_stationary.log
```

**Laptop terminal 7 · Verify and send the short goal.** Confirm that
`/joint_states` has one `amr_joint_telemetry` publisher, the Nav2 command
topic has one publisher and the navigator is active. Wait for `OWNED`,
`VERIFIED`, `READY` and `stationary_ready=true` with zero PWM and the
firmware disarmed. Confirm the same healthy session after the timed run
and check both logs for faults during that interval.

```bash
ros2 topic info -v /joint_states
ros2 topic info -v /amr/nav2_cmd_vel
ros2 lifecycle get /bt_navigator
ros2 topic echo --once /amr_bridge/status
timeout --signal=INT 125s ros2 topic hz /amr_bridge/status
ros2 topic echo --once /amr_bridge/status
```

After the stationary check, stop the adapter and bridge with Ctrl+C. Wait
for `Final STOP and stationary feedback verified` on the Pi. Restart the
bridge in Pi terminal 2, then run the motion adapter in laptop terminal 6
using the new session ID and a new `ACTIVATE` confirmation.

```bash
read -r SESSION
python3 -B tools/amr_cmd_vel_adapter.py --session "$SESSION" --source nav2 \
    --link-diagnostics 2>&1 | tee ~/nav2_adapter_6d8_motion.log
```

Verify the map pose, clear path, and healthy `OWNED` / `READY` status
before enabling motor power. In laptop terminal 7, use the pose output
to select a map goal approximately 0.25 m straight ahead with the same
yaw. Enter goal X, Y and the current yaw quaternion Z and W after stopping
`tf2_echo` with Ctrl+C.

```bash
ros2 run tf2_ros tf2_echo map base_link
read -r X Y QZ QW
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {z: $QZ, w: $QW}}}}" \
    --feedback
ros2 topic echo --once /amr_bridge/status
```

Confirm `SUCCEEDED` and wait for the bridge to return to verified stationary
`READY` with zero PWM and the firmware disarmed. After a fault, cut motor
power, cancel the goal and stop the adapter and bridge. A host-only fault
with healthy firmware can recover by restarting those two terminals and
explicitly activating the new session. Keep LiDAR, odometry, localization
and Nav2 running. If STOP is unverified or the firmware has a fault, keep
motor power isolated while diagnosing it.

### Verification results

- All **109 Python regressions** and both native C suites passed.
- The local full ROS stack ran for **120.001 s** using mock UART and
  synthetic LiDAR. Native Fast DDS write calls were blocked for **450 ms**
  and **1.2 s** in the joint publisher. The bridge timer's maximum
  interval was **60.127 ms**, and the adapter's maximum DDS status
  interval was **60.554 ms**. The mock firmware received zero arm or
  velocity frames.
- A local **0.28 m** `NavigateToPose` goal in a synthetic room succeeded
  with motion observed on mock firmware. The bridge returned to verified
  stationary `READY`, disarmed with zero PWM.
- Separate mock-UART DDS runs verified STOP on source silence and when
  the adapter process was suspended while raw commands continued.
  New commands could not rearm either latched session. The isolation
  regression also verifies STOP when an idle clock proof expires while
  the joint publisher remains blocked.
- Physical-Pi verification still requires the stationary run and short
  floor goal above. The SSH host responded but did not accept the
  available noninteractive credentials.
