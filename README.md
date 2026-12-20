# KUKA AGV Joystick

Python/Tkinter desktop prototype for testing differential-drive joystick input and observing VDA 5050 MQTT and native ROS 2 telemetry over SSH.

**The main joystick and WASD default to simulation.** An explicit Windows Real bench mode supports a continuously renewed hold on a restrained robot. MQTT and ROS telemetry clients are read-only. A separate experimental **Bench pulse…** dialog can request one bounded real ROS 2 pulse on a physically restrained robot, after fresh preflight and explicit confirmation. No autonomous real drive or VDA orders are implemented. This prototype is not a safety controller or a replacement for an approved manual control device.

## Windows 11

Install Python 3 with Tcl/Tk, then run in PowerShell:

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe kuka_joystick.py
```

Broker address and numeric robot serial number can be prefilled from .env (see below). Optional MQTT credentials can be entered in memory; do not commit credentials. The connection uses TCP port 1883 and MQTT 3.1.1. Use only a trusted, authorized local network.

- Hold Space and use WASD, or drag the virtual joystick.
- Release the mouse or Space to center input.
- Reset simulation to clear the virtual trajectory.
- Connect to the broker to observe VDA connection, state, visualization and factsheet topics. The broker subscription status is separate from the robot's reported connection state.
- The **VDA state** tab shows operating mode, battery, position, velocity, localization, order/node IDs, diagnostic safety fields and errors when provided. Missing fields are shown as unknown.
- The **VDA JSON** tab exposes the complete latest parsed object for each selected topic; **Copy JSON** copies it without dropping vendor-specific fields.
- Retained messages are labeled separately. State older than 75 seconds and visualization older than 5 seconds are marked stale based on receipt time or source timestamp. These display-only thresholds are configurable in the source; they are not safety timeouts. Connection is a last-reported event, not an independent heartbeat. The local PC must have an accurate clock for source timestamp checks.
- No motion message is sent. Simulated trajectory and reported robot position are separate.

### Optional local connection configuration

Copy the tracked template to an ignored local file beside the application:

```powershell
Copy-Item .env.example .env
notepad .env
```

Set your robot host, ID (numeric VDA serial), SSH user, ROS namespace and
SSH password in that file. Keep the actual password out of Git and chat.
The app reads the address fields at startup, and rereads the password when
you click **Connect ROS 2**. The saved password is used only for the matching
configured SSH host, user and namespace. Editing a target in the GUI requests
a fresh password instead. Remove/comment out KUKA_SSH_PASSWORD to keep the
password prompt; an explicitly empty value uses existing SSH keys/agent.
Use single quotes around a password with spaces or # characters. Values are
not expanded as shell expressions. OS environment variables with the same
names override .env, but a target change does not redirect a file-stored
password. KUKA_MQTT_HOST is optional and defaults to robot host.
MQTT credentials are still entered manually.

The .env file contains plaintext secrets. Restrict its file permissions
and avoid syncing it to shared/cloud-synced folders; prefer SSH keys when
available. No credentials are written by this application. The existing
SSH host-key policy is unchanged. No connection or motion is started
automatically on launch.

### Capture a real state message

With Mosquitto CLI installed, run in Windows CMD (replace the examples with your own broker and serial):

```cmd
mosquitto_sub -h BROKER_IP -p 1883 -t "uagv/v2/kuka/ROBOT_SERIAL/state" -C 1 -W 65
```

The topic layout and field extraction accommodate the observed KUKA v2 topics with 1.1 and 2.0 payloads; raw payloads are preserved as parsed JSON. The 65-second wait accommodates a 30-second state reporting period. A timeout does not imply that the robot is offline. Do not send an order to force a state response.

## Native ROS 2 telemetry over SSH

The Windows application does not need ROS 2, WSL or a server installed on the robot.
It launches a temporary Python subscriber inside the existing `ros2runtime` Docker container.
The executable source is sent through SSH; no robot configuration or persistent service is modified.

1. From Windows PowerShell, check the robot's SSH host key against its trusted fingerprint before accepting it:
   ```powershell
   ssh kuka@192.168.1.208
   ```
   This records the key in the Windows OpenSSH known_hosts file. The application rejects unknown or changed host keys.
2. In that SSH session, check whether you already have permission to access the container:
   ```bash
   docker inspect ros2runtime >/dev/null && echo Docker_OK
   ```
   If ordinary Docker access is unavailable, the application can use existing passwordless `sudo -n docker` permission. If neither works, report the error; do not modify sudoers or Docker group membership just for this prototype. Exit the SSH session.
3. Pull the latest version, install requirements, and run the joystick. Enter the SSH host, user and ROS namespace. Defaults match this particular development robot:
   - SSH: `kuka@192.168.1.208`
   - Domain: `42`
   - Namespace: `/nsid_9c_04_b6_38_05_87`
4. Click **Connect ROS 2**. The app uses the configured local .env password for the matching target, or prompts if none is configured. An empty configured password selects the existing SSH key/agent. MQTT and ROS can be connected independently.
5. The **ROS 2 state** tab shows reported mode, readiness, diagnostic safety flags, position, velocity, controller status, localization, battery fields and application status. **ROS 2 JSON** shows the full received message for each topic; copy it to troubleshoot vendor-specific schemas.

Subscribed ROS topics: `status`, `base_control_status`, `battery`, `localizer_pose`, `app_running_status`. The bridge uses best-effort/volatile subscriptions and sends new samples up to twice per second. It expires on SSH input closure or loss of the client heartbeat (12 seconds). Data age is based on callback receipt and local reception; source sensor timestamps are not independently validated. Stale data is marked and the cache is cleared on disconnect. The diagnostic flags are not safety-rated. Coordinates may be invalid while localization is false. Battery fields are displayed with firmware-native names until their schema is confirmed.

This integration targets the previously inspected KUKA ROS 2 Foxy container; a live test with the actual robot is still required. For connection errors, check the SSH fingerprint, Docker access, namespace and the error text under the SSH controls. No mode or map change is needed for reading.

## Motor lab (isolated simulation)

The `MotorController` is a local command model. The `SimulatedPublisher` is an
in-memory test sink with a bounded 200-frame history, with **no ROS publisher,
network transport or hardware output**. The simulation runs even with SSH and MQTT
disconnected. No vendor command fields are guessed.

- Hold Space + WASD, or press and drag the joystick pad, to enable simulation input.
  Release the deadman, press Escape, use **Stop simulation**, or leave the active
  window to set the simulated output to zero. **Reset simulation / center** also resets
  the simulated trajectory.
- The worker runs independently of Tk at approximately 20 Hz. If GUI input heartbeats
  stop for 250 ms, the simulated output is set to zero; input must be released before
  it can become active again. This is a desktop simulation watchdog, not a safety-rated
  or real-time controller. Operating-system scheduling can delay it.
- Simulation ceiling: 2.00 m/s linear, 0.80 rad/s angular. Default selected velocities remain 0.20 m/s and 0.50 rad/s; default ramps are 0.40 m/s² and
  1.20 rad/s². These are illustrative values for the virtual model only,
  not verified settings for physical motion. Release/watchdog stop immediately in the
  model and does not simulate physical braking distance.
- Open **Motor lab** to compare requested and limited simulated velocities, inspect the
  latest local command frames, and separately see reported KUKA wheel speeds and
  currents from the existing read-only ROS 2 status subscription. Vendor wheel fields
  retain raw names and units. Old samples are labeled stale.
- Continuous physical motor transport remains unimplemented pending verified semantics,
  approved enable/stop behavior and a manufacturer-supported commissioning procedure.

## Self-test

```powershell
.\.venv\Scripts\python.exe kuka_joystick.py --self-test
```

The self-test checks joystick normalization, simulated kinematics, topic filtering, JSON parsing, unavailable fields, timestamp freshness and retained messages using synthetic telemetry. ROS tests cover message parsing, freshness, namespace validation and subscription-only bridge construction. Motor controller tests cover limits, acceleration, deadman, invalid inputs, stale input, watchdog recovery, worker timing and bounded logs. The GUI, SSH connection and live ROS/MQTT data require separate testing.

## Integration roadmap

- Verify the supported manufacturer interface for remote manual control.
- Verify the VDA adapter configuration and operating modes.
- Add a map viewer and offline route editor.
- Keep diagnostic monitoring separated from any subsequently validated motion-control integration.

## TechVill driver core v0.1

The desktop joystick now feeds the existing ramp/deadman model into the shared
`kuka_driver` simulation core; its trajectory uses the same simulated chassis as
the driver CLI. Real robot telemetry remains independent and cannot enable motion.

```bash
python3 -m kuka_driver simulate
python3 kuka_joystick.py --self-test
```

See [DRIVER.md](DRIVER.md) for the architecture, standalone ROS 2 receive-only
probe and verification steps. Live command publishing is intentionally absent:
the native control-mode semantics and controller-level stop/timeout require
confirmation, and hardware commissioning has not been performed. The simulator
and software checks are not safety-rated.

## Restrained bench pulse (experimental)

Only for a rated fixture with clear wheels, an operator at the verified hardware E-stop, approved manual mode and intact safeguards. Start the GUI as usual and select **Bench pulse…**. Select `forward`, `turn`, or `keyboard`, acknowledge the fixture, and click Prepare. Once READY appears, click Send ONE pulse (button modes) or use the keyboard chord within the visible countdown (up to 18 seconds; robot-side window 20 seconds). Each attempt requires a new preparation; no automatic retry. The main-window keyboard and virtual pad are simulated unless explicitly switched to Real bench mode (see below). In the separate Bench pulse window, select `keyboard`, prepare, wait for READY, focus the keyboard pad, then press SPACE and one fresh W/A/S/D key. The robot accepts exactly one whitelisted directional token per preparation, then sends zeros; holding keys does not repeat pulses. SPACE must be pressed after READY. Escape or keyboard focus loss cancels preparation before dispatch. SPACE is a software UI interlock, not a safety-rated enabling device; releasing it cannot retract an already dispatched pulse. W = forward, A = positive yaw, S = reverse, D = negative yaw. Reverse and negative yaw are new unverified physical directions, tested offline only. The remote container checks fresh status and battery, command endpoint counts, stationary wheels and no reported faults. Its conservative observed battery window (48–50 V, 30–100%) is an experimental gate, not a manufacturer rating. It sends one fixed 0.03 m/s or 0.03 rad/s request, targets a nominal 100 ms interval before requesting zero five times, and reports wheel feedback. The desktop must already have SSH host keys and existing Docker permissions; no sudo configuration is changed.

The same test can be run on the robot in `ros2runtime`, after sourcing ROS Foxy and the workspace and setting `ROS_DOMAIN_ID=42`: `python3 bench_pulse.py /your_namespace forward`. Type `GO` only when ready. A zero request, a desktop disconnect or REST_REPORTED is not a safety guarantee. The controller watchdog remains unverified; do not use this tool on the floor or with people near moving parts. Do not retry if the outcome is uncertain; verify physical rest and follow the approved stop procedure.

The manual shell experiments on 18 Dec 2026 confirmed a 0.03 rad/s pulse, wheel feedback and zero return. A subsequent 0.03 m/s pulse produced visibly slight wheel movement; full feedback for that second test was not supplied. The new GUI and automated runner have not been tested on the physical robot.

### Held WASD / virtual joystick (restrained bench only)

Choose `held` in Bench pulse, confirm the fixture and prepare. After READY, hold a fresh W/A/S/D key (no Space) or hold the mouse button on the circular pad and move away from center. Cardinal direction only: W forward, A positive yaw, S reverse, D negative yaw. Center/dead zone, leaving the pad, changing direction, key/mouse release, Escape, lost focus or an unresponsive GUI stops renewing the request. Each new preparation permits one bounded stream with a nominal maximum of **1 second**, using the same fixed 0.03 m/s or 0.03 rad/s request. The robot issues sequential challenges and expects one matching response while the UI still holds input; no automatic reconnect or restart. The nominal response deadline is 120 ms, and the GUI input freshness limit is 150 ms. The local process sends five zero requests on exit; scheduling, DDS delivery, loss of process/power, and MCU behavior can prevent timely physical stopping. This is not a safety-rated watchdog or an approved enabling device. Use only in the independently restrained test stand with verified safeguards and an operator at the hardware E-stop. This separate diagnostic mode remains time-bounded. The integrated held-mode GUI and robot-side stream are tested offline only.

## Robot feedback synchronization (read-only digital shadow)

Connect ROS 2 from the main window (use the same host and namespace as the bench session). The map selector offers **Simulation**, **Robot shadow** and **Reported map pose**. Robot shadow integrates reported `fused_v` and `fused_w` between consecutive source samples, starting from a user-resettable origin. The bridge targets 10 Hz for RobotStatus and 2 Hz for other topics; actual cadence depends on DDS, serialization and SSH. It sends robot-side monotonic receive timestamps and per-topic emission sequence numbers. Gaps, missing values and reconnects are not interpolated; the picture freezes without current feedback. Relative position is an estimate, not the physical chassis position (particularly on a test stand), and is not feedback into the simulated driver or motion commands. Reported map pose uses `agv_x/y/h` only with fresh telemetry and `localizer_normal == true`. The raw wheel speeds are displayed independently; no assumed wheelbase or encoder unit conversion. The freshness indication is approximate because SSH network transit time is not measured. The visualization is not a safety indicator.

### Main virtual joystick — Real bench

First click **Connect ROS 2** and wait for status feedback, then choose **Real bench** (the default remains Simulation), confirm the fixture/guards/E-stop, and click **Prepare real robot**. The app opens a separate held-mode command channel on the existing authenticated SSH transport without requesting the password again. Both control windows require the same connected target. The SSH reader clears its transient password after login; a manually configured local .env remains on disk. After READY, hold a fresh W/A/S/D key or drag the main circular pad. No Space is required. Simulation sliders never set physical speed; they are hidden in Real bench. Motion settings provides separate bench-only chassis requests (0.01–0.03 m/s and 0.01–0.03 rad/s) and adjustable local simulation acceleration. Changes require an idle control channel and fresh preparation. The main Windows joystick uses a continuously renewed stream with no fixed one-second maximum; it retains the 0.03 request ceiling, robot-side 120 ms challenge deadline, 150 ms local input freshness limit, preflight checks and zero requests. The Windows physical button or key state is checked before motion and during renewal, independently of Tk release events. Other platforms retain the bounded diagnostic mode only. Release, neutral or direction change stops the old request. After a timely explicit release acknowledged by the robot, a zero exit and confirmed rest, the app performs a fresh preflight on the same SSH transport. A fresh WASD key pressed during the ordinary stop/recheck can request the next direction, but it must remain physically held, with GUI focus, fresh local input, no other held direction and a successful rest/preflight result. This transition expires after five seconds, and a released key is never replayed. Otherwise wait for READY and press a direction again. Mouse direction changes still require a new drag. Lease expiry, loss of focus, Escape, Stop or an error require manual preparation. The separate Bench pulse window must be closed before preparing in the main window, and vice versa. Real and simulation paths are mutually exclusive. ROS observer loss also drops the main-pad hold. The digital shadow uses reported velocity feedback, not requested joystick speed. This continuous integration is tested offline only; it is not a safety-rated controller. Independent fixture/guards and the hardware E-stop must remain in service. No automatic motion restart after release or fault.

The main GUI uses fixed panel widths, cached drawing for unchanged pad/map geometry, and a 10 Hz visual redraw limit separate from the input heartbeat. Read-only telemetry and control use separate SSH channels on one authenticated transport; a disconnected reader prevents new motion sessions.

If a real session exits with an error, the Motor lab shows the latest control log first. Use **Copy control log** to retrieve the stored diagnostic messages. An error is not automatically rearmed; investigate the cause and verify rest before starting a new session.


### Real tray commissioning
Select **Real tray** rather than Real bench, verify the unloaded tray and
fixture/guards/E-stop, then prepare and hold Q (CCW) or E (CW). This is
one fixed low-speed 50 ms timeout jog frame per preparation, not continuous
tray control. The existing screen publisher is left intact. The probe checks
the observed OEM endpoint identities, stationary chassis/lift, fresh telemetry
and no preflight tray messages; it cannot provide exclusive source arbitration
on Foxy. Do not use the touchscreen or another controller concurrently.
The 50 ms timeout is documented in the installed TrayJogTurn schema, not
independently verified. After the frame the probe observes the reported angle
and rest; hardware E-stop remains independent. Real lift commissioning is described separately below. No changes were made to chassis control.


For the tray commissioning guard only, the measured wheel-speed diagnostic
band is 0.0031 in firmware-reported units, based on previously observed
idle samples near 0.003. The wheel command and lift limits remain 0.001,
and idle motion state / no chassis command publisher are still required.
This is not an OEM safety threshold. Rejected feedback now identifies
the offending field, measured value and limit.

Tray preflight additionally requires distinct fresh height samples over at least
one second, with no departure from the initial reported height greater than
0.0005 in the reported units through confirmation and the rest observation.
This supplementary diagnostic restriction is not an OEM safety threshold.
The lift speed and command limits are unchanged: investigate any refusal using
a read-only status capture before changing thresholds.

In Simulation, holding Up/Down moves a synthetic local lift model between
0 and 100% (not physical travel or a KUKA speed specification). Opposing
inputs cancel. No lift request is sent over SSH or ROS 2. In Real tray,
lift arrows remain locked; Real lift is a separate full-cycle commissioning mode.
The Motor lab additionally displays reported lift command, current, and
limit feedback; these are diagnostics, not safety-rated indications.


### Real lift — supervised single full cycle
This separate commissioning mode uses the native screen's observed
`load_tray` service, with its configured default travel and observed
operating mode / PLC case. A fresh reported heading is used to request no
heading change. Actual controller behavior has not been tested with this client.
Select Real lift only on an unloaded, approved test bench, with local
operator, clear lift area, and accessible independently verified hardware
E-stop. Do not use any other controller concurrently. Prepare, then hold
Up or Down until one request is dispatched. Each preparation dispatches at
most one full-cycle task. The driver monitors the service response, task
identity, reported position and rest; it does not reserve the robot or
provide exclusive arbitration. The app ID is selected distinct from the
current and previous reported IDs; firmware acceptance is unverified.
The task can continue after input release, GUI close, SSH loss or a software
error. There is NO software cancellation implemented for this mode, and
the observation deadline is NOT a motion timeout. Verify completion locally;
use the local hardware E-stop if needed. No automatic retry or rearming.
The original lift rest-speed limit remains 0.001 reported units.


### Real all — single-channel supervised commissioning

Windows physical keyboard polling is required. Select **Real all**, verify
the unloaded restrained bench, free wheels/tray and local hardware E-stop,
then Prepare. Press a motion key once to select its axis and launch a fresh
robot-side preflight. Release it and press a key of that axis again after
READY. No command is dispatched merely by selecting the axis or by a key
held through preparation. WASD controls chassis, Q/E controls tray, and
Up/Down requests one full OEM lift cycle. Mouse drag remains available in
the separate Real bench mode, not in Real all.

Only one motion worker/channel may be active; there are no queued cross-axis
commands. Chassis motion additionally checks measured lift speed, height
and tray angle and watches for other tray-topic traffic. A new task
requires another fresh preflight after the previous task reports rest and
exits normally. Unexpected feedback, lost input lease or uncertain task
result disarms the combined session. These are software interlocks within
this client; not certified safety functions or exclusive robot arbitration.

Q/E sends repeated native 50 ms-timeout jog frames under fresh physical-input
leases, with the original velocity/acceleration and a one-second commissioning
cap. Release or lease failure ends new requests; no zero-speed/default-speed
tray frame is invented. Check reported angle change and subsequent stable
rest, and verify physical stop locally. The timeout behavior has not yet
been physically validated for a repeated stream; no unrestricted continuous
tray control is enabled. Network delay may interrupt the test.

A lift request is a FULL CYCLE and can continue after release, app exit or
SSH loss. No remote cancellation or safety stop is implemented. Stay at
the approved stand, with local independently available hardware E-stop.
Verify each result physically; do not use other controllers concurrently.

### Motion settings

Open **Motion settings…** above the trajectory. The dialog clears operator input
and disarms real control before changes. Simulation speed (up to 2 m/s, purely
illustrative), angular speed, linear ramp and angular ramp are independent of
the real chassis. The original default settings are retained. The real chassis
profile allows only reduced positive requests within 0.01–0.03 m/s and
0.01–0.03 rad/s. A new prepared channel captures the profile; active channels
cannot be retuned. The remote script validates the bounds independently. The
separate diagnostic pulse, tray, lift, acceleration, zero requests and watchdog
remain unchanged. These limits are commissioning values, not rated or
safety-certified speeds. The new profile has not been validated on hardware.
