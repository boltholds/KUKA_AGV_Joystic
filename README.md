# KUKA AGV Joystick

Python/Tkinter desktop prototype for testing differential-drive joystick input and observing VDA 5050 MQTT telemetry.

**Motion is simulated only.** The MQTT client subscribes to messages and does not publish orders, velocity commands or instant actions. This prototype is not a safety controller or a replacement for an approved manual control device.

## Windows 11

Install Python 3 with Tcl/Tk, then run in PowerShell:

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe kuka_joystick.py
```

Enter the broker address and numeric robot serial number. Optional MQTT credentials can be entered in memory; do not commit credentials. The connection uses TCP port 1883 and MQTT 3.1.1. Use only a trusted, authorized local network.

- Hold Space and use WASD, or drag the virtual joystick.
- Release the mouse or Space to center input.
- Reset simulation to clear the virtual trajectory.
- Connect to the broker to observe VDA connection, state, visualization and factsheet topics. The broker subscription status is separate from the robot's reported connection state.
- The **Reported state** tab shows operating mode, battery, position, velocity, localization, order/node IDs, diagnostic safety fields and errors when provided. Missing fields are shown as unknown.
- The **Raw JSON** tab exposes the complete latest parsed object for each selected topic; **Copy JSON** copies it without dropping vendor-specific fields.
- Retained messages are labeled separately. State older than 75 seconds and visualization older than 5 seconds are marked stale based on receipt time or source timestamp. These display-only thresholds are configurable in the source; they are not safety timeouts. Connection is a last-reported event, not an independent heartbeat. The local PC must have an accurate clock for source timestamp checks.
- No motion message is sent. Simulated trajectory and reported robot position are separate.

### Capture a real state message

With Mosquitto CLI installed, run in Windows CMD (replace the examples with your own broker and serial):

```cmd
mosquitto_sub -h BROKER_IP -p 1883 -t "uagv/v2/kuka/ROBOT_SERIAL/state" -C 1 -W 65
```

The topic layout and field extraction support the observed KUKA VDA 5050 1.1-style interface; raw payloads are preserved as parsed JSON. The 65-second wait accommodates a 30-second state reporting period. A timeout does not imply that the robot is offline. Do not send an order to force a state response.

## Self-test

```powershell
.\.venv\Scripts\python.exe kuka_joystick.py --self-test
```

The self-test checks joystick normalization, simulated kinematics, topic filtering, JSON parsing, unavailable fields, timestamp freshness and retained messages using synthetic telemetry. The GUI and live MQTT connection require separate testing.

## Integration roadmap

- Verify the supported manufacturer interface for remote manual control.
- Verify the VDA adapter configuration and operating modes.
- Add a map viewer and offline route editor.
- Keep diagnostic monitoring separated from any subsequently validated motion-control integration.
