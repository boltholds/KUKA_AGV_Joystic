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
- Connect to the broker to observe VDA connection, state, visualization and factsheet topics. Retained messages may be stale.

## Self-test

```powershell
.\.venv\Scripts\python.exe kuka_joystick.py --self-test
```

The self-test checks joystick normalization and simulated kinematics. The GUI and live MQTT connection require separate testing.

## Integration roadmap

- Verify the supported manufacturer interface for remote manual control.
- Verify the VDA adapter configuration and operating modes.
- Add a map viewer and offline route editor.
- Keep diagnostic monitoring separated from any subsequently validated motion-control integration.
