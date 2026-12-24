import argparse
import os
from dataclasses import replace
from .core import KukaDriver, RobotStatus, BatteryStatus, SimulatedChassis
from .ros_probe import probe, DEFAULT_NS

def simulate():
    now = [0.0]
    chassis = SimulatedChassis()
    driver = KukaDriver(chassis, clock=lambda: now[0])
    status = RobotStatus(mode=2, amr_ready=True, amr_readytomove=True,
                         motor_enabled=True, amr_pause=False, emergency_on=False,
                         sleeping=False, amr_lowpower=False, amr_offlinestate=False,
                         battery48v_on=True, error_code=0, error_type=0)
    battery = BatteryStatus(0, 0, 70.0, 0)
    driver.update_status(status)
    driver.update_battery(battery)
    driver.arm()
    driver.move(0.1, 0.5)
    for _ in range(10):
        now[0] += 0.05
        driver.update_status(status)
        driver.tick()
    # Explicit rearm after lease expiry.
    now[0] += 0.05
    driver.tick()
    print("SIM move:", round(chassis.x, 6), "m; state:", driver.last_reason)
    driver.arm()
    driver.rotate(0.2, 0.5)
    for _ in range(11):
        now[0] += 0.05
        driver.update_status(status)
        driver.tick()
    print("SIM rotate:", round(chassis.yaw, 6), "rad; state:", driver.last_reason)
    driver.arm()
    driver.move(0.1, 0.5)
    driver.update_status(replace(status, emergency_on=True))
    print("SIM interruption:", driver.last_reason, "command:", chassis.command)
    print("SIMULATION ONLY. No ROS command published.")
    return 0

def main():
    parser = argparse.ArgumentParser(description="TechVill KUKA v0.1; simulation and live receive-only probe")
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("simulate")
    p = sub.add_parser("probe")
    p.add_argument("--namespace", default=os.environ.get("KUKA_ROS_NAMESPACE"), help="robot namespace (required unless KUKA_ROS_NAMESPACE is set)")
    p.add_argument("--seconds", type=float, default=6)
    p.add_argument("--capture", action="store_true", help="passively show native command traffic")
    args = parser.parse_args()
    if args.action == "simulate":
        return simulate()
    if not args.namespace or not args.namespace.startswith("/"):
        parser.error("Provide the robot namespace with --namespace or KUKA_ROS_NAMESPACE")
    if not 0 < args.seconds <= 300:
        parser.error("--seconds must be in (0, 300]")
    if os.environ.get("ROS_DOMAIN_ID") != "42":
        parser.error("Set ROS_DOMAIN_ID=42 for this robot")
    return probe(args.namespace, args.seconds, args.capture)

if __name__ == "__main__":
    raise SystemExit(main())
