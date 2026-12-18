"""Commissioning aid for a physically restrained KUKA. Not safety-rated."""
from collections import deque
import math
import os
import re
import select
import sys
import time

PULSE_SECONDS = .1
CONFIRM_SECONDS = 20
DIRECTIONS = {'forward': (.03, 0.), 'turn': (0., .03),
              'reverse': (-.03, 0.), 'right': (0., -.03)}
KEY_DIRECTIONS = {'W': 'forward', 'S': 'reverse', 'A': 'turn', 'D': 'right'}
STREAM_MODES = ('held', 'continuous')
MODES = ('forward', 'turn', 'keyboard') + STREAM_MODES
HOLD_LIMIT = 1.0
HOLD_LEASE = .12
HOLD_PERIOD = .05

def confirmed_direction(mode, token):
    if mode in ('keyboard',) + STREAM_MODES and token.startswith('GO ') and token[3:] in KEY_DIRECTIONS:
        return KEY_DIRECTIONS[token[3:]]
    if mode in ('forward', 'turn') and token == 'GO':
        return mode
    raise ValueError('Unexpected confirmation token')


def permit(status, battery, status_age, battery_age, publishers, subscribers, idle=True):
    if status is None or battery is None or not 0 <= status_age <= .5 or not 0 <= battery_age <= 8:
        return 'missing or stale telemetry'
    if publishers != 1 or subscribers != 1:
        return 'unexpected command endpoints'
    expected = {'mode': 2, 'motor_enabled': True, 'amr_ready': True,
                'amr_readytomove': True, 'amr_pause': False, 'sleeping': False,
                'amr_lowpower': False, 'amr_offlinestate': False, 'emergency_on': False,
                'obstaclestate_on': False, 'touch_edge_on': 0, 'error_type': 0,
                'error_code': 0, 'cs_isconnection': 0}
    for key, value in expected.items():
        if getattr(status, key, None) != value:
            return 'status: ' + key
    for key in ('charge_status', 'charge_station_status', 'error_code'):
        if getattr(battery, key, None) != 0:
            return 'battery: ' + key
    # Narrow observed test window, NOT an OEM operating specification.
    voltage = battery.voltage
    if not math.isfinite(voltage) or not 48 <= voltage <= 50:
        return 'voltage outside observed bench window (48–50 V)'
    if not math.isfinite(battery.percentage) or not 30 <= battery.percentage <= 100:
        return 'charge outside bench window (30–100%)'
    for key in ('left_speed', 'right_speed', 'left_cmd_speed', 'right_cmd_speed'):
        value = getattr(status, key, None)
        if not isinstance(value, (float, int)) or not math.isfinite(value):
            return 'invalid wheel feedback: ' + key
        if idle and abs(value) > .001:
            return 'wheels or command not at rest'
    if idle and status.motion_state != 0:
        return 'motion state not idle'
    return None


def message(cls, direction=None):
    m = cls()
    m.max_vx, m.max_wx = DIRECTIONS[direction] if direction else (0., 0.)
    m.max_acc = .5 if direction in ('forward', 'reverse') else 1.5
    m.max_wx_acc = .4
    m.delay_ms = 100
    m.remoter_mode = 0
    m.remoter_angle = 0
    return m


def await_hold(seq, direction, end, spin, check, ok):
    """One outstanding challenge; no queued renewals, no automatic resume."""
    expected = 'HOLD {} {}'.format(seq, direction)
    # The desktop responds to a challenge only while the UI still holds input.
    print('NEXT {}'.format(seq), flush=True)
    buf = b''
    while ok() and time.monotonic() < end:
        spin()
        if check(idle=False):
            return False
        if select.select([sys.stdin], [], [], 0)[0]:
            block = os.read(sys.stdin.fileno(), 128)
            if not block:
                return False
            buf += block
            if len(buf) > 128:
                return False
            if b'\n' in buf:
                # A timely explicit release is distinct from a missing lease.
                if time.monotonic() >= end:
                    return False
                if buf == b'RELEASE\n':
                    return 'released'
                return buf == (expected+'\n').encode('ascii')
    return False


def held_loop(direction, publish, spin, check, ok, renew=await_hold, *, duration=HOLD_LIMIT):
    """Stream while each fresh input lease and preflight check remain valid.

    This is a software lease, not an MCU or safety-rated watchdog.
    """
    deadline = math.inf if duration is None else time.monotonic()+duration
    seq = 0
    while ok() and time.monotonic() < deadline and not check(idle=False):
        publish(direction)
        slot = min(deadline, time.monotonic()+HOLD_PERIOD)
        while ok() and time.monotonic() < slot:
            spin()
            reason = check(idle=False)
            if reason:
                return 'preflight changed: '+reason
        if time.monotonic() >= deadline:
            return 'session limit'
        seq += 1
        lease = min(deadline, time.monotonic()+HOLD_LEASE)
        result = renew(seq, direction, lease, spin, check, ok)
        if result is not True:
            reason = check(idle=False)
            if reason:
                return 'guard changed: '+reason
            if result == 'released' and ok():
                return 'operator released'
            return 'input released / lease expired'
    return 'session ended / guard changed'


def run(namespace, direction):
    if not re.fullmatch(r'/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*', namespace) or direction not in MODES:
        raise ValueError('invalid namespace/direction')
    if os.environ.get('ROS_DOMAIN_ID') != '42':
        raise RuntimeError('ROS_DOMAIN_ID must be 42')
    import rclpy
    from nav_interfaces.msg import RemoteControl, RobotStatus, BatteryInfo
    rclpy.init(args=[])
    node = rclpy.create_node('kuka_bench_pulse')
    pub = node.create_publisher(RemoteControl, namespace + '/cmd_vel', 10)
    samples = {'status': (None, -math.inf), 'battery': (None, -math.inf)}
    feedback = None
    buffered = deque(maxlen=256)
    sent = False
    outcome = 'interrupted'
    try:
        def status_cb(msg):
            nonlocal feedback
            samples['status'] = (msg, time.monotonic())
            current = (msg.left_cmd_speed, msg.right_cmd_speed, msg.left_speed, msg.right_speed, msg.error_code)
            if current != feedback:
                buffered.append(current)
                feedback = current
        def battery_cb(msg):
            samples['battery'] = (msg, time.monotonic())
        node.create_subscription(RobotStatus, namespace + '/status', status_cb, 10)
        node.create_subscription(BatteryInfo, namespace + '/battery', battery_cb, 10)
        def check(idle=True):
            now = time.monotonic()
            s, ts = samples['status']; b, tb = samples['battery']
            return permit(s, b, now-ts, now-tb, node.count_publishers(namespace+'/cmd_vel'), pub.get_subscription_count(), idle)
        def spin():
            rclpy.spin_once(node, timeout_sec=.01)
        end = time.monotonic()+15
        reason = check()
        while reason and rclpy.ok() and time.monotonic() < end:
            spin(); reason = check()
        if reason or not rclpy.ok():
            raise RuntimeError('Preflight refused: '+str(reason))
        deadline = time.monotonic()+CONFIRM_SECONDS
        print('READY: confirm local stand, guards, E-stop, then type {} within {} seconds'.format('GO W/A/S/D (one)' if direction in ('keyboard',) + STREAM_MODES else 'GO', CONFIRM_SECONDS), flush=True)
        confirmed = False
        while time.monotonic() < deadline and rclpy.ok():
            spin()
            reason = check()
            if reason:
                raise RuntimeError('Preflight changed: '+reason+'; no motion sent')
            if select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line:
                    raise RuntimeError('Control input closed (EOF); no motion sent')
                try:
                    selected_direction = confirmed_direction(direction, line.strip())
                except ValueError as exc:
                    raise RuntimeError(str(exc)+'; no motion sent')
                confirmed = True
                break
        if not confirmed or time.monotonic() >= deadline:
            raise RuntimeError('Confirmation expired; no motion sent')
        reason = check()
        if reason or not rclpy.ok():
            raise RuntimeError('Final preflight refused: '+str(reason)+'; no motion sent')
        sent = True
        if direction in STREAM_MODES:
            if direction == 'continuous':
                outcome = held_loop(selected_direction, lambda d: pub.publish(message(RemoteControl,d)), spin, check, rclpy.ok, duration=None)
            else:
                outcome = held_loop(selected_direction, lambda d: pub.publish(message(RemoteControl,d)), spin, check, rclpy.ok)
        else:
            outcome = 'single pulse'
            deadline = time.monotonic()+PULSE_SECONDS
            pub.publish(message(RemoteControl, selected_direction))
            while rclpy.ok() and time.monotonic() < deadline:
                spin()
                if check(idle=False):
                    break
    finally:
        try:
            if sent:
                for _ in range(5):
                    pub.publish(message(RemoteControl))
                    spin()
                    time.sleep(.05)
                print('PULSE_ATTEMPTED '+selected_direction+'; ZERO_SENT — software request, not safety stop; '+outcome, flush=True)
                deadline = time.monotonic()+3
                stable_since = None
                rest_reason = 'ROS stopped before rest confirmation'
                while rclpy.ok() and time.monotonic() < deadline:
                    spin()
                    rest_reason = check()
                    if rest_reason is None:
                        if stable_since is None:
                            stable_since = time.monotonic()
                        if time.monotonic()-stable_since >= .3:
                            break
                    else:
                        stable_since = None
                else:
                    for item in buffered:
                        print('Feedback:', item, flush=True)
                    reason = rest_reason or 'rest stability interval not reached'
                    print('CONTROL_ERROR: STOP NOT CONFIRMED: '+reason, flush=True)
                    raise RuntimeError('STOP NOT CONFIRMED: '+reason+' — use hardware E-stop if needed')
                for item in buffered:
                    print('Feedback:', item, flush=True)
                print('REST_REPORTED — verify physically', flush=True)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit('usage: bench_pulse.py /namespace forward|turn|keyboard|held|continuous')
    try:
        raise SystemExit(run(sys.argv[1], sys.argv[2]))
    except Exception as exc:
        print('CONTROL_ERROR: '+str(exc), flush=True)
        raise
