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
BENCH_SPEEDS = (.03, .03) # fixed pulse speeds, not rated speeds
CHASSIS_SPEED_LIMITS = (1.8, 1.047) # continuous chassis command ceilings (m/s, rad/s)

def validate_bench_speeds(speeds):
    v, w = speeds
    if not all(math.isfinite(x) and .01 <= x <= cap for x, cap in zip((v, w), CHASSIS_SPEED_LIMITS)):
        raise ValueError('Chassis speeds must remain within 0.01–1.8 m/s and 0.01–1.047 rad/s')
    return v, w

KEY_DIRECTIONS = {'W': 'forward', 'S': 'reverse', 'A': 'turn', 'D': 'right'}
LIFT_KEYS = {'UP': 0, 'DOWN': 1}
TRAY_KEYS = {'Q': 1, 'E': 0} # CCW / CW, per installed TrayJogTurn.msg
# Observed idle encoder feedback in the supplied test logs reaches +/-0.003.
# This narrow diagnostic band applies to tray bench feedback only, never commands.
TRAY_WHEEL_FEEDBACK_REST = .0031
TRAY_HEIGHT_STABILITY = .0005 # additional diagnostic restriction, not an OEM limit
STREAM_MODES = ('held', 'continuous', 'combined_chassis')
MODES = ('forward', 'turn', 'keyboard', 'tray_pulse', 'tray_hold', 'lift_cycle') + STREAM_MODES
HOLD_LIMIT = 1.0
HOLD_LEASE = .12
HOLD_PERIOD = .05
TRAY_HOLD_LIMIT = 1.0
TRAY_HOLD_PERIOD = .01
TRAY_HOLD_LEASE = .04

def confirmed_direction(mode, token):
    if mode in ('keyboard',) + STREAM_MODES and token.startswith('GO ') and token[3:] in KEY_DIRECTIONS:
        return KEY_DIRECTIONS[token[3:]]
    if mode in ('forward', 'turn') and token == 'GO':
        return mode
    raise ValueError('Unexpected confirmation token')


def permit(status, battery, status_age, battery_age, publishers, subscribers, idle=True, expected_endpoints=(1,1)):
    if status is None or battery is None or not 0 <= status_age <= .5 or not 0 <= battery_age <= 8:
        return 'missing or stale telemetry'
    if (publishers,subscribers) != expected_endpoints:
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


def message(cls, direction=None, speeds=BENCH_SPEEDS):
    v, w = validate_bench_speeds(speeds)
    m = cls()
    dv, dw = DIRECTIONS[direction] if direction else (0., 0.)
    m.max_vx = math.copysign(v, dv) if dv else 0.
    m.max_wx = math.copysign(w, dw) if dw else 0.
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


def held_loop(direction, publish, spin, check, ok, renew=await_hold, *, duration=HOLD_LIMIT, period=HOLD_PERIOD, lease_time=HOLD_LEASE):
    """Stream while each fresh input lease and preflight check remain valid.

    This is a software lease, not an MCU or safety-rated watchdog.
    """
    deadline = math.inf if duration is None else time.monotonic()+duration
    seq = 0
    while ok() and time.monotonic() < deadline and not check(idle=False):
        publish(direction)
        slot = min(deadline, time.monotonic()+period)
        while ok() and time.monotonic() < slot:
            spin()
            reason = check(idle=False)
            if reason:
                return 'preflight changed: '+reason
        if time.monotonic() >= deadline:
            return 'session limit'
        seq += 1
        lease = min(deadline, time.monotonic()+lease_time)
        result = renew(seq, direction, lease, spin, check, ok)
        if result is not True:
            reason = check(idle=False)
            if reason:
                return 'guard changed: '+reason
            if result == 'released' and ok():
                return 'operator released'
            if time.monotonic() >= deadline and ok():
                return 'session limit'
            return 'input released / lease expired'
    return 'session ended / guard changed'



def tray_message(cls, key):
    """One finite jog request, no unconfirmed zero/default-speed command."""
    if key not in TRAY_KEYS:
        raise ValueError('unknown tray direction')
    m=cls()
    m.angular_vel=.03
    m.angular_acc=.4
    m.direction=TRAY_KEYS[key]
    m.delay_ms=50 # explicitly documented timeout example in installed message
    return m


def tray_permit(status,battery,status_age,battery_age,publishers,subscribers,idle=True):
    # Keep all health/endpoint/finite checks. Apply separate command and
    # measured wheel limits here rather than the chassis-specific idle test.
    reason=permit(status,battery,status_age,battery_age,publishers,subscribers,
                  False,expected_endpoints=(2,2))
    if reason:
        return reason
    if idle and getattr(status,'motion_state',None)!=0:
        return 'motion state not idle: '+str(getattr(status,'motion_state',None))
    if getattr(status,'tray_zero_confirm',None) is not True:
        return 'tray not zero-confirmed'
    if getattr(status,'rotatelimit_on',None) is not False:
        return 'tray rotation limit or missing limit feedback'
    for k in ('pod_angle','pod_height','lift_speed','lift_cmd_speed','left_speed',
              'right_speed','left_cmd_speed','right_cmd_speed'):
        v=getattr(status,k,None)
        if not isinstance(v,(int,float)) or not math.isfinite(v):
            return 'invalid auxiliary feedback: '+k
        if k in ('pod_angle','pod_height'):
            continue
        limit=TRAY_WHEEL_FEEDBACK_REST if k in ('left_speed','right_speed') else .001
        if abs(v)>limit:
            return '{} not at rest: {:.6f} (limit {:.4f})'.format(k,v,limit)
    return None



class TrayHeightWindow:
    """Require distinct fresh samples with bounded total height variation."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = self.since = self.last_stamp = None
        self.count = 0

    def unchanged(self, height):
        return (self.anchor is not None and math.isfinite(height)
                and abs(height-self.anchor) <= TRAY_HEIGHT_STABILITY)

    def observe(self, height, stamp):
        if not math.isfinite(height) or not math.isfinite(stamp):
            self.reset()
            return False
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return False
        if not self.unchanged(height):
            self.anchor, self.since, self.count = height, stamp, 1
        else:
            self.count += 1
        self.last_stamp = stamp
        return self.count >= 3 and stamp-self.since >= 1.


def run_tray(namespace, hold=False):
    """Single documented-timeout tray jog on a dedicated restrained bench.

    The native screen publisher remains enabled. Refuse all activity observed
    before the pulse. No claim of source arbitration or a safety-rated stop.
    """
    import rclpy
    from nav_interfaces.msg import TrayJogTurn, RobotStatus, BatteryInfo
    rclpy.init(args=[])
    node=rclpy.create_node('kuka_tray_bench')
    topic=namespace+'/tray_turn'
    samples={'status':(None,-math.inf),'battery':(None,-math.inf)}
    sent_count=received_count=0
    unexpected=False
    expected=None
    height_window=TrayHeightWindow()
    height_locked=False
    def status_cb(m):
        samples['status']=(m,time.monotonic())
    def battery_cb(m):
        samples['battery']=(m,time.monotonic())
    def tray_cb(m):
        nonlocal received_count,unexpected
        received_count+=1
        actual=(m.angular_vel,m.angular_acc,m.direction,m.delay_ms)
        if (expected is None or received_count>sent_count
                or abs(actual[0]-expected[0])>1e-6 or abs(actual[1]-expected[1])>1e-6
                or actual[2:]!=expected[2:]):
            unexpected=True
    def spin():
        rclpy.spin_once(node,timeout_sec=.01)
    def check(idle=True):
        now=time.monotonic()
        s,ts=samples['status']; b,tb=samples['battery']
        if node.count_publishers(namespace+'/cmd_vel')!=0:
            return 'chassis command publisher present'
        # Check identity of the already observed OEM endpoints; do not disable them.
        pubs={(i.node_namespace,i.node_name) for i in node.get_publishers_info_by_topic(topic)}
        subs={(i.node_namespace,i.node_name) for i in node.get_subscriptions_info_by_topic(topic)}
        if pubs!={(namespace,'screen_node'),('/','kuka_tray_bench')} or subs!={(namespace,'base_control'),('/','kuka_tray_bench')}:
            return 'unexpected tray endpoint identities'
        if unexpected:
            return 'other tray topic traffic observed'
        reason=tray_permit(s,b,now-ts,now-tb,node.count_publishers(topic),
                           node.count_subscribers(topic),idle)
        if reason:
            return reason
        if height_locked and not height_window.unchanged(s.pod_height):
            return 'lift height changed since preflight'
        return None
    try:
        # Own subscriber allows detection of any traffic before our one frame.
        node.create_subscription(TrayJogTurn,topic,tray_cb,10)
        node.create_subscription(RobotStatus,namespace+'/status',status_cb,10)
        node.create_subscription(BatteryInfo,namespace+'/battery',battery_cb,10)
        pub=node.create_publisher(TrayJogTurn,topic,10)
        deadline=time.monotonic()+15
        while rclpy.ok() and time.monotonic()<deadline:
            spin()
            if unexpected:
                raise RuntimeError('existing tray traffic; no motion sent')
            reason=check()
            if reason:
                height_window.reset()
            else:
                s,stamp=samples['status']
                if height_window.observe(s.pod_height,stamp):
                    height_locked=True
                    break
        else:
            s,_=samples['status']
            if s is not None:
                print('Lift feedback: height={!r} measured_speed={!r} command_speed={!r}'.format(
                    getattr(s,'pod_height',None),getattr(s,'lift_speed',None),
                    getattr(s,'lift_cmd_speed',None)),flush=True)
            raise RuntimeError('Tray preflight refused: '+str(check() or 'stable lift height not established'))
        print('READY: confirm free tray, stand, guards, E-stop; hold Q or E'+(' for bounded hold test' if hold else ''),flush=True)
        end=time.monotonic()+CONFIRM_SECONDS
        while rclpy.ok() and time.monotonic()<end:
            spin()
            reason=check()
            if reason:
                raise RuntimeError('Tray preflight changed: '+reason)
            if select.select([sys.stdin],[],[],0)[0]:
                line=sys.stdin.readline().strip()
                if line not in ('GO Q','GO E'):
                    raise RuntimeError('Invalid or closed tray input; no motion sent')
                key=line[-1]; break
        else:
            raise RuntimeError('Tray confirmation expired; no motion sent')
        reason=check()
        if reason or not rclpy.ok():
            raise RuntimeError('Final tray preflight refused: '+str(reason))
        before=samples['status'][0].pod_angle
        m=tray_message(TrayJogTurn,key)
        expected=(m.angular_vel,m.angular_acc,m.direction,m.delay_ms)
        def publish(_):
            nonlocal sent_count
            sent_count+=1
            pub.publish(m)
        outcome='single pulse'
        if hold:
            outcome=held_loop(key,publish,spin,check,rclpy.ok,duration=TRAY_HOLD_LIMIT,
                              period=TRAY_HOLD_PERIOD,lease_time=TRAY_HOLD_LEASE)
            print('TRAY_HOLD_ENDED '+key+'; frames='+str(sent_count)+'; '+outcome+
                  '; no more jog frames; timeout requested, not safety stop',flush=True)
        else:
            publish(key)
            print('TRAY_PULSE_SENT '+key+'; one frame; timeout requested, not safety stop',flush=True)
        deadline=time.monotonic()+3.
        stable=None; last_stamp=None; anchor_angle=None; count=0
        while rclpy.ok() and time.monotonic()<deadline:
            spin()
            if unexpected:
                raise RuntimeError('unexpected tray topic traffic after pulse; verify physically')
            reason=check()
            s,stamp=samples['status']
            if reason:
                stable=None; anchor_angle=None; count=0
            elif stamp!=last_stamp:
                angle=s.pod_angle
                if anchor_angle is None or abs(math.remainder(angle-anchor_angle,2*math.pi))>.001:
                    anchor_angle=angle; stable=stamp; count=1
                else:
                    count+=1
                last_stamp=stamp
                if stable is not None and stamp-stable>=.3 and count>=3:
                    print('Tray angle feedback: initial={} final={}'.format(before,angle),flush=True)
                    print('REST_REPORTED — verify physically',flush=True)
                    if hold and (outcome not in ('operator released','session limit') or sent_count==0):
                        raise RuntimeError('Tray hold interrupted: '+outcome+'; verify physically; no retry')
                    if hold and abs(math.remainder(angle-before,2*math.pi))<=.001:
                        raise RuntimeError('Tray movement not confirmed by angle feedback; verify physically')
                    return 0
        raise RuntimeError('Tray rest not confirmed; verify physically and use hardware E-stop if needed')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def lift_guard(s,b,sa,ba,service_ready,idle=True):
    """Diagnostic checks only; physical safeguards remain independent."""
    reason=permit(s,b,sa,ba,int(service_ready),1,False)
    if reason:
        return reason
    if getattr(s,'tray_zero_confirm',None) is not True:
        return 'tray not zero-confirmed'
    if getattr(s,'safety_plc_state',None)!=0:
        return 'unexpected reported PLC state'
    for k in ('left_speed','right_speed','left_cmd_speed','right_cmd_speed','lift_speed',
              'lift_cmd_speed','pod_height','pod_angle','agv_h'):
        v=getattr(s,k,None)
        if not isinstance(v,(int,float)) or not math.isfinite(v):
            return 'invalid lift feedback: '+k
        if k in ('left_speed','right_speed','left_cmd_speed','right_cmd_speed') and abs(v)>.001:
            return 'chassis not at rest: '+k
        if idle and k in ('lift_speed','lift_cmd_speed') and abs(v)>.001:
            return 'lift not at rest: '+k
    if idle and (s.motion_state!=0 or getattr(s,'task_status',None)!=0):
        return 'task not idle'
    if idle and getattr(s,'with_shelve_status',None) not in (0,1):
        return 'unknown reported tray position'
    return None

def lift_request(cls,key,status,stamp):
    """One native full-cycle request; no software stop or automatic retry."""
    if key not in LIFT_KEYS:
        raise ValueError('invalid lift key')
    if status.with_shelve_status != (0 if key=='UP' else 1):
        raise ValueError('requested end position already reported')
    if not math.isfinite(status.agv_h):
        raise ValueError('invalid heading')
    ids=(status.app_id,status.last_app_id)
    if any(type(x) is not int or not 0<=x<=65535 for x in ids):
        raise ValueError('invalid task identity')
    # Fresh nonzero app ID distinct from both reported IDs. No automatic retry.
    app_id=max(ids)+1
    if app_id>65535:
        raise ValueError('app ID exhausted; no request')
    r=cls()
    r.cmd_type=LIFT_KEYS[key]
    r.operating_mode=0
    r.target_heading=float(status.agv_h) # no requested heading change
    r.angular_velocity=0.
    r.angular_acceleration=0.
    r.lifting_height=0 # OEM configured full cycle, observed native screen request
    r.safety_plc_case=0 # observed on the native screen for both directions
    r.app_id=app_id
    r.start_time=0
    r.enable_start_time=False
    r.time_stamp=stamp
    return r

def run_lift(namespace):
    """One local-supervised full-cycle task. Release/disconnect cannot cancel it."""
    import rclpy
    from nav_interfaces.msg import RobotStatus, BatteryInfo, TrayJogTurn
    from nav_interfaces.srv import LoadTray
    rclpy.init(args=[])
    node=rclpy.create_node('kuka_lift_bench')
    service=namespace+'/load_tray'
    samples={'status':(None,-math.inf),'battery':(None,-math.inf)}
    foreign=[]
    def status_cb(m):
        samples['status']=(m,time.monotonic())
    def battery_cb(m):
        samples['battery']=(m,time.monotonic())
    def spin():
        rclpy.spin_once(node,timeout_sec=.01)
    def check(idle=True):
        s,ts=samples['status']; b,tb=samples['battery']; now=time.monotonic()
        if foreign:
            return 'tray traffic observed'
        if node.count_publishers(namespace+'/cmd_vel')!=0:
            return 'chassis command publisher present'
        return lift_guard(s,b,now-ts,now-tb,client.service_is_ready(),idle)
    def server_check():
        servers=[]
        for name,ns in node.get_node_names_and_namespaces():
            for n,types in node.get_service_names_and_types_by_node(name,ns):
                if n==service:
                    if types!=['nav_interfaces/srv/LoadTray']:
                        raise RuntimeError('unexpected load service type')
                    servers.append((name,ns))
        if servers!=[('base_control',namespace)]:
            raise RuntimeError('unexpected load service server identities')
    try:
        node.create_subscription(RobotStatus,namespace+'/status',status_cb,10)
        node.create_subscription(BatteryInfo,namespace+'/battery',battery_cb,10)
        node.create_subscription(TrayJogTurn,namespace+'/tray_turn',lambda m: foreign.append(True) if not foreign else None,10)
        client=node.create_client(LoadTray,service)
        window=TrayHeightWindow()
        deadline=time.monotonic()+15
        while rclpy.ok() and time.monotonic()<deadline:
            spin()
            if check():
                window.reset()
            elif window.observe(samples['status'][0].pod_height,samples['status'][1]):
                break
        else:
            raise RuntimeError('Lift preflight refused: '+str(check() or 'height not stable'))
        server_check()
        print('READY: confirm unloaded clear lift, local operator and hardware E-stop; hold UP or DOWN for ONE full cycle. Releasing/SSH loss will NOT cancel it.',flush=True)
        end=time.monotonic()+CONFIRM_SECONDS
        while rclpy.ok() and time.monotonic()<end:
            spin()
            reason=check()
            if reason or not window.unchanged(samples['status'][0].pod_height):
                raise RuntimeError('Lift preflight changed: '+str(reason or 'height changed'))
            if select.select([sys.stdin],[],[],0)[0]:
                line=sys.stdin.readline().strip()
                if line not in ('GO UP','GO DOWN'):
                    raise RuntimeError('Invalid confirmation; no lift request sent')
                key=line.split()[1]
                break
        else:
            raise RuntimeError('Lift confirmation expired; no request sent')
        server_check()
        reason=check()
        if reason or not rclpy.ok() or time.monotonic()>=end or not window.unchanged(samples['status'][0].pod_height):
            raise RuntimeError('Final lift preflight refused; no request sent')
        initial=samples['status'][0]
        request=lift_request(LoadTray.Request,key,initial,time.time_ns()//1000)
        print('LIFT_REQUEST_ATTEMPTED '+key+'; one full cycle; no software cancel. Verify physically.',flush=True)
        # Exactly once. False, timeout, lost link or exception never causes retry.
        future=client.call_async(request)
        accepted=False
        seen_task=False
        rest=TrayHeightWindow()
        deadline=time.monotonic()+15
        while rclpy.ok() and time.monotonic()<deadline:
            spin()
            reason=check(False)
            if reason:
                raise RuntimeError('Lift task state uncertain: '+reason+'; use local hardware stop if needed')
            if future.done() and not accepted:
                response=future.result()
                if response is None or response.result is not True:
                    raise RuntimeError('Lift request not acknowledged; verify physically; no retry')
                accepted=True
            s,stamp=samples['status']
            if s.app_id==request.app_id and s.task_id!=initial.task_id:
                seen_task=True
                if s.cmd_type!=(4 if key=='UP' else 5) or s.task_status not in (0,1):
                    raise RuntimeError('Unexpected lift task feedback; verify physically')
            elif s.task_status==1:
                raise RuntimeError('Different active task reported; verify physically')
            at_target=s.with_shelve_status==(1 if key=='UP' else 0)
            changed=(s.pod_height-initial.pod_height)* (1 if key=='UP' else -1)>.0005
            if (accepted and seen_task and s.app_id==request.app_id and s.task_status==0
                    and at_target and changed and not check()):
                if rest.observe(s.pod_height,stamp):
                    print('Lift feedback: initial={} final={}'.format(initial.pod_height,s.pod_height),flush=True)
                    print('REST_REPORTED — verify physically',flush=True)
                    return 0
            else:
                rest.reset()
        raise RuntimeError('Lift completion/rest not confirmed; task may continue; verify locally, hardware stop if needed; no retry')
    finally:
        node.destroy_node()
        rclpy.shutdown()



def auxiliary_rest(s,reference=None):
    """Additional combined-mode constraint: no observed tray/lift motion."""
    for k in ('pod_height','pod_angle','lift_speed','lift_cmd_speed'):
        v=getattr(s,k,None)
        if not isinstance(v,(int,float)) or not math.isfinite(v):
            return 'invalid auxiliary feedback: '+k
        if k in ('lift_speed','lift_cmd_speed') and abs(v)>.001:
            return 'auxiliary not at rest: '+k
    if reference is not None:
        if abs(s.pod_height-reference[0])>TRAY_HEIGHT_STABILITY:
            return 'lift height changed'
        if abs(math.remainder(s.pod_angle-reference[1],2*math.pi))>.001:
            return 'tray angle changed'
    return None


def run(namespace, direction, speeds=BENCH_SPEEDS):
    speeds = validate_bench_speeds(speeds)
    if direction not in ('continuous', 'combined_chassis') and speeds != BENCH_SPEEDS:
        raise ValueError('Custom bench speeds apply only to main chassis control')
    if not re.fullmatch(r'/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*', namespace) or direction not in MODES:
        raise ValueError('invalid namespace/direction')
    if os.environ.get('ROS_DOMAIN_ID') != '42':
        raise RuntimeError('ROS_DOMAIN_ID must be 42')
    if direction in ('tray_pulse','tray_hold'):
        return run_tray(namespace,hold=direction=='tray_hold')
    if direction=='lift_cycle':
        return run_lift(namespace)
    import rclpy
    from nav_interfaces.msg import RemoteControl, RobotStatus, BatteryInfo
    rclpy.init(args=[])
    node = rclpy.create_node('kuka_bench_pulse')
    pub = node.create_publisher(RemoteControl, namespace + '/cmd_vel', 10)
    samples = {'status': (None, -math.inf), 'battery': (None, -math.inf)}
    feedback = None
    aux_reference=None
    external_tray=False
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
        if direction=='combined_chassis':
            from nav_interfaces.msg import TrayJogTurn
            def tray_cb(_):
                nonlocal external_tray
                external_tray=True
            node.create_subscription(TrayJogTurn,namespace+'/tray_turn',tray_cb,10)
        def check(idle=True):
            now = time.monotonic()
            s, ts = samples['status']; b, tb = samples['battery']
            reason=permit(s, b, now-ts, now-tb, node.count_publishers(namespace+'/cmd_vel'), pub.get_subscription_count(), idle)
            if reason:
                return reason
            if direction=='combined_chassis':
                return 'other tray topic traffic observed' if external_tray else auxiliary_rest(s,aux_reference)
            return None
        def spin():
            rclpy.spin_once(node, timeout_sec=.01)
        end = time.monotonic()+15
        reason = check()
        while reason and rclpy.ok() and time.monotonic() < end:
            spin(); reason = check()
        if reason or not rclpy.ok():
            raise RuntimeError('Preflight refused: '+str(reason))
        if direction=='combined_chassis':
            s=samples['status'][0]
            aux_reference=(s.pod_height,s.pod_angle)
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
            if direction in ('continuous','combined_chassis'):
                outcome = held_loop(selected_direction, lambda d: pub.publish(message(RemoteControl,d,speeds)), spin, check, rclpy.ok, duration=None)
            else:
                outcome = held_loop(selected_direction, lambda d: pub.publish(message(RemoteControl,d,speeds)), spin, check, rclpy.ok)
        else:
            outcome = 'single pulse'
            deadline = time.monotonic()+PULSE_SECONDS
            pub.publish(message(RemoteControl, selected_direction,speeds))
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
    if len(sys.argv) not in (3, 5):
        raise SystemExit('usage: bench_pulse.py /namespace forward|turn|keyboard|held|continuous|combined_chassis|tray_pulse|tray_hold|lift_cycle')
    try:
        raise SystemExit(run(sys.argv[1], sys.argv[2], tuple(map(float, sys.argv[3:])) if len(sys.argv)==5 else BENCH_SPEEDS))
    except Exception as exc:
        print('CONTROL_ERROR: '+str(exc), flush=True)
        raise
