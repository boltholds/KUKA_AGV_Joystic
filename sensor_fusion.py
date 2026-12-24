"""Offline telemetry diagnostics and synthetic planar EKF experiment.

No robot interfaces, map registration, or executable navigation output.
"""
import gzip
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
import numpy as np

TOPICS = ("imu_raw", "odom_raw", "localizer_pose", "localizer_pose_ext")
MAX_BYTES = 48_000_000
MAX_ROWS = 50_000


def load_recording(path):
    path = Path(path)
    if path.stat().st_size > MAX_BYTES:
        raise ValueError("Recording too large")
    opener = gzip.open if path.suffix.lower() == ".gz" else open
    rows = defaultdict(list)
    size = 0
    with opener(path, "rb") as f:
        for i in range(MAX_ROWS + 1):
            line = f.readline(128_001)
            if not line:
                break
            size += len(line)
            if i == MAX_ROWS or size > MAX_BYTES or len(line) > 128_000:
                raise ValueError("Recording exceeds limits")
            record = json.loads(line)
            if (not isinstance(record, dict) or record.get("topic") not in TOPICS
                    or type(record.get("received_ns")) is not int
                    or not isinstance(record.get("data"), dict)):
                raise ValueError("Invalid telemetry record")
            rows[record["topic"]].append(record)
    if any(len(rows[k]) < 2 for k in TOPICS):
        raise ValueError("Need at least two messages from each of the four topics")
    return rows


def stamp(r):
    s = r["data"]["header"]["stamp"]
    sec, ns = s["sec"], s["nanosec"]
    if type(sec) is not int or type(ns) is not int or not 0 <= ns < 10**9:
        raise ValueError("Invalid source timestamp")
    return sec*10**9+ns


def vec(v, keys=("x", "y", "z")):
    values = np.array([v[k] for k in keys], dtype=float)
    if not np.all(np.isfinite(values)):
        raise ValueError("Nonfinite sensor value")
    return values


def diagnostics(rows):
    counts, timing = {}, {}
    for k in TOPICS:
        rs = rows[k]
        receive = [r["received_ns"] for r in rs]
        source = [stamp(r) for r in rs] if k != "localizer_pose_ext" else receive
        elapsed = (source[-1]-source[0])/1e9
        if elapsed <= 0:
            raise ValueError("Nonpositive capture duration")
        counts[k] = len(rs)
        dt = np.array([b-a for a,b in zip(source,source[1:])])/1e6
        age = np.array([a-b for a,b in zip(receive,source)])/1e6
        timing[k] = dict(hz=(len(rs)-1)/elapsed, jitter_ms=float(dt.std(ddof=1)) if len(dt)>1 else 0.,
                         nonpositive_intervals=int(np.count_nonzero(dt<=0)), age_ms=float(np.median(age)) if k!="localizer_pose_ext" else None,
                         age_p95_ms=float(np.percentile(age,95)) if k!="localizer_pose_ext" else None)
    imu = {stamp(r):r["data"] for r in rows["imu_raw"]}
    odom = {stamp(r):r["data"] for r in rows["odom_raw"]}
    common = imu.keys() & odom.keys()
    duplicate = {}
    for key, getter in (("orientation",lambda d:d["pose"]["pose"]["orientation"]),
                        ("angular_velocity",lambda d:d["twist"]["twist"]["angular"]),
                        ("linear_acceleration",lambda d:d["linear_acceleration"])):
        duplicate[key] = sum(imu[t][key] == getter(odom[t]) for t in common)
    gyro = np.array([vec(r["data"]["angular_velocity"]) for r in rows["imu_raw"]])
    accel = np.array([vec(r["data"]["linear_acceleration"]) for r in rows["imu_raw"]])
    op = np.array([vec(r["data"]["pose"]["pose"]["position"])[:2] for r in rows["odom_raw"]])
    lp = np.array([vec(r["data"]["kuka_pose"],("x","y","theta")) for r in rows["localizer_pose"]])
    return dict(counts=counts,timing=timing,matched=len(common),duplicate=duplicate,
                gyro_mean=gyro.mean(axis=0),gyro_std=gyro.std(axis=0,ddof=1),
                gyro_cov=np.cov(gyro.T),accel_mean=accel.mean(axis=0),accel_std=accel.std(axis=0,ddof=1),
                odom_extent=float(np.linalg.norm(np.ptp(op,axis=0))),
                localizer_extent=float(np.linalg.norm(np.ptp(lp[:,:2],axis=0))),
                localizer_yaw_extent=float(np.ptp(lp[:,2])),
                quality=Counter((r["data"]["map_id"],r["data"]["kuka_localizer_pose_quality"],r["data"]["fps"]) for r in rows["localizer_pose"]),
                extra=Counter((r["data"]["map_match_rate"],r["data"]["pose_confidence"],r["data"]["pose_source"]) for r in rows["localizer_pose_ext"]))


def wrap(a):
    return (a+math.pi)%(2*math.pi)-math.pi


class PlanarEKF:
    """Three-state first-order unicycle EKF, synthetic experiment only."""
    def __init__(self):
        self.x = np.zeros(3)
        self.P = np.diag([.01,.01,.01])

    def predict(self, v, omega, dt, Q):
        a = self.x[2]
        self.x += np.array([v*dt*math.cos(a),v*dt*math.sin(a),omega*dt])
        self.x[2] = wrap(self.x[2])
        F = np.eye(3)
        F[0,2], F[1,2] = -v*dt*math.sin(a), v*dt*math.cos(a)
        self.P = F @ self.P @ F.T + Q

    def correct(self, z, R):
        residual = np.asarray(z)-self.x
        residual[2] = wrap(residual[2])
        S = self.P+R
        if residual @ np.linalg.solve(S,residual) > 16.27:
            return False
        K = np.linalg.solve(S,self.P.T).T
        self.x += K @ residual
        self.x[2] = wrap(self.x[2])
        A = np.eye(3)-K
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.P = (self.P+self.P.T)/2
        return True


def simulate(seed=42):
    """Known synthetic truth, artificial odom bias/noise and independent pose fixes."""
    rng = np.random.default_rng(seed)
    dt = .05
    kf = PlanarEKF()
    truth, raw = np.zeros(3), np.zeros(3)
    traces = {k:[np.zeros(3)] for k in ("truth","odom","ekf")}
    # Illustrative tuning, deliberately unrelated to stationary KUKA estimates.
    Q = np.diag([.003**2,.003**2,.008**2])
    R = np.diag([.06**2,.06**2,.04**2])
    accepted = rejected = 0
    for i in range(600):
        v, omega = .35, .22*math.sin(i*dt/3)+.09
        for state,u,w in ((truth,v,omega),(raw,v+.025+rng.normal(0,.025),omega+.025+rng.normal(0,.025))):
            state[:] += [u*dt*math.cos(state[2]),u*dt*math.sin(state[2]),w*dt]
            state[2] = wrap(state[2])
            if state is raw:
                kf.predict(u,w,dt,Q)
        if i%10 == 0:
            z = truth+rng.normal(0,[.06,.06,.04])
            if kf.correct(z,R): accepted += 1
            else: rejected += 1
        for key,state in (("truth",truth),("odom",raw),("ekf",kf.x)):
            traces[key].append(state.copy())
    traces={k:np.array(v) for k,v in traces.items()}
    rmse={k:float(np.sqrt(np.mean(np.sum((v[:,:2]-traces["truth"][:,:2])**2,axis=1)))) for k,v in traces.items() if k!="truth"}
    return traces,rmse,accepted,rejected,kf.P.copy()
