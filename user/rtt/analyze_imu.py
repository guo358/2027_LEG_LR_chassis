"""Evaluate a stationary interval in a channel-2 IMU1 or IMU2 CSV. Requires NumPy."""
import argparse
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("csv")
parser.add_argument("--seconds", type=float, default=60, help="use the final N seconds")
args = parser.parse_args()
data = np.genfromtxt(args.csv, names=True, delimiter=",", ndmin=1)
if len(data) < 2 or args.seconds <= 0 or np.any(np.diff(data["ms"]) <= 0):
    raise SystemExit("Need increasing timestamps and a positive interval")
d = data[data["ms"] >= data["ms"][-1] - args.seconds * 1000]
if len(d) < 2 or np.any(np.diff(d["updates"]) <= 0) or not np.isfinite(d.tolist()).all():
    raise SystemExit("No valid continuous attitude updates. Check initialization, restarts and NaNs.")
t = (d["ms"] - d["ms"][0]) / 1000

def vec(fields):
    return np.column_stack([d[name] for name in fields.split()])

def norm(v):
    return np.linalg.norm(v, axis=-1)

def report(label, v):
    print(label, "mean", v.mean(axis=0), "std", v.std(axis=0),
          "min", v.min(axis=0), "max", v.max(axis=0))

def angle(a, b):
    return np.degrees(np.arctan2(norm(np.cross(a, b)), np.sum(a*b, axis=-1)))

np.set_printoptions(precision=7, suppress=True)
q = vec("qw qx qy qz")
versions = np.unique(data["imu_version"]) if "imu_version" in data.dtype.names else np.array([1])
if len(versions) != 1 or versions[0] not in (1, 2):
    raise SystemExit("Unsupported or mixed IMU frame versions")
body = versions[0] == 2
def to_body(v):
    return v[:, [1, 0, 2]] * [1, 1, -1]

raw_accel = vec("ax ay az")
accel = to_body(raw_accel) if body else raw_accel
print("IMU version", int(versions[0]), "quaternion / bias frame", "body FLU" if body else "legacy sensor")
if np.any(norm(q) < 1e-6) or np.any(norm(accel) < 1e-6):
    raise SystemExit("Zero quaternion or accelerometer vector")
w, x, y, z = (q / norm(q)[:, None]).T
pred = np.column_stack((2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))
yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
roll = np.arctan2(pred[:, 1], pred[:, 2])
pitch = np.arcsin(np.clip(-pred[:, 0], -1, 1))
angles = (np.column_stack((-yaw, -pitch, -roll)) if body else
          np.column_stack((-yaw, -roll, pitch)))
if body:
    report("sensor_accel_m_s2", raw_accel)
    report("body_raw_deg_s", np.degrees(to_body(vec("gx gy gz"))))
    report("LR_rate_sign_error_deg_s", np.degrees(vec("wx wy wz") + vec("cx cy cz")))
    report("body_static_residual_m_s2", accel - 9.81 * pred)
board = vec("yaw pitch roll")
delta = board - angles
board_deg = np.degrees(np.unwrap(board, axis=0))
print("samples", len(d), "board_ms", d["ms"][[0,-1]], "duration_s", t[-1],
      "max_gap_ms", np.diff(d["ms"]).max(), "updates_Hz", (d["updates"][-1]-d["updates"][0])/t[-1])
print("stable_fraction", d["stable"].mean(), "converged_fraction", d["converged"].mean())
report("temperature_C", d["tempC"])
for name, fields in (("raw", "gx gy gz"), ("bias", "bx by bz"), ("corrected", "cx cy cz"),
                     ("chassis", "wx wy wz")):
    report(name+"_deg_s", np.degrees(vec(fields)))
report("accel_m_s2", accel)
report("accel_norm_m_s2", norm(accel))
report("linear_accel_m_s2", vec("lax lay laz"))
report("q_norm", norm(q))
print("last_q_wxyz", q[-1])
report("gravity_angle_deg", angle(pred, accel))
print("angle_between_mean_vectors_deg", angle(pred.mean(0), accel.mean(0)))
report("chassis_yaw_pitch_roll_deg", board_deg)
report("chassis_minus_normalized_q_deg", np.degrees(np.arctan2(np.sin(delta), np.cos(delta))))
print("change_ypr_deg", board_deg[-1]-board_deg[0])
print("trend_ypr_deg_min", np.polyfit(t, board_deg, 1)[0]*60)
