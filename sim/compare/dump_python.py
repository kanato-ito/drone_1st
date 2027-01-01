"""Python版でノイズなしの飛行を回し、本当の姿勢と位置を CSV に書く（compare.jl が Julia版と比べる）。

    cd sim && python -m compare.dump_python     # sim/out/compare_*.csv
"""
import csv
from pathlib import Path

from fcsim.drone import DroneParams
from fcsim.scenarios import flight as F

OUT = Path(__file__).resolve().parents[1] / "out"


def quiet() -> DroneParams:
    p = DroneParams()
    p.imu.gyro_noise_rps = p.imu.accel_noise_g = 0.0
    return p


OUT.mkdir(exist_ok=True)
for name, log in {
    "hover": F.hover(plot=False, params=quiet()).log,
    "disturbance": F.disturbance(plot=False, params=quiet()).log,
    "windup_old": F.windup(F.I_ENABLE_OLD_G, F.TAU_OLD_S, plot=False, params=quiet()).log,
    "windup_decided": F.windup(F.I_ENABLE_DECIDED_G, F.TAU_DECIDED_S, plot=False, params=quiet()).log,
}.items():
    with open(OUT / f"compare_{name}.csv", "w", newline="") as f:
        w = csv.writer(f)
        for i, t in enumerate(log["t"]):
            w.writerow([t, int(log["state"][i]), *log["model_true_angle_rad"][i], *log["model_pos_m"][i], *log["duty"][i]])
    print(name, len(log["t"]), "周期")
