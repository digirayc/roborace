#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Generate f1tenth_gym reference fixtures. Run by hand; not part of the build.

Requires numpy and numba. Loads tools/reference/dynamic_models.py directly.
"""

from __future__ import annotations

import importlib.util
import math
import pathlib
import struct

ROOT = pathlib.Path(__file__).resolve().parent
COMMIT = "4fdb9c7e6fb7c701290f4dc18377d07c1681724f"
DT = 0.001

PARAMS = dict(
    mu=1.0489,
    C_Sf=4.718,
    C_Sr=5.4562,
    lf=0.15875,
    lr=0.17145,
    h=0.074,
    m=3.74,
    I=0.04712,
    s_min=-0.4189,
    s_max=0.4189,
    sv_min=-3.2,
    sv_max=3.2,
    v_switch=7.319,
    a_max=9.51,
    v_min=-5.0,
    v_max=20.0,
)


def load_model():
    path = ROOT / "dynamic_models.py"
    spec = importlib.util.spec_from_file_location("dynamic_models", path)
    if spec is None or spec.loader is None:
        raise RuntimeError("cannot load dynamic_models.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def steer_rate(delta, target):
    return clamp((target - delta) / DT, PARAMS["sv_min"], PARAMS["sv_max"])


def rk4_step(model, state, target_steer, accel):
    def f(s):
        u = [steer_rate(s[2], target_steer), accel]
        return model.vehicle_dynamics_st(
            s,
            u,
            PARAMS["mu"],
            PARAMS["C_Sf"],
            PARAMS["C_Sr"],
            PARAMS["lf"],
            PARAMS["lr"],
            PARAMS["h"],
            PARAMS["m"],
            PARAMS["I"],
            PARAMS["s_min"],
            PARAMS["s_max"],
            PARAMS["sv_min"],
            PARAMS["sv_max"],
            PARAMS["v_switch"],
            PARAMS["a_max"],
            PARAMS["v_min"],
            PARAMS["v_max"],
        )

    k1 = f(state)
    k2 = f(state + 0.5 * DT * k1)
    k3 = f(state + 0.5 * DT * k2)
    k4 = f(state + DT * k3)
    nxt = state + (DT / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    nxt[2] = clamp(nxt[2], PARAMS["s_min"], PARAMS["s_max"])
    return nxt


def bits(x):
    return struct.unpack(">Q", struct.pack(">d", float(x)))[0]


def run_scenario(model, name, state0, steps, command_fn):
    import numpy as np

    state = np.array(state0, dtype=float)
    rows = []
    distance = 0.0
    yaw_hist = []
    ay_hist = []
    grip_hist = []
    for i in range(steps):
        target_steer, accel = command_fn(i, state)
        speed = abs(float(state[3]))
        yaw_rate = float(state[5])
        ay = speed * yaw_rate
        # linear reference lateral demand estimate from steer
        ay_hist.append(ay)
        yaw_hist.append(yaw_rate)
        grip_hist.append(abs(ay) / (PARAMS["mu"] * 9.81))
        distance += speed * DT
        rows.append((i, state.copy(), target_steer, accel, distance, ay))
        state = rk4_step(model, state, target_steer, accel)
    return {
        "name": name,
        "final": state,
        "distance": distance,
        "yaw_tail": yaw_hist[-500:] if len(yaw_hist) >= 500 else yaw_hist,
        "ay_max": max(abs(a) for a in ay_hist) if ay_hist else 0.0,
        "grip_max": max(grip_hist) if grip_hist else 0.0,
        "rows": rows,
    }


def main():
    import numpy as np

    model = load_model()
    out = ROOT.parent.parent / "tests" / "fixtures"
    out.mkdir(parents=True, exist_ok=True)

    scenarios = []

    scenarios.append(
        run_scenario(
            model,
            "accel",
            [0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0],
            2000,
            lambda i, s: (0.0, 3.0),
        )
    )
    scenarios.append(
        run_scenario(
            model,
            "brake",
            [0.0, 0.0, 0.0, 8.0, 0.0, 0.0, 0.0],
            1500,
            lambda i, s: (0.0, -3.0),
        )
    )
    scenarios.append(
        run_scenario(
            model,
            "turn_left",
            [0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0],
            3000,
            lambda i, s: (0.03, 0.0),
        )
    )
    scenarios.append(
        run_scenario(
            model,
            "turn_right",
            [0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0],
            3000,
            lambda i, s: (-0.03, 0.0),
        )
    )
    scenarios.append(
        run_scenario(
            model,
            "slalom",
            [0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0],
            3000,
            lambda i, s: (0.025 * math.sin(2.0 * math.pi * i * DT / 1.0), 0.0),
        )
    )
    grip = run_scenario(
        model,
        "grip_limit",
        [0.0, 0.0, 0.0, 6.0, 0.0, 0.0, 0.0],
        2000,
        lambda i, s: (0.40, 0.0),
    )

    summary = out / "reference_summary.txt"
    with summary.open("w", encoding="utf-8") as fh:
        fh.write(f"commit {COMMIT}\n")
        fh.write("format name steps distance final_x final_y final_yaw final_v final_yaw_rate steady_yaw ay_max grip_max\n")
        for sc in scenarios + [grip]:
            final = sc["final"]
            steady = float(np.mean(sc["yaw_tail"]))
            fh.write(
                f"{sc['name']} {len(sc['rows'])} {sc['distance']:.17g} "
                f"{final[0]:.17g} {final[1]:.17g} {final[4]:.17g} {final[3]:.17g} "
                f"{final[5]:.17g} {steady:.17g} {sc['ay_max']:.17g} {sc['grip_max']:.17g}\n"
            )
            traj = out / f"{sc['name']}.traj"
            with traj.open("w", encoding="utf-8") as tf:
                tf.write(f"commit {COMMIT}\n")
                tf.write(f"name {sc['name']}\n")
                tf.write(f"steps {len(sc['rows'])}\n")
                for i, state, steer, accel, distance, ay in sc["rows"]:
                    v = float(state[3])
                    beta = float(state[6])
                    vx = v * math.cos(beta)
                    vy = v * math.sin(beta)
                    tf.write(
                        f"{i} {steer:.17g} {accel:.17g} {float(state[0]):.17g} "
                        f"{float(state[1]):.17g} {float(state[4]):.17g} {vx:.17g} "
                        f"{vy:.17g} {float(state[5]):.17g} {float(state[2]):.17g} "
                        f"{distance:.17g} {ay:.17g}\n"
                    )
                tf.write(
                    "final "
                    + " ".join(f"{float(x):.17g}" for x in final)
                    + "\n"
                )
    print(f"wrote fixtures under {out}")
    for sc in scenarios + [grip]:
        print(
            sc["name"],
            "distance",
            sc["distance"],
            "grip_max",
            sc["grip_max"],
            "ay_max",
            sc["ay_max"],
        )


if __name__ == "__main__":
    main()
