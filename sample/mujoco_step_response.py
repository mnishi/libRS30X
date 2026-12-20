#!/usr/bin/env python3
"""Run the step-response profile used by sample/step_response on a MuJoCo model."""

import argparse
import csv
import math
import sys
from pathlib import Path

import mujoco


CONTROL_PERIOD_S = 0.010
PHASE_HOLD_S = 0.500
COMMAND_TARGETS_TENTH_DEG = (0, 30, -30, 0)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Run a four-phase servo step response in MuJoCo and write CSV."
    )
    parser.add_argument(
        "--model",
        type=Path,
        default=Path(__file__).with_name("mujoco_step_response.xml"),
        help="MuJoCo XML model (default: the bundled roll-joint model).",
    )
    parser.add_argument("--joint", default="roll", help="Hinge joint name.")
    parser.add_argument(
        "--actuator", default="roll_position", help="Position actuator name."
    )
    parser.add_argument("--kp", type=float, required=True, help="Position actuator kp.")
    parser.add_argument("--kv", type=float, required=True, help="Position actuator kv.")
    parser.add_argument(
        "--command-delay-ms",
        type=float,
        default=0.0,
        help="Optional setpoint delay for matching measured command latency (default: 0).",
    )
    parser.add_argument(
        "--servo-id", type=int, default=1, help="Servo ID written to the CSV (default: 1)."
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if args.kp < 0 or args.kv < 0:
        raise SystemExit("kp and kv must be non-negative")
    if args.command_delay_ms < 0:
        raise SystemExit("command delay must be non-negative")
    if not 0 <= args.servo_id <= 255:
        raise SystemExit("servo ID must be between 0 and 255")

    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, args.joint)
    actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, args.actuator)
    if joint_id < 0 or actuator_id < 0:
        raise SystemExit("Joint or actuator not found in the selected model")

    if model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE:
        raise SystemExit("The selected joint must be a hinge joint")
    if model.actuator_trntype[actuator_id] != mujoco.mjtTrn.mjTRN_JOINT:
        raise SystemExit("The selected actuator must target a joint")
    if model.actuator_trnid[actuator_id, 0] != joint_id:
        raise SystemExit("The selected actuator does not target the selected joint")

    # A MuJoCo position actuator applies kp*(target-position) - kv*velocity.
    model.actuator_gainprm[actuator_id, 0] = args.kp
    model.actuator_biasprm[actuator_id, 1] = -args.kp
    model.actuator_biasprm[actuator_id, 2] = -args.kv

    steps_per_sample = int(round(CONTROL_PERIOD_S / model.opt.timestep))
    if steps_per_sample < 1 or not math.isclose(
        steps_per_sample * model.opt.timestep,
        CONTROL_PERIOD_S,
        rel_tol=0.0,
        abs_tol=1e-9,
    ):
        raise SystemExit(
            "Model timestep must divide the 10 ms control period; current timestep is {} s".format(
                model.opt.timestep
            )
        )

    qpos_address = model.jnt_qposadr[joint_id]
    qvel_address = model.jnt_dofadr[joint_id]
    delay_samples = int(math.ceil(args.command_delay_ms / 1000.0 / CONTROL_PERIOD_S))
    delayed_targets = [0.0] * delay_samples
    active_target_tenth_deg = 0
    sent_at_ms = 0.0
    total_samples = int(len(COMMAND_TARGETS_TENTH_DEG) * PHASE_HOLD_S / CONTROL_PERIOD_S)

    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(
        [
            "elapsed_ms",
            "command_sent_elapsed_ms",
            "step",
            "servo_id",
            "command_tenth_deg",
            "current_tenth_deg",
            "status_ok",
        ]
    )

    for step in range(1, total_samples + 1):
        phase_index = min((step - 1) // int(PHASE_HOLD_S / CONTROL_PERIOD_S),
                          len(COMMAND_TARGETS_TENTH_DEG) - 1)
        if step == 1 or (step - 1) % int(PHASE_HOLD_S / CONTROL_PERIOD_S) == 0:
            active_target_tenth_deg = COMMAND_TARGETS_TENTH_DEG[phase_index]
            sent_at_ms = (step - 1) * CONTROL_PERIOD_S * 1000.0
        if delay_samples:
            delayed_targets.append(float(active_target_tenth_deg))
            target_tenth_deg = delayed_targets.pop(0)
        else:
            target_tenth_deg = float(active_target_tenth_deg)
        data.ctrl[actuator_id] = math.radians(target_tenth_deg / 10.0)

        for _ in range(steps_per_sample):
            mujoco.mj_step(model, data)

        current_tenth_deg = int(round(math.degrees(data.qpos[qpos_address]) * 10.0))
        writer.writerow(
            [
                "{:.3f}".format(data.time * 1000.0),
                "{:.3f}".format(sent_at_ms),
                step,
                args.servo_id,
                active_target_tenth_deg,
                current_tenth_deg,
                1,
            ]
        )

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
