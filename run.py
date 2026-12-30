"""Run four closed-loop tabletop tasks with two YAM arms in MuJoCo."""

import argparse
from contextlib import nullcontext
from pathlib import Path
from time import monotonic, sleep
from types import SimpleNamespace

import cv2
import mujoco as mj
import numpy as np
from judge import Judge
from policy import Controller

SCENES = Path(__file__).resolve().parent / "scenes"
TASKS = ("jepa", "cube", "marker", "airpods")
# Two six-axis arms. Each pair of sliding fingers shares one command.
DRIVE = np.repeat(np.arange(14), [1] * 6 + [2] + [1] * 6 + [2])
READ = np.r_[0:7, 8:15]


def reset(task, seed):
    model = mj.MjModel.from_xml_path(str(SCENES / f"{task}.xml"))
    data = mj.MjData(model)
    home = np.tile([0, 0.05, 0.025, -0.1, 0, 0, 0.0475], 2)
    data.qpos[:16] = data.ctrl[:] = home[DRIVE]
    if task == "airpods":
        data.joint("hinge").qpos[0] = 1.87
    if seed is not None:
        rng = np.random.default_rng(seed)
        # Keep the two loose pens in the cup during placement.
        for group in {
            "jepa": [("J",), ("E",), ("P",), ("A",)],
            "cube": [("cube",)],
            "marker": [("marker",), ("cup", "pen_red", "pen_black")],
            "airpods": [("bud",), ("case",)],
        }[task]:
            shift = rng.uniform(-0.012, 0.012, 2)
            for name in group:
                if name == "case":
                    model.body(name).pos[:2] += shift
                else:
                    data.joint(name).qpos[:2] += shift
    mj.mj_forward(model, data)
    mj.mj_step(model, data, nstep=50)
    return model, data


def display_model(task, model):
    """Give the desktop viewer its own lights and background, outside the RGB path."""
    spec = mj.MjSpec.from_file(str(SCENES / f"{task}.xml"))
    spec.add_texture(
        type=mj.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.985, 0.99, 1.0],
        rgb2=[0.895, 0.922, 0.96],
        width=256,
        height=256,
    )
    scene = spec.compile()
    scene.body_pos[:] = model.body_pos
    scene.vis.global_.fovy = 42
    scene.vis.headlight.ambient[:] = [0.398, 0.407, 0.425]
    scene.vis.headlight.diffuse[:] = 0.185
    return scene


def sync_pose(scene, pose, data):
    pose.time = data.time
    pose.qpos[:] = data.qpos
    mj.mj_forward(scene, pose)


def run(task, seed, view):
    model, data = reset(task, seed)
    policy, judge = Controller("intact_" + task), Judge(task, model)
    options = mj.MjvOption()
    options.sitegroup[:] = 0
    window = nullcontext()
    if view:
        from mujoco.viewer import launch_passive

        scene = display_model(task, model)
        pose = mj.MjData(scene)
        sync_pose(scene, pose, data)
        window = launch_passive(scene, pose, show_left_ui=False, show_right_ui=False)
    with window as screen, mj.Renderer(model, height=960, width=1280) as camera:
        if view:
            with screen.lock():
                screen.cam.type = mj.mjtCamera.mjCAMERA_FREE
                screen.cam.lookat[:] = [0.18, -0.3064, 0.845]
                screen.cam.distance = 1.25
                screen.cam.azimuth = 0
                screen.cam.elevation = -61.39
                screen.opt.sitegroup[:] = 0
            screen.sync()
        for tick in range(5400 if task == "jepa" else 2600):
            start = monotonic()
            rgb = None
            if policy.wants_rgb(tick):
                camera.update_scene(data, camera="top", scene_option=options)
                rgb = camera.render().copy()
                rgb.setflags(write=False)
            joints = data.qpos[READ].copy()
            joints.setflags(write=False)
            cmd = policy(SimpleNamespace(joints=joints, rgb=rgb), tick)
            if cmd.shape != (14,) or not np.isfinite(cmd).all():
                raise ValueError("Expected 14 finite motor targets")
            data.ctrl[:] = cmd[DRIVE]
            mj.mj_step(model, data, nstep=10)
            judge.update(data)
            if view:
                if not screen.is_running():
                    raise SystemExit("Viewer closed")
                with screen.lock():
                    sync_pose(scene, pose, data)
                screen.sync()
                sleep(max(0, start + 10 * model.opt.timestep - monotonic()))
            if policy.retries >= 3 or (judge.passed and policy.phase == "solved"):
                break
    ok = judge.passed and policy.phase == "solved"
    print(
        task,
        "PASS" if ok else "FAIL",
        f"steps={tick + 1} frames={policy.frames} retries={policy.retries}",
        flush=True,
    )
    return ok


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("task", nargs="?", choices=(*TASKS, "all"), default="all")
    parser.add_argument(
        "--seed",
        type=int,
        help="Jitter initial XY positions in metres by up to 0.012 per axis",
    )
    parser.add_argument(
        "--view", action="store_true", help="Show the simulation in a desktop window"
    )
    args = parser.parse_args()
    cv2.setNumThreads(1)
    tasks = TASKS if args.task == "all" else [args.task]
    results = [run(name, args.seed, args.view) for name in tasks]
    raise SystemExit(0 if all(results) else 1)
