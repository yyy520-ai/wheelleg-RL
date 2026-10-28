"""Load MJCF through memory to support Windows paths containing Chinese characters."""
import argparse
from pathlib import Path

import mujoco
import mujoco.viewer
from PIL import Image

from calibrate_mass import ROOT, TARGET, load_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=TARGET)
    parser.add_argument("--render", type=Path, help="Save an initial-pose preview instead of opening a window")
    args = parser.parse_args()
    path = args.model.resolve()
    model = load_model(path.read_text(encoding="utf-8"), path.parent)
    print(f"Loaded: {path}\nTotal mass: {model.body_mass.sum():.6f} kg")
    if args.render:
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        model.vis.headlight.ambient[:] = [0.65, 0.65, 0.65]
        model.vis.headlight.diffuse[:] = [0.7, 0.7, 0.7]
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [0, 0, -0.05]
        camera.distance = 0.65
        camera.azimuth = 135
        camera.elevation = -20
        with mujoco.Renderer(model, height=480, width=640) as renderer:
            renderer.update_scene(data, camera=camera)
            args.render.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(renderer.render()).save(args.render)
    else:
        mujoco.viewer.launch(model)


if __name__ == "__main__":
    main()
