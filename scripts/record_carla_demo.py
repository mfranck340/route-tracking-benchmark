#!/usr/bin/env python3
"""Record an RGB chase camera while a project controller follows a CARLA route.

Connect to a dedicated, already loaded, renderer-enabled world. No map is reloaded.
Frames and run metadata are written under --output-dir for later GIF/video encoding.
"""
import argparse
import json
from pathlib import Path
import queue
import random
import sys
import threading

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import carla
import numpy as np
from PIL import Image
from code_control.carla_scripts import simulation as simulation_module
from code_control.carla_scripts.simulation import Simulation
from code_control.carla_scripts.utils.sim_setup import create_client
from code_control.carla_scripts.utils.utils_spline import parse_xml_route


def main():
    import os
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--routes-file", type=Path, default=Path(os.environ.get("DDMPC_ROUTES_FILE", "leaderboard/data/routes_training.xml")))
    parser.add_argument("--route", type=int, default=16)
    parser.add_argument("--controller", choices=["LQR", "MPC_STANDARD", "MPC_ADAPTIVE", "DeePC"], default="LQR")
    parser.add_argument("--steps", type=int, default=500)
    parser.add_argument("--width", type=int, default=960)
    parser.add_argument("--height", type=int, default=540)
    parser.add_argument("--output-dir", type=Path, default=Path("logs/carla-camera"))
    args = parser.parse_args()
    if args.steps < 1 or args.width < 64 or args.height < 64:
        parser.error("Require positive steps and image dimensions of at least 64")
    if args.output_dir.exists():
        parser.error("Choose a new --output-dir; existing captures are protected")
    if not args.routes_file.is_file():
        parser.error("The route XML does not exist")

    random.seed(0)
    np.random.seed(0)
    client = create_client(args.host, args.port)
    world = client.get_world()
    town = world.get_map().name.split("/")[-1]
    _, required_town = parse_xml_route(str(args.routes_file), args.route)
    if town != required_town:
        raise RuntimeError(f"Load {required_town} before recording; the current world is {town}")
    original_settings = world.get_settings()
    original_weather = world.get_weather()
    original_draw = simulation_module.draw_comparison
    # Keep reference-debug arrows out of the RGB recording; controller logic is unchanged.
    simulation_module.draw_comparison = lambda *args, **kwargs: None
    frames_dir = args.output_dir / "frames"
    frames_dir.mkdir(parents=True)
    demo = Simulation()
    demo.client, demo.world = client, world
    demo.simulation_async = True
    demo.xml_file, demo.route_id = str(args.routes_file), args.route
    demo.controller_type = args.controller
    demo.vmin, demo.vmax = 3.5, 10.0
    demo.enabled_logging = True
    demo.path_log = str(args.output_dir / "run")
    demo.max_steps = args.steps
    camera = None
    pending = queue.Queue()
    finished = threading.Event()
    frames, errors = [], []
    capture_start = None

    def receive_image(image):
        if capture_start is not None and image.frame >= capture_start:
            pending.put(image)

    def save_frames():
        while not finished.is_set() or not pending.empty():
            try:
                image = pending.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                # Encode raw BGRA sensor pixels with light, lossless PNG compression.
                rgb = Image.frombytes("RGBA", (image.width, image.height), image.raw_data, "raw", "BGRA").convert("RGB")
                rgb.save(frames_dir / f"{image.frame:08d}.png", compress_level=1)
                frames.append({"frame": image.frame, "t_sim": image.timestamp})
            except Exception as exc:
                errors.append(str(exc))
            finally:
                pending.task_done()

    writer = threading.Thread(target=save_frames, daemon=True)
    writer.start()
    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05
        settings.no_rendering_mode = False
        world.apply_settings(settings)
        weather = carla.WeatherParameters.ClearNoon
        weather.fog_density = 0
        world.set_weather(weather)
        demo._load_route()
        demo._load_controller()
        vehicle_bp = world.get_blueprint_library().find(demo.car_model)
        vehicle_bp.set_attribute("color", "15,90,180")
        demo.vehicle = world.spawn_actor(vehicle_bp, carla.Transform(demo.location, demo.rotation))
        demo._load_logger()
        camera_bp = world.get_blueprint_library().find("sensor.camera.rgb")
        camera_bp.set_attribute("image_size_x", str(args.width))
        camera_bp.set_attribute("image_size_y", str(args.height))
        camera_bp.set_attribute("fov", "85")
        camera_bp.set_attribute("sensor_tick", "0.05")
        camera_bp.set_attribute("enable_postprocess_effects", "True")
        for attribute in ("bloom_intensity", "lens_flare_intensity", "motion_blur_intensity"):
            if camera_bp.has_attribute(attribute):
                camera_bp.set_attribute(attribute, "0.0")
        camera = world.spawn_actor(camera_bp, carla.Transform(carla.Location(x=-7, z=3.2), carla.Rotation(pitch=-16)), attach_to=demo.vehicle)
        camera.listen(receive_image)
        # Settle the vehicle and camera before starting the controller.
        for _ in range(40):
            world.tick()
        capture_start = world.get_snapshot().frame + 1
        start = demo.vehicle.get_location()
        demo.run()
        end = demo.vehicle.get_location()
        # Drain the camera's asynchronous renderer without advancing physics.
        pending.join()
        camera.stop()
        camera.destroy()
        camera = None
        finished.set()
        writer.join(timeout=30)
        if writer.is_alive() or errors:
            raise RuntimeError("Frame writing failed: " + "; ".join(errors))
        assert len(frames) >= args.steps - 5, "Too few camera frames were received"
        assert all(b["frame"] == a["frame"] + 1 for a, b in zip(frames, frames[1:])), "Camera frame gaps detected"
        assert start.distance(end) > 10, "The vehicle did not travel far enough"
        metadata = {"source": "CARLA sensor.camera.rgb", "carla_client_version": client.get_client_version(), "town": town, "route_id": args.route, "controller": args.controller, "car_model": demo.car_model, "width": args.width, "height": args.height, "capture_fps": 20, "controller_steps": demo.control_steps, "frame_count": len(frames), "termination": demo.termination_reason, "start_frame": frames[0]["frame"], "end_frame": frames[-1]["frame"], "camera_transform": {"x_m": -7, "z_m": 3.2, "pitch_deg": -16}, "weather": "ClearNoon (fog disabled)", "frames": frames}
        (args.output_dir / "capture.json").write_text(json.dumps(metadata, indent=2) + "\n")
        print(f"Recorded {len(frames)} RGB frames: {town}, route {args.route}, {args.controller}")
    finally:
        simulation_module.draw_comparison = original_draw
        if camera is not None:
            camera.stop()
            camera.destroy()
        finished.set()
        writer.join(timeout=30)
        try:
            if demo.logger is not None:
                demo.logger.metadata.update({"termination_reason": demo.termination_reason or "interrupted_or_error", "control_steps": demo.control_steps})
                demo.logger.save()
        finally:
            try:
                if demo.vehicle is not None and demo.vehicle.is_alive:
                    demo.vehicle.destroy()
            finally:
                world.set_weather(original_weather)
                world.apply_settings(original_settings)


if __name__ == "__main__":
    main()
