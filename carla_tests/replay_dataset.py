import argparse
import csv
import glob
import json
import os
import queue
import sys
import time

try:
    sys.path.append(glob.glob('/home/jrguezg/carla/PythonAPI/carla/dist/carla-*%d.%d-%s.egg' % (
        sys.version_info.major,
        sys.version_info.minor,
        'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass

import carla
import cv2 as cv
import numpy as np

FIXED_DELTA = 0.05
POSE_COLUMNS = ["cam_x", "cam_y", "cam_z", "cam_pitch", "cam_yaw", "cam_roll"]

DEFAULT_META = {
    "town": None,
    "vehicle": "vehicle.mercedes.coupe_2020",
    "camera_width": 800,
    "camera_height": 600,
    "camera_fov": 90.0,
    "camera_location": [1.5, 0.0, 2.4],
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("dataset", help="recorded dataset folder (data.csv + images + meta.json)")
    parser.add_argument("--weather", nargs="+", required=True,
                        help="one or more carla.WeatherParameters presets, e.g. ClearSunset")
    parser.add_argument("--out", default=None,
                        help="output folder (only with one weather; default: <dataset>_<Weather>)")
    parser.add_argument("--town", default=None, help="override the map stored in meta.json")
    parser.add_argument("--settle", type=int, default=3,
                        help="ticks per frame after moving the car; the last one is saved. "
                             "Avoids motion blur from the teleport (default 3)")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    return parser.parse_args()


def get_weather(name):
    weather = getattr(carla.WeatherParameters, name, None)
    if not isinstance(weather, carla.WeatherParameters):
        presets = [n for n in dir(carla.WeatherParameters)
                   if isinstance(getattr(carla.WeatherParameters, n), carla.WeatherParameters)]
        raise SystemExit(f"Unknown weather {name!r}. Options: {', '.join(sorted(presets))}")
    return weather


def load_dataset(folder):
    csv_path = os.path.join(folder, "data.csv")
    with open(csv_path, newline="") as fh:
        reader = csv.DictReader(fh)
        header = reader.fieldnames
        rows = list(reader)
    missing = [c for c in POSE_COLUMNS if c not in header]
    if missing:
        raise SystemExit(f"{csv_path} has no {', '.join(missing)} columns. Only datasets "
                         f"recorded with the updated get_data_manual_steeringwheel.py can be replayed.")
    if not rows:
        raise SystemExit(f"{csv_path} is empty")

    meta = dict(DEFAULT_META)
    meta_path = os.path.join(folder, "meta.json")
    if os.path.exists(meta_path):
        with open(meta_path) as fh:
            meta.update(json.load(fh))
    else:
        print(f"WARNING: no meta.json in {folder}, assuming the default camera settings")
    return header, rows, meta


def vehicle_transform(row, camera_location):
    rotation = carla.Rotation(pitch=float(row["cam_pitch"]),
                              yaw=float(row["cam_yaw"]),
                              roll=float(row["cam_roll"]))
    basis = carla.Transform(carla.Location(), rotation)
    fwd, right, up = basis.get_forward_vector(), basis.get_right_vector(), basis.get_up_vector()
    ox, oy, oz = camera_location
    location = carla.Location(
        x=float(row["cam_x"]) - (fwd.x * ox + right.x * oy + up.x * oz),
        y=float(row["cam_y"]) - (fwd.y * ox + right.y * oy + up.y * oz),
        z=float(row["cam_z"]) - (fwd.z * ox + right.z * oy + up.z * oz),
    )
    return carla.Transform(location, rotation)


def carla_to_bgr(image):
    array = np.frombuffer(image.raw_data, dtype=np.uint8)
    array = np.reshape(array, (image.height, image.width, 4))
    return array[:, :, :3]


def tick_and_get(world, image_queue, ticks):
    frame = None
    for _ in range(ticks):
        frame = world.tick()
    while True:
        image = image_queue.get(timeout=10.0)
        if image.frame == frame:
            return image


def spawn_car(world, meta, first_transform):
    blueprint = world.get_blueprint_library().find(meta["vehicle"])
    blueprint.set_attribute("role_name", "replay")

    spawn_tf = carla.Transform(first_transform.location + carla.Location(z=1.0),
                               first_transform.rotation)
    vehicle = world.try_spawn_actor(blueprint, spawn_tf)
    if vehicle is None:
        for point in world.get_map().get_spawn_points():
            vehicle = world.try_spawn_actor(blueprint, point)
            if vehicle is not None:
                break
    if vehicle is None:
        raise SystemExit("Could not spawn the replay car (are leftover actors blocking it?)")
    vehicle.set_simulate_physics(False)
    return vehicle


def spawn_camera(world, meta, vehicle):
    camera_bp = world.get_blueprint_library().find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", str(meta["camera_width"]))
    camera_bp.set_attribute("image_size_y", str(meta["camera_height"]))
    camera_bp.set_attribute("fov", str(meta["camera_fov"]))
    camera = world.spawn_actor(camera_bp,
                               carla.Transform(carla.Location(*meta["camera_location"])),
                               attach_to=vehicle)
    image_queue = queue.Queue()
    camera.listen(image_queue.put)
    return camera, image_queue


def replay(world, rows, header, meta, weather_name, out_dir, settle, source):
    os.makedirs(out_dir, exist_ok=True)
    world.set_weather(get_weather(weather_name))

    transforms = [vehicle_transform(r, meta["camera_location"]) for r in rows]
    vehicle = spawn_car(world, meta, transforms[0])
    camera, image_queue = spawn_camera(world, meta, vehicle)

    try:

        vehicle.set_transform(transforms[0])
        tick_and_get(world, image_queue, 20)

        start = time.time()
        for i, (row, transform) in enumerate(zip(rows, transforms), 1):
            vehicle.set_transform(transform)
            image = tick_and_get(world, image_queue, settle)
            cv.imwrite(os.path.join(out_dir, row["image_name"]), carla_to_bgr(image))
            if i % 200 == 0 or i == len(rows):
                rate = i / max(time.time() - start, 1e-6)
                print(f"  [{weather_name}] {i}/{len(rows)} images ({rate:.1f} img/s)")
    finally:
        camera.stop()
        camera.destroy()
        vehicle.destroy()

    with open(os.path.join(out_dir, "data.csv"), "w", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=header)
        writer.writeheader()
        writer.writerows(rows)
    with open(os.path.join(out_dir, "meta.json"), "w") as fh:
        json.dump({**meta, "weather": weather_name, "replayed_from": source}, fh, indent=2)
    print(f"Saved {len(rows)} images + data.csv to {out_dir}")


def main():
    args = parse_args()
    source = os.path.abspath(args.dataset.rstrip("/"))
    header, rows, meta = load_dataset(source)
    for name in args.weather:
        get_weather(name)
    if args.out and len(args.weather) > 1:
        raise SystemExit("--out can only be used with a single --weather")

    town = args.town or meta["town"]
    if not town:
        raise SystemExit("No map in meta.json; pass it with --town")

    client = carla.Client(args.host, args.port)
    client.set_timeout(60.0)
    world = client.load_world_if_different(town) or client.get_world()

    original_settings = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = FIXED_DELTA
    world.apply_settings(settings)

    print(f"{len(rows)} frames from {source} on {town}")
    try:
        for name in args.weather:
            out_dir = args.out or f"{source}_{name}"
            replay(world, rows, header, meta, name, out_dir, args.settle, source)
    finally:
        world.apply_settings(original_settings)


if __name__ == "__main__":
    main()
