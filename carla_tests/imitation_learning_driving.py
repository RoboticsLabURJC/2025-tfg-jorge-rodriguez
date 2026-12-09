import csv
import glob
import os
import queue
import sys
import threading

try:
    sys.path.append(glob.glob('/home/jrguezg/carla/PythonAPI/carla/dist/carla-*%d.%d-%s.egg' % (
        sys.version_info.major,
        sys.version_info.minor,
        'win-amd64' if os.name == 'nt' else 'linux-x86_64'))[0])
except IndexError:
    pass

import torch
import torch.nn as nn
import torchvision.transforms as T
from PIL import Image
import carla
import random
import time
import numpy as np
import pandas as pd
import pygame

class PilotNet(nn.Module):
    def __init__(self):
        super().__init__()

        self.conv = nn.Sequential(
            nn.Conv2d(3, 24, 5, stride=2),
            nn.ReLU(),
            nn.Conv2d(24, 36, 5, stride=2),
            nn.ReLU(),
            nn.Conv2d(36, 48, 5, stride=2),
            nn.ReLU(),
            nn.Conv2d(48, 64, 3),
            nn.ReLU(),
            nn.Conv2d(64, 64, 3),
            nn.ReLU(),
        )

        with torch.no_grad():
            dummy = torch.zeros(1, 3, 66, 200)
            n_features = self.conv(dummy).view(1, -1).size(1)

        self.fc = nn.Sequential(
            nn.Flatten(),
            nn.Linear(n_features, 100),
            nn.ReLU(),
            nn.Linear(100, 50),
            nn.ReLU(),
            nn.Linear(50, 10),
            nn.ReLU(),
            nn.Linear(10, 2)
        )

    def forward(self, x):
        x = self.conv(x)
        return self.fc(x)

device = torch.device("cpu")

model = PilotNet().to(device)
model.load_state_dict(torch.load("../pytorch_files/pilotnet/TOWN01_3WEATHERS_ST_PILOTNET_045_25/TOWN01_3WEATHERS_ST_PILOTNET_045_25.pth", map_location=device))
# model.load_state_dict(torch.load("../pytorch_files/pilotnet/TOWN01_1WEATHERS_ST_045/TOWN01_1WEATHERS_ST_045.pth", map_location=device))
# model.load_state_dict(torch.load("../pytorch_files/pilotnet/TOWN01_2WEATHERS_ST/TOWN01_2WEATHERS_ST.pth", map_location=device))
model.eval()

CROP_PCT = 0.45

preprocess = T.Compose([
    T.Resize((66, 200)),
    T.ToTensor(),
    T.Normalize(mean=[0.5, 0.5, 0.5],
                std=[0.5, 0.5, 0.5])
])

latest_frame = None

RECORD_DIR = "_out"


class Recorder:
    """Saves camera images + steer/throttle while active. Toggled with SPACE.

    record() is called from the camera thread and toggle() from the main one,
    so both use a lock. PNGs are written by a separate thread so saving them
    doesn't slow down driving.
    """

    def __init__(self, root):
        self.root = root
        self.active = False
        self.session_dir = None
        self.csv_file = None
        self.csv_writer = None
        self.count = 0
        self.lock = threading.Lock()
        self.queue = queue.Queue()
        threading.Thread(target=self._write_images, daemon=True).start()

    def toggle(self):
        with self.lock:
            if self.active:
                self.active = False
                print(f"[REC] Stopped. {self.count} frames recorded in {self.session_dir}")
                return
            if self.csv_file is None:
                self._open_session()
            self.active = True
            print(f"[REC] Recording to {self.session_dir}")

    def _open_session(self):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.session_dir = os.path.join(self.root, f"pilotnet_{stamp}")
        os.makedirs(os.path.join(self.session_dir, "images"), exist_ok=True)
        self.csv_file = open(os.path.join(self.session_dir, "labels.csv"), "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["frame", "image", "steering", "throttle"])

    def record(self, frame, pil_image, steer, throttle):
        with self.lock:
            if not self.active:
                return
            # CARLA limits the controls to these ranges, so save what the car really gets
            steer = min(max(steer, -1.0), 1.0)
            throttle = min(max(throttle, 0.0), 1.0)
            name = f"{frame:06d}.png"
            self.queue.put((os.path.join(self.session_dir, "images", name), pil_image))
            self.csv_writer.writerow([frame, name, f"{steer:.6f}", f"{throttle:.6f}"])
            self.csv_file.flush()
            self.count += 1

    def _write_images(self):
        while True:
            path, pil_image = self.queue.get()
            try:
                pil_image.save(path, compress_level=1)  # lossless, faster to write
            except OSError as e:
                print(f"[REC] Could not save {path}: {e}")
            finally:
                self.queue.task_done()

    def close(self):
        with self.lock:
            self.active = False
        if self.queue.unfinished_tasks:
            print(f"[REC] Saving the last {self.queue.unfinished_tasks} images, please wait...")
        self.queue.join()  # wait until every image is on disk
        if self.csv_file is not None:
            self.csv_file.close()
            print(f"[REC] {self.count} frames recorded in {self.session_dir}")


recorder = Recorder(RECORD_DIR)

stopped = False  # set on exit so the camera callback stops driving

def predict_steering(image: Image.Image):

    img_tensor = preprocess(image).unsqueeze(0).to(device)
    
    with torch.no_grad():
        pred = model(img_tensor)
    
    steering = pred[0, 0].item()
    throttle = pred[0, 1].item()

    return steering, throttle

def camera_callback(image, vehicle):
    global latest_frame

    if stopped:
        latest_frame = Image.fromarray(
            np.reshape(np.copy(image.raw_data), (image.height, image.width, 4))[:, :, :3][:, :, ::-1]
        )
        return

    array = np.reshape(np.copy(image.raw_data), (image.height, image.width, 4))
    array = array[:, :, :3]

    array = array[:, :, ::-1]

    pil_image = Image.fromarray(array)

    width, height = pil_image.size

    # Eliminates sky as its not necessary
    crop = pil_image.crop((0, height*CROP_PCT, width, height))

    steer_value, throttle_value = predict_steering(crop)
    control = carla.VehicleControl()
    control.throttle = throttle_value
    control.steer = steer_value
    vehicle.apply_control(control)
    recorder.record(image.frame, pil_image, steer_value, throttle_value)

    latest_frame = pil_image

def main_fun():
    global vehicle, stopped

    vehicle = None
    camera = None

    pygame.init()
    display_size = (800, 600)
    display = pygame.display.set_mode(display_size)
    pygame.display.set_caption("CARLA PilotNet Camera")

    client = carla.Client('localhost', 2000)
    client.set_timeout(10.0)

    client.load_world_if_different('Town02')

    world = client.get_world()

    world.set_weather(carla.WeatherParameters.ClearNoon)

    bp = world.get_blueprint_library().filter('vehicle.mercedes.coupe_2020')[0]
    spawn_points = world.get_map().get_spawn_points()

    random.shuffle(spawn_points)

    try:
        # Random spawn point; if it is blocked, try the next one
        for spawn_point in spawn_points:
            vehicle = world.try_spawn_actor(bp, spawn_point)
            if vehicle is not None:
                break
        if vehicle is None:
            raise RuntimeError("Could not spawn the car: all spawn points are blocked")

        spectator = world.get_spectator()
        transform = spectator.get_transform()
        location = transform.location

        print(location)

        blueprint_library = world.get_blueprint_library()
        camera_bp = blueprint_library.find("sensor.camera.rgb")
        camera_bp.set_attribute("image_size_x", "800")
        camera_bp.set_attribute("image_size_y", "600")
        camera_bp.set_attribute("fov", "90")

        camera_transform = carla.Transform(
            carla.Location(x=1.5, z=2.4)
        )

        camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)
        camera.listen(lambda image: camera_callback(image, vehicle))

        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    raise KeyboardInterrupt()
                if event.type == pygame.KEYDOWN and event.key == pygame.K_SPACE:
                    recorder.toggle()
                
            if latest_frame is not None:
                img = latest_frame.convert("RGB")
                raw_str = latest_frame.tobytes()
                pg_image = pygame.image.fromstring(raw_str, img.size, "RGB")
                display.blit(pg_image, (0,0))
                if recorder.active:
                    pygame.draw.circle(display, (255, 0, 0), (20, 20), 8)  # REC indicator
                pygame.display.flip()

            world.tick()

    except KeyboardInterrupt:
        print("CTRL+C PRESSED - GOODBYE!")

    finally:
        # Remove the car first: saving the pending images can take a while
        stopped = True  # the camera callback stops sending controls
        try:
            if camera is not None:
                camera.stop()
                camera.destroy()
        finally:
            try:
                if vehicle is not None:
                    vehicle.destroy()
            finally:
                pygame.quit()
                recorder.close()
        

if __name__ == '__main__':
    main_fun()