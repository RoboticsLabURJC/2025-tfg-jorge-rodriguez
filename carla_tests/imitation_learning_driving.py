import glob
import os
import sys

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
model.load_state_dict(torch.load("../pytorch_files/TOWN01_1WEATHERS_ST_NO_CROP.pth", map_location=device))
# model.load_state_dict(torch.load("../pytorch_files/TOWN01_1WEATHERS_ST_045.pth", map_location=device))
# model.load_state_dict(torch.load("../pytorch_files/TOWN01_2WEATHERS_ST.pth", map_location=device))
model.eval()

CROP_PCT = 0.00

preprocess = T.Compose([
    T.Resize((66, 200)),
    T.ToTensor(),
    T.Normalize(mean=[0.5, 0.5, 0.5],
                std=[0.5, 0.5, 0.5])
])

latest_frame = None

TARGET_DISTANCE = 200.0
PRINT_STEP = 10.0

total_distance = 0.0
last_location = None
last_printed_step = 0
stopped = False
spawn_time = None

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

    latest_frame = pil_image

def update_distance_tracking(vehicle):
    global total_distance, last_location, last_printed_step, stopped

    current_location = vehicle.get_location()

    if last_location is not None:
        total_distance += current_location.distance(last_location)

    last_location = current_location

    # Print every time we cross a new multiple of PRINT_STEP
    current_step = int(total_distance // PRINT_STEP)
    if current_step > last_printed_step:
        last_printed_step = current_step
        print(f"Car has moved {current_step * int(PRINT_STEP)} meters")

    # Stop the vehicle once it reaches the target distance
    if not stopped and total_distance >= TARGET_DISTANCE:
        stopped = True
        vehicle.apply_control(carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0))
        elapsed = time.time() - spawn_time if spawn_time is not None else 0.0
        print(f"Target distance of {TARGET_DISTANCE} meters reached ({total_distance:.2f} m). Car stopped.")
        print(f"Time elapsed from spawn to reaching the target distance: {elapsed:.2f} seconds")

def main_fun():
    global vehicle, spawn_time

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

    spawn_location = carla.Transform(
        carla.Location(x=174.660187, y=187.441437, z=0.5),
        carla.Rotation(pitch=0.0, yaw=180.0, roll=0.0)
    )
    vehicle = world.spawn_actor(bp, spawn_location)
    spawn_time = time.time()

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

    try:
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    raise KeyboardInterrupt()
                
            if latest_frame is not None:
                img = latest_frame.convert("RGB")
                raw_str = latest_frame.tobytes()
                pg_image = pygame.image.fromstring(raw_str, img.size, "RGB")
                display.blit(pg_image, (0,0))
                pygame.display.flip()

            update_distance_tracking(vehicle)

            world.tick()
            if total_distance >= TARGET_DISTANCE:
                break

    except KeyboardInterrupt:
        print("CTRL+C PRESSED - GOODBYE!")

    finally:
        camera.stop()
        camera.destroy()
        vehicle.destroy()
        pygame.quit()
        

if __name__ == '__main__':
    main_fun()