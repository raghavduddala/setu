import os
import carla
import argparse
import cv2
import numpy as np

IP = "localhost"
PORT = 2000
IMG_W = 1280
IMG_H = 720
FOV = 90  # in degrees
TP = 0.05  # time period in sec (20 hz)
TIMEOUT = 40.0
EPISODE_LEN = 100  # number of ticks for sensor to listen

data_dir = "/home/raghav/code/setu/setufleet/data"
os.makedirs(data_dir, exist_ok=True)

fourcc = cv2.VideoWriter_fourcc(*"mp4v")
video_out = None  # making videowriter object placeholder global


def to_bgr_array(image: carla.Image):
    array = np.frombuffer(image.raw_data, dtype=np.uint8)
    array = array.reshape((image.height, image.width, 4))
    bgr_array = array[:, :, :3]
    return bgr_array


def write_video(image):
    frame = to_bgr_array(image)
    video_out.write(frame)


def get_sensor_data(**spawn_kwargs):
    town = spawn_kwargs.get("map")
    vehicle_str = spawn_kwargs.get("vehicle")
    sensor_str = spawn_kwargs.get("sensor")

    global video_out

    video_out = cv2.VideoWriter(
        f"{data_dir}/{town}_{vehicle_str}_{sensor_str}.mp4",
        fourcc,
        1 / TP,
        (IMG_W, IMG_H),
    )
    carla_client = carla.Client(IP, PORT)
    carla_client.set_timeout(
        TIMEOUT
    )  # value in seconds for RPC timeout for subsequent calls
    print("client connected")

    world = carla_client.load_world(town)
    vehicle_spawn_pts = world.get_map().get_spawn_points()
    # town origin used for debugging
    # vehicle_spawn_pts = carla.Transform(carla.Location(x=0.0, y=0.0, z=0.0))

    blueprint_lib = world.get_blueprint_library()
    vehicle_bp = blueprint_lib.find(f"vehicle.{vehicle_str}")  # vehicle str
    vehicle = world.spawn_actor(
        vehicle_bp, vehicle_spawn_pts[0]
    )  # select first loc from recommended spawn points

    print("vehicle spawned")

    sensor_bp = blueprint_lib.find(f"sensor.{sensor_str}")
    if sensor_str == "camera.rgb":
        sensor_bp.set_attribute("image_size_x", str(IMG_W))
        sensor_bp.set_attribute("image_size_y", str(IMG_H))
        sensor_bp.set_attribute("fov", str(FOV))
        sensor_bp.set_attribute("sensor_tick", str(TP))

    # these are local coordinates relative to the vehicle's orsigin
    sensor_transform = carla.Transform(
        carla.Location(x=0.8, y=0.0, z=1.2),
        carla.Rotation(pitch=0.0, yaw=0.0, roll=0.0),
    )

    sensor = world.spawn_actor(sensor_bp, sensor_transform, attach_to=vehicle)

    print("sensor spawned")

    sensor.listen(write_video)
    print("sensor listening")

    try:
        tick = 0
        while True:
            world.tick()
            tick += 1
            if tick > EPISODE_LEN:
                break
    finally:
        sensor.stop()
        sensor.destroy()
        vehicle.destroy()

    video_out.release()
    print("video cap released")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="get sensor data from robots and save")
    parser.add_argument("--sensor")
    parser.add_argument("--map")
    parser.add_argument("--vehicle")
    # sensor: camera.rgb
    # map: Town01
    # vehicle: tesla.model3

    args = parser.parse_args()

    get_sensor_data(**vars(args))
