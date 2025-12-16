import os
import carla
import argparse
import cv2
import numpy as np
import random

IP = "localhost"
RPC_PORT = 2000
TM_PORT = 8000
IMG_W = 1280
IMG_H = 720
FOV = 90  # in degrees
TP = 0.05  # time period in sec (20 hz)
TIMEOUT = 40.0
EPISODE_LEN = 4000  # number of ticks for sensor to listen
NUM_NPC_VEHICLES = 8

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
    carla_client = carla.Client(IP, RPC_PORT)
    carla_client.set_timeout(
        TIMEOUT
    )  # value in seconds for RPC timeout for subsequent calls
    print("client connected")

    world = carla_client.load_world(town)
    vehicle_spawn_pts = world.get_map().get_spawn_points()
    # town origin used for debugging
    # vehicle_spawn_pts = carla.Transform(carla.Location(x=0.0, y=0.0, z=0.0))
    # enabling settings for synchronous mode for traffic manager
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = TP
    # need to set both the world and TM in synchronous mode and fixed delta sec
    # for the tick(): otherwise the tick would run at the frequency set by the
    # hardware limit the TM would run at its set TP leading to control commands operated
    # on the simulator (i.e) the physics in the simulator happening at a different
    # speed
    world.apply_settings(settings)
    world.tick()

    # launch ego vehicle and npc vehicles and register to world
    blueprint_lib = world.get_blueprint_library()
    # selecting all the npc's to be model-3
    npc_bps = blueprint_lib.filter("vehicle.tesla.model3*")
    vehicle_bp = blueprint_lib.find(f"vehicle.{vehicle_str}")  # vehicle str
    vehicle = world.spawn_actor(
        vehicle_bp, vehicle_spawn_pts[0]
    )  # select first loc from recommended spawn points
    world.tick()
    print("ego-vehicle spawned")

    # Setup Traffic Manager
    tm = carla_client.get_trafficmanager(TM_PORT)
    tm.set_synchronous_mode(True)
    random.seed(0)
    tm.set_random_device_seed(0)
    # need to set both the world and TM in synchronous mode
    # as the vehicle needs to be communicative with the traffic manager running as a
    # separate process on a different port
    npc_actor_batch = []
    npc_vehicles = []
    npc_spawn_pts = vehicle_spawn_pts[1:]
    random.shuffle(npc_spawn_pts)
    npc_spawn_pts = npc_spawn_pts[:NUM_NPC_VEHICLES]
    for npc_transform in npc_spawn_pts:
        # each spwan point is basically a transform (world pose)
        # selecting the spawn points from index 1 to last as the zeroth index spawn
        # point is for ego vehicle above
        npc_bp = random.choice(npc_bps)
        npc_actor_batch.append(carla.command.SpawnActor(npc_bp, npc_transform))
    npc_spawn_results = carla_client.apply_batch_sync(npc_actor_batch)
    world.tick()

    for i, result in enumerate(npc_spawn_results):
        print(result.has_error())
        if not result.has_error():
            npc_vehicles.append(world.get_actor(result.actor_id))

    # set ego vehicle autopilot with TM
    vehicle.set_autopilot(True, TM_PORT)
    world.tick()

    # setting npc_vehicles to autopilot with TM
    for npc_vehicle in npc_vehicles:
        npc_vehicle.set_autopilot(True, TM_PORT)
    world.tick()

    # for i, npc in enumerate(npc_vehicles):
    #     print(f"NPC {i}: autopilot={npc.get_autopilot()}, loc={npc.get_location()}")

    # setup sensor to ego vehicle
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
