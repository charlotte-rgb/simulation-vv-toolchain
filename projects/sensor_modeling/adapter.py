"""
Adapter to connect sensor_configuration.py to the unified toolchain.
"""

from .sensor_configuration import SensorConfiguration, LidarScene
import carla
import random
import time
from datetime import datetime


def run(config, metrics, logger):
    """Run LiDAR characterization with unified interface."""
    # Connect to CARLA
    client = carla.Client(config.get('host', '127.0.0.1'),
                          config.get('port', 2000))
    client.set_timeout(10.0)
    world = client.get_world()

    if config.get('map'):
        world = client.load_world(config['map'])

    # Spawn ego vehicle
    blueprint_library = world.get_blueprint_library()
    vehicle_bp = blueprint_library.filter('vehicle.tesla.model3')[0]
    spawn_point = random.choice(world.get_map().get_spawn_points())
    ego_vehicle = world.spawn_actor(vehicle_bp, spawn_point)

    # LiDAR config (support sweep overrides via top-level keys)
    lidar_cfg = config.get('lidar', {}) or {}
    lidar_range_m = float(config.get(
        'range', lidar_cfg.get('range', 50.0)) or 50.0)
    noise_stddev_m = float(config.get('noise_stddev', 0.0) or 0.0)

    sensor_config_dict = {
        'lidar_range_m': lidar_range_m,
        'noise_stddev': noise_stddev_m,
        'dropout_lambda': float(config.get('dropout_lambda', 0.0) or 0.0),
        'snapshot': config.get('snapshot', {}) or {},
    }

    sensor_config = SensorConfiguration(
        world, ego_vehicle, config=sensor_config_dict)

    # Setup LiDAR
    sensor_config.setup_lidar(
        location=carla.Location(
            **(lidar_cfg.get('location', {}) or {'x': 2.0, 'y': 0.0, 'z': 1.5})),
        rotation=carla.Rotation(
            **(lidar_cfg.get('rotation', {}) or {'pitch': 0.0, 'yaw': 0.0, 'roll': 0.0})),
        lidar_range_m=lidar_range_m,
        points_per_second=int(lidar_cfg.get(
            'points_per_second', 100000) or 100000),
        rotation_frequency=float(lidar_cfg.get(
            'rotation_frequency', 10.0) or 10.0),
        upper_fov=float(lidar_cfg.get('upper_fov', 15.0) or 15.0),
        lower_fov=float(lidar_cfg.get('lower_fov', -25.0) or -25.0),
    )

    # Optional: snapshot camera for LiDAR overlay visualization
    snapshot_cfg = config.get('snapshot', {}) or {}
    if snapshot_cfg.get('enabled'):
        cam_cfg = snapshot_cfg.get('camera', {}) or {}
        sensor_config.setup_snapshot_camera(
            location=carla.Location(
                **(cam_cfg.get('location', {}) or {'x': -8.0, 'y': 0.0, 'z': 3.0})),
            rotation=carla.Rotation(
                **(cam_cfg.get('rotation', {}) or {'pitch': -15.0, 'yaw': 0.0, 'roll': 0.0})),
            fov=float(cam_cfg.get('fov', 90.0) or 90.0),
            image_size_x=int(cam_cfg.get('image_size_x', 1280) or 1280),
            image_size_y=int(cam_cfg.get('image_size_y', 720) or 720),
        )

    # Controlled static targets to generate returns (not used for detection)
    scene = LidarScene(world)
    scene.spawn_static_targets(
        origin=spawn_point.location,
        distances_m=config.get('target_distances_m'),
        lateral_offsets_m=config.get('target_lateral_offsets_m'),
    )

    # Run scenario
    duration = config.get('duration', 10)
    start_time = time.time()
    while time.time() - start_time < duration:
        world.tick()
        time.sleep(0.02)

    # Summarize (store artifacts under the logger's base output dir)
    output_subdir = config.get('output_dir', 'sensor')
    artifact_dir = str(logger.output_dir / output_subdir)
    metrics_summary, run_dir = sensor_config.summarize_run(artifact_dir)

    results = {
        'timestamp': datetime.now().isoformat(),
        'map': config.get('map', ''),
        'output_subdir': output_subdir,
        'duration_s': float(duration),
        'lidar_range_m': lidar_range_m,
        'noise_stddev_m': noise_stddev_m,
        'points_per_second': int(lidar_cfg.get('points_per_second', 100000) or 100000),
        'rotation_frequency_hz': float(lidar_cfg.get('rotation_frequency', 10.0) or 10.0),
        'upper_fov_deg': float(lidar_cfg.get('upper_fov', 15.0) or 15.0),
        'lower_fov_deg': float(lidar_cfg.get('lower_fov', -25.0) or -25.0),
        'dropout_lambda': float(sensor_config_dict.get('dropout_lambda', 0.0) or 0.0),
        **metrics_summary,
    }

    # Log (keep all outputs under the same subdir)
    logger.append_csv(results, 'sensor_results.csv', subdir=output_subdir)
    logger.save_json(
        results, f"sensor_{results['timestamp'].replace(':', '-')}.json", subdir=output_subdir)

    # Cleanup
    sensor_config.cleanup()
    scene.cleanup()
    ego_vehicle.destroy()

    return results
