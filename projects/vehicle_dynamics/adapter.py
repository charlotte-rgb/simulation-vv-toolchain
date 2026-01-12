"""
Adapter to connect vehicle_dynamics.py to the unified toolchain.
"""

import sys
from pathlib import Path
import random
import time

sys.path.insert(0, str(Path(__file__).parent))

from vehicle_dynamics import VehicleDynamicsTester
import carla


def run(config, metrics, logger):
    """Run vehicle dynamics test with unified interface."""
    # Connect to CARLA
    client = carla.Client(config.get('host', '127.0.0.1'), config.get('port', 2000))
    client.set_timeout(10.0)
    world = client.get_world()
    
    if config.get('map'):
        world = client.load_world(config['map'])
    
    # Spawn vehicle
    blueprint_library = world.get_blueprint_library()
    vehicle_bp = blueprint_library.filter('vehicle.tesla.model3')[0]
    spawn_point = random.choice(world.get_map().get_spawn_points())
    vehicle = world.spawn_actor(vehicle_bp, spawn_point)
    
    # Create tester
    tester = VehicleDynamicsTester(world, vehicle)
    
    # Configure vehicle
    tester.configure_vehicle_parameters(
        mass=config.get('mass'),
        tire_friction=config.get('tire_friction'),
        suspension_stiffness=config.get('suspension_stiffness'),
        damping_rate=config.get('damping_rate')
    )
    
    time.sleep(1.0)
    
    # Run tests
    results = {}
    
    if config.get('test') in ['braking', 'both']:
        braking_config = config.get('braking', {})
        braking_result = tester.run_braking_test(
            initial_speed=braking_config.get('initial_speed', 50.0),
            brake_intensity=braking_config.get('brake_intensity', 1.0),
            duration=braking_config.get('duration', 5.0)
        )
        results.update({f'braking_{k}': v for k, v in braking_result.items()})
    
    if config.get('test') in ['cornering', 'both']:
        # Reset position
        spawn_point = random.choice(world.get_map().get_spawn_points())
        vehicle.set_transform(spawn_point)
        time.sleep(0.5)
        
        cornering_config = config.get('cornering', {})
        cornering_result = tester.run_cornering_test(
            speed=cornering_config.get('speed', 40.0),
            steer_angle=cornering_config.get('steer_angle', 0.5),
            duration=cornering_config.get('duration', 5.0)
        )
        results.update({f'cornering_{k}': v for k, v in cornering_result.items()})
    
    # Add configuration to results
    results.update({
        'mass': config.get('mass'),
        'tire_friction': config.get('tire_friction'),
        'suspension_stiffness': config.get('suspension_stiffness'),
        'timestamp': time.strftime('%Y-%m-%dT%H:%M:%S')
    })
    
    # Save log
    timestamp_str = results['timestamp'].replace(':', '-')
    mass = config.get('mass', 'default')
    friction = config.get('tire_friction', 'default')
    susp = config.get('suspension_stiffness', 'default')
    
    log_filename = f"vehicle_log_mass_{mass}_friction_{friction}_susp_{susp}.csv"
    
    log_path = logger.save_csv_batch(
        tester.log_data,
        log_filename,
        subdir='vehicle'
    )
    
    # Log summary
    logger.append_csv(results, 'vehicle_results.csv', subdir='vehicle')
    logger.save_json(results, f"vehicle_{timestamp_str}.json", subdir='vehicle')
    
    # Cleanup
    vehicle.destroy()
    
    return results
