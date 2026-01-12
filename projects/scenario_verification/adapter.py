"""
Adapter to connect intersection_scenario.py to the unified toolchain.

This wraps the existing code without modifying it.
"""

import sys
from pathlib import Path

# Import from same package using relative import
from .intersection_scenario import IntersectionScenario
import carla


def run(config, metrics, logger):
    """Run intersection scenario with unified interface.

    Args:
        config: Configuration dictionary
        metrics: MetricsCollector instance
        logger: ResultLogger instance

    Returns:
        Results dictionary
    """
    # Connect to CARLA (assumes server is running)
    client = carla.Client(config.get('host', '127.0.0.1'),
                          config.get('port', 2000))
    client.set_timeout(10.0)
    world = client.get_world()

    if config.get('map'):
        map_name = config['map']
        # Check if it's a .xodr file path
        if map_name.endswith('.xodr'):
            # Check if it's the custom intersection map - generate dynamically
            if 'custom_intersection' in map_name:
                # Import map generator
                import sys
                xodr_maps_dir = Path(
                    __file__).parent.parent.parent / 'xodr_maps'
                if str(xodr_maps_dir) not in sys.path:
                    sys.path.insert(0, str(xodr_maps_dir))
                from generate_map import generate_intersection_xodr

                # Generate map with config parameters
                lane_width = config.get('lane_width', 3.5)
                turn_radius = config.get('turn_radius', 10.0)
                shoulder_width = config.get('shoulder_width', 1.5)
                opendrive_content = generate_intersection_xodr(
                    lane_width, turn_radius, shoulder_width)
                print(
                    f"Generated intersection map: lane_width={lane_width}m, turn_radius={turn_radius}m, shoulder_width={shoulder_width}m")
            else:
                # Load OpenDRIVE map from file (static file)
                xodr_path = Path(__file__).parent.parent.parent / map_name
                with open(xodr_path, 'r') as f:
                    opendrive_content = f.read()
            # Generate world from OpenDRIVE content with parameters to eliminate walls
            generation_parameters = carla.OpendriveGenerationParameters(
                vertex_distance=2.0,
                max_road_length=50.0,
                wall_height=0.0,  # Set to 0 to eliminate wall artifacts
                additional_width=0.6,
                smooth_junctions=True,
                enable_mesh_visibility=True
            )
            print(
                "Generating OpenDRIVE world with wall_height=0.0 to eliminate wall artifacts...")
            world = client.generate_opendrive_world(
                opendrive_content, generation_parameters)
        else:
            # Load built-in CARLA map
            world = client.load_world(map_name)

    # Create scenario with config parameters
    scenario = IntersectionScenario(
        client, world,
        lane_width=config.get('lane_width', 3.5),
        turn_radius=config.get('turn_radius', 10.0)
    )

    # Hook metrics collector to scenario callbacks
    original_on_collision = scenario.on_collision
    original_on_lane_invasion = scenario.on_lane_invasion

    def wrapped_on_collision(event):
        original_on_collision(event)
        metrics.record_event('collision', {
            'timestamp': event.timestamp,
            'other_actor': event.other_actor.type_id,
            'impulse': {
                'x': event.normal_impulse.x,
                'y': event.normal_impulse.y,
                'z': event.normal_impulse.z
            }
        })

    def wrapped_on_lane_invasion(event):
        original_on_lane_invasion(event)
        metrics.record_event('lane_invasion', {
            'timestamp': event.timestamp,
            'crossed_markings': [str(m.type) for m in event.crossed_lane_markings]
        })

    # Replace callbacks to integrate with unified metrics
    scenario.on_collision = wrapped_on_collision
    scenario.on_lane_invasion = wrapped_on_lane_invasion

    # Run scenario
    scenario.run_scenario(
        duration=config.get('duration', 60),
        follow_ego=config.get('follow_ego', True),
        speed_reduction=config.get('speed_reduction', 40)
    )

    # Get results
    results = scenario.get_results_dict()

    # Log results
    logger.append_csv(results, 'scenario_results.csv', subdir='scenario')
    logger.save_json(
        results, f"scenario_{results['timestamp'].replace(':', '-')}.json", subdir='scenario')

    # Cleanup
    scenario.cleanup()

    return results
