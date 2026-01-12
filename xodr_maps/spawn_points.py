# Generated spawn points for CARLA
import carla


def get_spawn_points(lane_width=3.5):
    """
    Get all defined spawn points as CARLA Transforms.

    Args:
        lane_width: Lane width in meters. Spawn points are positioned on the right lane
                    (lane -1) which is offset by half lane width from the road centerline.

    Returns:
        List of CARLA Transforms for spawn points
    """
    # Calculate offset from centerline to right lane center
    # Right lane (lane -1) is offset by half lane width from centerline
    lane_offset = lane_width / 2.0

    spawn_points = [
        # spawn_east_1 - 50m from intersection, on right lane
        # East road: heading west (180°), right lane is to the left (negative y)
        carla.Transform(
            carla.Location(x=50.00, y=-lane_offset, z=0.50),
            carla.Rotation(yaw=180.00)
        ),
        # spawn_east_2 - 80m from intersection, on right lane
        carla.Transform(
            carla.Location(x=80.00, y=-lane_offset, z=0.50),
            carla.Rotation(yaw=180.00)
        ),
        # spawn_north_1 - 50m from intersection, on right lane
        # North road: heading south (-90°), right lane is to the left (negative x)
        carla.Transform(
            carla.Location(x=-lane_offset, y=50.00, z=0.50),
            carla.Rotation(yaw=-90.00)
        ),
        # spawn_north_2 - 80m from intersection, on right lane
        carla.Transform(
            carla.Location(x=-lane_offset, y=80.00, z=0.50),
            carla.Rotation(yaw=-90.00)
        ),
        # spawn_south_1 - 50m from intersection, on right lane
        # South road: heading north (90°), right lane is to the right (positive x)
        carla.Transform(
            carla.Location(x=lane_offset, y=-50.00, z=0.50),
            carla.Rotation(yaw=90.00)
        ),
        # spawn_south_2 - 80m from intersection, on right lane
        carla.Transform(
            carla.Location(x=lane_offset, y=-80.00, z=0.50),
            carla.Rotation(yaw=90.00)
        ),
        # spawn_west_1 - 50m from intersection, on right lane
        # West road: heading east (0°), right lane is to the right (negative y)
        carla.Transform(
            carla.Location(x=-50.00, y=-lane_offset, z=0.50),
            carla.Rotation(yaw=0.00)
        ),
        # spawn_west_2 - 80m from intersection, on right lane
        carla.Transform(
            carla.Location(x=-80.00, y=-lane_offset, z=0.50),
            carla.Rotation(yaw=0.00)
        ),
    ]
    return spawn_points


def get_spawn_points_by_direction(lane_width=3.5):
    """
    Get spawn points grouped by direction.

    Args:
        lane_width: Lane width in meters
    """
    all_points = get_spawn_points(lane_width)

    # Map spawn point indices to directions
    # Based on naming convention: spawn_{direction}_{number}
    directions = {
        'north': [0, 1],  # Indices in all_points list
        'south': [2, 3],
        'east': [4, 5],
        'west': [6, 7],
    }

    return {
        direction: [all_points[i] for i in indices]
        for direction, indices in directions.items()
    }


def get_spawn_point_by_name(name, lane_width=3.5):
    """
    Get a specific spawn point by name.

    Args:
        name: Spawn point name (e.g., "spawn_east_1")
        lane_width: Lane width in meters
    """
    all_points = get_spawn_points(lane_width)
    names = [
        "spawn_east_1",
        "spawn_east_2",
        "spawn_north_1",
        "spawn_north_2",
        "spawn_south_1",
        "spawn_south_2",
        "spawn_west_1",
        "spawn_west_2",
    ]

    try:
        index = names.index(name)
        return all_points[index]
    except ValueError:
        print(f"Spawn point '{name}' not found")
        return None
