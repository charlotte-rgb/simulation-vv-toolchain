"""
Parameterized Intersection Scenario for Planner Verification

This script implements a minimal, parameterized 4-way intersection scenario
to validate autonomous driving planner behavior under controlled geometric variations.
"""

import carla
import random
import argparse
import time
from collections import defaultdict
import math
import json
import csv
import os
from datetime import datetime


class IntersectionScenario:
    """Manages a parameterized intersection scenario for planner verification."""

    def __init__(self, client, world, lane_width=3.5, turn_radius=10.0):
        """
        Initialize the intersection scenario.

        Args:
            client: CARLA client instance
            world: CARLA world instance
            lane_width: Parameterized lane width in meters
            turn_radius: Parameterized turn radius in meters
        """
        self.client = client
        self.world = world
        self.lane_width = lane_width
        self.turn_radius = turn_radius

        # Metrics tracking
        self.lane_invasions = []
        self.collisions = []
        self.actors = []

        # Derived metrics (computed during run_scenario)
        self._carla_map = self.world.get_map()
        self.ego_vehicle = None
        self.scenario_start_sim_time_s = None
        self.scenario_end_sim_time_s = None
        self.scenario_elapsed_s = None
        self.time_to_first_violation_s = None
        self.peak_lateral_deviation_m = 0.0

        # Camera smoothing
        self.last_spectator_location = None
        self.last_spectator_rotation = None

        # Get blueprint library
        self.blueprint_library = world.get_blueprint_library()

    def _reset_derived_metrics(self):
        """Reset derived metrics for a fresh run (called at scenario start)."""
        self.scenario_start_sim_time_s = None
        self.scenario_end_sim_time_s = None
        self.scenario_elapsed_s = None
        self.time_to_first_violation_s = None
        self.peak_lateral_deviation_m = 0.0

    def _note_violation_timestamp(self, event_timestamp_s):
        """Record time-to-first-violation using CARLA event timestamps."""
        if event_timestamp_s is None:
            return
        if self.scenario_start_sim_time_s is None:
            # Scenario hasn't "started" yet (we set start time after warm-up).
            return
        if self.time_to_first_violation_s is not None:
            return

        dt = float(event_timestamp_s) - float(self.scenario_start_sim_time_s)
        # Guard against tiny negative dt due to ordering / tick timing.
        if dt < 0:
            dt = 0.0
        self.time_to_first_violation_s = dt

    def find_intersection(self):
        """Find a suitable intersection in the current map."""
        map = self.world.get_map()
        waypoints = map.generate_waypoints(2.0)

        # Find waypoints that are at intersections
        intersection_waypoints = []
        for waypoint in waypoints:
            # Check if this waypoint is at an intersection
            if waypoint.is_intersection:
                intersection_waypoints.append(waypoint)

        if not intersection_waypoints:
            raise RuntimeError("No intersection found in the current map")

        # Return the first intersection waypoint
        return intersection_waypoints[0]

    def setup_spawn_points(self, intersection_waypoint=None, num_roads=4):
        """
        Set up spawn points for the intersection.
        First tries to use predefined spawn points from spawn_points.py,
        falls back to CARLA's built-in spawn points if not available.

        Args:
            intersection_waypoint: Waypoint at the intersection center (optional)
            num_roads: Number of roads entering the intersection
        """
        # Try to load predefined spawn points first
        try:
            import sys
            from pathlib import Path

            # Add xodr_maps directory to path
            xodr_maps_dir = Path(__file__).parent.parent.parent / 'xodr_maps'
            if str(xodr_maps_dir) not in sys.path:
                sys.path.insert(0, str(xodr_maps_dir))

            from spawn_points import get_spawn_points
            # Pass lane_width to ensure spawn points are on the road
            spawn_points = get_spawn_points(lane_width=self.lane_width)

            if spawn_points:
                print(
                    f"Using {len(spawn_points)} predefined spawn points (lane_width={self.lane_width}m)")
                return spawn_points
        except (ImportError, Exception) as e:
            print(f"✗ Could not load predefined spawn points: {e}")
            print("  Falling back to CARLA's built-in spawn points")

        # Fallback: use CARLA's built-in spawn points
        print("Using CARLA map spawn points...")
        spawn_points = []
        map = self.world.get_map()

        # Get all available spawn points from the map
        all_spawn_points = map.get_spawn_points()

        if len(all_spawn_points) == 0:
            print("No spawn points in map, generating from waypoints...")
            # Generate spawn points from waypoints
            waypoints = map.generate_waypoints(5.0)

            if len(waypoints) > 0:
                # Use every 10th waypoint to get decent spacing
                selected = waypoints[::max(1, len(waypoints)//8)][:8]
                return selected
            else:
                raise RuntimeError(
                    "Cannot generate spawn points - no waypoints available in map!")

        # If no intersection waypoint provided, try to find one
        if intersection_waypoint is None:
            try:
                intersection_waypoint = self.find_intersection()
            except RuntimeError:
                print("  No intersection found, using all available spawn points")
                return all_spawn_points[:num_roads]

        intersection_location = intersection_waypoint.transform.location

        # Filter spawn points near the intersection (within 100m)
        nearby_spawn_points = []
        for sp in all_spawn_points:
            distance = intersection_location.distance(sp.location)
            if 20 < distance < 100:  # Between 20m and 100m from intersection
                nearby_spawn_points.append((sp, distance))

        # Sort by distance and select the closest ones
        nearby_spawn_points.sort(key=lambda x: x[1])

        # Select spawn points from different directions
        selected_spawns = []
        used_directions = set()

        for sp, distance in nearby_spawn_points:
            if len(selected_spawns) >= num_roads:
                break

            # Calculate direction vector from intersection to spawn point
            dx = sp.location.x - intersection_location.x
            dy = sp.location.y - intersection_location.y

            # Quantize direction to 8 cardinal/intercardinal directions
            if dx != 0 or dy != 0:
                angle = math.atan2(dy, dx)
                direction_key = int((angle + math.pi) / (math.pi / 4)) % 8
            else:
                continue  # Skip if spawn point is at intersection

            # Only add if we don't have a spawn point in this general direction
            if direction_key not in used_directions:
                selected_spawns.append(sp)
                used_directions.add(direction_key)

        # If we don't have enough, just use the closest ones
        if len(selected_spawns) < num_roads:
            for sp, distance in nearby_spawn_points:
                if sp not in selected_spawns:
                    selected_spawns.append(sp)
                    if len(selected_spawns) >= num_roads:
                        break

        return selected_spawns

    def setup_traffic_signals(self, intersection_waypoint):
        """Set up traffic signals at the intersection."""
        map = self.world.get_map()

        # Get all traffic lights near the intersection
        traffic_lights = self.world.get_actors().filter('traffic.traffic_light')

        intersection_lights = []
        intersection_location = intersection_waypoint.transform.location

        for light in traffic_lights:
            light_location = light.get_location()
            distance = intersection_location.distance(light_location)

            if distance < 30:  # Within 30m of intersection
                intersection_lights.append(light)

        return intersection_lights

    def spawn_ego_vehicle(self, spawn_points):
        """Spawn the ego vehicle at a spawn point with retry logic.

        Returns:
            tuple: (vehicle, spawn_point_used)
        """
        # Get vehicle blueprint
        vehicle_bp = self.blueprint_library.filter('vehicle.tesla.model3')[0]

        # Try each spawn point until one works
        for i, spawn_point in enumerate(spawn_points):

            # Try multiple z-heights
            z_offsets = [0.0, 0.5, 1.0, 2.0, 5.0]

            for z_offset in z_offsets:
                try:
                    adjusted_transform = carla.Transform(
                        carla.Location(
                            spawn_point.location.x,
                            spawn_point.location.y,
                            spawn_point.location.z + z_offset
                        ),
                        spawn_point.rotation
                    )
                    vehicle = self.world.spawn_actor(
                        vehicle_bp, adjusted_transform)
                    self.actors.append(vehicle)
                    print(f"Spawned ego vehicle at spawn point {i+1}")
                    return vehicle, spawn_point
                except RuntimeError as e:
                    if z_offset == z_offsets[-1]:  # Last attempt
                        print(f"  ✗ Failed at spawn point {i+1}: {e}")
                    continue

        # If all spawn points failed, raise an error
        raise RuntimeError("Failed to spawn ego vehicle at any spawn point")

    def spawn_npc_vehicles(self, spawn_points, ego_spawn_point, num_npc=3):
        """Spawn NPC vehicles at other spawn points."""
        npc_vehicles = []
        vehicle_bps = self.blueprint_library.filter('vehicle.*')

        # Filter out the ego vehicle's spawn point (compare by location)
        if ego_spawn_point:
            available_spawn_points = [
                sp for sp in spawn_points
                if sp.location.distance(ego_spawn_point.location) > 5.0
            ]
        else:
            available_spawn_points = spawn_points[1:] if len(
                spawn_points) > 1 else []

        # Limit to available spawn points
        npc_spawn_points = available_spawn_points[:min(
            len(available_spawn_points), num_npc)]

        for i, spawn_point in enumerate(npc_spawn_points):
            vehicle_bp = random.choice(vehicle_bps)
            max_retries = 3

            for retry in range(max_retries):
                try:
                    # Try spawning at the exact location
                    npc = self.world.spawn_actor(vehicle_bp, spawn_point)
                    npc_vehicles.append(npc)
                    self.actors.append(npc)
                    print(f"  Spawned NPC vehicle {i+1}: {npc.type_id}")
                    break
                except RuntimeError as e:
                    if "collision" in str(e).lower() and retry < max_retries - 1:
                        # Try with slight adjustment
                        adjusted_transform = carla.Transform(
                            carla.Location(
                                spawn_point.location.x,
                                spawn_point.location.y,
                                spawn_point.location.z + 0.1
                            ),
                            spawn_point.rotation
                        )
                        try:
                            npc = self.world.spawn_actor(
                                vehicle_bp, adjusted_transform)
                            npc_vehicles.append(npc)
                            self.actors.append(npc)
                            print(
                                f"  Spawned NPC vehicle {i+1} (adjusted): {npc.type_id}")
                            break
                        except:
                            if retry == max_retries - 1:
                                print(
                                    f"  Failed to spawn NPC vehicle at spawn point {i+1} after {max_retries} retries")
                    else:
                        if retry == max_retries - 1:
                            print(
                                f"  Failed to spawn NPC vehicle at spawn point {i+1}: {e}")

        return npc_vehicles

    def setup_metrics(self, ego_vehicle):
        """Set up collision and lane invasion sensors for metrics tracking."""
        # Collision sensor
        collision_bp = self.blueprint_library.find('sensor.other.collision')
        collision_sensor = self.world.spawn_actor(
            collision_bp,
            carla.Transform(carla.Location(x=0, y=0, z=0)),
            attach_to=ego_vehicle
        )
        collision_sensor.listen(lambda event: self.on_collision(event))
        self.actors.append(collision_sensor)

        # Lane invasion sensor
        lane_invasion_bp = self.blueprint_library.find(
            'sensor.other.lane_invasion')
        lane_invasion_sensor = self.world.spawn_actor(
            lane_invasion_bp,
            carla.Transform(carla.Location(x=0, y=0, z=0)),
            attach_to=ego_vehicle
        )
        lane_invasion_sensor.listen(lambda event: self.on_lane_invasion(event))
        self.actors.append(lane_invasion_sensor)

        return collision_sensor, lane_invasion_sensor

    def on_collision(self, event):
        """Callback for collision events."""
        other_actor_type = event.other_actor.type_id

        # Filter out collisions with static environment objects
        # Only report significant collisions (vehicles, pedestrians, walkers)
        is_static = 'static' in other_actor_type.lower()
        is_vegetation = 'vegetation' in other_actor_type.lower()
        is_prop = 'prop' in other_actor_type.lower()
        is_ground = 'ground' in other_actor_type.lower()
        is_pole = 'pole' in other_actor_type.lower()
        is_wall = 'wall' in other_actor_type.lower()
        is_building = 'building' in other_actor_type.lower()
        is_road = 'road' in other_actor_type.lower()
        is_lane = 'lane' in other_actor_type.lower()
        is_terrain = 'terrain' in other_actor_type.lower()

        # Consider collision significant only if it's with another vehicle or pedestrian
        is_vehicle = 'vehicle' in other_actor_type.lower()
        is_walker = 'walker' in other_actor_type.lower(
        ) or 'pedestrian' in other_actor_type.lower()

        # For OpenDRIVE maps, ignore any static/terrain/road collisions
        is_environment = is_static or is_vegetation or is_prop or is_ground or is_pole or is_wall or is_building or is_road or is_lane or is_terrain

        is_significant = (is_vehicle or is_walker) and not is_environment

        collision_data = {
            'timestamp': event.timestamp,
            'other_actor': other_actor_type,
            'impulse': event.normal_impulse,
            'is_significant': is_significant
        }
        self.collisions.append(collision_data)

        if is_significant:
            self._note_violation_timestamp(event.timestamp)

        # Only print significant collisions to avoid spam
        if is_significant:
            impulse_magnitude = (event.normal_impulse.x**2 +
                                 event.normal_impulse.y**2 +
                                 event.normal_impulse.z**2)**0.5
            print(
                f"⚠️  COLLISION: {other_actor_type} (impulse: {impulse_magnitude:.1f} N·s)")

    def on_lane_invasion(self, event):
        """Callback for lane invasion events."""
        lane_markings = [
            marking.type for marking in event.crossed_lane_markings]
        invasion_data = {
            'timestamp': event.timestamp,
            'crossed_markings': lane_markings,
        }
        self.lane_invasions.append(invasion_data)
        self._note_violation_timestamp(event.timestamp)
        print(f"Lane invasion detected: {lane_markings}")

    def setup_spectator_follow(self, ego_vehicle, smooth=True, alpha=0.1):
        """Position spectator to follow ego vehicle from behind and above with smooth interpolation.

        Args:
            ego_vehicle: Vehicle to follow
            smooth: Enable smooth camera interpolation
            alpha: Smoothing factor (0.0 = no movement, 1.0 = instant, 0.05-0.15 is good)
        """
        # Check if vehicle is still alive
        if not ego_vehicle.is_alive:
            return

        try:
            spectator = self.world.get_spectator()

            # Get vehicle transform
            vehicle_transform = ego_vehicle.get_transform()

            # Calculate target camera position behind and above the vehicle
            forward_vector = vehicle_transform.get_forward_vector()
            target_location = carla.Location(
                x=vehicle_transform.location.x - forward_vector.x * 10,
                y=vehicle_transform.location.y - forward_vector.y * 10,
                z=vehicle_transform.location.z + 5
            )

            # Target camera rotation
            target_rotation = carla.Rotation(
                pitch=-15,
                yaw=vehicle_transform.rotation.yaw,
                roll=0
            )

            if smooth and self.last_spectator_location is not None:
                # Smooth interpolation (lerp) between last and target positions
                spectator_location = carla.Location(
                    x=self.last_spectator_location.x +
                    (target_location.x - self.last_spectator_location.x) * alpha,
                    y=self.last_spectator_location.y +
                    (target_location.y - self.last_spectator_location.y) * alpha,
                    z=self.last_spectator_location.z +
                    (target_location.z - self.last_spectator_location.z) * alpha
                )

                # Smooth rotation interpolation with angle wrapping fix
                # Calculate angle differences
                yaw_diff = target_rotation.yaw - self.last_spectator_rotation.yaw
                pitch_diff = target_rotation.pitch - self.last_spectator_rotation.pitch

                # Normalize yaw to [-180, 180] to take shortest rotation path
                # This prevents spinning when crossing 0°/360° boundary
                while yaw_diff > 180:
                    yaw_diff -= 360
                while yaw_diff < -180:
                    yaw_diff += 360

                # Normalize pitch (less common but good practice)
                while pitch_diff > 180:
                    pitch_diff -= 360
                while pitch_diff < -180:
                    pitch_diff += 360

                spectator_rotation = carla.Rotation(
                    pitch=self.last_spectator_rotation.pitch + pitch_diff * alpha,
                    yaw=self.last_spectator_rotation.yaw + yaw_diff * alpha,
                    roll=0
                )
            else:
                # First frame or smooth disabled - use target directly
                spectator_location = target_location
                spectator_rotation = target_rotation

            # Store for next frame
            self.last_spectator_location = spectator_location
            self.last_spectator_rotation = spectator_rotation

            spectator.set_transform(carla.Transform(
                spectator_location, spectator_rotation))
        except RuntimeError:
            # Vehicle was destroyed between the is_alive check and now
            pass

    def run_scenario(self, duration=60, follow_ego=True, speed_reduction=40):
        """
        Run the intersection scenario.

        Args:
            duration: Duration of the scenario in seconds
            follow_ego: Whether to position spectator to follow ego vehicle
            speed_reduction: Percentage to reduce speed (0-100, default 40 = 40% slower)
        """
        print("Setting up intersection scenario...")

        # Setup spawn points (will try predefined first, then fallback)
        spawn_points = self.setup_spawn_points(num_roads=4)

        # If we got predefined spawn points, we may not need to find intersection
        # Otherwise find intersection for legacy behavior
        intersection_waypoint = None
        try:
            intersection_waypoint = self.find_intersection()
            print(
                f"Found intersection at: {intersection_waypoint.transform.location}")
        except RuntimeError:
            print("No intersection found in map (this is ok for custom maps)")

        print(f"Using {len(spawn_points)} spawn points")

        # Setup traffic signals
        if intersection_waypoint:
            traffic_lights = self.setup_traffic_signals(intersection_waypoint)
            print(
                f"Found {len(traffic_lights)} traffic lights at intersection")
        else:
            traffic_lights = []
            print("No traffic lights configured for this map")

        # Spawn ego vehicle
        if not spawn_points:
            raise RuntimeError("No spawn points available")

        ego_vehicle, ego_spawn_point = self.spawn_ego_vehicle(spawn_points)
        self.ego_vehicle = ego_vehicle
        print(f"Spawned ego vehicle: {ego_vehicle.type_id}")

        # Setup metrics
        collision_sensor, lane_invasion_sensor = self.setup_metrics(
            ego_vehicle)

        # Setup spectator camera
        if follow_ego:
            self.setup_spectator_follow(ego_vehicle)
            print("Spectator camera positioned to follow ego vehicle")

        # Spawn NPC vehicles (currently disabled for testing)
        npc_vehicles = []

        # Get Traffic Manager for vehicle control
        traffic_manager = self.client.get_trafficmanager()
        traffic_manager.set_synchronous_mode(True)

        # Configure Traffic Manager global settings
        # Use lane_width to adjust following distance (narrower lanes = closer following)
        following_distance = max(1.0, self.lane_width * 0.5)  # 0.5x lane width
        traffic_manager.set_global_distance_to_leading_vehicle(
            following_distance)

        # Use turn_radius to adjust speed (tighter turns = slower speed)
        # Smaller turn_radius increases speed reduction for safety
        turn_speed_adjustment = max(
            0, 20 - (self.turn_radius * 2))  # 0-20% extra reduction
        effective_speed_reduction = min(
            100, speed_reduction + turn_speed_adjustment)
        traffic_manager.global_percentage_speed_difference(
            effective_speed_reduction)

        # Enable hybrid physics mode for better collision avoidance
        traffic_manager.set_hybrid_physics_mode(True)
        traffic_manager.set_hybrid_physics_radius(
            70.0)  # Detailed physics within 70m

        # Set random device for reproducibility
        traffic_manager.set_random_device_seed(42)

        # Enable autopilot for ego vehicle
        ego_vehicle.set_autopilot(True, traffic_manager.get_port())
        print("Enabled autopilot for ego vehicle")

        # Configure ego vehicle parameters based on lane_width and turn_radius
        traffic_manager.vehicle_percentage_speed_difference(
            ego_vehicle, effective_speed_reduction)
        traffic_manager.distance_to_leading_vehicle(
            ego_vehicle, following_distance * 1.2)  # 20% more cautious than NPCs
        traffic_manager.ignore_lights_percentage(
            ego_vehicle, 0)  # Always obey traffic lights
        traffic_manager.auto_lane_change(
            ego_vehicle, False)  # Disable lane changes
        traffic_manager.ignore_vehicles_percentage(
            ego_vehicle, 0)  # Never ignore vehicles
        traffic_manager.ignore_walkers_percentage(
            ego_vehicle, 0)  # Never ignore pedestrians

        # Configure NPC vehicles (currently none for testing)

        print(
            f"Parameters: lane_width={self.lane_width}m → following_distance={following_distance:.1f}m")
        print(
            f"Parameters: turn_radius={self.turn_radius}m → speed_reduction={effective_speed_reduction}%")

        # Wait a moment for autopilot to initialize
        for _ in range(10):
            self.world.tick()
        time.sleep(0.5)

        # Reset counters/metrics so warm-up doesn't count against the run timer.
        self.lane_invasions = []
        self.collisions = []
        self._reset_derived_metrics()
        self.scenario_start_sim_time_s = self.world.get_snapshot().timestamp.elapsed_seconds

        # Run scenario
        print(f"Running scenario for {duration} seconds...")
        print("Camera: Smooth interpolation enabled for buttery-smooth following")
        start_time = time.time()
        tick_count = 0

        try:
            while time.time() - start_time < duration:
                # Check if ego vehicle is still alive
                if not ego_vehicle.is_alive:
                    print(
                        "\nWARNING: Ego vehicle was destroyed! Ending scenario early.")
                    print(
                        f"Scenario ran for {time.time() - start_time:.1f} seconds before vehicle destruction.")
                    break

                # Update spectator EVERY tick with smooth interpolation (no jumping!)
                if follow_ego:
                    self.setup_spectator_follow(
                        ego_vehicle, smooth=True, alpha=0.15)

                tick_count += 1
                self.world.tick()

                # Track peak lateral deviation (distance to nearest lane centerline)
                try:
                    wp = self._carla_map.get_waypoint(
                        ego_vehicle.get_location(),
                        project_to_road=True,
                        lane_type=carla.LaneType.Driving
                    )
                    if wp is not None:
                        loc = ego_vehicle.get_location()
                        center = wp.transform.location
                        lateral_dev = math.hypot(loc.x - center.x, loc.y - center.y)
                        if lateral_dev > self.peak_lateral_deviation_m:
                            self.peak_lateral_deviation_m = lateral_dev
                except RuntimeError:
                    # Ego may have been destroyed between checks.
                    pass

                time.sleep(0.02)  # Higher frequency for smoother simulation
        except KeyboardInterrupt:
            print("Scenario interrupted by user")

        # Close out derived timing metrics
        try:
            self.scenario_end_sim_time_s = self.world.get_snapshot().timestamp.elapsed_seconds
            if self.scenario_start_sim_time_s is not None:
                self.scenario_elapsed_s = float(self.scenario_end_sim_time_s) - float(self.scenario_start_sim_time_s)
        except Exception:
            pass

        # If no violation occurred, define "time-to-first-violation" as time observed (capped by requested duration)
        if self.time_to_first_violation_s is None:
            if self.scenario_elapsed_s is not None:
                self.time_to_first_violation_s = min(float(duration), float(self.scenario_elapsed_s))
            else:
                self.time_to_first_violation_s = float(duration)

        # Print results (saving handled by adapter/toolkit)
        self.print_results()

    def print_results(self):
        """Print scenario results and metrics."""
        print("\n" + "="*50)
        print("SCENARIO RESULTS")
        print("="*50)
        print(f"Lane Width Parameter: {self.lane_width} m")
        print(f"Turn Radius Parameter: {self.turn_radius} m")

        # Count only significant collisions
        significant_collisions = [
            c for c in self.collisions if c.get('is_significant', True)]

        print(f"\nLane Invasions: {len(self.lane_invasions)}")
        print(f"Significant Collisions: {len(significant_collisions)}")
        print(f"Total Collisions (including minor): {len(self.collisions)}")
        if self.time_to_first_violation_s is not None:
            print(f"Time to First Violation: {self.time_to_first_violation_s:.2f} s")
        print(f"Peak Lateral Deviation: {self.peak_lateral_deviation_m:.3f} m")

        if self.lane_invasions:
            print("\nLane Invasion Details:")
            for i, invasion in enumerate(self.lane_invasions[:5], 1):
                print(f"  {i}. Markings: {invasion['crossed_markings']}")

        if significant_collisions:
            print("\nSignificant Collision Details:")
            for i, collision in enumerate(significant_collisions[:5], 1):
                print(f"  {i}. With: {collision['other_actor']}")

        if len(self.collisions) > len(significant_collisions):
            print(
                f"\n(Note: {len(self.collisions) - len(significant_collisions)} minor collisions with vegetation/props were filtered out)")

    def get_results_dict(self):
        """Get results as a dictionary for logging."""
        significant_collisions = [
            c for c in self.collisions if c.get('is_significant', True)]

        return {
            'lane_width': self.lane_width,
            'turn_radius': self.turn_radius,
            'lane_invasions': len(self.lane_invasions),
            'significant_collisions': len(significant_collisions),
            'total_collisions': len(self.collisions),
            'minor_collisions': len(self.collisions) - len(significant_collisions),
            'time_to_first_violation_s': self.time_to_first_violation_s,
            'peak_lateral_deviation_m': self.peak_lateral_deviation_m,
            'passed': len(self.lane_invasions) <= 3 and len(significant_collisions) <= 2,
            'timestamp': datetime.now().isoformat()
        }

    def save_results(self, output_dir='results', format='both'):
        """Save results to file(s).

        Args:
            output_dir: Directory to save results
            format: 'json', 'csv', or 'both'
        """
        os.makedirs(output_dir, exist_ok=True)
        results = self.get_results_dict()

        # Generate filename based on parameters
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        base_filename = f"results_lw{self.lane_width}_tr{self.turn_radius}_{timestamp}"

        if format in ['json', 'both']:
            json_path = os.path.join(output_dir, f"{base_filename}.json")
            with open(json_path, 'w') as f:
                json.dump(results, f, indent=2)
            print(f"\nResults saved to: {json_path}")

        if format in ['csv', 'both']:
            csv_path = os.path.join(output_dir, "results_log.csv")
            file_exists = os.path.exists(csv_path)

            with open(csv_path, 'a', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=results.keys())
                if not file_exists:
                    writer.writeheader()
                writer.writerow(results)

            print(f"Results appended to: {csv_path}")

    def cleanup(self):
        """Clean up all spawned actors."""
        print("Cleaning up actors...")
        for actor in self.actors:
            if actor.is_alive:
                actor.destroy()
        self.actors.clear()
        print("Cleanup complete")


def main():
    """Main function to run the intersection scenario."""
    parser = argparse.ArgumentParser(
        description='Parameterized Intersection Scenario')
    parser.add_argument('--host', default='127.0.0.1',
                        help='CARLA server host')
    parser.add_argument('--port', type=int, default=2000,
                        help='CARLA server port')
    parser.add_argument('--map', default='Town03', help='CARLA map to use')
    parser.add_argument('--lane-width', type=float,
                        default=3.5, help='Lane width parameter (meters)')
    parser.add_argument('--turn-radius', type=float,
                        default=10.0, help='Turn radius parameter (meters)')
    parser.add_argument('--duration', type=int, default=60,
                        help='Scenario duration (seconds)')
    parser.add_argument('--no-follow', action='store_true',
                        help='Disable spectator camera following ego vehicle')
    parser.add_argument('--speed-reduction', type=int, default=40,
                        help='Speed reduction percentage (0-100, default 40 = 40%% slower, safer)')

    args = parser.parse_args()

    original_settings = None

    try:
        # Connect to CARLA
        client = carla.Client(args.host, args.port)
        client.set_timeout(10.0)
        world = client.get_world()

        # Load map if specified
        if args.map:
            world = client.load_world(args.map)

        # Save original settings
        original_settings = world.get_settings()

        # Enable synchronous mode for deterministic simulation
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = 0.05  # 20 FPS
        world.apply_settings(settings)
        print("Enabled synchronous mode")

        # Create scenario
        scenario = IntersectionScenario(
            client, world,
            lane_width=args.lane_width,
            turn_radius=args.turn_radius
        )

        # Run scenario
        scenario.run_scenario(duration=args.duration,
                              follow_ego=not args.no_follow,
                              speed_reduction=args.speed_reduction)

        # Cleanup
        scenario.cleanup()

    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()

    finally:
        # Restore original settings
        if original_settings:
            world.apply_settings(original_settings)
            print("Restored original world settings")


if __name__ == '__main__':
    main()
