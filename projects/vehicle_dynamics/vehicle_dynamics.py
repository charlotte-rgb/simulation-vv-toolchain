"""
Vehicle Dynamics Parameter Tuning and Testing

This project explores how vehicle dynamics parameters influence simulated driving
behavior and downstream autonomy performance, focusing on physical correctness and controllability.
"""

import carla
import numpy as np
import argparse
import time
import csv
import os
import random
from collections import defaultdict


class VehicleDynamicsTester:
    """Tests vehicle dynamics with different parameter configurations."""

    def __init__(self, world, vehicle):
        """
        Initialize vehicle dynamics tester.

        Args:
            world: CARLA world instance
            vehicle: Vehicle to test
        """
        self.world = world
        self.vehicle = vehicle
        self.physic_control = carla.VehiclePhysicsControl()
        self.log_data = []

    def configure_vehicle_parameters(self, mass=None, tire_friction=None,
                                     suspension_stiffness=None, damping_rate=None):
        """
        Configure vehicle dynamics parameters.

        Args:
            mass: Vehicle mass in kg
            tire_friction: Tire friction coefficient
            suspension_stiffness: Suspension stiffness
            damping_rate: Suspension damping rate
        """
        # Get current physics control
        physics_control = self.vehicle.get_physics_control()

        # Update mass if provided
        if mass is not None:
            physics_control.mass = mass
            print(f"  Mass set to: {mass} kg")

        # Update tire friction if provided
        if tire_friction is not None:
            for wheel in physics_control.wheels:
                wheel.tire_friction = tire_friction
            print(f"  Tire friction set to: {tire_friction}")

        # Update suspension if provided
        if suspension_stiffness is not None:
            for wheel in physics_control.wheels:
                wheel.suspension_stiffness = suspension_stiffness
            print(f"  Suspension stiffness set to: {suspension_stiffness}")

        if damping_rate is not None:
            for wheel in physics_control.wheels:
                wheel.damping_rate = damping_rate
            print(f"  Damping rate set to: {damping_rate}")

        # Apply physics control
        self.vehicle.apply_physics_control(physics_control)
        self.physic_control = physics_control

    def log_vehicle_state(self, control_input=None):
        """
        Log current vehicle state and control inputs.

        Args:
            control_input: Current control input (throttle, steer, brake)
        """
        transform = self.vehicle.get_transform()
        velocity = self.vehicle.get_velocity()
        acceleration = self.vehicle.get_acceleration()
        angular_velocity = self.vehicle.get_angular_velocity()

        # Calculate speed
        speed = np.sqrt(velocity.x**2 + velocity.y **
                        2 + velocity.z**2) * 3.6  # km/h

        # Get control if not provided
        if control_input is None:
            control_input = self.vehicle.get_control()

        # CARLA returns angular velocity in degrees/second, convert to rad/s
        # for proper physics analysis (1 deg/s = 0.0174533 rad/s)
        deg_to_rad = np.pi / 180.0

        log_entry = {
            'timestamp': time.time(),
            'location_x': transform.location.x,
            'location_y': transform.location.y,
            'location_z': transform.location.z,
            'rotation_pitch': transform.rotation.pitch,
            'rotation_yaw': transform.rotation.yaw,
            'rotation_roll': transform.rotation.roll,
            'velocity_x': velocity.x,
            'velocity_y': velocity.y,
            'velocity_z': velocity.z,
            'speed_kmh': speed,
            'acceleration_x': acceleration.x,
            'acceleration_y': acceleration.y,
            'acceleration_z': acceleration.z,
            'angular_velocity_x': angular_velocity.x * deg_to_rad,
            'angular_velocity_y': angular_velocity.y * deg_to_rad,
            'angular_velocity_z': angular_velocity.z * deg_to_rad,
            'throttle': control_input.throttle if hasattr(control_input, 'throttle') else 0.0,
            'steer': control_input.steer if hasattr(control_input, 'steer') else 0.0,
            'brake': control_input.brake if hasattr(control_input, 'brake') else 0.0,
        }

        self.log_data.append(log_entry)
        return log_entry

    def setup_spectator_follow(self, smooth=True, alpha=0.1):
        """Position spectator to follow vehicle from behind and above with smooth interpolation.
        
        Args:
            smooth: Enable smooth camera interpolation
            alpha: Smoothing factor (0.05-0.15 is good)
        """
        if not self.vehicle or not self.vehicle.is_alive:
            return

        try:
            spectator = self.world.get_spectator()
            vehicle_transform = self.vehicle.get_transform()

            # Calculate target camera position behind and above the vehicle
            forward_vector = vehicle_transform.get_forward_vector()
            target_location = carla.Location(
                x=vehicle_transform.location.x - forward_vector.x * 15,
                y=vehicle_transform.location.y - forward_vector.y * 15,
                z=vehicle_transform.location.z + 6
            )

            target_rotation = carla.Rotation(
                pitch=-20,
                yaw=vehicle_transform.rotation.yaw,
                roll=0
            )

            if smooth and hasattr(self, 'last_spectator_location') and self.last_spectator_location:
                # Linear interpolation for location
                spectator_location = carla.Location(
                    x=self.last_spectator_location.x +
                    (target_location.x - self.last_spectator_location.x) * alpha,
                    y=self.last_spectator_location.y +
                    (target_location.y - self.last_spectator_location.y) * alpha,
                    z=self.last_spectator_location.z +
                    (target_location.z - self.last_spectator_location.z) * alpha
                )

                # Handle angle wrap-around for rotation
                yaw_diff = target_rotation.yaw - self.last_spectator_rotation.yaw
                while yaw_diff > 180:
                    yaw_diff -= 360
                while yaw_diff < -180:
                    yaw_diff += 360

                spectator_rotation = carla.Rotation(
                    pitch=self.last_spectator_rotation.pitch +
                    (target_rotation.pitch -
                     self.last_spectator_rotation.pitch) * alpha,
                    yaw=self.last_spectator_rotation.yaw + yaw_diff * alpha,
                    roll=0
                )
            else:
                spectator_location = target_location
                spectator_rotation = target_rotation

            self.last_spectator_location = spectator_location
            self.last_spectator_rotation = spectator_rotation

            spectator.set_transform(carla.Transform(
                spectator_location, spectator_rotation))
        except RuntimeError:
            pass

    def run_braking_test(self, initial_speed=50.0, brake_intensity=1.0, duration=5.0, update_spectator=True):
        """
        Run braking test scenario.

        Args:
            initial_speed: Initial speed in km/h
            brake_intensity: Brake intensity (0.0 to 1.0)
            duration: Test duration in seconds
            update_spectator: Whether to update spectator camera
        """
        print(
            f"\nRunning braking test: Initial speed={initial_speed} km/h, Brake={brake_intensity}")

        # Setup spectator at start
        if update_spectator:
            self.setup_spectator_follow()

        # Accelerate to initial speed
        control = carla.VehicleControl(throttle=1.0, brake=0.0, steer=0.0)
        target_speed_ms = initial_speed / 3.6  # Convert to m/s

        start_time = time.time()
        tick_count = 0
        while time.time() - start_time < 3.0:  # Accelerate for 3 seconds
            current_velocity = self.vehicle.get_velocity()
            current_speed = np.sqrt(
                current_velocity.x**2 + current_velocity.y**2)

            if current_speed < target_speed_ms * 0.95:
                control.throttle = 1.0
            else:
                control.throttle = 0.5

            self.vehicle.apply_control(control)
            self.log_vehicle_state(control)
            
            # Update spectator every tick for buttery smooth view
            if update_spectator:
                self.setup_spectator_follow(smooth=True, alpha=0.1)
                
            self.world.tick()
            time.sleep(0.02)

        # Apply brakes
        print("Applying brakes...")
        control = carla.VehicleControl(
            throttle=0.0, brake=brake_intensity, steer=0.0)
        start_time = time.time()
        tick_count = 0

        while time.time() - start_time < duration:
            self.vehicle.apply_control(control)
            state = self.log_vehicle_state(control)

            # Check for instability
            if abs(state['rotation_roll']) > 15 or abs(state['rotation_pitch']) > 15:
                print(
                    f"  WARNING: Instability detected! Roll={state['rotation_roll']:.1f}°, Pitch={state['rotation_pitch']:.1f}°")

            # Update spectator every tick for buttery smooth view (no jumping!)
            if update_spectator:
                self.setup_spectator_follow(smooth=True, alpha=0.1)

            self.world.tick()
            time.sleep(0.02)  # Higher frequency for smoother simulation

        # Analyze results
        final_speed = self.log_data[-1]['speed_kmh']
        deceleration = (initial_speed - final_speed) / \
            duration if duration > 0 else 0
        print(f"  Final speed: {final_speed:.2f} km/h")
        print(f"  Average deceleration: {deceleration:.2f} km/h/s")

        # Check stability throughout the test, not just at the end
        braking_logs = self.log_data[-int(duration*20):]
        max_roll = max([abs(s['rotation_roll']) for s in braking_logs])
        max_pitch = max([abs(s['rotation_pitch']) for s in braking_logs])
        is_stable = (max_roll < 10) and (max_pitch < 10)

        return {
            'initial_speed': initial_speed,
            'final_speed': final_speed,
            'deceleration': deceleration,
            'stable': is_stable,
            'max_roll': max_roll,
            'max_pitch': max_pitch
        }

    def run_cornering_test(self, speed=40.0, steer_angle=0.5, duration=5.0, update_spectator=True):
        """
        Run cornering test scenario.

        Args:
            speed: Target speed in km/h
            steer_angle: Steering angle (-1.0 to 1.0)
            duration: Test duration in seconds
            update_spectator: Whether to update spectator camera
        """
        print(
            f"\nRunning cornering test: Speed={speed} km/h, Steer={steer_angle}")

        # Setup spectator at start
        if update_spectator:
            self.setup_spectator_follow()

        # Accelerate to target speed
        control = carla.VehicleControl(throttle=1.0, brake=0.0, steer=0.0)
        target_speed_ms = speed / 3.6

        start_time = time.time()
        tick_count = 0
        while time.time() - start_time < 2.0:
            current_velocity = self.vehicle.get_velocity()
            current_speed = np.sqrt(
                current_velocity.x**2 + current_velocity.y**2)

            if current_speed < target_speed_ms * 0.95:
                control.throttle = 0.8
            else:
                control.throttle = 0.3

            self.vehicle.apply_control(control)
            self.log_vehicle_state(control)

            # Update spectator every tick for buttery smooth view (no jumping!)
            if update_spectator:
                self.setup_spectator_follow(smooth=True, alpha=0.1)

            self.world.tick()
            time.sleep(0.02)  # Higher frequency for smoother simulation

        # Apply steering
        print("Applying steering...")
        control = carla.VehicleControl(
            throttle=0.5, brake=0.0, steer=steer_angle)
        start_time = time.time()

        yaw_rates = []
        tick_count = 0

        while time.time() - start_time < duration:
            self.vehicle.apply_control(control)
            state = self.log_vehicle_state(control)

            yaw_rates.append(state['angular_velocity_z'])

            # Check for over/under-steering
            if abs(state['rotation_roll']) > 20:
                print(
                    f"  WARNING: Excessive roll detected! Roll={state['rotation_roll']:.1f}°")

            # Update spectator every tick for buttery smooth view (no jumping!)
            if update_spectator:
                self.setup_spectator_follow(smooth=True, alpha=0.1)

            self.world.tick()
            time.sleep(0.02)  # Higher frequency for smoother simulation

        # Analyze results
        avg_yaw_rate = np.mean(np.abs(yaw_rates))
        max_yaw_rate = np.max(np.abs(yaw_rates))
        cornering_logs = self.log_data[-int(duration*20):]
        max_roll = max([abs(s['rotation_roll']) for s in cornering_logs])

        print(f"  Average yaw rate: {avg_yaw_rate:.3f} rad/s")
        print(f"  Maximum yaw rate: {max_yaw_rate:.3f} rad/s")
        print(f"  Maximum roll: {max_roll:.1f}°")

        # Determine over/under-steering (simplified heuristic)
        # Now using rad/s (angular velocity converted from CARLA's deg/s)
        if avg_yaw_rate < 0.15:  # < 8.6 deg/s
            steering_behavior = "under-steering"
        elif avg_yaw_rate > 1.0:  # > 57 deg/s
            steering_behavior = "over-steering"
        else:
            steering_behavior = "normal"

        print(f"  Steering behavior: {steering_behavior}")

        # Stability check includes both roll and yaw rate (skidding)
        # Loss of control typically shows yaw rates > 1.5 rad/s (86 deg/s)
        is_stable = (max_roll < 20) and (max_yaw_rate < 1.5)

        return {
            'speed': speed,
            'steer_angle': steer_angle,
            'avg_yaw_rate': avg_yaw_rate,
            'max_yaw_rate': max_yaw_rate,
            'max_roll': max_roll,
            'steering_behavior': steering_behavior,
            'stable': is_stable
        }

    def save_log(self, filename):
        """Save logged data to CSV file."""
        if not self.log_data:
            print("No data to save")
            return

        os.makedirs(os.path.dirname(filename) if os.path.dirname(
            filename) else '.', exist_ok=True)

        with open(filename, 'w', newline='') as csvfile:
            fieldnames = self.log_data[0].keys()
            writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.log_data)

        print(f"Saved log data to: {filename}")

    def clear_log(self):
        """Clear logged data."""
        self.log_data.clear()


def run_parameter_sweep(world, vehicle, output_dir='vehicle_dynamics_logs'):
    """
    Run parameter sweep to test different vehicle configurations.

    Args:
        world: CARLA world instance
        vehicle: Vehicle to test
        output_dir: Directory to save logs
    """
    os.makedirs(output_dir, exist_ok=True)

    # Parameter ranges
    masses = [1500, 2000, 2500]  # kg
    tire_frictions = [0.8, 1.0, 1.2, 1.5]
    suspension_stiffnesses = [5.0, 10.0, 15.0, 20.0]

    results = []

    print("="*60)
    print("VEHICLE DYNAMICS PARAMETER SWEEP")
    print("="*60)

    for mass in masses:
        for tire_friction in tire_frictions:
            for suspension_stiffness in suspension_stiffnesses:
                print(f"\n{'='*60}")
                print(
                    f"Testing: Mass={mass}kg, Tire Friction={tire_friction}, Suspension={suspension_stiffness}")
                print(f"{'='*60}")

                # Configure vehicle
                tester = VehicleDynamicsTester(world, vehicle)
                tester.configure_vehicle_parameters(
                    mass=mass,
                    tire_friction=tire_friction,
                    suspension_stiffness=suspension_stiffness
                )

                # Wait for physics to settle
                time.sleep(1.0)

                # Run braking test
                braking_result = tester.run_braking_test(
                    initial_speed=50.0, brake_intensity=1.0, duration=3.0)

                # Reset vehicle position
                spawn_point = random.choice(world.get_map().get_spawn_points())
                vehicle.set_transform(spawn_point)
                time.sleep(0.5)

                # Run cornering test
                cornering_result = tester.run_cornering_test(
                    speed=40.0, steer_angle=0.5, duration=3.0)

                # Save log
                log_filename = os.path.join(
                    output_dir,
                    f"mass_{mass}_friction_{tire_friction}_susp_{suspension_stiffness}.csv"
                )
                tester.save_log(log_filename)

                # Store results
                result = {
                    'mass': mass,
                    'tire_friction': tire_friction,
                    'suspension_stiffness': suspension_stiffness,
                    'braking_stable': braking_result['stable'],
                    'cornering_stable': cornering_result['stable'],
                    'steering_behavior': cornering_result['steering_behavior'],
                    'overall_stable': braking_result['stable'] and cornering_result['stable']
                }
                results.append(result)

                tester.clear_log()

    # Print summary
    print("\n" + "="*60)
    print("PARAMETER SWEEP SUMMARY")
    print("="*60)

    stable_configs = [r for r in results if r['overall_stable']]
    unstable_configs = [r for r in results if not r['overall_stable']]

    print(f"\nStable configurations: {len(stable_configs)}/{len(results)}")
    print(f"Unstable configurations: {len(unstable_configs)}/{len(results)}")

    if unstable_configs:
        print("\nUnstable configurations:")
        for config in unstable_configs[:5]:  # Show first 5
            print(f"  Mass={config['mass']}kg, Friction={config['tire_friction']}, "
                  f"Suspension={config['suspension_stiffness']}, "
                  f"Braking={'✓' if config['braking_stable'] else '✗'}, "
                  f"Cornering={'✓' if config['cornering_stable'] else '✗'}")

    return results


def main():
    """Main function to run vehicle dynamics testing."""
    parser = argparse.ArgumentParser(
        description='Vehicle Dynamics Parameter Tuning')
    parser.add_argument('--host', default='127.0.0.1',
                        help='CARLA server host')
    parser.add_argument('--port', type=int, default=2000,
                        help='CARLA server port')
    parser.add_argument('--map', default='Town03', help='CARLA map to use')
    parser.add_argument('--mass', type=float, default=None,
                        help='Vehicle mass in kg')
    parser.add_argument('--tire-friction', type=float,
                        default=None, help='Tire friction coefficient')
    parser.add_argument('--suspension-stiffness', type=float,
                        default=None, help='Suspension stiffness')
    parser.add_argument('--test', choices=['braking', 'cornering', 'both', 'sweep'],
                        default='both', help='Test to run')
    parser.add_argument(
        '--output-dir', default='vehicle_dynamics_logs', help='Output directory for logs')

    args = parser.parse_args()

    try:
        # Connect to CARLA
        client = carla.Client(args.host, args.port)
        client.set_timeout(10.0)
        world = client.get_world()

        # Load map if specified
        if args.map:
            world = client.load_world(args.map)

        # Spawn vehicle
        blueprint_library = world.get_blueprint_library()
        vehicle_bp = blueprint_library.filter('vehicle.tesla.model3')[0]
        spawn_point = random.choice(world.get_map().get_spawn_points())
        vehicle = world.spawn_actor(vehicle_bp, spawn_point)
        print(f"Spawned vehicle at: {spawn_point.location}")

        if args.test == 'sweep':
            # Run parameter sweep
            results = run_parameter_sweep(
                world, vehicle, output_dir=args.output_dir)
        else:
            # Run single configuration test
            tester = VehicleDynamicsTester(world, vehicle)

            if args.mass or args.tire_friction or args.suspension_stiffness:
                tester.configure_vehicle_parameters(
                    mass=args.mass,
                    tire_friction=args.tire_friction,
                    suspension_stiffness=args.suspension_stiffness
                )
                time.sleep(1.0)

            if args.test in ['braking', 'both']:
                tester.run_braking_test(
                    initial_speed=50.0, brake_intensity=1.0, duration=5.0)

            if args.test in ['cornering', 'both']:
                # Reset position for cornering test
                spawn_point = random.choice(world.get_map().get_spawn_points())
                vehicle.set_transform(spawn_point)
                time.sleep(0.5)
                tester.run_cornering_test(
                    speed=40.0, steer_angle=0.5, duration=5.0)

            # Save log
            log_filename = os.path.join(
                args.output_dir, 'vehicle_dynamics_test.csv')
            tester.save_log(log_filename)

        # Cleanup
        vehicle.destroy()

    except Exception as e:
        print(f"Error: {e}")
        import traceback
        traceback.print_exc()


if __name__ == '__main__':
    main()
