"""
LiDAR sensor characterization (CARLA).

Focus:
- Sweep LiDAR noise and sensing range
- Log point cloud density proxies (point count) and range distribution statistics
- Highlight parameter regions where point clouds thin out and measurement variance rises

Non-goals:
- No obstacle detection / perception validation
- No occlusion modeling
- No downstream planning/control conclusions
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from datetime import datetime
from typing import Any

import carla
import numpy as np


@dataclass(frozen=True)
class LidarFrameStats:
    frame: int
    timestamp: float
    num_points: int
    range_mean_m: float
    range_std_m: float
    range_min_m: float
    range_max_m: float


class SensorConfiguration:
    """LiDAR-only characterization helper (collects per-frame statistics)."""

    def __init__(self, world: carla.World, vehicle: carla.Actor, config: dict[str, Any] | None = None):
        self.world = world
        self.vehicle = vehicle
        self.blueprint_library = world.get_blueprint_library()
        self.config: dict[str, Any] = config or {}

        self.sensors: list[carla.Actor] = []
        self.lidar_sensor: carla.Actor | None = None
        self.snapshot_camera: carla.Actor | None = None

        self._lidar_frames: list[LidarFrameStats] = []
        self._last_points_xyz: np.ndarray | None = None
        self._last_frame: int | None = None
        self._last_camera_rgb: np.ndarray | None = None
        self._last_camera_frame: int | None = None

    def setup_lidar(
        self,
        *,
        location: carla.Location = carla.Location(x=2.0, y=0.0, z=1.5),
        rotation: carla.Rotation = carla.Rotation(
            pitch=0.0, yaw=0.0, roll=0.0),
        lidar_range_m: float = 50.0,
        points_per_second: int = 100_000,
        rotation_frequency: float = 10.0,
        upper_fov: float = 15.0,
        lower_fov: float = -25.0,
    ) -> carla.Actor:
        lidar_bp = self.blueprint_library.find("sensor.lidar.ray_cast")
        lidar_bp.set_attribute("range", str(float(lidar_range_m)))
        lidar_bp.set_attribute("points_per_second",
                               str(int(points_per_second)))
        lidar_bp.set_attribute("rotation_frequency",
                               str(float(rotation_frequency)))
        lidar_bp.set_attribute("upper_fov", str(float(upper_fov)))
        lidar_bp.set_attribute("lower_fov", str(float(lower_fov)))

        lidar_transform = carla.Transform(location, rotation)
        lidar = self.world.spawn_actor(
            lidar_bp, lidar_transform, attach_to=self.vehicle)
        self.sensors.append(lidar)
        self.lidar_sensor = lidar

        lidar.listen(lambda point_cloud: self.on_lidar_data(point_cloud))
        print(
            f"LiDAR configured: range={lidar_range_m}m, pps={points_per_second}, rot_hz={rotation_frequency}, fov=[{lower_fov},{upper_fov}]"
        )
        return lidar

    def setup_snapshot_camera(
        self,
        *,
        location: carla.Location,
        rotation: carla.Rotation,
        fov: float,
        image_size_x: int,
        image_size_y: int,
    ) -> carla.Actor:
        """Optional RGB camera for saving a LiDAR overlay snapshot."""
        cam_bp = self.blueprint_library.find("sensor.camera.rgb")
        cam_bp.set_attribute("image_size_x", str(int(image_size_x)))
        cam_bp.set_attribute("image_size_y", str(int(image_size_y)))
        cam_bp.set_attribute("fov", str(float(fov)))

        cam_tf = carla.Transform(location, rotation)
        cam = self.world.spawn_actor(cam_bp, cam_tf, attach_to=self.vehicle)
        self.sensors.append(cam)
        self.snapshot_camera = cam
        cam.listen(lambda image: self.on_camera_data(image))
        print(
            f"Snapshot camera enabled: {image_size_x}x{image_size_y}, fov={fov}")
        return cam

    def on_camera_data(self, image: carla.Image) -> None:
        """Store last RGB frame for overlay snapshot."""
        array = np.frombuffer(image.raw_data, dtype=np.uint8)
        array = np.reshape(array, (image.height, image.width, 4))
        rgb = array[:, :, :3][:, :, ::-1]  # BGRA -> RGB (drop alpha)
        self._last_camera_rgb = rgb
        self._last_camera_frame = int(image.frame)

    def on_lidar_data(self, point_cloud: carla.LidarMeasurement) -> None:
        points = np.frombuffer(point_cloud.raw_data, dtype=np.dtype("f4"))
        points = np.reshape(points, (int(points.shape[0] / 4), 4))
        points_xyz = points[:, :3]

        # Configured noise model (xyz perturbation) + simple dropout to mimic degraded returns.
        noise_stddev_m = float(self.config.get("noise_stddev", 0.0) or 0.0)
        if noise_stddev_m > 0.0:
            points_xyz = points_xyz + \
                np.random.normal(0.0, noise_stddev_m, points_xyz.shape)

        # Optional: noise-driven dropout (kept simple; intent is to show density reduction under noise).
        dropout_lambda = float(self.config.get("dropout_lambda", 0.0) or 0.0)
        if dropout_lambda > 0.0 and noise_stddev_m > 0.0 and len(points_xyz) > 0:
            p_drop = float(1.0 - np.exp(-dropout_lambda * noise_stddev_m))
            p_drop = float(np.clip(p_drop, 0.0, 0.95))
            keep = np.random.random(len(points_xyz)) >= p_drop
            points_xyz = points_xyz[keep]

        self._last_points_xyz = points_xyz
        self._last_frame = int(point_cloud.frame)

        if len(points_xyz) == 0:
            stats = LidarFrameStats(
                frame=int(point_cloud.frame),
                timestamp=float(point_cloud.timestamp),
                num_points=0,
                range_mean_m=0.0,
                range_std_m=0.0,
                range_min_m=0.0,
                range_max_m=0.0,
            )
        else:
            distances = np.linalg.norm(points_xyz, axis=1).astype(np.float64)
            stats = LidarFrameStats(
                frame=int(point_cloud.frame),
                timestamp=float(point_cloud.timestamp),
                num_points=int(points_xyz.shape[0]),
                range_mean_m=float(np.mean(distances)),
                range_std_m=float(np.std(distances)),
                range_min_m=float(np.min(distances)),
                range_max_m=float(np.max(distances)),
            )

        self._lidar_frames.append(stats)

    def summarize_run(self, output_dir: str) -> tuple[dict[str, Any], str]:
        """Return run-level aggregated stats and create an organized run directory."""
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        run_dir = os.path.join(output_dir, f"run_{timestamp}")
        os.makedirs(run_dir, exist_ok=True)

        frames = self._lidar_frames
        num_frames = len(frames)
        point_counts = np.array(
            [f.num_points for f in frames], dtype=np.float64) if frames else np.array([0.0])
        range_std = np.array([f.range_std_m for f in frames],
                             dtype=np.float64) if frames else np.array([0.0])
        range_mean = np.array([f.range_mean_m for f in frames],
                              dtype=np.float64) if frames else np.array([0.0])

        metrics = {
            "run_dir": run_dir,
            "num_frames": int(num_frames),
            "points_per_frame_mean": float(np.mean(point_counts)),
            "points_per_frame_std": float(np.std(point_counts)),
            "range_mean_m": float(np.mean(range_mean)),
            # mean per-frame std as a variance proxy
            "range_std_m": float(np.mean(range_std)),
            "range_std_m_p95": float(np.percentile(range_std, 95)) if len(range_std) > 0 else 0.0,
        }

        # Save one PLY artifact (last received frame) for quick visual inspection.
        if self._last_points_xyz is not None and self._last_frame is not None:
            ply_path = os.path.join(
                run_dir, f"lidar_frame_{self._last_frame}.ply")
            self.save_point_cloud(self._last_points_xyz, ply_path)
            metrics["ply_path"] = ply_path

        # Optional: save a LiDAR-on-RGB overlay snapshot
        snapshot_cfg = self.config.get("snapshot", {}) or {}
        if snapshot_cfg.get("enabled") and self._last_camera_rgb is not None and self._last_points_xyz is not None:
            snap_path = os.path.join(run_dir, "snapshot_overlay.png")
            try:
                self.save_overlay_snapshot(
                    snap_path,
                    max_points=int(snapshot_cfg.get(
                        "max_points", 20000) or 20000),
                    every_n=int(snapshot_cfg.get("every_n", 1) or 1),
                    point_radius=int(snapshot_cfg.get("point_radius", 1) or 1),
                    color_by=str(snapshot_cfg.get(
                        "color_by", "depth") or "depth"),
                )
                metrics["snapshot_overlay_path"] = snap_path
            except Exception as e:
                metrics["snapshot_overlay_error"] = str(e)

        return metrics, run_dir

    @staticmethod
    def _transform_to_matrix(transform: carla.Transform) -> np.ndarray:
        """Create a 4x4 transform matrix from a CARLA Transform (world space)."""
        import math

        loc = transform.location
        rot = transform.rotation

        cy = math.cos(math.radians(rot.yaw))
        sy = math.sin(math.radians(rot.yaw))
        cp = math.cos(math.radians(rot.pitch))
        sp = math.sin(math.radians(rot.pitch))
        cr = math.cos(math.radians(rot.roll))
        sr = math.sin(math.radians(rot.roll))

        # Rotation matrix (CARLA / UE4 convention)
        R = np.array(
            [
                [cp * cy, cy * sp * sr - sy * cr, -cy * sp * cr - sy * sr],
                [cp * sy, sy * sp * sr + cy * cr, -sy * sp * cr + cy * sr],
                [sp, -cp * sr, cp * cr],
            ],
            dtype=np.float64,
        )
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = R
        T[:3, 3] = np.array([float(loc.x), float(
            loc.y), float(loc.z)], dtype=np.float64)
        return T

    def save_overlay_snapshot(
        self,
        output_path: str,
        *,
        max_points: int = 20000,
        every_n: int = 1,
        point_radius: int = 1,
        color_by: str = "depth",
    ) -> None:
        """Project LiDAR points into the snapshot camera image and save a PNG overlay."""
        if self.snapshot_camera is None or self.lidar_sensor is None:
            raise RuntimeError(
                "snapshot_camera and lidar_sensor must be initialized")
        if self._last_camera_rgb is None or self._last_points_xyz is None:
            raise RuntimeError("No camera/LiDAR data available yet")

        from PIL import Image, ImageDraw

        img = self._last_camera_rgb.copy()
        h, w, _ = img.shape

        cam_tf = self.snapshot_camera.get_transform()
        lidar_tf = self.lidar_sensor.get_transform()

        cam_T = self._transform_to_matrix(cam_tf)
        lidar_T = self._transform_to_matrix(lidar_tf)
        world_T_cam = np.linalg.inv(cam_T)

        pts = self._last_points_xyz
        if every_n > 1:
            pts = pts[::every_n]
        if max_points > 0 and len(pts) > max_points:
            idx = np.random.choice(len(pts), size=max_points, replace=False)
            pts = pts[idx]

        # LiDAR (sensor local) -> world
        pts_h = np.ones((len(pts), 4), dtype=np.float64)
        pts_h[:, :3] = pts.astype(np.float64)
        pts_world = (lidar_T @ pts_h.T).T

        # world -> camera
        pts_cam = (world_T_cam @ pts_world.T).T[:, :3]

        # CARLA camera coordinates: X forward, Y right, Z up
        X = pts_cam[:, 0]
        Y = pts_cam[:, 1]
        Z = pts_cam[:, 2]

        in_front = X > 0.1
        X = X[in_front]
        Y = Y[in_front]
        Z = Z[in_front]

        if len(X) == 0:
            raise RuntimeError("No points in front of camera for overlay")

        # Intrinsics from FOV
        fov = float(self.snapshot_camera.attributes.get("fov", 90.0))
        fx = w / (2.0 * np.tan(np.radians(fov) / 2.0))
        fy = fx
        cx = w / 2.0
        cy = h / 2.0

        u = fx * (Y / X) + cx
        v = fy * (-Z / X) + cy

        u = u.astype(np.int32)
        v = v.astype(np.int32)

        valid = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        u = u[valid]
        v = v[valid]
        depth = X[valid]
        rng = np.sqrt(X[valid] ** 2 + Y[valid] ** 2 + Z[valid] ** 2)

        if len(u) == 0:
            raise RuntimeError("All projected points were out of image bounds")

        # Simple colormap (near=red, far=blue)
        metric = depth if color_by.lower() == "depth" else rng
        lo = float(np.percentile(metric, 5))
        hi = float(np.percentile(metric, 95))
        denom = (hi - lo) if hi > lo else 1.0
        t = np.clip((metric - lo) / denom, 0.0, 1.0)

        pil = Image.fromarray(img)
        draw = ImageDraw.Draw(pil)
        for px, py, tt in zip(u.tolist(), v.tolist(), t.tolist()):
            r = int(255 * (1.0 - tt))
            g = int(80 * (1.0 - abs(tt - 0.5) * 2.0))
            b = int(255 * tt)
            rr = max(1, int(point_radius))
            draw.ellipse((px - rr, py - rr, px + rr, py + rr), fill=(r, g, b))

        pil.save(output_path)

    @staticmethod
    def save_point_cloud(points_xyz: np.ndarray, filename: str) -> None:
        """Save point cloud to PLY format (xyz only)."""
        with open(filename, "w") as f:
            f.write("ply\n")
            f.write("format ascii 1.0\n")
            f.write(f"element vertex {len(points_xyz)}\n")
            f.write("property float x\n")
            f.write("property float y\n")
            f.write("property float z\n")
            f.write("end_header\n")
            for p in points_xyz:
                f.write(f"{float(p[0])} {float(p[1])} {float(p[2])}\n")

    def cleanup(self) -> None:
        for sensor in self.sensors:
            try:
                if sensor.is_alive:
                    sensor.destroy()
            except Exception:
                pass
        self.sensors.clear()


class LidarScene:
    """Minimal static scene to generate LiDAR returns (not used for detection)."""

    def __init__(self, world: carla.World):
        self.world = world
        self.blueprint_library = world.get_blueprint_library()
        self.actors: list[carla.Actor] = []

    def spawn_static_targets(
        self,
        *,
        origin: carla.Location,
        distances_m: list[float] | None = None,
        lateral_offsets_m: list[float] | None = None,
    ) -> None:
        distances_m = distances_m or [10.0, 25.0, 45.0, 65.0]
        lateral_offsets_m = lateral_offsets_m or [-2.0, 2.0]

        vehicle_bps = self.blueprint_library.filter("vehicle.*")
        if not vehicle_bps:
            return

        spawned = 0
        for d in distances_m:
            for lat in lateral_offsets_m:
                bp = vehicle_bps[spawned % len(vehicle_bps)]
                loc = carla.Location(
                    x=origin.x + lat, y=origin.y + float(d), z=origin.z)
                tf = carla.Transform(loc, carla.Rotation(yaw=90.0))
                try:
                    actor = self.world.spawn_actor(bp, tf)
                    actor.set_simulate_physics(False)
                    self.actors.append(actor)
                    spawned += 1
                except Exception:
                    continue

    def cleanup(self) -> None:
        for a in self.actors:
            try:
                if a.is_alive:
                    a.destroy()
            except Exception:
                pass
        self.actors.clear()
