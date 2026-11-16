"""Shared CSV-based 3-D pose reconstruction pipeline."""

import csv
from contextlib import ExitStack
from itertools import islice, zip_longest
from pathlib import Path
import pickle
from typing import Iterator

import numpy as np
from OneEuroFilter import OneEuroFilter

from utils_3D.core.camera import Camera
from utils_3D.core.point import Point3D
from utils_3D.core.projection import undistort_points
from utils_3D.core.triangulation import triangulate


NUM_KEYPOINTS = 17


def load_cameras(calibration_dir: str | Path, num_cameras: int) -> list[Camera]:
    if num_cameras < 1:
        raise ValueError("At least one camera is required.")

    cameras = []
    for index in range(1, num_cameras + 1):
        camera_dir = Path(calibration_dir) / f"cam{index}"
        with open(camera_dir / "projection_matrix.pkl", "rb") as file:
            projection_matrix = pickle.load(file)
        with open(camera_dir / "cameraMatrix.pkl", "rb") as file:
            camera_matrix = pickle.load(file)
        with open(camera_dir / "dist.pkl", "rb") as file:
            distortion_coefficients = pickle.load(file)
        cameras.append(Camera(
            f"cam_{index}",
            projection_matrix=projection_matrix,
            camera_matrix=camera_matrix,
            distortion_coefficients=distortion_coefficients,
        ))
    return cameras


def _parse_landmarks_row(row: list[str]) -> list[list[float]] | None:
    keypoints = row[1:NUM_KEYPOINTS + 1]
    if len(keypoints) != NUM_KEYPOINTS:
        raise ValueError(f"Expected {NUM_KEYPOINTS} keypoints in landmark row.")
    if "null" in keypoints:
        return None
    return [
        [float(value.split(":")[1]) for value in keypoint.split(",")]
        for keypoint in keypoints
    ]


def iter_triangulated_frames(
    cameras: list[Camera],
    landmarks_dir: str | Path,
    start_frame: int = 0,
    end_frame: int | None = None,
    use_confidence_weights: bool = True,
) -> Iterator[list[Point3D | None] | None]:
    """Yield filtered 3-D frames from synchronized landmark CSVs."""
    if not cameras:
        raise ValueError("At least one camera is required.")
    if start_frame < 0 or (end_frame is not None and end_frame < start_frame):
        raise ValueError("Frame range must satisfy 0 <= start_frame <= end_frame.")

    projection_matrices = np.array([camera.projection_matrix for camera in cameras])
    euro_filters = [
        [OneEuroFilter(freq=30, mincutoff=1.0, beta=0.0) for _ in range(3)]
        for _ in range(NUM_KEYPOINTS)
    ]
    with ExitStack() as stack:
        readers = []
        for index in range(1, len(cameras) + 1):
            filepath = Path(landmarks_dir) / f"cam_{index}_pose_landmarks2.csv"
            file = stack.enter_context(open(filepath, mode="r", newline=""))
            reader = csv.reader(file)
            next(reader, None)
            readers.append(reader)

        rows = islice(zip_longest(*readers), start_frame, end_frame)
        for frame_index, camera_rows in enumerate(rows):
            camera_points = []
            for row in camera_rows:
                if row is None:
                    raise ValueError("Landmark CSV files have different frame counts.")
                camera_points.append(_parse_landmarks_row(row))
            if any(points is None for points in camera_points):
                missing = [
                    index + 1
                    for index, points in enumerate(camera_points)
                    if points is None
                ]
                print(f"Skipping frame {frame_index}: missing keypoints in camera(s) {missing}")
                yield None
                continue

            frame_3d = []
            for keypoint_index in range(NUM_KEYPOINTS):
                keypoints = [
                    points[keypoint_index] for points in camera_points if points is not None
                ]
                weights = (
                    np.array([keypoint[2] for keypoint in keypoints])
                    if use_confidence_weights else None
                )
                undistorted_keypoints = np.array([
                    undistort_points(
                        np.array([[keypoint[0], keypoint[1]]]),
                        cameras[index].camera_matrix,
                        cameras[index].distortion_coefficients,
                    )[0]
                    for index, keypoint in enumerate(keypoints)
                ])
                try:
                    point = triangulate(undistorted_keypoints, projection_matrices, weights=weights)
                    if not isinstance(point, Point3D):
                        raise TypeError("Triangulation did not return a Point3D.")
                    filters = euro_filters[keypoint_index]
                    timestamp = frame_index / 30
                    frame_3d.append(Point3D(
                        filters[0](point.x, timestamp),
                        filters[1](point.y, timestamp),
                        filters[2](point.z, timestamp),
                    ))
                except Exception as error:
                    print(f"Error triangulating keypoint {keypoint_index} at frame {frame_index}: {error}")
                    frame_3d.append(None)
            yield frame_3d
