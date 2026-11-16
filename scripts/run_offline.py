import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from config import CALIBRATION_DIR, CAMERA_INDICES, LANDMARKS_DIR
from utils_3D.offline_pipeline import iter_triangulated_frames, load_cameras


USE_CONFIDENCE_WEIGHTS = True


def main(start_frame: int, end_frame: int | None, visualize: bool = True):
    cameras = load_cameras(CALIBRATION_DIR, len(CAMERA_INDICES))
    frames = iter_triangulated_frames(
        cameras, LANDMARKS_DIR, start_frame, end_frame, USE_CONFIDENCE_WEIGHTS
    )
    triangulated_points = []
    for frame_index, frame in enumerate(frames):
        if frame is not None:
            print(f"Triangulated frame {frame_index}: kp3={frame[3]}")
        if visualize:
            triangulated_points.append(frame)

    if visualize and triangulated_points:
        from utils_3D.core.projection import decompose_projection_matrix
        from utils_3D.visualization.plotting import plot_sequence

        cameras_vis = []
        for camera in cameras:
            _, rotation, center = decompose_projection_matrix(camera.projection_matrix)
            cameras_vis.append({
                "label": camera.name,
                "position": center,
                "rotation": rotation.T,
            })

        last_frame = start_frame + len(triangulated_points) - 1
        plot_sequence(
            cameras_vis,
            triangulated_points,
            title=f"Triangulation — frames {start_frame} — {last_frame}",
            start_frame=start_frame,
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run offline triangulation and visualization.")
    parser.add_argument("--start_frame", type=int, default=0, help="Frame of video to start from (inclusive)")
    parser.add_argument("--end_frame", type=int, default=None, help="Frame of video to end at (exclusive)")
    parser.add_argument("--no-visualization", action="store_true", help="Run without opening the visualization")
    args = parser.parse_args()

    main(args.start_frame, args.end_frame, visualize=not args.no_visualization)
