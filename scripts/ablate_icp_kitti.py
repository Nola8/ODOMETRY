import argparse
import glob
import os
import numpy as np
import open3d as o3d


def load_kitti_bin(path: str) -> np.ndarray:
    pts = np.fromfile(path, dtype=np.float32).reshape(-1, 4)
    return pts[:, :3]


def save_kitti_poses(poses: list[np.ndarray], out_path: str) -> None:
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    with open(out_path, "w") as f:
        for T in poses:
            row = T[:3, :].reshape(-1)
            f.write(" ".join(f"{v:.6e}" for v in row) + "\n")


def run_odometry(velodyne_dir: str, voxel_size: float, max_frames: int | None = None):
    files = sorted(glob.glob(os.path.join(velodyne_dir, "*.bin")))
    if max_frames:
        files = files[:max_frames]

    T_world = np.eye(4)
    poses = [T_world.copy()]

    prev_pcd = None
    criteria = o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=30)

    for idx, fpath in enumerate(files):
        xyz = load_kitti_bin(fpath)
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(xyz)
        pcd = pcd.voxel_down_sample(voxel_size=voxel_size)
        pcd.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size * 2.5, max_nn=30)
        )

        if prev_pcd is not None:
            reg = o3d.pipelines.registration.registration_icp(
                pcd,
                prev_pcd,
                max_correspondence_distance=voxel_size * 2.0,
                init=np.eye(4),
                estimation_method=o3d.pipelines.registration.TransformationEstimationPointToPlane(),
                criteria=criteria,
            )
            T_world = T_world @ reg.transformation
            poses.append(T_world.copy())

        prev_pcd = pcd
        if (idx + 1) % 250 == 0:
            print(f"[voxel={voxel_size}] processed {idx + 1}/{len(files)} scans")

    return poses


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--velodyne-dir", required=True)
    ap.add_argument("--voxel-a", type=float, default=0.3)
    ap.add_argument("--voxel-b", type=float, default=0.8)
    ap.add_argument("--out-a", default="results/part6_ape/icp_voxel_a.txt")
    ap.add_argument("--out-b", default="results/part6_ape/icp_voxel_b.txt")
    ap.add_argument("--max-frames", type=int, default=None)
    args = ap.parse_args()

    save_kitti_poses(run_odometry(args.velodyne_dir, args.voxel_a, args.max_frames), args.out_a)
    save_kitti_poses(run_odometry(args.velodyne_dir, args.voxel_b, args.max_frames), args.out_b)


if __name__ == "__main__":
    main()