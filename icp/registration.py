"""Point-to-plane ICP registration against a cached local map."""

from dataclasses import dataclass

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

from .geometry import transform


@dataclass
class RegistrationResult:
    """Describe one ICP alignment and its acceptance decision."""

    transform: np.ndarray
    fitness: float
    rmse: float
    accepted: bool


def make_cloud(points, voxel_size=0.3, estimate_normals=False):
    """Create, downsample, and optionally prepare an Open3D point cloud."""
    cloud = o3d.geometry.PointCloud(
        o3d.utility.Vector3dVector(np.asarray(points))
    )
    if voxel_size:
        cloud = cloud.voxel_down_sample(voxel_size)
    if estimate_normals:
        search = o3d.geometry.KDTreeSearchParamHybrid(radius=1.2, max_nn=30)
        cloud.estimate_normals(search)
    return cloud


class LocalMapICP:
    """Align scans to a fixed local-map snapshot using coarse-to-fine ICP."""

    def __init__(self, target_points):
        if len(target_points) < 50:
            raise ValueError('The ICP target map must contain at least 50 points')

        self.target_points = np.asarray(target_points)
        self.neighbor_tree = cKDTree(self.target_points)
        self.target_cloud = make_cloud(
            self.target_points, voxel_size=0, estimate_normals=True
        )

    def align(self, source_points, initial_transform):
        """Run the released V2 two-stage robust point-to-plane alignment."""
        estimate = initial_transform.copy()
        source_cloud = make_cloud(source_points, voxel_size=0)
        objective = o3d.pipelines.registration.TransformationEstimationPointToPlane(
            o3d.pipelines.registration.HuberLoss(0.15)
        )

        for correspondence_distance in (1.2, 0.5):
            result = o3d.pipelines.registration.registration_icp(
                source_cloud,
                self.target_cloud,
                correspondence_distance,
                estimate,
                objective,
                o3d.pipelines.registration.ICPConvergenceCriteria(
                    max_iteration=20
                ),
            )
            estimate = result.transformation.copy()

        distances, _ = self.neighbor_tree.query(
            transform(estimate, source_points), workers=1
        )
        inliers = distances < 1.5
        fitness = float(inliers.mean())
        rmse = (
            float(np.sqrt(np.mean(distances[inliers] ** 2)))
            if inliers.any()
            else float('inf')
        )
        accepted = (
            fitness >= 0.25
            and rmse < 0.8
            and np.isfinite(estimate).all()
        )
        return RegistrationResult(estimate, fitness, rmse, accepted)
