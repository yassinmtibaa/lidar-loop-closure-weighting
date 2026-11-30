# MIT License

# Copyright (c) 2025 Tiziano Guadagnino, Benedikt Mersch, Saurabh Gupta, Cyrill
# Stachniss.

# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:

# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.

# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.
import numpy as np
from kiss_icp.kiss_icp import KissICP
from kiss_icp.voxelization import voxel_down_sample

from kiss_slam.config import KissSLAMConfig
from kiss_slam.local_map_graph import LocalMapGraph
from kiss_slam.loop_closer import LoopCloser
from kiss_slam.pose_graph_optimizer import PoseGraphOptimizer
from kiss_slam.voxel_map import VoxelMap


import os
from time import perf_counter_ns

from kiss_slam import hessian_info

# Experiment H: KS_ODOM_INFO=hessian uses the ICP-Hessian on odometry factors (DECISIONS 2026-11-14).
ODOM_HESSIAN = os.environ.get("KS_ODOM_INFO") == "hessian"
# Experiment T: KS_TIMING=<file.jsonl> records per-event times (DECISIONS 2026-11-27).
TIMING = bool(os.environ.get("KS_TIMING"))


def _info(name):
    v = os.environ.get(name)
    if not v:
        return np.eye(6)
    d = [float(x) for x in v.split(',')]
    assert len(d) == 6, name
    return np.diag(d)


def transform_points(pcd, T):
    R = T[:3, :3]
    t = T[:3, -1]
    return pcd @ R.T + t


class KissSLAM:
    def __init__(self, config: KissSLAMConfig):
        self.config = config
        self.odometry = KissICP(config.kiss_icp_config())
        self.closer = LoopCloser(config.loop_closer)
        local_map_config = self.config.local_mapper
        self.local_map_voxel_size = local_map_config.voxel_size
        self.voxel_grid = VoxelMap(self.local_map_voxel_size)
        self.local_map_graph = LocalMapGraph()
        self.local_map_splitting_distance = local_map_config.splitting_distance
        self.optimizer = PoseGraphOptimizer(config.pose_graph_optimizer)
        self.optimizer.add_variable(self.local_map_graph.last_id, self.local_map_graph.last_keypose)
        self.optimizer.fix_variable(self.local_map_graph.last_id)
        self.closures = []
        assert not ODOM_HESSIAN or self.odometry.registration._registration._compute_hessian, (
            "KS_ODOM_INFO=hessian needs KISS_ICP_HESSIAN unset or 1"
        )
        # body-frame ICP information per local-trajectory entry (index 0 has none)
        self.frame_info = {self.local_map_graph.last_id: [None]}
        self.events = []

    def get_closures(self):
        return self.closures

    def get_keyposes(self):
        return list(self.local_map_graph.keyposes())

    def process_scan(self, frame, timestamps):
        if TIMING:
            t0 = perf_counter_ns()
        deskewed_frame, _ = self.odometry.register_frame(frame, timestamps)
        current_pose = self.odometry.last_pose
        if TIMING:
            t1 = perf_counter_ns()
        if ODOM_HESSIAN:
            H_body = hessian_info.map_to_body(self.odometry.registration.hessian, current_pose)
            if self.local_map_graph.last_local_map.local_trajectory:
                self.frame_info[self.local_map_graph.last_id].append(H_body)
        mapping_frame = voxel_down_sample(deskewed_frame, self.local_map_voxel_size)
        self.voxel_grid.integrate_frame(mapping_frame, current_pose)
        self.local_map_graph.last_local_map.local_trajectory.append(current_pose)
        traveled_distance = np.linalg.norm(current_pose[:3, -1])
        if TIMING:
            t2 = perf_counter_ns()
            burst = 0
        if traveled_distance > self.local_map_splitting_distance:
            self.generate_new_node()
            if TIMING:
                burst = perf_counter_ns() - t2
        if TIMING:
            self.events.append(
                {
                    "ev": "scan",
                    "register_frame": t1 - t0,
                    "rest": t2 - t1,
                    "burst": burst,
                    "total": t2 - t0 + burst,
                    "hessian": self.odometry.registration.hessian_time_ns,
                }
            )

    def compute_closures(self, query_id, query):
        if TIMING:
            t0 = perf_counter_ns()
        is_good, source_id, target_id, pose_constraint = self.closer.compute(
            query_id, query, self.local_map_graph
        )
        if TIMING:
            t1 = perf_counter_ns()
            opt = None
        if is_good:
            self.closures.append((source_id, target_id))
            self.optimizer.add_factor(source_id, target_id, pose_constraint, _info('KS_CLOSURE_INFO'))
            if TIMING:
                t2 = perf_counter_ns()
            self.optimize_pose_graph()
            if TIMING:
                opt = perf_counter_ns() - t2
        if TIMING:
            self.events.append(
                {"ev": "node", "id": int(query_id), "closer": t1 - t0, "good": bool(is_good), "optimize": opt}
            )

    def optimize_pose_graph(self):
        self.optimizer.optimize()
        estimates = self.optimizer.estimates()
        for id_, pose in estimates.items():
            self.local_map_graph[id_].keypose = np.copy(pose)

    def generate_new_node(self):
        points = self.odometry.local_map.point_cloud()
        # Reset odometry
        last_local_map = self.local_map_graph.last_local_map
        relative_motion = last_local_map.local_trajectory[-1]
        inverse_relative_motion = np.linalg.inv(relative_motion)
        transformed_local_map = transform_points(points, inverse_relative_motion)

        self.odometry.local_map.clear()
        self.odometry.local_map.add_points(transformed_local_map)
        self.odometry.last_pose = np.eye(4)

        query_id = last_local_map.id
        query_points = self.voxel_grid.point_cloud()
        self.local_map_graph.finalize_local_map(self.voxel_grid)
        self.voxel_grid.clear()
        self.voxel_grid.add_points(transformed_local_map)
        self.optimizer.add_variable(self.local_map_graph.last_id, self.local_map_graph.last_keypose)
        if ODOM_HESSIAN:
            odom_info = hessian_info.to_g2o(
                hessian_info.propagate(last_local_map.local_trajectory, self.frame_info[query_id][1:])
            )
            self.frame_info[self.local_map_graph.last_id] = [None]
        else:
            odom_info = _info('KS_ODOM_INFO')
        self.optimizer.add_factor(self.local_map_graph.last_id, query_id, relative_motion, odom_info)
        self.compute_closures(query_id, query_points)

    @property
    def poses(self):
        poses = [np.eye(4)]
        for node in self.local_map_graph.local_maps():
            for rel_pose in node.local_trajectory[1:]:
                poses.append(node.keypose @ rel_pose)
        return poses

    def fine_grained_optimization(self):
        pgo = PoseGraphOptimizer(self.config.pose_graph_optimizer)
        id_ = 0
        pgo.add_variable(id_, self.local_map_graph[id_].keypose)
        pgo.fix_variable(id_)
        for node in self.local_map_graph.local_maps():
            odometry_factors = [
                np.linalg.inv(T0) @ T1
                for T0, T1 in zip(node.local_trajectory[:-1], node.local_trajectory[1:])
            ]
            for i, factor in enumerate(odometry_factors):
                pgo.add_variable(id_ + 1, node.keypose @ node.local_trajectory[i + 1])
                if ODOM_HESSIAN:
                    odom_info = hessian_info.to_g2o(self.frame_info[node.id][i + 1])
                else:
                    odom_info = _info('KS_ODOM_INFO')
                pgo.add_factor(id_ + 1, id_, factor, odom_info)
                id_ += 1
            pgo.fix_variable(id_ - 1)

        pgo.optimize()
        poses = [x for x in pgo.estimates().values()]
        return poses, pgo
