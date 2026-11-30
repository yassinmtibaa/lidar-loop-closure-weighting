"""Gate G2 of experiment H (DECISIONS 2026-11-14), synthetic, no data.

(a) H_body from the adjoint of the patched KISS-ICP's hessian_ (map frame) equals J^T J / N built from body-frame
    points, to 1e-9 relative. The Hessian comes from the compiled binding in .venv-hessian (subprocess), so the C++
    path is what is tested.
(b) A GTSAM BetweenFactorPose3 with it has the expected whitened error 0.5 xi^T H_body xi for a known perturbation,
    and the g2o conversion gives the same cost to first order, also through fusion.graph's g2o -> GTSAM conversion."""
import json
import os
import subprocess
import sys

import gtsam
import numpy as np
from scipy.spatial.transform import Rotation

from fusion import graph

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(ROOT), "third_party", "kiss_slam_hessian"))
import hessian_info  # noqa: E402

HESSIAN_PY = os.path.join(ROOT, ".venv-hessian", "bin", "python")

_BINDING = r"""
import json, sys
import numpy as np
from kiss_icp.mapping import VoxelHashMap
from kiss_icp.registration import Registration
T = np.array(json.loads(sys.argv[1])); pb = np.array(json.loads(sys.argv[2]))
vmap = VoxelHashMap(voxel_size=1.0, max_distance=1e4, max_points_per_voxel=20)
vmap.add_points(pb @ T[:3, :3].T + T[:3, 3])
reg = Registration(max_num_iterations=500, convergence_criterion=1e-4, max_num_threads=1)
T_est = reg.align_points_to_map(pb, vmap, T, max_correspondance_distance=0.5, kernel=0.5)
print(json.dumps({"T_est": T_est.tolist(), "H_map": reg.hessian.tolist()}))
"""


def _pose(rotvec, t):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    T[:3, 3] = t
    return T


def _setup():
    rng = np.random.default_rng(1)
    pb = rng.uniform(-20, 20, size=(400, 3)) * np.array([1.0, 1.0, 0.2])
    T = _pose([0.1, -0.2, 2.3], [80.0, -40.0, 5.0])  # far from the origin: the adjoint matters
    out = subprocess.run([HESSIAN_PY, "-c", _BINDING, json.dumps(T.tolist()), json.dumps(pb.tolist())],
                         check=True, capture_output=True, text=True)
    r = json.loads(out.stdout)
    return pb, T, np.array(r["T_est"]), np.array(r["H_map"])


def _rel(A, B):
    return np.linalg.norm(A - B) / np.linalg.norm(B)


def test_adjoint_matches_body_frame_jtj():
    pb, T, T_est, H_map = _setup()
    assert _rel(T_est, T) < 1e-9                      # ICP started at the truth stays there
    H_ref = np.zeros((6, 6))
    for p in pb:                                      # J_body = R [I, -hat(p)]; R drops out of J^T J
        J = np.hstack([np.eye(3), -hessian_info.hat(p)])
        H_ref += J.T @ J
    H_ref /= len(pb)
    assert np.linalg.eigvalsh(H_ref).min() > 1e-3     # the clamp does not bind in this case
    H_body = hessian_info.map_to_body(H_map, T_est)
    print(f"G2a relative error {_rel(H_body, H_ref):.2e}, without adjoint {_rel(H_map, H_ref):.2e}")
    assert _rel(H_body, H_ref) < 1e-9
    assert _rel(H_map, H_ref) > 1e-2                  # the test can tell the frames apart


def test_gtsam_whitened_error_and_g2o_cost():
    pb, T, T_est, H_map = _setup()
    H = hessian_info.map_to_body(H_map, T_est)       # (t, R)
    rng = np.random.default_rng(2)
    for scale in (1e-4, 1e-2):
        Ti = _pose(rng.normal(size=3) * 0.3, rng.normal(size=3) * 10)
        Z = _pose(rng.normal(size=3) * 0.1, rng.normal(size=3))
        xi_g = rng.normal(size=6) * scale             # GTSAM order (R, t)
        xi = np.r_[xi_g[3:], xi_g[:3]]                # Sophus/KISS order (t, R)
        delta = gtsam.Pose3.Expmap(xi_g).matrix()
        Tj = Ti @ Z @ delta
        v = gtsam.Values()
        v.insert(0, gtsam.Pose3(Ti))
        v.insert(1, gtsam.Pose3(Tj))
        expected = 0.5 * xi @ H @ xi
        f = gtsam.BetweenFactorPose3(0, 1, gtsam.Pose3(Z),
                                     gtsam.noiseModel.Gaussian.Information(hessian_info.to_gtsam(H)))
        err = f.error(v)
        print(f"G2b scale {scale:g}: GTSAM {err:.12e} expected {expected:.12e}")
        assert abs(err - expected) <= 1e-9 * expected
        # g2o EdgeSE3 cost with the converted information: same to first order
        q = Rotation.from_matrix(delta[:3, :3]).as_quat()
        e = np.r_[delta[:3, 3], np.sign(q[3]) * q[:3]]
        cost_g2o = 0.5 * e @ hessian_info.to_g2o(H) @ e
        assert abs(cost_g2o - expected) <= 10 * scale * expected
        # and the project's g2o -> GTSAM conversion recovers the GTSAM information
        assert _rel(graph.info_g2o_to_gtsam(hessian_info.to_g2o(H)), hessian_info.to_gtsam(H)) < 1e-12


def test_propagation_single_frame_and_chain():
    """Propagation of one frame returns its own information; along a chain it matches a brute-force Jacobian."""
    rng = np.random.default_rng(3)
    A = rng.normal(size=(6, 6))
    H1 = A @ A.T + np.eye(6)
    P = [np.eye(4), _pose(rng.normal(size=3) * 0.1, rng.normal(size=3))]
    assert _rel(hessian_info.propagate(P, [H1]), H1) < 1e-12
    Zs = [_pose(rng.normal(size=3) * 0.05, rng.normal(size=3)) for _ in range(5)]
    Hs = [(lambda B: B @ B.T + np.eye(6))(rng.normal(size=(6, 6))) for _ in Zs]
    traj = [np.eye(4)]
    for Z in Zs:
        traj.append(traj[-1] @ Z)
    # brute force: d log(P_N^-1 P_N(xi_k)) / d xi_k by central differences, Sophus-order perturbations
    def end(perturb):
        T = np.eye(4)
        for Z, d in zip(Zs, perturb):
            T = T @ Z @ gtsam.Pose3.Expmap(np.r_[d[3:], d[:3]]).matrix()
        lg = gtsam.Pose3.Logmap(gtsam.Pose3(np.linalg.inv(traj[-1]) @ T))
        return np.r_[lg[3:], lg[:3]]
    S = np.zeros((6, 6))
    for k, H in enumerate(Hs):
        J = np.zeros((6, 6))
        for c in range(6):
            d = [np.zeros(6) for _ in Zs]
            d[k][c] = 1e-6
            plus = end(d)
            d[k][c] = -1e-6
            J[:, c] = (plus - end(d)) / 2e-6
        S += J @ np.linalg.inv(H) @ J.T
    assert _rel(hessian_info.propagate(traj, Hs), np.linalg.inv(S)) < 1e-6
