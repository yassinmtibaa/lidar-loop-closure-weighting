"""ICP-Hessian information for KISS-SLAM factors (experiment H, DECISIONS 2026-11-14).

Conventions (Sophus/KISS order: translation first, then rotation; right perturbation T exp(xi)):
- KISS-ICP's hessian_ is the information of a LEFT (map-frame) perturbation exp(d) T, because the
  points are already in the map frame. With exp(d) T = T exp(Ad_{T^-1} d): H_body = Ad_T^T H_map Ad_T.
- g2o EdgeSE3 error is [t, q.vec] of Z^-1 Ti^-1 Tj, and q.vec ~ half angle: rotation block x4,
  translation-rotation blocks x2 (README note 4 in third_party/retro_slam_icp_hessian/).
- Local-map factors: first-order propagation of the per-frame covariances along the local
  trajectory (our choice, not the maintainer's).
"""
import numpy as np


def hat(v):
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def adjoint(T):
    """SE(3) adjoint in (translation, rotation) order: exp(Ad_T xi) = T exp(xi) T^-1."""
    R, t = T[:3, :3], T[:3, 3]
    A = np.zeros((6, 6))
    A[:3, :3] = R
    A[:3, 3:] = hat(t) @ R
    A[3:, 3:] = R
    return A


def map_to_body(H_map, T):
    """Information of a left (map-frame) perturbation -> right (body-frame) perturbation of T."""
    A = adjoint(T)
    return A.T @ H_map @ A


def propagate(local_trajectory, H_frames):
    """Information of the right perturbation of local_trajectory[-1], given per-frame body-frame
    information H_frames[k-1] of each relative motion Z_k = P_{k-1}^-1 P_k (k = 1..N), treated as
    independent: Sigma_k = Ad_{Z_k^-1} Sigma_{k-1} Ad_{Z_k^-1}^T + H_k^-1."""
    assert len(H_frames) == len(local_trajectory) - 1
    S = np.zeros((6, 6))
    for P0, P1, H in zip(local_trajectory[:-1], local_trajectory[1:], H_frames):
        A = adjoint(np.linalg.inv(P1) @ P0)  # Ad_{Z^-1}
        S = A @ S @ A.T + np.linalg.inv(H)
    return np.linalg.inv(S)


_G2O = np.diag([1.0, 1.0, 1.0, 2.0, 2.0, 2.0])


def to_g2o(H):
    """Body-frame information (translation, rotation in rad) -> g2o EdgeSE3 (translation, q.vec)."""
    return _G2O @ H @ _G2O


def to_gtsam(H):
    """Body-frame information (translation, rotation) -> GTSAM Pose3 order (rotation, translation)."""
    P = np.zeros((6, 6))
    P[:3, 3:] = np.eye(3)
    P[3:, :3] = np.eye(3)
    return P @ H @ P.T
