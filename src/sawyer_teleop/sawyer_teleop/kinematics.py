"""Sawyer 7-DOF forward kinematics and Jacobian via Pinocchio or URDF XML."""

import os
from pathlib import Path

import numpy as np

from .settings import TCP_FRAME, TCP_OFFSET, joint_names

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover
    get_package_share_directory = None


def resolve_sawyer_urdf() -> str:
    """Resolve Sawyer URDF or xacro path from SAWYER_URDF or sawyer_description."""
    env_path = os.environ.get('SAWYER_URDF')
    if env_path:
        if os.path.exists(env_path):
            return env_path
        raise RuntimeError(f'SAWYER_URDF is set but does not exist: {env_path}')
    if get_package_share_directory is not None:
        try:
            pkg_urdf = Path(get_package_share_directory('sawyer_description')) / 'urdf' / 'sawyer.urdf'
            if pkg_urdf.exists():
                return str(pkg_urdf)
        except Exception:
            pass
    for parent in Path(__file__).resolve().parents:
        candidate = parent / 'src' / 'sawyer_description' / 'urdf' / 'sawyer.urdf'
        if candidate.exists():
            return str(candidate)
    raise RuntimeError('Could not find Sawyer URDF: source the workspace (sawyer_description) or set SAWYER_URDF.')


def load_sawyer_urdf_xml() -> str:
    """Return expanded Sawyer URDF XML string."""
    path = Path(resolve_sawyer_urdf())
    if path.suffix != '.xacro':
        return path.read_text()
    import xacro

    return xacro.process_file(str(path)).toxml()


def tcp_pose(frame_transform: np.ndarray, tcp_offset=TCP_OFFSET) -> tuple[np.ndarray, np.ndarray]:
    """Return (position (3,), rotation (3, 3)) of the TCP in base frame."""
    T = np.asarray(frame_transform, dtype=np.float64)
    return T[:3, 3] + T[:3, :3] @ np.asarray(tcp_offset, dtype=np.float64), T[:3, :3]


class SawyerKinematics:
    """Forward kinematics and 6x7 geometric Jacobian for Sawyer's right arm."""

    def __init__(self, tcp_frame: str = TCP_FRAME, tcp_offset=TCP_OFFSET):
        import pinocchio as pin

        self.joint_names = joint_names('right')
        self.tcp_offset = np.asarray(tcp_offset, dtype=np.float64)
        self.model = pin.buildModelFromXML(load_sawyer_urdf_xml())
        self._data = self.model.createData()
        joints = [self.model.joints[self.model.getJointId(name)] for name in self.joint_names]
        if any(j.nq != 1 or j.nv != 1 for j in joints):
            raise RuntimeError('Sawyer arm joints must be single-axis in URDF')
        self._iq = np.array([j.idx_q for j in joints])
        self._iv = np.array([j.idx_v for j in joints])
        self._q = pin.neutral(self.model)
        self._frame = self.model.getFrameId(tcp_frame, pin.FrameType.BODY)
        if self._frame >= self.model.nframes:
            raise RuntimeError(f'Frame {tcp_frame!r} not found in Sawyer URDF')

    def _set_q(self, q: np.ndarray) -> np.ndarray:
        self._q[self._iq] = np.asarray(q, dtype=np.float64)
        return self._q

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (position (3,), rotation (3, 3)) of the TCP in base frame."""
        import pinocchio as pin

        pin.forwardKinematics(self.model, self._data, self._set_q(q))
        pin.updateFramePlacement(self.model, self._data, self._frame)
        oMf = self._data.oMf[self._frame]
        return oMf.translation + oMf.rotation @ self.tcp_offset, oMf.rotation.copy()

    def jacobian(self, q: np.ndarray) -> np.ndarray:
        """Return 6x7 world-aligned geometric Jacobian at the TCP."""
        import pinocchio as pin

        pin.computeJointJacobians(self.model, self._data, self._set_q(q))
        pin.updateFramePlacement(self.model, self._data, self._frame)
        J_full = pin.getFrameJacobian(self.model, self._data, self._frame, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        J = J_full[:, self._iv].copy()
        if np.any(self.tcp_offset):
            r = self._data.oMf[self._frame].rotation @ self.tcp_offset
            # Shift linear velocity from frame origin to TCP offset: v_tcp = v_0 + w x r
            skew = np.array([[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]])
            J[:3, :] -= skew @ J[3:, :]
        return J
