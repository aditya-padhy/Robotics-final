"""
A lightweight PyBullet visualisation for the tracked arm and hand.

This wrapper intentionally avoids shadowing the real pybullet package when imported from
controller.py, even though the file is named `pybullet.py`.
"""

import importlib.util
import os
import sys

# Import the real pybullet package without importing this local module again.

def _import_real_pybullet():
    current_dir = os.path.dirname(__file__)
    original_path = list(sys.path)
    if current_dir in sys.path:
        sys.path.remove(current_dir)

    try:
        spec = importlib.util.find_spec("pybullet")
        if spec is None or spec.origin is None:
            raise ImportError("pybullet package not found; install it with `pip install pybullet`.")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        sys.path[:] = original_path

_p = _import_real_pybullet()
import pybullet_data


class PyBulletHandSimulator:
    def __init__(self, use_gui=True, time_step=1.0 / 240.0):
        self.client = _p.connect(_p.GUI if use_gui else _p.DIRECT)
        if self.client < 0:
            raise RuntimeError("Unable to start PyBullet GUI client.")

        _p.setAdditionalSearchPath(pybullet_data.getDataPath())
        _p.resetSimulation()
        _p.setGravity(0, 0, 0)
        _p.setRealTimeSimulation(0)
        _p.setTimeStep(time_step)
        _p.configureDebugVisualizer(_p.COV_ENABLE_GUI, 0)
        self.hand = self._build_hand()

    def _create_box(self, half_extents, rgba_color):
        collision_id = _p.createCollisionShape(_p.GEOM_BOX, halfExtents=half_extents)
        visual_id = _p.createVisualShape(_p.GEOM_BOX, halfExtents=half_extents, rgbaColor=rgba_color)
        return collision_id, visual_id

    def _build_hand(self):
        # Create a small ground plane to keep the scene stable.
        _p.loadURDF("plane.urdf", [0, 0, -0.15], useFixedBase=True)

        # Build a simple arm and hand skeleton.
        link_masses = []
        link_collision_shape_indices = []
        link_visual_shape_indices = []
        link_positions = []
        link_orientations = []
        link_inertial_frame_positions = []
        link_inertial_frame_orientations = []
        link_parent_indices = []
        link_joint_types = []
        link_joint_axes = []

        # Upper arm, forearm, wrist, and palm segments.
        upper_arm_len = 0.18
        forearm_len = 0.16
        wrist_len = 0.05
        palm_len = 0.06

        upper_arm_col, upper_arm_vis = self._create_box([upper_arm_len / 2, 0.02, 0.02], [0.8, 0.3, 0.3, 1])
        forearm_col, forearm_vis = self._create_box([forearm_len / 2, 0.018, 0.018], [0.8, 0.5, 0.3, 1])
        wrist_col, wrist_vis = self._create_box([wrist_len / 2, 0.015, 0.015], [0.3, 0.7, 0.9, 1])
        palm_col, palm_vis = self._create_box([palm_len / 2, 0.04, 0.01], [0.3, 0.6, 0.9, 1])

        link_masses.extend([0.1, 0.08, 0.03, 0.03, 0.03])
        link_collision_shape_indices.extend([upper_arm_col, forearm_col, wrist_col, wrist_col, palm_col])
        link_visual_shape_indices.extend([upper_arm_vis, forearm_vis, wrist_vis, wrist_vis, palm_vis])
        link_positions.extend([
            [0, 0, 0],
            [upper_arm_len, 0, 0],
            [forearm_len, 0, 0],
            [wrist_len, 0, 0],
            [wrist_len, 0, 0],
        ])
        link_orientations.extend([[0, 0, 0, 1]] * 5)
        link_inertial_frame_positions.extend([
            [upper_arm_len / 2, 0, 0],
            [forearm_len / 2, 0, 0],
            [wrist_len / 2, 0, 0],
            [wrist_len / 2, 0, 0],
            [palm_len / 2, 0, 0],
        ])
        link_inertial_frame_orientations.extend([[0, 0, 0, 1]] * 5)
        link_parent_indices.extend([0, 1, 2, 3, 4])
        link_joint_types.extend([_p.JOINT_REVOLUTE, _p.JOINT_REVOLUTE, _p.JOINT_REVOLUTE, _p.JOINT_REVOLUTE, _p.JOINT_REVOLUTE])
        link_joint_axes.extend([
            [0, 0, 1],  # Shoulder yaw
            [0, 1, 0],  # Shoulder pitch
            [0, 1, 0],  # Elbow flex
            [1, 0, 0],  # Wrist yaw
            [0, 1, 0],  # Wrist pitch
        ])

        # Add a small palm roll link, then attach fingers to that palm link.
        palm_roll_col, palm_roll_vis = self._create_box([0.015, 0.02, 0.02], [0.3, 0.6, 0.9, 1])
        link_masses.append(0.02)
        link_collision_shape_indices.append(palm_roll_col)
        link_visual_shape_indices.append(palm_roll_vis)
        link_positions.append([0.02, 0, 0])
        link_orientations.append([0, 0, 0, 1])
        link_inertial_frame_positions.append([0.01, 0, 0])
        link_inertial_frame_orientations.append([0, 0, 0, 1])
        link_parent_indices.append(5)
        link_joint_types.append(_p.JOINT_REVOLUTE)
        link_joint_axes.append([0, 0, 1])

        # Palm frame after wrist roll.
        palm_frame_col, palm_frame_vis = self._create_box([palm_len / 2, 0.025, 0.01], [0.2, 0.5, 0.8, 1])
        link_masses.append(0.02)
        link_collision_shape_indices.append(palm_frame_col)
        link_visual_shape_indices.append(palm_frame_vis)
        link_positions.append([0.03, 0, 0])
        link_orientations.append([0, 0, 0, 1])
        link_inertial_frame_positions.append([palm_len / 2, 0, 0])
        link_inertial_frame_orientations.append([0, 0, 0, 1])
        link_parent_indices.append(6)
        link_joint_types.append(_p.JOINT_FIXED)
        link_joint_axes.append([0, 0, 0])

        # Finger attachments from the palm frame.
        finger_base_positions = [
            [palm_len, 0.03, 0],   # index
            [palm_len, 0.01, 0],   # middle
            [palm_len, -0.01, 0],  # ring
            [palm_len, -0.03, 0],  # pinky
            [0.02, -0.045, 0],     # thumb
        ]
        finger_colors = [
            [0.9, 0.4, 0.4, 1],
            [0.4, 0.9, 0.4, 1],
            [0.4, 0.4, 0.9, 1],
            [0.9, 0.9, 0.4, 1],
            [0.8, 0.4, 0.9, 1],
        ]

        finger_lengths = [0.05, 0.045]
        palm_index = 7

        for index, attach_position in enumerate(finger_base_positions):
            link_col, link_vis = self._create_box([finger_lengths[0] / 2, 0.007, 0.007], finger_colors[index])
            link_masses.append(0.01)
            link_collision_shape_indices.append(link_col)
            link_visual_shape_indices.append(link_vis)
            link_positions.append(attach_position)
            link_orientations.append([0, 0, 0, 1])
            link_inertial_frame_positions.append([finger_lengths[0] / 2, 0, 0])
            link_inertial_frame_orientations.append([0, 0, 0, 1])
            link_parent_indices.append(palm_index)
            link_joint_types.append(_p.JOINT_REVOLUTE)
            link_joint_axes.append([0, 1, 0])

            link_col2, link_vis2 = self._create_box([finger_lengths[1] / 2, 0.006, 0.006], finger_colors[index])
            link_masses.append(0.008)
            link_collision_shape_indices.append(link_col2)
            link_visual_shape_indices.append(link_vis2)
            link_positions.append([finger_lengths[0], 0, 0])
            link_orientations.append([0, 0, 0, 1])
            link_inertial_frame_positions.append([finger_lengths[1] / 2, 0, 0])
            link_inertial_frame_orientations.append([0, 0, 0, 1])
            link_parent_indices.append(palm_index + 1 + index * 2)
            link_joint_types.append(_p.JOINT_REVOLUTE)
            link_joint_axes.append([0, 1, 0])

        body_id = _p.createMultiBody(
            baseMass=0,
            baseCollisionShapeIndex=-1,
            baseVisualShapeIndex=-1,
            basePosition=[0, 0, 0.1],
            baseOrientation=[0, 0, 0, 1],
            linkMasses=link_masses,
            linkCollisionShapeIndices=link_collision_shape_indices,
            linkVisualShapeIndices=link_visual_shape_indices,
            linkPositions=link_positions,
            linkOrientations=link_orientations,
            linkInertialFramePositions=link_inertial_frame_positions,
            linkInertialFrameOrientations=link_inertial_frame_orientations,
            linkParentIndices=link_parent_indices,
            linkJointTypes=link_joint_types,
            linkJointAxis=link_joint_axes,
        )

        # Disable default motor control for all joints.
        for joint_index in range(_p.getNumJoints(body_id)):
            _p.setJointMotorControl2(body_id, joint_index, _p.VELOCITY_CONTROL, force=0)

        return body_id

    def update_joint_angles(self, joint_angles):
        if self.hand is None:
            return

        # Map sensor angles into the simulated skeleton.
        targets = [
            joint_angles[20],  # shoulder yaw
            joint_angles[19],  # shoulder pitch
            joint_angles[22],  # elbow flex
            joint_angles[17],  # wrist yaw
            joint_angles[16],  # wrist pitch
            joint_angles[18],  # wrist roll
            joint_angles[0],   # index MCP
            joint_angles[2],   # index PIP
            joint_angles[3],   # middle MCP
            joint_angles[5],   # middle PIP
            joint_angles[6],   # ring MCP
            joint_angles[8],   # ring PIP
            joint_angles[9],   # pinky MCP
            joint_angles[11],  # pinky PIP
            joint_angles[12],  # thumb base
            joint_angles[14],  # thumb IP
        ]

        for joint_idx, target_degree in enumerate(targets):
            if joint_idx >= _p.getNumJoints(self.hand):
                break
            target_rad = float(target_degree) * (3.14159265 / 180.0)
            _p.setJointMotorControl2(
                bodyUniqueId=self.hand,
                jointIndex=joint_idx,
                controlMode=_p.POSITION_CONTROL,
                targetPosition=target_rad,
                force=5.0,
                positionGain=0.8,
                velocityGain=1.0,
            )

        _p.stepSimulation()

    def close(self):
        if self.client is not None:
            _p.disconnect(self.client)
            self.client = None
            self.hand = None
