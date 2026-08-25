"""ReboCap 24-bone kinematics and MuJoCo visualization helpers.

ReboCap exposes global bone rotations.  Joint positions are therefore rebuilt
by rotating each child's rest offset with its *parent's global quaternion*.
The accompanying MuJoCo model uses independent mocap bodies, so applying a
frame is kinematic and never feeds vendor data through a physics controller.
"""

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

import mujoco

from .rebocap_source import REBOCAP_JOINT_NAMES, QuaternionTuple, RebocapFrame
from .rebocap_tracker import TRACKER_SLOTS

type Vector3 = tuple[float, float, float]

DEFAULT_REBOCAP_MODEL_PATH = Path(__file__).resolve().parents[2] / "models" / "rebocap_humanoid.xml"
# SDK ``trans`` is already the pelvis world position.  Keep the default offset
# zero; synthetic sources put their pelvis at a visible standing height.
DEFAULT_REBOCAP_PELVIS_ORIGIN_M: Vector3 = (0.0, 0.0, 0.0)

# The indices follow REBOCAP_JOINT_NAMES.  Pelvis is the only root.
REBOCAP_PARENT_INDICES: tuple[int, ...] = (
    -1,  # Pelvis
    0,  # L_Hip
    0,  # R_Hip
    0,  # Spine1
    1,  # L_Knee
    2,  # R_Knee
    3,  # Spine2
    4,  # L_Ankle
    5,  # R_Ankle
    6,  # Spine3
    7,  # L_Foot
    8,  # R_Foot
    9,  # Neck
    9,  # L_Collar
    9,  # R_Collar
    12,  # Head
    13,  # L_Shoulder
    14,  # R_Shoulder
    16,  # L_Elbow
    17,  # R_Elbow
    18,  # L_Wrist
    19,  # R_Wrist
    20,  # L_Hand
    21,  # R_Hand
)

# Approximate adult rest offsets in metres, expressed in the parent bone's
# coordinates.  MuJoCo/Blender convention here is +Z up, +X to the model's
# left, and +Y forward.  Identity rotations form a readable T-pose.
REBOCAP_REST_OFFSETS_M: tuple[Vector3, ...] = (
    (0.0, 0.0, 0.0),
    (0.10, 0.0, -0.08),
    (-0.10, 0.0, -0.08),
    (0.0, 0.0, 0.12),
    (0.0, 0.0, -0.40),
    (0.0, 0.0, -0.40),
    (0.0, 0.0, 0.14),
    (0.0, 0.0, -0.40),
    (0.0, 0.0, -0.40),
    (0.0, 0.0, 0.15),
    (0.0, 0.03, -0.07),
    (0.0, 0.03, -0.07),
    (0.0, 0.0, 0.18),
    (0.08, 0.0, 0.08),
    (-0.08, 0.0, 0.08),
    (0.0, 0.0, 0.18),
    (0.16, 0.0, 0.0),
    (-0.16, 0.0, 0.0),
    (0.30, 0.0, 0.0),
    (-0.30, 0.0, 0.0),
    (0.27, 0.0, 0.0),
    (-0.27, 0.0, 0.0),
    (0.10, 0.0, 0.0),
    (-0.10, 0.0, 0.0),
)

# One visual link per SDK bone.  For non-leaf bones this is the rest vector to
# the most representative child.  Leaves receive a short terminal segment.
REBOCAP_LINK_VECTORS_M: tuple[Vector3, ...] = (
    REBOCAP_REST_OFFSETS_M[3],
    REBOCAP_REST_OFFSETS_M[4],
    REBOCAP_REST_OFFSETS_M[5],
    REBOCAP_REST_OFFSETS_M[6],
    REBOCAP_REST_OFFSETS_M[7],
    REBOCAP_REST_OFFSETS_M[8],
    REBOCAP_REST_OFFSETS_M[9],
    REBOCAP_REST_OFFSETS_M[10],
    REBOCAP_REST_OFFSETS_M[11],
    REBOCAP_REST_OFFSETS_M[12],
    (0.0, 0.16, 0.0),
    (0.0, 0.16, 0.0),
    REBOCAP_REST_OFFSETS_M[15],
    REBOCAP_REST_OFFSETS_M[16],
    REBOCAP_REST_OFFSETS_M[17],
    (0.0, 0.0, 0.16),
    REBOCAP_REST_OFFSETS_M[18],
    REBOCAP_REST_OFFSETS_M[19],
    REBOCAP_REST_OFFSETS_M[20],
    REBOCAP_REST_OFFSETS_M[21],
    REBOCAP_REST_OFFSETS_M[22],
    REBOCAP_REST_OFFSETS_M[23],
    (0.11, 0.0, 0.0),
    (-0.11, 0.0, 0.0),
)

REBOCAP_TRACKER_NAMES: tuple[str, ...] = (
    "Waist",
    "L_UpperLeg",
    "R_UpperLeg",
    "L_LowerLeg",
    "R_LowerLeg",
    "L_Foot",
    "R_Foot",
    "Chest",
    "Head",
    "L_UpperArm",
    "R_UpperArm",
    "L_LowerArm",
    "R_LowerArm",
    "L_Hand",
    "R_Hand",
)

REBOCAP_TRACKER_LABELS_ZH: tuple[str, ...] = tuple(slot.name_zh for slot in TRACKER_SLOTS)

# Hardware tracker IDs used by the Windows application.  Hand trackers drive
# L_Wrist/R_Wrist (20/21), not the SDK's terminal L_Hand/R_Hand helper bones.
REBOCAP_TRACKER_BONE_INDICES: tuple[int, ...] = tuple(
    slot.pose_joint_index for slot in TRACKER_SLOTS
)

_TRACKER_LINK_FRACTIONS: tuple[float, ...] = (
    0.20,
    0.50,
    0.50,
    0.50,
    0.50,
    0.50,
    0.50,
    0.30,
    0.45,
    0.50,
    0.50,
    0.50,
    0.50,
    0.80,
    0.80,
)

_ACTIVE_TRACKER_RGBA = (0.06, 0.86, 0.96, 0.96)
_INACTIVE_TRACKER_RGBA = (0.16, 0.20, 0.22, 0.22)


@dataclass(frozen=True, slots=True)
class RebocapSkeletonPose:
    """A fully materialized 24-bone pose in MuJoCo world coordinates."""

    joint_positions_m: tuple[Vector3, ...]
    global_quaternions_wxyz: tuple[QuaternionTuple, ...]


def _normalized_quaternion(quaternion: object, index: int) -> QuaternionTuple:
    try:
        values = tuple(float(value) for value in quaternion)  # type: ignore[union-attr]
    except (TypeError, ValueError, OverflowError) as error:
        raise ValueError(f"pose24_wxyz[{index}] must contain four numeric values") from error
    if len(values) != 4 or not all(math.isfinite(value) for value in values):
        raise ValueError(f"pose24_wxyz[{index}] must contain four finite values")
    norm = math.sqrt(math.fsum(value * value for value in values))
    if norm <= 1e-12:
        raise ValueError(f"pose24_wxyz[{index}] has zero norm")
    w, x, y, z = values
    return (w / norm, x / norm, y / norm, z / norm)


def _rotate_vector(quaternion: QuaternionTuple, vector: Vector3) -> Vector3:
    """Rotate a vector by a normalized scalar-first quaternion."""

    w, x, y, z = quaternion
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _add(left: Vector3, right: Vector3) -> Vector3:
    return (left[0] + right[0], left[1] + right[1], left[2] + right[2])


def _scale(vector: Vector3, factor: float) -> Vector3:
    return (vector[0] * factor, vector[1] * factor, vector[2] * factor)


def compute_rebocap_skeleton(
    frame: RebocapFrame,
    *,
    pelvis_origin_m: Vector3 = DEFAULT_REBOCAP_PELVIS_ORIGIN_M,
) -> RebocapSkeletonPose:
    """Reconstruct joint positions from one frame of global bone rotations.

    The SDK root translation is the pelvis world position and is preserved by
    default.  ``pelvis_origin_m`` is an explicit optional display transform,
    not an implicit standing-height correction.
    """

    if len(frame.pose24_wxyz) != len(REBOCAP_JOINT_NAMES):
        raise ValueError(f"pose24_wxyz has {len(frame.pose24_wxyz)} quaternions; expected 24")
    root = tuple(float(value) for value in frame.root_position_m)
    if len(root) != 3 or not all(math.isfinite(value) for value in root):
        raise ValueError("root_position_m must contain three finite values")
    origin = tuple(float(value) for value in pelvis_origin_m)
    if len(origin) != 3 or not all(math.isfinite(value) for value in origin):
        raise ValueError("pelvis_origin_m must contain three finite values")

    rotations = tuple(
        _normalized_quaternion(quaternion, index)
        for index, quaternion in enumerate(frame.pose24_wxyz)
    )
    positions: list[Vector3] = [(root[0] + origin[0], root[1] + origin[1], root[2] + origin[2])]
    for index in range(1, len(REBOCAP_JOINT_NAMES)):
        parent_index = REBOCAP_PARENT_INDICES[index]
        parent_offset = _rotate_vector(rotations[parent_index], REBOCAP_REST_OFFSETS_M[index])
        positions.append(_add(positions[parent_index], parent_offset))

    return RebocapSkeletonPose(
        joint_positions_m=tuple(positions),
        global_quaternions_wxyz=rotations,
    )


def load_rebocap_model(
    model_path: str | Path = DEFAULT_REBOCAP_MODEL_PATH,
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    """Compile the full-body model and create its mutable simulation data."""

    path = Path(model_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"MuJoCo ReboCap model does not exist: {path}")
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data


def _mocap_id(model: mujoco.MjModel, body_name: str) -> int:
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    if body_id < 0:
        raise ValueError(f"MuJoCo model is missing body {body_name!r}")
    mocap_id = int(model.body_mocapid[body_id])
    if mocap_id < 0:
        raise ValueError(f"MuJoCo body {body_name!r} is not a mocap body")
    return mocap_id


def _geom_id(model: mujoco.MjModel, geom_name: str) -> int:
    geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
    if geom_id < 0:
        raise ValueError(f"MuJoCo model is missing geom {geom_name!r}")
    return geom_id


def _validated_tracker_ids(active_tracker_ids: Iterable[int]) -> frozenset[int]:
    active: set[int] = set()
    for tracker_id in active_tracker_ids:
        if isinstance(tracker_id, bool) or not isinstance(tracker_id, int):
            raise TypeError("active tracker IDs must be integers in 0..14")
        if not 0 <= tracker_id < len(REBOCAP_TRACKER_NAMES):
            raise ValueError(f"active tracker ID {tracker_id} is outside 0..14")
        active.add(tracker_id)
    return frozenset(active)


def apply_rebocap_frame(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    frame: RebocapFrame,
    *,
    active_tracker_ids: Iterable[int] = (),
    pelvis_origin_m: Vector3 = DEFAULT_REBOCAP_PELVIS_ORIGIN_M,
) -> RebocapSkeletonPose:
    """Apply one ReboCap frame to all bone links and tracker boxes.

    Inactive tracker boxes remain faintly visible so the same scene scales
    from a two-tracker prototype to all 15 tracker slots.  IDs 13 and 14 use
    wrist bones 20 and 21 directly for both position and orientation.
    """

    pose = compute_rebocap_skeleton(frame, pelvis_origin_m=pelvis_origin_m)
    active = _validated_tracker_ids(active_tracker_ids)

    for bone_index, (position, quaternion) in enumerate(
        zip(pose.joint_positions_m, pose.global_quaternions_wxyz, strict=True)
    ):
        mocap_id = _mocap_id(model, f"rebocap_bone_{bone_index:02d}")
        data.mocap_pos[mocap_id] = position
        data.mocap_quat[mocap_id] = quaternion

    for tracker_id, bone_index in enumerate(REBOCAP_TRACKER_BONE_INDICES):
        quaternion = pose.global_quaternions_wxyz[bone_index]
        along_link = _scale(REBOCAP_LINK_VECTORS_M[bone_index], _TRACKER_LINK_FRACTIONS[tracker_id])
        tracker_position = _add(
            pose.joint_positions_m[bone_index], _rotate_vector(quaternion, along_link)
        )
        mocap_id = _mocap_id(model, f"rebocap_tracker_{tracker_id:02d}")
        data.mocap_pos[mocap_id] = tracker_position
        data.mocap_quat[mocap_id] = quaternion

        geom_id = _geom_id(model, f"rebocap_tracker_geom_{tracker_id:02d}")
        model.geom_rgba[geom_id] = (
            _ACTIVE_TRACKER_RGBA if tracker_id in active else _INACTIVE_TRACKER_RGBA
        )

    mujoco.mj_forward(model, data)
    return pose


__all__ = [
    "DEFAULT_REBOCAP_MODEL_PATH",
    "DEFAULT_REBOCAP_PELVIS_ORIGIN_M",
    "REBOCAP_LINK_VECTORS_M",
    "REBOCAP_PARENT_INDICES",
    "REBOCAP_REST_OFFSETS_M",
    "REBOCAP_TRACKER_BONE_INDICES",
    "REBOCAP_TRACKER_LABELS_ZH",
    "REBOCAP_TRACKER_NAMES",
    "RebocapSkeletonPose",
    "apply_rebocap_frame",
    "compute_rebocap_skeleton",
    "load_rebocap_model",
]
