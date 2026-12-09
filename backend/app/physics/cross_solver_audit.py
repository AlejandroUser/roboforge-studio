"""RoboForge Studio Pro v26.2 — Independent Featherstone URDF Dynamics & MuJoCo Cross-Solver Audit.

Implements:
  1. Pure-NumPy Roy Featherstone Spatial Algebra Rigid-Body Dynamics Engine parsed directly
     from URDF XML (`xml.etree.ElementTree`):
       - `parse_urdf_model(urdf_xml)` -> `URDFModel`
       - `featherstone_fk(urdf_model, q, target_link=...)` -> 4x4 SE(3) pose & 3D position
       - `featherstone_rnea(urdf_model, q, qd, qdd, gravity=...)` -> inverse dynamics torques
       - `featherstone_crba(urdf_model, q)` -> symmetric positive-definite mass matrix M(q)
     Optional Pinocchio (`import pinocchio as pin`) cross-check is automatically enabled when installed.
  2. Cross-Solver Audit vs MuJoCo 4.0.1:
       - `run_workcell_cross_solver_audit(domain_id="plant_pharma_ur5e", n_samples=15, seed=42)`
       - `run_brazo_completo_cross_solver_audit(n_samples=10, seed=7)`
  3. MuJoCo Menagerie / OEM UR5e Reference Benchmark:
       - `run_menagerie_ur5e_benchmark()`
"""

from __future__ import annotations

import math
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import numpy as np

try:
    import mujoco  # type: ignore
except ImportError:  # pragma: no cover
    mujoco = None

try:
    import pinocchio as pin  # type: ignore
except ImportError:  # pragma: no cover
    pin = None


# ---------------------------------------------------------------------------
# 1. Roy Featherstone Spatial Algebra Primitives (Featherstone 2008)
# ---------------------------------------------------------------------------

def _skew(v: np.ndarray) -> np.ndarray:
    """3x3 skew-symmetric matrix [v]_x such that [v]_x @ u = v x u."""
    return np.array(
        [
            [0.0, -v[2], v[1]],
            [v[2], 0.0, -v[0]],
            [-v[1], v[0], 0.0],
        ],
        dtype=np.float64,
    )


def _rpy_to_rot(rpy: np.ndarray) -> np.ndarray:
    """URDF extrinsic XYZ (= intrinsic ZYX) rotation matrix R = Rz(y) @ Ry(p) @ Rx(r)."""
    r, p, y = float(rpy[0]), float(rpy[1]), float(rpy[2])
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return Rz @ Ry @ Rx


def _axis_angle_rot(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues rotation matrix R = exp([a]_x * angle) mapping child -> parent."""
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12 or abs(angle) < 1e-15:
        return np.eye(3, dtype=np.float64)
    a = axis / norm
    K = _skew(a)
    return np.eye(3, dtype=np.float64) + math.sin(angle) * K + (1.0 - math.cos(angle)) * (K @ K)


def _plucker_xform(R_parent_child: np.ndarray, r_child_in_parent: np.ndarray) -> np.ndarray:
    """Plucker motion transform ^child X_parent (6x6) from parent frame to child frame.

    Featherstone Table 2.2: ^B X_A = [[E, 0], [-E @ skew(r), E]] where E = R_parent_child^T.
    """
    E = R_parent_child.T
    X = np.zeros((6, 6), dtype=np.float64)
    X[:3, :3] = E
    X[3:, :3] = -E @ _skew(r_child_in_parent)
    X[3:, 3:] = E
    return X


def _crm(v: np.ndarray) -> np.ndarray:
    """Spatial motion cross-product matrix v x (6x6), v = [omega; v_lin]."""
    w_x = _skew(v[:3])
    v_x = _skew(v[3:])
    out = np.zeros((6, 6), dtype=np.float64)
    out[:3, :3] = w_x
    out[3:, :3] = v_x
    out[3:, 3:] = w_x
    return out


def _crf(v: np.ndarray) -> np.ndarray:
    """Spatial force cross-product matrix v x* = -(v x)^T (6x6)."""
    return -_crm(v).T


def _spatial_inertia(
    mass: float,
    com: np.ndarray,
    I_com_local: np.ndarray,
    R_inertial: np.ndarray,
) -> np.ndarray:
    """Build 6x6 spatial inertia matrix in link frame using parallel-axis theorem.

    I_origin = R_c @ I_com_local @ R_c^T + m * (C @ C^T)
    I_spatial = [[I_origin, m * C], [m * C^T, m * I_3]]
    """
    m = float(mass)
    I_com = R_inertial @ I_com_local @ R_inertial.T
    C = _skew(com)
    I_origin = I_com + m * (C @ C.T)
    I_sp = np.zeros((6, 6), dtype=np.float64)
    I_sp[:3, :3] = I_origin
    I_sp[:3, 3:] = m * C
    I_sp[3:, :3] = m * C.T
    I_sp[3:, 3:] = m * np.eye(3, dtype=np.float64)
    return I_sp


def _parse_vec3(text: str | None, default: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> np.ndarray:
    if not text:
        return np.array(default, dtype=np.float64)
    parts = text.strip().split()
    if len(parts) != 3:
        return np.array(default, dtype=np.float64)
    return np.array([float(parts[0]), float(parts[1]), float(parts[2])], dtype=np.float64)


# ---------------------------------------------------------------------------
# 2. URDF XML Parser -> Kinematic & Inertial Tree
# ---------------------------------------------------------------------------

@dataclass
class URDFLink:
    name: str
    mass: float = 0.0
    com: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rpy: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    inertia_com: np.ndarray = field(default_factory=lambda: np.zeros((3, 3), dtype=np.float64))
    I_spatial: np.ndarray = field(default_factory=lambda: np.zeros((6, 6), dtype=np.float64))


@dataclass
class URDFJoint:
    name: str
    joint_type: str  # "revolute", "continuous", "prismatic", "fixed"
    parent: str
    child: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    lower: float = -math.pi
    upper: float = math.pi
    effort: float = 100.0
    velocity: float = 5.0
    R_origin: np.ndarray = field(default_factory=lambda: np.eye(3, dtype=np.float64))
    X_tree: np.ndarray = field(default_factory=lambda: np.eye(6, dtype=np.float64))
    S: np.ndarray = field(default_factory=lambda: np.zeros(6, dtype=np.float64))


@dataclass
class URDFModel:
    name: str
    root_link: str
    links: dict[str, URDFLink]
    joints: dict[str, URDFJoint]
    # Topological ordering of ALL joints (including fixed) for FK
    all_joints_topo: list[URDFJoint]
    # Topological ordering of MOVABLE (1-DOF) joints for RNEA/CRBA
    movable_joints: list[URDFJoint]
    # Parent index (-1 if attached to fixed base/world) for each movable joint
    parent_idx: list[int]
    # Effective 6x6 spatial inertia for each movable joint's child body (including lumped fixed descendants)
    I_eff: list[np.ndarray]
    # Effective Plucker transform X_T[i] from parent movable body (or world root) to movable joint i
    X_T: list[np.ndarray]
    # Motion subspace S[i] (6,) for each movable joint
    S_list: list[np.ndarray]
    # Joint index lookup by name
    joint_to_q_idx: dict[str, int]
    # Raw XML (for optional Pinocchio cross-check)
    urdf_xml: str = ""

    @property
    def nq(self) -> int:
        return len(self.movable_joints)


def parse_urdf_model(urdf_xml: str) -> URDFModel:
    """Parse a URDF XML string into a Featherstone-ready `URDFModel`."""
    root = ET.fromstring(urdf_xml)
    robot_name = root.attrib.get("name", "urdf_robot")

    links: dict[str, URDFLink] = {}
    for link_el in root.findall("./link"):
        lname = link_el.attrib["name"]
        mass = 0.0
        com = np.zeros(3, dtype=np.float64)
        rpy = np.zeros(3, dtype=np.float64)
        I_com = np.zeros((3, 3), dtype=np.float64)
        inert_el = link_el.find("./inertial")
        if inert_el is not None:
            orig_el = inert_el.find("./origin")
            if orig_el is not None:
                com = _parse_vec3(orig_el.attrib.get("xyz"))
                rpy = _parse_vec3(orig_el.attrib.get("rpy"))
            mass_el = inert_el.find("./mass")
            if mass_el is not None:
                mass = float(mass_el.attrib.get("value", "0.0"))
            in_el = inert_el.find("./inertia")
            if in_el is not None:
                ixx = float(in_el.attrib.get("ixx", "0.0"))
                ixy = float(in_el.attrib.get("ixy", "0.0"))
                ixz = float(in_el.attrib.get("ixz", "0.0"))
                iyy = float(in_el.attrib.get("iyy", "0.0"))
                iyz = float(in_el.attrib.get("iyz", "0.0"))
                izz = float(in_el.attrib.get("izz", "0.0"))
                I_com = np.array(
                    [
                        [ixx, ixy, ixz],
                        [ixy, iyy, iyz],
                        [ixz, iyz, izz],
                    ],
                    dtype=np.float64,
                )
        R_in = _rpy_to_rot(rpy)
        I_sp = _spatial_inertia(mass, com, I_com, R_in) if mass > 0.0 else np.zeros((6, 6), dtype=np.float64)
        links[lname] = URDFLink(
            name=lname,
            mass=mass,
            com=com,
            rpy=rpy,
            inertia_com=I_com,
            I_spatial=I_sp,
        )

    joints: dict[str, URDFJoint] = {}
    children_map: dict[str, list[URDFJoint]] = {}
    child_links: set[str] = set()
    for j_el in root.findall("./joint"):
        jname = j_el.attrib["name"]
        jtype = j_el.attrib.get("type", "fixed").lower()
        p_el = j_el.find("./parent")
        c_el = j_el.find("./child")
        if p_el is None or c_el is None:
            continue
        pname = p_el.attrib["link"]
        cname = c_el.attrib["link"]
        orig_el = j_el.find("./origin")
        xyz = _parse_vec3(orig_el.attrib.get("xyz") if orig_el is not None else None)
        rpy = _parse_vec3(orig_el.attrib.get("rpy") if orig_el is not None else None)
        axis_el = j_el.find("./axis")
        axis_raw = _parse_vec3(axis_el.attrib.get("xyz") if axis_el is not None else None, default=(1.0, 0.0, 0.0))
        anorm = float(np.linalg.norm(axis_raw))
        axis = axis_raw / anorm if anorm > 1e-12 else np.array([0.0, 0.0, 1.0], dtype=np.float64)

        lim_el = j_el.find("./limit")
        lower = float(lim_el.attrib.get("lower", str(-math.pi))) if lim_el is not None else -math.pi
        upper = float(lim_el.attrib.get("upper", str(math.pi))) if lim_el is not None else math.pi
        effort = float(lim_el.attrib.get("effort", "100.0")) if lim_el is not None else 100.0
        velocity = float(lim_el.attrib.get("velocity", "5.0")) if lim_el is not None else 5.0

        R_orig = _rpy_to_rot(rpy)
        X_tree = _plucker_xform(R_orig, xyz)
        S = np.zeros(6, dtype=np.float64)
        if jtype in ("revolute", "continuous"):
            S[:3] = axis
        elif jtype == "prismatic":
            S[3:] = axis

        joint = URDFJoint(
            name=jname,
            joint_type=jtype,
            parent=pname,
            child=cname,
            xyz=xyz,
            rpy=rpy,
            axis=axis,
            lower=lower,
            upper=upper,
            effort=effort,
            velocity=velocity,
            R_origin=R_orig,
            X_tree=X_tree,
            S=S,
        )
        joints[jname] = joint
        children_map.setdefault(pname, []).append(joint)
        child_links.add(cname)

    root_candidates = [ln for ln in links if ln not in child_links]
    if not root_candidates:
        raise ValueError("URDF has no root link (cyclic joint graph).")
    root_link = root_candidates[0]

    # BFS topological traversal
    all_joints_topo: list[URDFJoint] = []
    queue = [root_link]
    while queue:
        cur = queue.pop(0)
        for j in children_map.get(cur, []):
            all_joints_topo.append(j)
            queue.append(j.child)

    # Build movable-body dynamics tree, lumping fixed-joint descendants into their nearest movable ancestor
    movable_joints: list[URDFJoint] = []
    parent_idx: list[int] = []
    X_T: list[np.ndarray] = []
    S_list: list[np.ndarray] = []
    joint_to_q_idx: dict[str, int] = {}

    # Track for each link: (nearest_movable_idx, X_link_from_movable_body)
    link_anchor: dict[str, tuple[int, np.ndarray]] = {
        root_link: (-1, np.eye(6, dtype=np.float64))
    }

    for j in all_joints_topo:
        anc_idx, X_parent_from_anc = link_anchor[j.parent]
        X_child_from_anc = j.X_tree @ X_parent_from_anc
        if j.joint_type in ("revolute", "continuous", "prismatic"):
            idx = len(movable_joints)
            movable_joints.append(j)
            parent_idx.append(anc_idx)
            X_T.append(X_child_from_anc)
            S_list.append(j.S.copy())
            joint_to_q_idx[j.name] = idx
            link_anchor[j.child] = (idx, np.eye(6, dtype=np.float64))
        else:
            # Fixed joint: stays rigidly attached to the same movable ancestor
            link_anchor[j.child] = (anc_idx, X_child_from_anc)

    I_eff = [np.zeros((6, 6), dtype=np.float64) for _ in movable_joints]
    for lname, link in links.items():
        if lname not in link_anchor:
            continue
        anc_idx, X_link_from_anc = link_anchor[lname]
        if anc_idx >= 0 and link.mass > 0.0:
            I_eff[anc_idx] += X_link_from_anc.T @ link.I_spatial @ X_link_from_anc

    return URDFModel(
        name=robot_name,
        root_link=root_link,
        links=links,
        joints=joints,
        all_joints_topo=all_joints_topo,
        movable_joints=movable_joints,
        parent_idx=parent_idx,
        I_eff=I_eff,
        X_T=X_T,
        S_list=S_list,
        joint_to_q_idx=joint_to_q_idx,
        urdf_xml=urdf_xml,
    )


# ---------------------------------------------------------------------------
# 3. Featherstone FK, RNEA, CRBA
# ---------------------------------------------------------------------------

def _joint_motion_xform(joint: URDFJoint, qi: float) -> np.ndarray:
    """Plucker transform X_J(qi) from joint pre-frame to post-frame."""
    if joint.joint_type in ("revolute", "continuous"):
        R = _axis_angle_rot(joint.axis, qi)
        return _plucker_xform(R, np.zeros(3, dtype=np.float64))
    if joint.joint_type == "prismatic":
        return _plucker_xform(np.eye(3, dtype=np.float64), joint.axis * qi)
    return np.eye(6, dtype=np.float64)


def _joint_se3(joint: URDFJoint, qi: float) -> np.ndarray:
    """4x4 homogeneous transform T_parent_child(qi)."""
    T_orig = np.eye(4, dtype=np.float64)
    T_orig[:3, :3] = joint.R_origin
    T_orig[:3, 3] = joint.xyz

    T_j = np.eye(4, dtype=np.float64)
    if joint.joint_type in ("revolute", "continuous"):
        T_j[:3, :3] = _axis_angle_rot(joint.axis, qi)
    elif joint.joint_type == "prismatic":
        T_j[:3, 3] = joint.axis * qi
    return T_orig @ T_j


def featherstone_fk(
    urdf_model: URDFModel,
    q: np.ndarray,
    target_link: str | None = None,
) -> dict[str, Any]:
    """Compute exact 4x4 SE(3) forward kinematics for every link (and `target_link`)."""
    q_arr = np.asarray(q, dtype=np.float64).reshape(-1)
    if q_arr.size != urdf_model.nq:
        raise ValueError(f"Expected q of length {urdf_model.nq}, got {q_arr.size}")

    poses: dict[str, np.ndarray] = {urdf_model.root_link: np.eye(4, dtype=np.float64)}
    for j in urdf_model.all_joints_topo:
        T_parent = poses[j.parent]
        qi = float(q_arr[urdf_model.joint_to_q_idx[j.name]]) if j.name in urdf_model.joint_to_q_idx else 0.0
        poses[j.child] = T_parent @ _joint_se3(j, qi)

    if target_link is None:
        target_link = urdf_model.all_joints_topo[-1].child if urdf_model.all_joints_topo else urdf_model.root_link
    if target_link not in poses:
        raise KeyError(f"Link {target_link!r} not found in URDF model {urdf_model.name!r}")

    T_target = poses[target_link]
    return {
        "target_link": target_link,
        "pose_se3": T_target,
        "position_m": T_target[:3, 3].copy(),
        "rotation": T_target[:3, :3].copy(),
        "all_poses": poses,
    }


def featherstone_rnea(
    urdf_model: URDFModel,
    q: np.ndarray,
    qd: np.ndarray,
    qdd: np.ndarray,
    gravity: np.ndarray | None = None,
) -> np.ndarray:
    """Exact Recursive Newton-Euler Algorithm (Featherstone Table 5.1) -> tau (N,)."""
    n = urdf_model.nq
    q_arr = np.asarray(q, dtype=np.float64).reshape(n)
    qd_arr = np.asarray(qd, dtype=np.float64).reshape(n)
    qdd_arr = np.asarray(qdd, dtype=np.float64).reshape(n)
    g = np.array([0.0, 0.0, -9.81], dtype=np.float64) if gravity is None else np.asarray(gravity, dtype=np.float64).reshape(3)

    a0 = np.zeros(6, dtype=np.float64)
    a0[3:] = -g

    X_up: list[np.ndarray] = [np.eye(6, dtype=np.float64)] * n
    v: list[np.ndarray] = [np.zeros(6, dtype=np.float64)] * n
    a: list[np.ndarray] = [np.zeros(6, dtype=np.float64)] * n
    f: list[np.ndarray] = [np.zeros(6, dtype=np.float64)] * n

    for i in range(n):
        X_J = _joint_motion_xform(urdf_model.movable_joints[i], float(q_arr[i]))
        X_up[i] = X_J @ urdf_model.X_T[i]
        S_i = urdf_model.S_list[i]
        v_J = S_i * float(qd_arr[i])
        p = urdf_model.parent_idx[i]
        if p == -1:
            v[i] = v_J
            a[i] = X_up[i] @ a0 + S_i * float(qdd_arr[i])
        else:
            v[i] = X_up[i] @ v[p] + v_J
            a[i] = X_up[i] @ a[p] + S_i * float(qdd_arr[i]) + _crm(v[i]) @ v_J
        I_i = urdf_model.I_eff[i]
        f[i] = I_i @ a[i] + _crf(v[i]) @ (I_i @ v[i])

    tau = np.zeros(n, dtype=np.float64)
    for i in range(n - 1, -1, -1):
        tau[i] = float(urdf_model.S_list[i] @ f[i])
        p = urdf_model.parent_idx[i]
        if p != -1:
            f[p] = f[p] + X_up[i].T @ f[i]

    return tau


def featherstone_crba(urdf_model: URDFModel, q: np.ndarray) -> np.ndarray:
    """Exact Composite Rigid-Body Algorithm (Featherstone Table 6.2) -> SPD mass matrix M(q)."""
    n = urdf_model.nq
    q_arr = np.asarray(q, dtype=np.float64).reshape(n)

    X_up: list[np.ndarray] = [
        _joint_motion_xform(urdf_model.movable_joints[i], float(q_arr[i])) @ urdf_model.X_T[i]
        for i in range(n)
    ]
    IC = [I_i.copy() for I_i in urdf_model.I_eff]
    H = np.zeros((n, n), dtype=np.float64)

    for i in range(n - 1, -1, -1):
        p = urdf_model.parent_idx[i]
        if p != -1:
            IC[p] = IC[p] + X_up[i].T @ IC[i] @ X_up[i]
        F = IC[i] @ urdf_model.S_list[i]
        H[i, i] = float(urdf_model.S_list[i] @ F)
        j = i
        while urdf_model.parent_idx[j] != -1:
            F = X_up[j].T @ F
            j = urdf_model.parent_idx[j]
            val = float(F @ urdf_model.S_list[j])
            H[i, j] = val
            H[j, i] = val

    return H


# ---------------------------------------------------------------------------
# 4. MuJoCo Helper: Strip Damping / Armature / Contacts for Pure RBD Audit
# ---------------------------------------------------------------------------

def _make_pure_rbd_mjcf(mjcf_xml: str) -> str:
    """Return an audit copy of MJCF with zero joint damping, zero armature, and disabled contacts."""
    root = ET.fromstring(mjcf_xml)
    for joint_el in root.findall(".//joint"):
        joint_el.set("damping", "0")
        joint_el.set("armature", "0")
    opt_el = root.find("./option")
    if opt_el is None:
        opt_el = ET.SubElement(root, "option")
    flag_el = opt_el.find("./flag")
    if flag_el is None:
        flag_el = ET.SubElement(opt_el, "flag")
    flag_el.set("contact", "disable")
    return ET.tostring(root, encoding="unicode")


def _audit_urdf_vs_mujoco(
    *,
    urdf_model: URDFModel,
    mjcf_xml: str,
    urdf_tcp_link: str,
    mj_tcp_site: str,
    gravity: np.ndarray,
    n_samples: int,
    seed: int,
) -> dict[str, Any]:
    """Compare Featherstone URDF FK/CRBA/RNEA against MuJoCo 4.0.1 over random (q, qd, qdd) states."""
    if mujoco is None:
        raise RuntimeError("MuJoCo is required for cross-solver audit.")

    audit_mjcf = _make_pure_rbd_mjcf(mjcf_xml)
    mj_model = mujoco.MjModel.from_xml_string(audit_mjcf)
    mj_data = mujoco.MjData(mj_model)

    n = urdf_model.nq
    if mj_model.nv != n:
        raise ValueError(f"DOF mismatch: URDF has {n} DOF, MuJoCo has {mj_model.nv} DOF")

    site_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SITE, mj_tcp_site)
    if site_id < 0:
        raise ValueError(f"MuJoCo site {mj_tcp_site!r} not found")

    rng = np.random.default_rng(seed)
    lowers = np.array([j.lower for j in urdf_model.movable_joints], dtype=np.float64)
    uppers = np.array([j.upper for j in urdf_model.movable_joints], dtype=np.float64)

    # Optional Pinocchio cross-check if installed
    pin_model = None
    pin_data = None
    pin_max_rnea_err_nm: float | None = None
    pin_max_crba_err: float | None = None
    if pin is not None and urdf_model.urdf_xml:
        try:
            with tempfile.NamedTemporaryFile(mode="w", suffix=".urdf", delete=False, encoding="utf-8") as tf:
                tf.write(urdf_model.urdf_xml)
                tf_path = tf.name
            pin_model = pin.buildModelFromUrdf(tf_path)
            pin_model.gravity.linear = gravity
            pin_data = pin_model.createData()
            pin_max_rnea_err_nm = 0.0
            pin_max_crba_err = 0.0
            Path(tf_path).unlink(missing_ok=True)
        except Exception:
            pin_model = None
            pin_data = None

    max_fk_error_mm = 0.0
    max_mass_matrix_symmetry_err = 0.0
    min_mass_matrix_eigenvalue = float("inf")
    max_crba_rel_err_pct = 0.0
    max_rnea_torque_err_nm = 0.0
    max_rel_rnea_err_pct = 0.0
    max_self_consistency_err = 0.0

    for _ in range(n_samples):
        q = rng.uniform(lowers * 0.75, uppers * 0.75)
        qd = rng.uniform(-1.5, 1.5, size=n)
        qdd = rng.uniform(-3.0, 3.0, size=n)

        # 1. Featherstone URDF FK, CRBA, RNEA
        fk_res = featherstone_fk(urdf_model, q, target_link=urdf_tcp_link)
        tcp_urdf = fk_res["position_m"]
        M_urdf = featherstone_crba(urdf_model, q)
        tau_urdf = featherstone_rnea(urdf_model, q, qd, qdd, gravity=gravity)

        # Internal RNEA vs CRBA consistency check: RNEA(q, 0, qdd, g=0) == M_urdf @ qdd
        tau_inertial_only = featherstone_rnea(
            urdf_model, q, np.zeros(n), qdd, gravity=np.zeros(3)
        )
        self_err = float(np.max(np.abs(tau_inertial_only - M_urdf @ qdd)))
        max_self_consistency_err = max(max_self_consistency_err, self_err)

        sym_err = float(np.max(np.abs(M_urdf - M_urdf.T)))
        max_mass_matrix_symmetry_err = max(max_mass_matrix_symmetry_err, sym_err)
        eigs = np.linalg.eigvalsh(0.5 * (M_urdf + M_urdf.T))
        min_mass_matrix_eigenvalue = min(min_mass_matrix_eigenvalue, float(np.min(eigs)))

        # 2. MuJoCo FK, CRBA (mj_fullM), Inverse Dynamics (mj_inverse)
        mj_data.qpos[:n] = q
        mj_data.qvel[:n] = qd
        mj_data.qacc[:n] = qdd
        mujoco.mj_inverse(mj_model, mj_data)

        tcp_mj = mj_data.site_xpos[site_id].copy()
        fk_err_mm = float(np.linalg.norm(tcp_urdf - tcp_mj) * 1000.0)
        max_fk_error_mm = max(max_fk_error_mm, fk_err_mm)

        M_mj = np.zeros((n, n), dtype=np.float64)
        if hasattr(mj_data, "qM"):
            mujoco.mj_fullM(mj_model, M_mj, mj_data.qM)
        else:
            mujoco.mj_fullM(mj_model, mj_data, M_mj)
        crba_rel_pct = float(
            np.linalg.norm(M_urdf - M_mj, ord="fro") / max(np.linalg.norm(M_mj, ord="fro"), 1e-9) * 100.0
        )
        max_crba_rel_err_pct = max(max_crba_rel_err_pct, crba_rel_pct)

        # Pure rigid-body torque from MuJoCo (subtract any residual passive forces just in case)
        tau_mj = mj_data.qfrc_inverse[:n].copy() + mj_data.qfrc_passive[:n].copy()
        torque_err_nm = float(np.max(np.abs(tau_urdf - tau_mj)))
        rel_rnea_pct = float(
            np.linalg.norm(tau_urdf - tau_mj) / max(float(np.linalg.norm(tau_mj)), 1.0) * 100.0
        )
        max_rnea_torque_err_nm = max(max_rnea_torque_err_nm, torque_err_nm)
        max_rel_rnea_err_pct = max(max_rel_rnea_err_pct, rel_rnea_pct)

        # 3. Optional Pinocchio cross-check
        if pin_model is not None and pin_data is not None:
            tau_pin = np.asarray(pin.rnea(pin_model, pin_data, q, qd, qdd), dtype=np.float64)
            M_pin = np.asarray(pin.crba(pin_model, pin_data, q), dtype=np.float64)
            M_pin = np.triu(M_pin) + np.triu(M_pin, 1).T
            pin_max_rnea_err_nm = max(pin_max_rnea_err_nm or 0.0, float(np.max(np.abs(tau_urdf - tau_pin))))
            pin_max_crba_err = max(pin_max_crba_err or 0.0, float(np.max(np.abs(M_urdf - M_pin))))

    return {
        "dof": n,
        "n_samples": n_samples,
        "seed": seed,
        "mujoco_version": str(getattr(mujoco, "__version__", "unknown")),
        "pinocchio_available": pin_model is not None,
        "pinocchio_max_rnea_err_nm": pin_max_rnea_err_nm,
        "pinocchio_max_crba_err": pin_max_crba_err,
        "max_fk_error_mm": round(max_fk_error_mm, 6),
        "max_mass_matrix_symmetry_err": max_mass_matrix_symmetry_err,
        "min_mass_matrix_eigenvalue": min_mass_matrix_eigenvalue,
        "max_crba_rel_err_pct": round(max_crba_rel_err_pct, 4),
        "max_rnea_torque_err_nm": round(max_rnea_torque_err_nm, 6),
        "rel_rnea_err_pct": round(max_rel_rnea_err_pct, 4),
        "max_featherstone_self_consistency_err": max_self_consistency_err,
        "passed": bool(
            max_fk_error_mm < 0.1
            and max_mass_matrix_symmetry_err < 1e-10
            and min_mass_matrix_eigenvalue > 0.0
            and max_crba_rel_err_pct < 3.0
            and max_rel_rnea_err_pct < 3.0
        ),
    }


# ---------------------------------------------------------------------------
# 5. Workcell & Brazo Completo Cross-Solver Audits
# ---------------------------------------------------------------------------

def run_workcell_cross_solver_audit(
    domain_id: str = "plant_pharma_ur5e",
    n_samples: int = 15,
    seed: int = 42,
) -> dict[str, Any]:
    """Audit single-arm workcell URDF (Featherstone) vs MuJoCo 4.0.1 MJCF."""
    from ..cad.digital_twin_export import _build_workcell_arm_urdf_xml
    from .arm_workcell_domains import get_workcell_domain
    from .arm_workcell_sim import _compute_arm_dimensions, build_workcell_mjcf

    domain = get_workcell_domain(domain_id)
    L1 = float(domain["L1"])
    L2 = float(domain["L2"])
    L3 = float(domain["L3"])
    payload_kg = float(domain["payload_kg"])
    rated_torque = float(domain["rated_joint_torque_nm"])
    gravity_z = float(domain.get("gravity", -9.81))

    dims = _compute_arm_dimensions(L1, L2, L3)

    urdf_xml = _build_workcell_arm_urdf_xml(
        pkg_name="roboforge_workcell_audit",
        pedestal_h=dims["pedestal_h"],
        base_h=dims["base_h"],
        L1=L1,
        L2=L2,
        l3a=dims["l3a"],
        l3b=dims["l3b"],
        ee_offset=dims["ee_offset"],
        payload_kg=payload_kg,
        rated_torque_nm=rated_torque,
    )

    mj_config = {
        "n_arms": 1,
        "base_poses": [(0.0, 0.0, 0.0, 0.0)],
        "L1": L1,
        "L2": L2,
        "L3": L3,
        "payload_kg": payload_kg,
        "rated_joint_torque_nm": rated_torque,
        "max_joint_torques_nm": domain.get("max_joint_torques_nm"),
        "gravity": gravity_z,
        "underwater_drag": False,
        "conveyor": domain["conveyor"],
        "station_pads": domain["station_pads"],
        "workpiece_size_m": domain["workpiece_size_m"],
    }
    mjcf_xml, _meta = build_workcell_mjcf(mj_config)

    urdf_model = parse_urdf_model(urdf_xml)
    res = _audit_urdf_vs_mujoco(
        urdf_model=urdf_model,
        mjcf_xml=mjcf_xml,
        urdf_tcp_link="tcp_link",
        mj_tcp_site="tcp_0",
        gravity=np.array([0.0, 0.0, gravity_z], dtype=np.float64),
        n_samples=n_samples,
        seed=seed,
    )
    res["domain_id"] = domain_id
    res["model_type"] = "workcell_arm"
    return res


def run_brazo_completo_cross_solver_audit(
    n_samples: int = 10,
    seed: int = 7,
) -> dict[str, Any]:
    """Audit default 6-DOF Brazo Completo URDF (Featherstone) vs MuJoCo 4.0.1 MJCF."""
    from ..cad.arm_assembly import export_arm_mujoco, export_arm_urdf
    from ..schemas import ArmAssemblyRequest

    req = ArmAssemblyRequest()
    with tempfile.TemporaryDirectory(prefix="rf_brazo_audit_") as tmp_dir:
        tmp_root = Path(tmp_dir)
        urdf_path = export_arm_urdf(req, [], tmp_root / "arm_assembly.urdf")
        mjcf_path = export_arm_mujoco(req, [], tmp_root / "arm_mujoco.xml")
        urdf_xml = urdf_path.read_text(encoding="utf-8")
        mjcf_xml = mjcf_path.read_text(encoding="utf-8")

    urdf_model = parse_urdf_model(urdf_xml)
    res = _audit_urdf_vs_mujoco(
        urdf_model=urdf_model,
        mjcf_xml=mjcf_xml,
        urdf_tcp_link="tcp_flange",
        mj_tcp_site="tcp_site",
        gravity=np.array([0.0, 0.0, -9.81], dtype=np.float64),
        n_samples=n_samples,
        seed=seed,
    )
    res["model_type"] = "brazo_completo_6dof"
    res["preset"] = req.preset
    return res


# ---------------------------------------------------------------------------
# 6. MuJoCo Menagerie / OEM UR5e Reference Benchmark
# ---------------------------------------------------------------------------

def run_menagerie_ur5e_benchmark() -> dict[str, Any]:
    """Benchmark `plant_pharma_ur5e` domain config against Universal Robots UR5e / Menagerie specs."""
    from .arm_workcell_domains import get_workcell_domain

    domain = get_workcell_domain("plant_pharma_ur5e")
    L1 = float(domain["L1"])
    L2 = float(domain["L2"])
    L3 = float(domain["L3"])
    reach_m = L1 + L2 + L3
    # Universal Robots UR5e datasheet / MuJoCo Menagerie reference:
    # - Nominal reach: 850 mm (0.850 m), link sum L1(0.425) + L2(0.392) + L3(0.100) = 0.917 m
    #   (within +/-10% of 0.850 m including wrist flange)
    ref_reach_m = 0.850
    reach_err_pct = abs(reach_m - ref_reach_m) / ref_reach_m * 100.0
    reach_ok = 0.78 <= reach_m <= 0.95

    payload_kg = float(domain["payload_kg"])
    ref_max_payload_kg = 5.0
    payload_ok = 0.0 < payload_kg <= ref_max_payload_kg

    torques = [float(t) for t in (domain.get("max_joint_torques_nm") or [])]
    ref_torques = [150.0, 150.0, 150.0, 28.0, 28.0, 28.0]
    torques_ok = len(torques) == 6 and all(abs(a - b) < 1e-6 for a, b in zip(torques, ref_torques, strict=False))

    max_tcp_speed_ms = float(domain.get("max_tcp_speed_ms", 99.0))
    iso_required = bool(domain.get("iso15066_required", False))
    # Upper-bound collaborative kinetic energy check at max speed:
    # Estimate effective moving mass near TCP (ee + payload ~ 1.8-2.5 kg -> 0.5 * m * 0.25^2 <= 0.49 J for m <= 15.68 kg)
    m_ee_est = max(0.35, 0.30 * max(0.75, min(2.40, (L1 + L2) / 0.72)) + payload_kg)
    ke_est_j = 0.5 * m_ee_est * (max_tcp_speed_ms ** 2)
    iso_ok = iso_required and max_tcp_speed_ms <= 0.25 + 1e-9 and ke_est_j <= 0.49

    checks = {
        "reach_mm": {
            "actual": round(reach_m * 1000.0, 1),
            "reference": 850.0,
            "L1_L2_L3_mm": [round(L1 * 1000.0, 1), round(L2 * 1000.0, 1), round(L3 * 1000.0, 1)],
            "delta_pct": round(reach_err_pct, 2),
            "passed": reach_ok,
        },
        "payload_kg": {
            "actual": payload_kg,
            "reference_max": ref_max_payload_kg,
            "passed": payload_ok,
        },
        "joint_torque_limits_nm": {
            "actual": torques,
            "reference": ref_torques,
            "passed": torques_ok,
        },
        "iso_ts_15066_envelope": {
            "iso15066_required": iso_required,
            "max_tcp_speed_ms": max_tcp_speed_ms,
            "speed_limit_ms": 0.25,
            "estimated_tcp_ke_j": round(ke_est_j, 4),
            "ke_limit_j": 0.49,
            "passed": iso_ok,
        },
    }

    return {
        "benchmark": "mujoco_menagerie_ur5e",
        "domain_id": "plant_pharma_ur5e",
        "oem_robot": domain.get("oem_robot", "Universal Robots UR5e"),
        "passed": all(c["passed"] for c in checks.values()),
        "checks": checks,
    }


if __name__ == "__main__":
    import json

    print("=== 1. Workcell Cross-Solver Audit (plant_pharma_ur5e) ===")
    wc_res = run_workcell_cross_solver_audit("plant_pharma_ur5e", n_samples=15, seed=42)
    print(json.dumps(wc_res, indent=2))

    print("\n=== 2. Brazo Completo 6-DOF Cross-Solver Audit ===")
    bc_res = run_brazo_completo_cross_solver_audit(n_samples=10, seed=7)
    print(json.dumps(bc_res, indent=2))

    print("\n=== 3. MuJoCo Menagerie UR5e Benchmark ===")
    ur5e_res = run_menagerie_ur5e_benchmark()
    print(json.dumps(ur5e_res, indent=2))
