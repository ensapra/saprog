"""Build a MuJoCo model without changing any URDF link/joint relationships."""

import hashlib
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from robot_calibration import model_calibration
from tabs.leg_test.urdf_model import LEGS, mesh_path, origin

from .actuator import STALL_TORQUE

ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "urdf/urdf/URDF.urdf"
CONFIG = ROOT / "ros2/saprog_dynamixel/config/saprog.yaml"
BOUNDS = ROOT / "ros2/saprog_simulation/profiles/offline-baseline.json"
SERVOS = tuple(f"servo_{i}" for ids in LEGS.values() for i in ids)
JOINTS = tuple(name for leg, ids in LEGS.items()
               for name in (f"{leg}_{ids[0]}", f"{leg}_{ids[1]}", f"{leg}_joint_{ids[2]}"))


def numbers(values):
    return " ".join(str(float(v)) for v in values)


def bounds_profile(path=BOUNDS):
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    return validate_profile(document)


def validate_profile(document):
    bounds = document["servo_bounds"]
    if (document.get("schema_version") != 1 or document.get("units") != "radians"
            or set(bounds) != set(SERVOS)):
        raise ValueError("Bounds profile must specify all twelve logical servos in radians")
    array = np.asarray([bounds[s] for s in SERVOS], dtype=float)
    if array.shape != (12, 2) or not np.isfinite(array).all() or np.any(array[:, 0] >= array[:, 1]):
        raise ValueError("Bounds must be finite lower/upper pairs")
    mechanism = document.get("mechanism", {})
    if not isinstance(mechanism, dict):
        raise ValueError("Mechanism settings must be a mapping")
    solref = mechanism.get("knee_solref", "0.0065 1")
    if not isinstance(solref, str):
        raise ValueError("Knee solref must be a string")
    parts = solref.split()
    if len(parts) != 2:
        raise ValueError("Knee solref must contain time constant and damping ratio")
    time_constant, damping_ratio = (float(part) for part in parts)
    if not np.isfinite([time_constant, damping_ratio]).all() or time_constant <= 0 or damping_ratio <= 0:
        raise ValueError("Knee solref values must be finite and positive")
    x3_load_factor = float(mechanism.get("x3_worst_case_factor", 1.))
    if not np.isfinite(x3_load_factor) or x3_load_factor < 1:
        raise ValueError("x3 worst-case factor must be finite and at least 1")
    return document


def configuration_signature(urdf=URDF, config=CONFIG):
    # Changing encoder calibration or geometry invalidates an exported controller.
    calibration = [model_calibration(s) for s in SERVOS]
    return hashlib.sha256(Path(urdf).read_bytes() + Path(config).read_bytes()
                          + json.dumps(bounds_profile()).encode()
                          + json.dumps(calibration).encode()).hexdigest()


def validate_hardware_config(config=CONFIG):
    import yaml

    data = yaml.safe_load(Path(config).read_text(encoding="utf-8"))["/**"]["ros__parameters"]
    ids, signs, zeros = (data[k] for k in ("servo_ids", "directions", "zero_positions"))
    if (len(ids) != 12 or set(ids) != {int(s[6:]) for s in SERVOS}
            or len(signs) != 12 or len(zeros) != 12
            or any(s not in (-1, 1) for s in signs)
            or any(not 0 <= z <= 1023 for z in zeros)):
        raise ValueError("Invalid servo IDs, directions or encoder zeros in saprog.yaml")
    return data


def build_model(*, urdf=URDF, profile=None, supported=False, timestep=.001, height=.16):
    import mujoco

    validate_hardware_config()
    if not .0005 <= timestep <= .005 or not .05 <= height <= 2:
        raise ValueError("Invalid physics timestep or spawn height")
    profile = validate_profile(profile) if profile is not None else bounds_profile()
    bounds = profile["servo_bounds"]
    source = ET.parse(urdf).getroot()
    links = {link.get("name"): link for link in source.findall("link")}
    joints = source.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    roots = links.keys() - children
    if len(roots) != 1:
        raise ValueError("URDF must be a single rooted tree")
    xml = ET.Element("mujoco", model="saprog")
    ET.SubElement(xml, "compiler", angle="radian", autolimits="true", inertiafromgeom="false")
    ET.SubElement(xml, "option", timestep=str(timestep), gravity="0 0 -9.81",
                  integrator="implicitfast", iterations="60")
    asset = ET.SubElement(xml, "asset")
    world = ET.SubElement(xml, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1", ambient=".4 .4 .4",
                  diffuse=".8 .8 .8", castshadow="false")
    leg_collision_bits = {leg: 1 << (index + 2) for index, leg in enumerate(LEGS)}
    all_leg_collision_bits = sum(leg_collision_bits.values())
    ET.SubElement(world, "geom", name="floor", type="plane", size="3 3 .1",
                  rgba=".18 .22 .25 1", friction="1 .005 .0001", contype="1",
                  conaffinity=str(2 | all_leg_collision_bits))
    equality = ET.SubElement(xml, "equality")
    mechanism = profile.get("mechanism", {})
    knee_solref = mechanism.get("knee_solref", "0.0065 1")
    actuators = ET.SubElement(xml, "actuator")
    by_parent = {}
    for joint in joints:
        by_parent.setdefault(joint.find("parent").get("link"), []).append(joint)
    servo_by_joint = dict(zip(JOINTS, SERVOS))
    mesh_names = {}
    visited = set()

    def frame(element):
        transform = origin(element)
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, transform[:3, :3].flatten())
        return {"pos": numbers(transform[:3, 3]), "quat": numbers(quat)}

    def add_link(name, parent, joint=None):
        if name in visited:
            raise ValueError("URDF contains a cycle or repeated child link")
        visited.add(name)
        body = ET.SubElement(parent, "body", name=name,
                             **(frame(joint.find("origin")) if joint is not None else
                                {"pos": f"0 0 {height}"}))
        if joint is None and not supported:
            ET.SubElement(body, "freejoint", name="floating_base")
        if joint is not None and joint.get("type") != "fixed":
            if joint.get("type") not in ("continuous", "revolute"):
                raise ValueError("Only fixed and rotary URDF joints are supported")
            joint_name = joint.get("name")
            mimic = joint.find("mimic")
            if mimic is None:
                if joint_name not in servo_by_joint:
                    raise ValueError(f"Unmapped motor joint: {joint_name}")
                gain, offset = model_calibration(servo_by_joint[joint_name])
                lo, hi = sorted(gain*v + offset for v in bounds[servo_by_joint[joint_name]])
                ET.SubElement(actuators, "motor", name=servo_by_joint[joint_name], joint=joint_name,
                              ctrllimited="true", ctrlrange=f"{-STALL_TORQUE} {STALL_TORQUE}")
            else:
                driving = mimic.get("joint")
                gain, offset = model_calibration(servo_by_joint[driving])
                multiplier = float(mimic.get("multiplier", "1"))
                intercept = float(mimic.get("offset", "0"))
                lo, hi = sorted(multiplier*(gain*v+offset)+intercept
                                for v in bounds[servo_by_joint[driving]])
                ET.SubElement(equality, "joint", joint1=joint_name, joint2=driving,
                              polycoef=f"{intercept} {multiplier} 0 0 0",
                              solref=knee_solref)
            axis = joint.find("axis")
            ET.SubElement(body, "joint", name=joint_name, type="hinge",
                          axis=axis.get("xyz") if axis is not None else "1 0 0",
                          range=f"{lo} {hi}", damping=".003", armature=".00001")
        link = links[name]
        inertial = link.find("inertial")
        if inertial is not None:
            i = inertial.find("inertia").attrib
            tensor = np.array([[float(i["ixx"]), float(i["ixy"]), float(i["ixz"])],
                               [float(i["ixy"]), float(i["iyy"]), float(i["iyz"])],
                               [float(i["ixz"]), float(i["iyz"]), float(i["izz"])]])
            transform = origin(inertial.find("origin"))
            tensor = transform[:3, :3] @ tensor @ transform[:3, :3].T
            ET.SubElement(body, "inertial", pos=numbers(transform[:3, 3]),
                          mass=inertial.find("mass").get("value"),
                          fullinertia=numbers(tensor[(0, 1, 2, 0, 0, 1), (0, 1, 2, 1, 2, 2)]))
        for kind in ("visual", "collision"):
            for index, geometry in enumerate(link.findall(kind)):
                mesh = geometry.find("geometry/mesh")
                if mesh is None:
                    raise ValueError("This importer expects the supplied mesh-based URDF")
                path = mesh_path(mesh.get("filename"), Path(urdf)).resolve()
                key = (str(path), mesh.get("scale", "1 1 1"))
                if key not in mesh_names:
                    mesh_names[key] = f"mesh_{len(mesh_names)}"
                    ET.SubElement(asset, "mesh", name=mesh_names[key], file=str(path), scale=key[1])
                color = geometry.find("material/color")
                leg = next((candidate for candidate in LEGS
                            if name.startswith(candidate + "_")), None)
                if kind == "collision" and leg is not None:
                    collision_bit = leg_collision_bits[leg]
                    contype = str(collision_bit)
                    conaffinity = str(1 | (all_leg_collision_bits ^ collision_bit))
                else:
                    contype = "2" if kind == "collision" else "0"
                    conaffinity = "1" if kind == "collision" else "0"
                ET.SubElement(body, "geom", name=f"{name}_{kind}_{index}", type="mesh",
                              mesh=mesh_names[key], **frame(geometry.find("origin")),
                              group="1" if kind == "collision" else "0",
                              contype=contype, conaffinity=conaffinity,
                              rgba=color.get("rgba") if color is not None else ".5 .6 .7 1",
                              friction="1 .005 .0001")
        for child in by_parent.get(name, []):
            add_link(child.find("child").get("link"), body, child)

    add_link(next(iter(roots)), world)
    if visited != links.keys():
        raise ValueError("URDF contains disconnected links")
    model = mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding="unicode"))
    if model.nu != 12 or model.neq != 4 or model.ntendon != 0:
        raise ValueError("Expected twelve motors and four compliant mimic constraints")
    return model
