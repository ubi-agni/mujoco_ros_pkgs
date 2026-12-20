#!/usr/bin/env python3
"""Drift checks between the DDS IDL and its sources of truth.

Runtime Options IDL must match the C++ RuntimeOptionsSnapshot / RuntimeOptionsPatch in name, order and type.
Control IDL must cover every service and the step action the Studio RosAPI advertises, with the same payload
fields as the mujoco_ros_msgs type it advertises. Reads text only: needs neither ROS nor FastDDS.
"""

import argparse
import pathlib
import re
import sys

IDL_FILES = ("Common.idl", "Control.idl", "RuntimeOptions.idl", "Step.idl")

CPP_TO_IDL = {"int": "int32", "double": "double", "bool": "boolean"}
ROS_PRIMITIVES = {
    "bool": "boolean",
    "float32": "float",
    "float64": "double",
    "uint8": "uint8",
    "uint16": "uint16",
    "int32": "int32",
    "string": "string",
}
# Stamped ROS geometry drops its header on DDS: the services only use the world frame.
ROS_GEOMETRY = {
    "geometry_msgs/Pose": "Pose",
    "geometry_msgs/PoseStamped": "Pose",
    "geometry_msgs/TwistStamped": "Twist",
    "geometry_msgs/Vector3": "Vec3",
}
GEOMETRY_IDL = {
    "Vec3": [("double", "x", None), ("double", "y", None), ("double", "z", None)],
    "Quat": [
        ("double", "x", None),
        ("double", "y", None),
        ("double", "z", None),
        ("double", "w", None),
    ],
    "Pose": [("Vec3", "position", None), ("Quat", "orientation", None)],
    "Twist": [("Vec3", "linear", None), ("Vec3", "angular", None)],
}
HEADER = ("RequestHeader", "header", None)
GOAL_ID = ("octet", "goal_id", "16")
# DDS-only members on top of the ROS payload: the goal id stands in for the action goal handle, and the result
# reports why a goal did not succeed.
STEP_PAIRS = (
    ("StepGoalRequest", "goal", [HEADER, GOAL_ID]),
    ("StepFeedback", "feedback", [GOAL_ID]),
    (
        "StepResultReply",
        "result",
        [HEADER, ("uint16", "steps_left", None), ("string", "status_message", None)],
    ),
)
OTHER_RPC_STRUCTS = (
    "StepGoalReply",
    "StepResultRequest",
    "StepCancelRequest",
    "StepCancelReply",
    "GetRuntimeOptionsRequest",
    "GetRuntimeOptionsReply",
    "ApplyRuntimeOptionsRequest",
    "ApplyRuntimeOptionsReply",
)


class Drift(Exception):
    pass


def require(condition, message):
    if not condition:
        raise Drift(message)


def read(path):
    path = pathlib.Path(path)
    require(path.is_file(), f"missing file {path}")
    return path.read_text()


def strip_comments(text):
    return re.sub(r"//[^\n]*|/\*.*?\*/", "", text, flags=re.S)


class Idl:
    def __init__(self, idl_dir):
        idl_dir = pathlib.Path(idl_dir)
        self.text = ""
        for name in IDL_FILES:
            self.text += strip_comments(read(idl_dir / name)) + "\n"
        self.structs = {}
        for match in re.finditer(r"((?:@\w+\s*)*)struct\s+(\w+)\s*\{([^{}]*)\}\s*;", self.text):
            require(
                match.group(2) not in self.structs, f"IDL struct {match.group(2)} defined twice"
            )
            self.structs[match.group(2)] = (match.group(1), self.members(match.group(3)))
        self.constants = {}
        for match in re.finditer(r"module\s+(\w+)_Constants\s*\{([^{}]*)\}\s*;", self.text):
            self.constants[match.group(1)] = re.findall(
                r"const\s+(\w+)\s+(\w+)\s*=\s*(\w+)\s*;", match.group(2)
            )

    @staticmethod
    def members(body):
        out = []
        for raw in body.split(";"):
            raw = raw.strip()
            if not raw:
                continue
            annotations = set(re.findall(r"@(\w+)", raw))
            decl = re.sub(r"@\w+(\([^)]*\))?", "", raw).strip()
            match = re.fullmatch(
                r"(sequence\s*<\s*\w+\s*>|\w+)\s+(\w+)\s*(?:\[\s*(\d+)\s*\])?", decl
            )
            require(match, f"cannot parse IDL member '{raw}'")
            out.append(
                (annotations, re.sub(r"\s+", "", match.group(1)), match.group(2), match.group(3))
            )
        return out

    def struct(self, name):
        require(name in self.structs, f"IDL struct {name} is missing")
        return self.structs[name]

    def fields(self, name):
        return [(t, n, a) for _, t, n, a in self.struct(name)[1]]

    def require_keyed_header(self, name):
        members = self.struct(name)[1]
        require(
            members[:1] and members[0][1:] == HEADER and "key" in members[0][0],
            f"IDL {name} must start with @key {HEADER}",
        )


def cpp_struct(header_text, name):
    match = re.search(r"struct\s+" + name + r"\s*\{(.*?)\n\};", header_text, flags=re.S)
    require(match, f"C++ struct {name} not found")
    out = []
    for line in match.group(1).splitlines():
        line = line.split("//")[0].strip()
        if line.startswith("friend"):
            break
        if not line or "(" in line:
            continue
        decl = re.fullmatch(r"(.+?)\s+(\w+)(?:\s*=.*)?;", line)
        if decl:
            out.append((decl.group(1).replace(" ", ""), decl.group(2)))
    require(out, f"C++ struct {name} has no members")
    return out


def cpp_to_idl(cpp_type):
    optional = re.fullmatch(r"std::optional<(.+)>", cpp_type)
    inner = optional.group(1) if optional else cpp_type
    array = re.fullmatch(r"std::array<(\w+),(\d+)>", inner)
    base, size = (array.group(1), array.group(2)) if array else (inner, None)
    require(base in CPP_TO_IDL, f"no IDL mapping for C++ type {cpp_type}")
    return bool(optional), CPP_TO_IDL[base], size


def compare(label, expected, actual):
    if expected != actual:
        index = next(
            (i for i, (e, a) in enumerate(zip(expected, actual)) if e != a),
            min(len(expected), len(actual)),
        )
        lines = [
            f"{label} drifted at member {index}:",
            f"  expected {expected[index:index + 1] or 'nothing'}",
            f"  actual   {actual[index:index + 1] or 'nothing'}",
        ]
        raise Drift("\n".join(lines))


def check_runtime_options(args):
    idl = Idl(args.idl_dir)
    header = read(args.runtime_options_hpp)
    for name, must_be_optional in (
        ("RuntimeOptionsSnapshot", False),
        ("RuntimeOptionsPatch", True),
    ):
        expected = []
        for cpp_type, field in cpp_struct(header, name):
            optional, idl_type, size = cpp_to_idl(cpp_type)
            require(
                optional == must_be_optional,
                f"C++ {name}.{field} optional={optional}, expected {must_be_optional}",
            )
            expected.append((optional, idl_type, field, size))
        annotations, members = idl.struct(name)
        require("appendable" in annotations, f"IDL {name} must be @appendable")
        actual = [("optional" in a, t, n, s) for a, t, n, s in members]
        compare(f"IDL {name} vs C++ {name}", expected, actual)


def ros_fields(text):
    fields, constants = [], []
    for line in text.splitlines():
        line = line.split("#")[0].strip()
        if not line:
            continue
        if "=" in line:
            const = re.fullmatch(r"(\w+)\s+(\w+)\s*=\s*(\w+)", line)
            require(const, f"cannot parse ROS constant '{line}'")
            constants.append(const.groups())
            continue
        parts = line.split()
        require(len(parts) == 2, f"cannot parse ROS field '{line}'")
        fields.append((parts[0], parts[1]))
    return fields, constants


def ros_sections(path):
    return [ros_fields(section) for section in re.split(r"^---\s*$", read(path), flags=re.M)]


def ros_to_idl(ros_type, nested):
    sequence = ros_type.endswith("[]")
    base = ros_type[:-2] if sequence else ros_type
    array = re.fullmatch(r"(\w+)\[(\d+)\]", base)
    base, size = (array.group(1), array.group(2)) if array else (base, None)
    if base in ROS_PRIMITIVES:
        idl_type = ROS_PRIMITIVES[base]
    elif base in ROS_GEOMETRY:
        idl_type = ROS_GEOMETRY[base]
    else:
        idl_type = base.split("/")[-1]
        require(
            base.count("/") == 0 or base.startswith("mujoco_ros_msgs/"),
            f"unmapped ROS type {base}",
        )
        nested.add(idl_type)
    return (f"sequence<{idl_type}>" if sequence else idl_type), size


def expected_from_ros(fields, nested):
    return [(*ros_to_idl(t, nested), n) for t, n in fields]


def check_payload(idl, struct_name, ros_payload, extras, nested):
    expected_ros = [(t, n, s) for t, s, n in expected_from_ros(ros_payload, nested)]
    actual = idl.fields(struct_name)
    extra_names = {n for _, n, _ in extras}
    for extra in extras:
        require(extra in actual, f"IDL {struct_name} lacks DDS member {extra}")
    compare(
        f"IDL {struct_name} vs ROS", expected_ros, [f for f in actual if f[1] not in extra_names]
    )


def check_messages(idl, msg_dir, nested):
    done = set()
    while nested - done:
        name = sorted(nested - done)[0]
        done.add(name)
        (fields, constants), *rest = ros_sections(pathlib.Path(msg_dir) / f"{name}.msg")
        require(not rest, f"{name}.msg has unexpected sections")
        check_payload(idl, name, fields, [], nested)
        if constants:
            compare(
                f"IDL {name}_Constants vs ROS {name}.msg constants",
                [(ROS_PRIMITIVES[t], n, v) for t, n, v in constants],
                idl.constants.get(name, []),
            )
    for name, expected in GEOMETRY_IDL.items():
        compare(f"IDL {name}", expected, idl.fields(name))


def camel(snake):
    return "".join(part.capitalize() for part in snake.split("_"))


def live_services(server_cpp):
    """(DDS service name, ROS srv type or None for std_srvs/Empty) for every service the ROS 2 Studio RosAPI serves."""
    text = read(server_cpp)
    table = read(pathlib.Path(server_cpp).with_name("studio_service_table.hpp"))
    services = []
    # One X(msg_package, Type, "name", method) entry per service, shared by the ROS 1 and ROS 2 servers.
    for package, ros_type, name in re.findall(
        r"^\s*X\(\s*(\w+)\s*,\s*(\w+)\s*,\s*\"(\w+)\"", table, re.M
    ):
        services.append((camel(name), None if package == "std_srvs" else ros_type))
    require(
        len(services) >= 20,
        f"found only {len(services)} services in {server_cpp}; parser out of date",
    )
    require(
        len({s[0] for s in services}) == len(services),
        f"duplicate services parsed from {server_cpp}",
    )
    require("create_server<Step>" in text, f"step action not found in {server_cpp}")
    return services


def check_services(args, only=None):
    idl = Idl(args.idl_dir)
    msgs = pathlib.Path(args.ros_msgs_dir)
    nested = set()
    services = live_services(args.ros_server_cpp)
    if only:
        services = [s for s in services if s[0] == only]
        require(services, f"service {only} is not served by the Studio RosAPI")
    for dds_name, ros_type in services:
        for part in ("Request", "Reply"):
            idl.require_keyed_header(dds_name + part)
        if ros_type is None:
            continue
        sections = ros_sections(msgs / "srv" / f"{ros_type}.srv")
        require(len(sections) == 2, f"{ros_type}.srv must have a request and a response")
        for part, (fields, constants) in zip(("Request", "Reply"), sections):
            require(not constants, f"{ros_type}.srv constants are not mapped")
            check_payload(idl, dds_name + part, fields, [HEADER], nested)
    if only is None:
        goal, result, feedback = (s[0] for s in ros_sections(msgs / "action" / "Step.action"))
        payloads = {"goal": goal, "result": result, "feedback": feedback}
        for struct_name, section, extras in STEP_PAIRS:
            check_payload(idl, struct_name, payloads[section], extras, nested)
        for struct_name in OTHER_RPC_STRUCTS:
            idl.require_keyed_header(struct_name)
    check_messages(idl, msgs / "msg", nested)
    unannotated = [n for n, (a, _) in idl.structs.items() if "appendable" not in a]
    require(not unannotated, f"IDL structs must be @appendable: {unannotated}")


def check_no_render_backpressure(args):
    idl = Idl(args.idl_dir)
    require(
        "backpressure" not in idl.text.lower(),
        "IDL exposes render backpressure, which is inert on Studio",
    )
    names = {n for _, members in idl.structs.values() for _, _, n, _ in members}
    require(
        not any("backpressure" in n.lower() for n in names),
        "IDL member names mention backpressure",
    )


CHECKS = {
    "RuntimeOptionsIdlMatchesCpp": check_runtime_options,
    "SetPauseIdlMatchesRosFields": lambda args: check_services(args, only="SetPause"),
    "ControlIdlMatchesStudioRosApi": check_services,
    "NoRenderBackpressureInIdl": check_no_render_backpressure,
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("check", choices=sorted(CHECKS))
    parser.add_argument("--idl-dir", required=True)
    parser.add_argument("--runtime-options-hpp", required=True)
    parser.add_argument("--ros-msgs-dir", required=True)
    parser.add_argument("--ros-server-cpp", required=True)
    args = parser.parse_args()
    try:
        CHECKS[args.check](args)
    except Drift as error:
        print(f"FAIL {args.check}: {error}")
        return 1
    print(f"PASS {args.check}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
