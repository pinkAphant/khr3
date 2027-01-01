"""Build private Jamit CAD examples from CubicWave and checked supplements.

Reads ../CubicWave/khr3-documents.jsonl.gz and khr3-index.csv without changing
them. Writes generated splits under training/data/jamit, which stays out of Git.
"""
from __future__ import annotations

import argparse
import ast
import csv
import gzip
import hashlib
import json
import math
import os
import random
import re
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
PYTHON_ROOT = HERE.parent
REPO_ROOT = PYTHON_ROOT.parent.parent
GITHUB = REPO_ROOT.parent
CUBICWAVE = GITHUB / "CubicWave"
JAMIT = GITHUB / "Jamit"
OUT_DEFAULT = HERE / "data" / "jamit"

SRC = PYTHON_ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))
from khr3.train import BASE_MODEL, BASE_REVISION, CHAT_TEMPLATE, TASKS, check_jamit_cad, prompt_messages

MAX_LENGTH = 3072
TASK = "jamit_cad"
SYSTEM = TASKS[TASK]
SEED = 97
TRAIN_MIN_ROWS = 128
TRAIN_MIN_ARTICULATED = 32
HELDOUT_MIN_PROMPTS = 30
HELDOUT_MIN_ARTICULATED = 10
DIM_TOL_MM = 2.0
AXIS_TOL = 0.08
LIMIT_TOL_DEG = 3.0
LIMIT_TOL_M = 0.004

SAND3D_MARKERS = ("sand3d", "s3d.", "import sand3d")
RESERVED = {
    "cad", "pi", "tau", "range", "sin", "cos", "sqrt", "radians", "abs", "min", "max",
    "body", "box", "capsule", "document", "param", "solid",
}
TYPO_WORDS = (
    ("door", "d00r"),
    ("hinged", "h1nged"),
    ("drawer", "dr4wer"),
    ("cabinet", "cab1net"),
    ("window", "wind0w"),
)


def jamit_imports():
    jamit = str(JAMIT)
    if jamit not in sys.path:
        sys.path.insert(0, jamit)
    from cad_source import SourceError, interpret, normalize
    from khr3 import compile_glb, read_glb
    return SourceError, interpret, normalize, compile_glb, read_glb


def load_index(path: Path) -> list[dict]:
    with path.open(encoding="utf8", newline="") as handle:
        return list(csv.DictReader(handle))


def load_documents(path: Path) -> dict[str, dict]:
    docs = {}
    with gzip.open(path, "rt", encoding="utf8") as handle:
        for line in handle:
            row = json.loads(line)
            docs[row["asset"]] = row["document"]
    return docs


def family_of(asset_id: str, glb: str) -> str:
    folder = glb.split("/")[1] if "/" in glb else "root"
    stem = asset_id.lower()
    parts = [p for p in re.split(r"[_\-]+", stem) if p]
    if not parts:
        return f"{folder}/misc"
    if parts[0] in {"c12", "ss", "sd", "wf"} and len(parts) > 1:
        key = "_".join(parts[:2])
    else:
        key = parts[0]
    return f"{folder}/{key}"


def geometry_key(doc: dict, index_row: dict) -> str:
    params = {p["id"]: p.get("default") for p in doc.get("params") or []}
    bodies = doc.get("bodies") or []
    joints = []
    kinds = Counter()
    for body in bodies:
        for solid in body.get("solids") or []:
            kinds[solid.get("kind")] += 1
        joint = body.get("joint")
        if joint:
            axis = (joint.get("anchor") or {}).get("worldAxis")
            joints.append((joint.get("kind"), tuple(axis) if isinstance(axis, list) else axis))
    payload = {
        "w": round(float(params.get("width") or 0), 1),
        "h": round(float(params.get("height") or 0), 1),
        "d": round(float(params.get("depth") or 0), 1),
        "bodies": len(bodies),
        "joints": joints,
        "kinds": dict(kinds),
        "solids": sum(kinds.values()),
        "tris": int(float(index_row.get("triangles") or 0)),
    }
    blob = json.dumps(payload, sort_keys=True, separators=(",", ":"))
    return hashlib.sha1(blob.encode()).hexdigest()[:16]


class UnionFind:
    def __init__(self):
        self.parent = {}

    def add(self, item):
        self.parent.setdefault(item, item)

    def find(self, item):
        self.add(item)
        while self.parent[item] != item:
            self.parent[item] = self.parent[self.parent[item]]
            item = self.parent[item]
        return item

    def union(self, a, b):
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.parent[rb] = ra


def extract_brief(index_row: dict) -> tuple[str | None, str]:
    count = int(index_row.get("candidate_count") or 0)
    source = (index_row.get("candidate_python_sources_by_id") or "").strip()
    if count > 1:
        return None, "ambiguous"
    if count != 1 or not source:
        return None, "missing"
    if " | " in source:
        return None, "ambiguous"
    path = CUBICWAVE / source.split(":")[0]
    if path.suffix == ".py" and path.is_file():
        text = path.read_text(encoding="utf8")
        match = re.match(r'\s*"""(.*?)"""', text, re.S)
        if match:
            brief = " ".join(match.group(1).split())
            if brief:
                return brief, "verified"
        return None, "unreadable"
    if path.suffix == ".jsonl" and path.is_file() and ":" in source:
        line_no = int(source.rsplit(":", 1)[1])
        record = json.loads(path.read_text(encoding="utf8").splitlines()[line_no - 1])
        user = next(m["content"] for m in record["messages"] if m["role"] == "user")
        match = re.search(r"Brief:\s*(.+)", user)
        if match:
            return match.group(1).strip(), "verified"
    return None, "unreadable"


def human_name(asset_id: str) -> str:
    return re.sub(r"[_\-]+", " ", asset_id).strip()


def derive_prompt(asset_id: str, doc: dict, measured: dict, brief: str | None) -> str:
    params = {p["id"]: p for p in doc.get("params") or []}
    width = measured["size_mm"][0]
    height = measured["size_mm"][1]
    depth = measured["size_mm"][2]
    bodies = doc.get("bodies") or []
    joints = measured["joints"]
    colors = measured["colors"]
    bits = []
    if brief:
        bits.append(brief.rstrip("."))
    else:
        bits.append(f"Make a {human_name(asset_id)}")
    bits.append(
        f"Overall size is {width/1000:.3f} m wide, {height/1000:.3f} m tall and {depth/1000:.3f} m deep"
    )
    bits.append(f"Use {len(bodies)} named part{'s' if len(bodies) != 1 else ''}")
    if colors:
        bits.append("Main colors: " + ", ".join(colors[:4]))
    if joints:
        descriptions = []
        for joint in joints:
            axis = joint["axis_name"]
            if joint["kind"] == "revolute":
                descriptions.append(
                    f"{joint['child']} revolves on {joint['parent']} around {axis} "
                    f"from {joint['limit_a']:.0f} to {joint['limit_b']:.0f} deg"
                )
            elif joint["kind"] == "prismatic":
                descriptions.append(
                    f"{joint['child']} slides on {joint['parent']} along {axis} "
                    f"from {joint['limit_a']/1000:.3f} to {joint['limit_b']/1000:.3f} m"
                )
            else:
                descriptions.append(
                    f"{joint['child']} joins {joint['parent']} as a {joint['kind']} joint"
                )
        bits.append("Moving parts: " + "; ".join(descriptions))
    else:
        bits.append("Keep the assembly static")
    if params:
        editable = ", ".join(
            f"{pid} default {float(params[pid]['default'])/1000:g} m"
            if (params[pid].get("unit") or "mm") == "mm"
            else f"{pid} default {params[pid]['default']:g} {params[pid].get('unit')}"
            for pid in ("width", "height", "depth")
            if pid in params
        )
        if editable:
            bits.append("Editable parameters: " + editable)
    bits.append("Author compact KHR3 constructor Python in meters")
    return ". ".join(bits) + "."


def axis_name(axis) -> str:
    if not isinstance(axis, (list, tuple)) or len(axis) != 3:
        return "the joint axis"
    labels = []
    names = "XYZ"
    for value, name in zip(axis, names):
        if abs(float(value)) >= 0.9:
            labels.append(("+" if float(value) >= 0 else "-") + name)
    return labels[0] if labels else "the joint axis"


def py_ident(name: str, used: set[str]) -> str:
    ident = re.sub(r"[^0-9A-Za-z_]", "_", name)
    if not ident or ident[0].isdigit() or ident in RESERVED:
        ident = "part_" + ident
    base = ident
    n = 2
    while ident in used or ident in RESERVED:
        ident = f"{base}_{n}"
        n += 1
    used.add(ident)
    return ident


def fmt(value: float) -> str:
    number = float(value)
    if abs(number - round(number)) < 1e-6:
        return str(int(round(number)))
    return f"{number:.3f}".rstrip("0").rstrip(".")


def py_str(value: str) -> str:
    return json.dumps(value, ensure_ascii=False)


def compact_target(asset_id: str, doc: dict, measured: dict) -> str:
    params = {p["id"]: p for p in doc.get("params") or []}
    defaults = {
        "width": float(params.get("width", {}).get("default") or measured["size_mm"][0] or 1),
        "height": float(params.get("height", {}).get("default") or measured["size_mm"][1] or 1),
        "depth": float(params.get("depth", {}).get("default") or measured["size_mm"][2] or 1),
    }
    lines = []
    body_names = []
    used = set()
    joints_by_child = {joint["child"]: joint for joint in measured["joints"]}
    for body in measured["bodies"]:
        var = py_ident(body["id"], used)
        body_names.append(var)
        sx, sy, sz = (max(v, 0.5) for v in body["size_mm"])
        cx, cy, cz = body["center_mm"]
        color = body.get("color") or "#c8c2b4"
        size = [
            f'"width*{fmt(sx / defaults["width"])}"',
            f'"height*{fmt(sy / defaults["height"])}"',
            f'"depth*{fmt(sz / defaults["depth"])}"',
        ]
        at = [
            f'"width*{fmt(cx / defaults["width"])}"',
            f'"height*{fmt(cy / defaults["height"])}"',
            f'"depth*{fmt(cz / defaults["depth"])}"',
        ]
        solid = (
            f'box({size[0]}, {size[1]}, {size[2]}, at=[{at[0]}, {at[1]}, {at[2]}], '
            f'name={py_str(body["id"])}, color={py_str(color)})'
        )
        joint = joints_by_child.get(body["id"])
        extras = []
        if joint:
            extras.append('motion="dynamic"')
            axis = joint["axis"]
            pivot = [v / 1000 for v in joint["pivot_mm"]]
            anchor = (
                '{"parent":%s,"kind":%s,"anchor":{"worldPivot":[%s,%s,%s],'
                '"worldAxis":[%s,%s,%s]}'
                % (
                    py_str(joint["parent"]),
                    py_str(joint["kind"]),
                    fmt(pivot[0]),
                    fmt(pivot[1]),
                    fmt(pivot[2]),
                    fmt(axis[0]),
                    fmt(axis[1]),
                    fmt(axis[2]),
                )
            )
            if joint["kind"] == "revolute":
                anchor += f',"rangeDeg":[{fmt(joint["limit_a"])},{fmt(joint["limit_b"])}]'
            elif joint["kind"] == "prismatic":
                anchor += (
                    f',"range":[{fmt(joint["limit_a"]/1000)},{fmt(joint["limit_b"]/1000)}]'
                )
            anchor += "}"
            extras.append(f"joint={anchor}")
        else:
            extras.append('motion="fixed"')
        lines.append(f'{var} = body({py_str(body["id"])}, {solid}, {", ".join(extras)})')
    param_bits = []
    for pid in ("width", "height", "depth"):
        spec = params.get(pid)
        if not spec:
            continue
        unit = spec.get("unit") or "mm"
        scale = 0.001 if unit == "mm" else 1.0
        param_bits.append(
            "param(%s, %s, %s, %s, unit=%s)"
            % (
                py_str(pid),
                fmt(float(spec["default"]) * scale),
                fmt(float(spec["min"]) * scale),
                fmt(float(spec["max"]) * scale),
                py_str("m" if unit == "mm" else unit),
            )
        )
    lines.append(
        "cad = document(%s, %s, units=\"m\", params=[%s])"
        % (py_str(doc.get("name") or asset_id), ", ".join(body_names), ", ".join(param_bits))
    )
    return "\n".join(lines)


class IsolatedCompiler:
    """Keep Jamit's isolated compile_glb worker alive across documents."""

    def __init__(self):
        python = JAMIT / ".venv" / "bin" / "python"
        if not python.is_file():
            python = Path(sys.executable)
        env = {"PATH": os.environ.get("PATH", os.defpath)}
        node = Path("/opt/homebrew/bin/node")
        if node.is_file():
            env["PATH"] = str(node.parent) + os.pathsep + env["PATH"]
        helper = r"""
import json, sys
from khr3 import compile_glb
for line in sys.stdin:
    try:
        payload = json.loads(line)
        data = compile_glb(payload["doc"], payload.get("overrides") or None)
        sys.stdout.buffer.write(len(data).to_bytes(4, "little") + data)
        sys.stdout.buffer.flush()
    except Exception as error:
        message = str(error).encode()[:1800]
        sys.stdout.buffer.write((0).to_bytes(4, "little") + len(message).to_bytes(4, "little") + message)
        sys.stdout.buffer.flush()
"""
        self.proc = subprocess.Popen(
            [str(python), "-I", "-c", helper],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            env=env,
        )

    def compile(self, doc: dict, overrides: dict | None = None) -> bytes:
        if self.proc.poll() is not None:
            raise ValueError("isolated compiler stopped")
        assert self.proc.stdin and self.proc.stdout
        request = json.dumps({"doc": doc, "overrides": overrides or {}}, allow_nan=False).encode() + b"\n"
        self.proc.stdin.write(request)
        self.proc.stdin.flush()
        header = self.proc.stdout.read(4)
        if len(header) != 4:
            raise ValueError("isolated compiler returned no header")
        size = int.from_bytes(header, "little")
        if size == 0:
            length = int.from_bytes(self.proc.stdout.read(4), "little")
            detail = self.proc.stdout.read(length).decode(errors="replace")
            raise ValueError(detail or "isolated compiler failed")
        data = self.proc.stdout.read(size)
        if len(data) != size:
            raise ValueError("truncated isolated compiler response")
        return data

    def close(self):
        if self.proc.poll() is None:
            self.proc.kill()
            self.proc.communicate()


COMPILER: IsolatedCompiler | None = None


def isolated_compile(doc: dict, overrides: dict | None = None) -> bytes:
    global COMPILER
    if COMPILER is None:
        COMPILER = IsolatedCompiler()
    return COMPILER.compile(doc, overrides)


def bounds_mm(data: bytes):
    from assembly import parts_from_glb
    import numpy as np

    _, parts = parts_from_glb(data)
    if not parts:
        raise ValueError("compiled GLB has no mesh parts")
    low = np.min([part.low for part in parts], axis=0) * 1000
    high = np.max([part.high for part in parts], axis=0) * 1000
    return low, high, parts


def measure_source(doc: dict, compile_glb, read_glb) -> dict:
    data = isolated_compile(doc)
    record = read_glb(data)
    low, high, parts = bounds_mm(data)
    size = high - low
    by_body = defaultdict(list)
    colors = []
    for part in parts:
        by_body[part.body].append(part)
        # color is not on assembly.Part; recover from document below
    measured_bodies = []
    color_seen = []
    for body in doc.get("bodies") or []:
        solids = body.get("solids") or []
        color = next((s.get("color") for s in solids if isinstance(s.get("color"), str)), "#c8c2b4")
        if color not in color_seen:
            color_seen.append(color)
        group = by_body.get(body["id"]) or []
        if group:
            import numpy as np
            b_low = np.min([part.low for part in group], axis=0) * 1000
            b_high = np.max([part.high for part in group], axis=0) * 1000
        else:
            b_low, b_high = low, high
        measured_bodies.append(
            {
                "id": body["id"],
                "size_mm": (b_high - b_low).tolist(),
                "center_mm": ((b_low + b_high) / 2).tolist(),
                "color": color,
            }
        )
    joints = []
    scene_joints = read_scene_joints(data, record["document"])
    for body in record["document"].get("bodies") or []:
        joint = body.get("joint")
        if not joint:
            continue
        evaluated = scene_joints.get(body["id"], {})
        kind = joint.get("kind")
        if kind == "revolute":
            limit_a = math.degrees(evaluated.get("min", 0.0))
            limit_b = math.degrees(evaluated.get("max", 0.0))
        else:
            limit_a = evaluated.get("min", 0.0) * 1000
            limit_b = evaluated.get("max", 0.0) * 1000
        axis_vals = evaluated.get("axis") or [0.0, 1.0, 0.0]
        pivot_mm = evaluated.get("pivot_mm") or [0.0, 0.0, 0.0]
        joints.append(
            {
                "child": body["id"],
                "parent": evaluated.get("parent") or joint.get("parent"),
                "kind": kind,
                "axis": axis_vals,
                "axis_name": axis_name(axis_vals),
                "pivot_mm": pivot_mm,
                "limit_a": limit_a,
                "limit_b": limit_b,
            }
        )
    params = {p["id"]: p.get("default") for p in doc.get("params") or []}
    return {
        "size_mm": size.tolist(),
        "low_mm": low.tolist(),
        "high_mm": high.tolist(),
        "bodies": measured_bodies,
        "joints": joints,
        "colors": color_seen,
        "params": params,
        "values": record.get("values") or {},
        "glb": data,
    }


def read_scene_joints(data: bytes, document: dict) -> dict:
    from desktop_scene import Scene
    import numpy as np

    scene = Scene(data)
    result = {}
    body_ids = [body["id"] for body in document.get("bodies") or []]
    node_to_id = {}
    # Scene stores joints by body node index; map through parents/document order.
    specs = {body["id"]: body for body in document.get("bodies") or []}
    for node_index, joint in scene.joints.items():
        # Recover body id from mesh ownership by matching node order is brittle;
        # use document specs and physics frames already evaluated in Scene.
        pass
    # Prefer document order: Scene.joints keys are node indices. Match by parent links.
    asset_bodies = []
    from assembly import chunks
    asset, _ = chunks(data)
    nodes = asset["nodes"]
    names = {}
    for i, node in enumerate(nodes):
        name = node.get("name")
        if name in specs:
            names[i] = name
    for node_index, joint in scene.joints.items():
        child = names.get(node_index)
        if not child:
            continue
        parent = None
        if joint.parent is not None:
            parent = names.get(joint.parent)
        axis = [0.0, 0.0, 0.0]
        axis[joint.axis] = 1.0
        frame = joint.frame
        pivot_m = frame[:3, 3]
        result[child] = {
            "parent": parent or specs[child].get("joint", {}).get("parent"),
            "axis": axis,
            "min": float(joint.closed if abs(joint.closed) < abs(joint.opened) else min(joint.closed, joint.opened)),
            "max": float(joint.opened if abs(joint.opened) >= abs(joint.closed) else max(joint.closed, joint.opened)),
            "pivot_mm": (np.array(pivot_m) * 1000).tolist(),
        }
        # Keep signed limits from closed/opened.
        result[child]["min"] = float(min(joint.closed, joint.opened))
        result[child]["max"] = float(max(joint.closed, joint.opened))
    return result


def looks_like_sand3d(text: str) -> bool:
    lowered = text.lower()
    return any(marker in lowered for marker in SAND3D_MARKERS)


def verify_target(source_text: str, expected: dict | None, interpret, normalize, compile_glb, read_glb, SourceError):
    if looks_like_sand3d(source_text):
        raise ValueError("Sand3D code is excluded")
    if "import " in source_text or "compile_glb" in source_text:
        raise ValueError("target must omit imports and compiler calls")
    check_jamit_cad(source_text, "prepare", 0)
    tree = ast.parse(source_text)
    if not tree.body or not isinstance(tree.body[-1], ast.Assign):
        raise ValueError("target must end in cad = document(...)")
    doc = interpret(source_text)
    doc = normalize(doc)
    data = isolated_compile(doc)
    record = read_glb(data)
    low, high, _ = bounds_mm(data)
    size = (high - low).tolist()
    joints = read_scene_joints(data, record["document"])
    report = {
        "document": record["document"],
        "values": record.get("values") or {},
        "size_mm": size,
        "joints": joints,
        "glb": data,
        "articulated": bool(joints),
    }
    if expected:
        for i, axis in enumerate("xyz"):
            delta = abs(size[i] - expected["size_mm"][i])
            tol = max(DIM_TOL_MM, 0.02 * max(expected["size_mm"][i], 1))
            if delta > tol:
                raise ValueError(
                    f"dimension {axis} {size[i]:.2f} mm differs from source {expected['size_mm'][i]:.2f} mm"
                )
        expected_joints = {joint["child"]: joint for joint in expected["joints"]}
        if set(expected_joints) != set(joints):
            raise ValueError("joint children differ from source")
        for child, joint in expected_joints.items():
            got = joints[child]
            if got.get("parent") != joint["parent"]:
                raise ValueError(f"joint parent mismatch on {child}")
            if record["document"]["bodies"]:
                spec = next(b for b in record["document"]["bodies"] if b["id"] == child)
                if spec.get("joint", {}).get("kind") != joint["kind"]:
                    raise ValueError(f"joint kind mismatch on {child}")
            axis = got.get("axis") or [0, 0, 0]
            if sum((a - b) ** 2 for a, b in zip(axis, joint["axis"])) ** 0.5 > AXIS_TOL:
                # Accept opposite axis if limits reverse; still require parallel.
                if sum((a + b) ** 2 for a, b in zip(axis, joint["axis"])) ** 0.5 > AXIS_TOL:
                    raise ValueError(f"joint axis mismatch on {child}")
            if joint["kind"] == "revolute":
                got_a = math.degrees(got["min"])
                got_b = math.degrees(got["max"])
                exp = sorted((joint["limit_a"], joint["limit_b"]))
                have = sorted((got_a, got_b))
                if abs(have[0] - exp[0]) > LIMIT_TOL_DEG or abs(have[1] - exp[1]) > LIMIT_TOL_DEG:
                    raise ValueError(f"joint limits mismatch on {child}")
            elif joint["kind"] == "prismatic":
                got_a = got["min"] * 1000
                got_b = got["max"] * 1000
                exp = sorted((joint["limit_a"], joint["limit_b"]))
                have = sorted((got_a, got_b))
                if abs(have[0] - exp[0]) > 4 or abs(have[1] - exp[1]) > 4:
                    raise ValueError(f"prismatic limits mismatch on {child}")
        params = expected.get("params") or {}
        if "width" in params and record.get("values", {}).get("width") is not None:
            edited = float(params["width"]) * 1.1
            spec = next(p for p in expected.get("param_specs") or [] if p["id"] == "width")
            edited = min(max(edited, spec["min"]), spec["max"])
            if abs(edited - float(params["width"])) > 1e-6:
                source_edit = isolated_compile(expected["source_doc"], {"width": edited})
                target_width = edited / 1000.0 if (spec.get("unit") or "mm") == "mm" else edited
                target_edit = isolated_compile(record["document"], {"width": target_width})
                s_low, s_high, _ = bounds_mm(source_edit)
                t_low, t_high, _ = bounds_mm(target_edit)
                s_size = (s_high - s_low).tolist()
                t_size = (t_high - t_low).tolist()
                if abs(t_size[0] - s_size[0]) > max(DIM_TOL_MM, 0.03 * max(s_size[0], 1)):
                    raise ValueError("parameter edit width mismatch against source")
                if abs((read_glb(target_edit).get("values") or {}).get("width", 0) - target_width) > 1e-3:
                    raise ValueError("parameter edit did not apply")
    return report


def load_processor():
    import transformers as tf

    return tf.AutoProcessor.from_pretrained(BASE_MODEL, revision=BASE_REVISION)


def count_tokens(processor, prompt: str, target: str) -> int:
    messages = prompt_messages(TASK, prompt)
    prefix = processor.apply_chat_template(messages, add_generation_prompt=True, **CHAT_TEMPLATE)["input_ids"]
    messages.append({"role": "assistant", "content": [{"type": "text", "text": target}]})
    batch = processor.apply_chat_template(messages, add_generation_prompt=False, **CHAT_TEMPLATE)
    n = prefix.shape[1]
    if not (prefix == batch["input_ids"][:, :n]).all():
        raise ValueError("Prompt token boundary mismatch")
    return int(batch["input_ids"].shape[1])


def meters_prompt(prompt: str) -> str:
    def repl(match):
        return f"{fmt(float(match.group(1)) / 1000)} m"
    return re.sub(r"(\d+(?:\.\d+)?)\s*mm\b", repl, prompt)


def eval_length(value, env: dict[str, float]):
    if isinstance(value, (int, float)):
        return float(value)
    if isinstance(value, str):
        return float(eval(value, {"__builtins__": {}}, env))
    raise ValueError(f"unsupported length {value!r}")


def scale_length(value, unit, env: dict[str, float] | None = None):
    if unit != "mm":
        return value
    number = eval_length(value, env or {})
    return number / 1000.0


def scale_vec(values, unit, env: dict[str, float] | None = None):
    if not isinstance(values, list):
        return values
    return [scale_length(v, unit, env) for v in values]


def scale_doc_to_meters(doc: dict) -> dict:
    unit = doc.get("units") or "m"
    if unit == "m":
        return json.loads(json.dumps(doc))
    if unit != "mm":
        raise ValueError(f"unsupported length unit {unit}")
    scaled = json.loads(json.dumps(doc))
    env = {p["id"]: float(p["default"]) for p in scaled.get("params") or []}
    scaled["units"] = "m"
    for param in scaled.get("params") or []:
        if (param.get("unit") or "mm") == "mm":
            for key in ("default", "min", "max", "step"):
                if key in param and isinstance(param[key], (int, float)):
                    param[key] = float(param[key]) / 1000.0
            param["unit"] = "m"
    for body in scaled.get("bodies") or []:
        if "at" in body:
            body["at"] = scale_vec(body["at"], "mm", env)
        joint = body.get("joint") or {}
        anchor = joint.get("anchor") or {}
        if "worldPivot" in anchor:
            anchor["worldPivot"] = scale_vec(anchor["worldPivot"], "mm", env)
        if joint.get("kind") == "prismatic" and isinstance(joint.get("range"), list):
            joint["range"] = scale_vec(joint["range"], "mm", env)
        for solid in body.get("solids") or []:
            for key in ("size", "at"):
                if key in solid:
                    solid[key] = scale_vec(solid[key], "mm", env)
            for key in ("height", "radius", "radiusBottom", "radiusTop", "depth", "thickness"):
                if key in solid:
                    solid[key] = scale_length(solid[key], "mm", env)
    return scaled


def emit_expr(value) -> str:
    if isinstance(value, str):
        return py_str(value)
    if isinstance(value, (int, float)):
        return fmt(value)
    if isinstance(value, list):
        return "[" + ", ".join(emit_expr(v) for v in value) + "]"
    return repr(value)


def emit_meters_target(doc: dict) -> str:
    lines = []
    names = []
    used = set()
    for body in doc.get("bodies") or []:
        var = py_ident(body["id"], used)
        names.append(var)
        solids = []
        for solid in body.get("solids") or []:
            if solid.get("kind") != "box":
                raise ValueError("supplement emitter currently expects boxes")
            size = solid["size"]
            extras = []
            if solid.get("at") is not None:
                extras.append(f"at={emit_expr(solid['at'])}")
            if solid.get("name"):
                extras.append(f"name={py_str(solid['name'])}")
            if solid.get("color"):
                extras.append(f"color={py_str(solid['color'])}")
            extra = (", " + ", ".join(extras)) if extras else ""
            solids.append(f"box({emit_expr(size[0])}, {emit_expr(size[1])}, {emit_expr(size[2])}{extra})")
        fields = [py_str(body["id"]), *solids]
        if body.get("motion"):
            fields.append(f"motion={py_str(body['motion'])}")
        if body.get("joint"):
            fields.append("joint=" + repr(body["joint"]))
        lines.append(f"{var} = body({', '.join(fields)})")
    params = []
    for spec in doc.get("params") or []:
        params.append(
            "param(%s, %s, %s, %s, unit=%s)"
            % (py_str(spec["id"]), fmt(spec["default"]), fmt(spec["min"]), fmt(spec["max"]), py_str(spec.get("unit") or "m"))
        )
    param_src = f", params=[{', '.join(params)}]" if params else ""
    lines.append(f"cad = document({py_str(doc['name'])}, {', '.join(names)}, units=\"m\"{param_src})")
    return "\n".join(lines) + "\n"


def supplement_examples() -> list[dict]:
    examples = []

    def add(family, prompt, target, articulated=False):
        examples.append(
            {
                "id": family,
                "family": f"supplement/{family}",
                "prompt": prompt,
                "target": target.strip() + "\n",
                "articulated": articulated,
                "origin": "supplement",
            }
        )

    add(
        "crate",
        "Make a wooden crate 600 mm wide, 400 mm tall and 400 mm deep with a 20 mm wall.",
        '''
wall = 20
crate = body("crate", box("width", "height", "depth", at=[0, "height/2", 0], name="Crate", color="#a67848"), motion="fixed")
cad = document("Crate", crate, units="mm", params=[param("width", 600, 300, 1200, unit="mm"), param("height", 400, 200, 800, unit="mm"), param("depth", 400, 200, 800, unit="mm")])
''',
    )
    add(
        "bench",
        "Make a bench 1200 mm wide with a 40 mm seat and two legs. Keep width editable from 600 mm to 2400 mm.",
        '''
seat = body("seat", box("width", 40, 360, at=[0, 440, 0], name="Seat", color="#a67848"), box(60, 420, 320, at=["60-width/2", 210, 0], name="Left leg", color="#6d4c32"), box(60, 420, 320, at=["width/2-60", 210, 0], name="Right leg", color="#6d4c32"), motion="fixed")
cad = document("Bench", seat, units="mm", params=[param("width", 1200, 600, 2400, unit="mm")])
''',
    )
    add(
        "wall",
        "Make a solid wall panel 3000 mm wide, 3000 mm tall and 200 mm thick.",
        '''
wall = body("wall", box("width", "height", "depth", at=[0, "height/2", 0], name="Wall", color="#d9d3c5"), motion="fixed")
cad = document("Wall", wall, units="mm", params=[param("width", 3000, 1500, 6000, unit="mm"), param("height", 3000, 1500, 6000, unit="mm"), param("depth", 200, 100, 400, unit="mm")])
''',
    )
    add(
        "shelf",
        "Make a wall shelf 900 mm wide, 240 mm deep and 30 mm thick, sitting 1400 mm above the floor.",
        '''
shelf = body("shelf", box("width", 30, "depth", at=[0, 1400, 0], name="Shelf", color="#c4a574"), motion="fixed")
cad = document("Shelf", shelf, units="mm", params=[param("width", 900, 450, 1800, unit="mm"), param("depth", 240, 160, 400, unit="mm")])
''',
    )
    add(
        "table",
        "Make a table 1400 mm wide, 750 mm tall and 800 mm deep with a 40 mm top.",
        '''
top = body("top", box("width", 40, "depth", at=[0, 730, 0], name="Top", color="#b5834a"), box(70, 710, 70, at=["80-width/2", 355, "80-depth/2"], name="Leg FL"), box(70, 710, 70, at=["width/2-80", 355, "80-depth/2"], name="Leg FR"), box(70, 710, 70, at=["80-width/2", 355, "depth/2-80"], name="Leg BL"), box(70, 710, 70, at=["width/2-80", 355, "depth/2-80"], name="Leg BR"), motion="fixed")
cad = document("Table", top, units="mm", params=[param("width", 1400, 800, 2200, unit="mm"), param("depth", 800, 500, 1200, unit="mm")])
''',
    )
    add(
        "door-left",
        "Make a hinged d00r 900 mm wide and 2100 mm tall. The leaf swings 0 to 90 deg around +Y on the left jamb.",
        '''
frame = body("frame", box(80, 2100, 120, at=[-490, 1050, 0], name="Left jamb", color="#6d6256"), box(80, 2100, 120, at=[490, 1050, 0], name="Right jamb", color="#6d6256"), box(1060, 80, 120, at=[0, 2140, 0], name="Head", color="#6d6256"), motion="fixed")
leaf = body("leaf", box(860, 2060, 40, at=[0, 1030, 0], name="Leaf", color="#c4a574"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[-430, 0, 0],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 90]})
cad = document("Hinged door", frame, leaf, units="mm", params=[param("width", 900, 700, 1200, unit="mm"), param("height", 2100, 1800, 2400, unit="mm")])
''',
        True,
    )
    add(
        "door-right",
        "Make a right-hand hinged door 800 mm wide and 2000 mm tall that opens 0 to 100 deg around -Y.",
        '''
frame = body("frame", box(70, 2000, 110, at=[-435, 1000, 0], name="Left jamb"), box(70, 2000, 110, at=[435, 1000, 0], name="Right jamb"), box(940, 70, 110, at=[0, 2035, 0], name="Head"), motion="fixed")
leaf = body("leaf", box(760, 1960, 36, at=[0, 980, 0], name="Leaf", color="#b08968"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[380, 0, 0],"worldAxis":[0, -1, 0]},"rangeDeg":[0, 100]})
cad = document("Right door", frame, leaf, units="mm", params=[param("width", 800, 600, 1100, unit="mm")])
''',
        True,
    )
    add(
        "double-door",
        "Make a double door 1800 mm wide and 2100 mm tall. Each leaf opens 0 to 90 deg from its outer jamb.",
        '''
frame = body("frame", box(80, 2100, 140, at=[-940, 1050, 0], name="Left jamb"), box(80, 2100, 140, at=[940, 1050, 0], name="Right jamb"), box(1960, 80, 140, at=[0, 2140, 0], name="Head"), motion="fixed")
left = body("left", box(860, 2060, 40, at=[-450, 1030, 0], name="Left leaf", color="#c4a574"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[-880, 0, 0],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 90]})
right = body("right", box(860, 2060, 40, at=[450, 1030, 0], name="Right leaf", color="#c4a574"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[880, 0, 0],"worldAxis":[0, -1, 0]},"rangeDeg":[0, 90]})
cad = document("Double door", frame, left, right, units="mm", params=[param("width", 1800, 1400, 2400, unit="mm")])
''',
        True,
    )
    add(
        "cabinet",
        "Make a cabinet 800 mm wide, 720 mm tall and 360 mm deep with a left door that opens 0 to 110 deg.",
        '''
case = body("case", box("width", "height", "depth", at=[0, "height/2", 0], name="Case", color="#8d6a45"), motion="fixed")
door = body("door", box("width-24", "height-24", 18, at=[0, "height/2", "depth/2+9"], name="Door", color="#c4a574"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[-388, 360, 180],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 110]})
cad = document("Cabinet", case, door, units="mm", params=[param("width", 800, 500, 1200, unit="mm"), param("height", 720, 500, 1200, unit="mm"), param("depth", 360, 280, 500, unit="mm")])
''',
        True,
    )
    add(
        "drawer",
        "Make a cabinet drawer 500 mm wide that slides 0 to 320 mm along +Z.",
        '''
case = body("case", box(500, 180, 400, at=[0, 90, 0], name="Case", color="#8d6a45"), motion="fixed")
drawer = body("drawer", box(460, 140, 360, at=[0, 90, 20], name="Drawer", color="#c4a574"), motion="dynamic", joint={"parent":"case","kind":"prismatic","anchor":{"worldPivot":[0, 90, 180],"worldAxis":[0, 0, 1]},"range":[0, 320]})
cad = document("Drawer", case, drawer, units="mm", params=[param("width", 500, 350, 800, unit="mm")])
''',
        True,
    )
    add(
        "lid",
        "Make a chest 800 mm wide with a lid that opens 0 to 100 deg around -X at the back edge.",
        '''
case = body("case", box("width", 360, 420, at=[0, 180, 0], name="Case", color="#235d61"), motion="fixed")
lid = body("lid", box("width", 24, 420, at=[0, 372, 0], name="Lid", color="#e7ab51"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[0, 360, -210],"worldAxis":[-1, 0, 0]},"rangeDeg":[0, 100]})
cad = document("Chest", case, lid, units="mm", params=[param("width", 800, 500, 1200, unit="mm")])
''',
        True,
    )
    add(
        "laptop",
        "Make a laptop 320 mm wide with a screen that opens 0 to 130 deg around +X.",
        '''
base = body("base", box("width", 18, 220, at=[0, 9, 0], name="Base", color="#4a4f57"), motion="fixed")
screen = body("screen", box("width", 210, 12, at=[0, 114, -104], name="Screen", color="#1d2128"), motion="dynamic", joint={"parent":"base","kind":"revolute","anchor":{"worldPivot":[0, 18, -110],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 130]})
cad = document("Laptop", base, screen, units="mm", params=[param("width", 320, 260, 400, unit="mm")])
''',
        True,
    )
    add(
        "hatch",
        "Make a roof hatch 900 mm square whose lid opens 0 to 80 deg around +X.",
        '''
curb = body("curb", box(900, 80, 900, at=[0, 40, 0], name="Curb", color="#6d6256"), motion="fixed")
lid = body("lid", box(860, 30, 860, at=[0, 95, 0], name="Lid", color="#9aa3ad"), motion="dynamic", joint={"parent":"curb","kind":"revolute","anchor":{"worldPivot":[0, 80, -430],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 80]})
cad = document("Hatch", curb, lid, units="mm", params=[param("width", 900, 600, 1400, unit="mm")])
''',
        True,
    )
    add(
        "gate",
        "Make a yard gate 1200 mm wide and 1400 mm tall that swings 0 to 90 deg around +Y.",
        '''
post = body("post", box(90, 1400, 90, at=[-645, 700, 0], name="Hinge post"), box(90, 1400, 90, at=[645, 700, 0], name="Latch post"), motion="fixed")
leaf = body("leaf", box(1140, 1280, 40, at=[0, 700, 0], name="Gate", color="#7a8b6f"), motion="dynamic", joint={"parent":"post","kind":"revolute","anchor":{"worldPivot":[-570, 0, 0],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 90]})
cad = document("Gate", post, leaf, units="mm", params=[param("width", 1200, 800, 1800, unit="mm")])
''',
        True,
    )
    add(
        "usb",
        "Make a swivel USB drive 56 mm long whose clip rotates 0 to 180 deg around +Y.",
        '''
core = body("core", box(34, 8, 12, at=[0, 4, 0], name="Core", color="#2c3038"), motion="fixed")
clip = body("clip", box(40, 6, 14, at=[8, 4, 0], name="Clip", color="#d4dae0"), motion="dynamic", joint={"parent":"core","kind":"revolute","anchor":{"worldPivot":[-22, 4, 0],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 180]})
cad = document("USB drive", core, clip, units="mm", params=[param("width", 56, 28, 112, unit="mm")])
''',
        True,
    )
    add(
        "curtain",
        "Make a curtain 1500 mm wide that slides 0 to 700 mm along +X.",
        '''
rail = body("rail", box(1500, 40, 40, at=[0, 2200, 0], name="Rail", color="#888888"), motion="fixed")
cloth = body("cloth", box(700, 2000, 20, at=[-350, 1180, 0], name="Curtain", color="#3d4c6b"), motion="dynamic", joint={"parent":"rail","kind":"prismatic","anchor":{"worldPivot":[-750, 2200, 0],"worldAxis":[1, 0, 0]},"range":[0, 700]})
cad = document("Curtain", rail, cloth, units="mm", params=[param("width", 1500, 900, 2400, unit="mm")])
''',
        True,
    )
    add(
        "window",
        "Make a casement window 900 mm wide and 1200 mm tall whose sash opens 0 to 70 deg around +Y.",
        '''
frame = body("frame", box(900, 1200, 80, at=[0, 600, 0], name="Frame", color="#d9d3c5"), motion="fixed")
sash = body("sash", box(820, 1120, 36, at=[0, 600, 20], name="Sash", color="#9ec3d9"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[-410, 0, 20],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 70]})
cad = document("Window", frame, sash, units="mm", params=[param("width", 900, 600, 1400, unit="mm")])
''',
        True,
    )
    add(
        "lever",
        "Make a control lever that rotates -30 to 45 deg around +X on a 200 mm pedestal.",
        '''
base = body("base", box(80, 200, 80, at=[0, 100, 0], name="Pedestal", color="#555555"), motion="fixed")
arm = body("arm", box(24, 24, 180, at=[0, 200, 70], name="Lever", color="#c0392b"), motion="dynamic", joint={"parent":"base","kind":"revolute","anchor":{"worldPivot":[0, 200, 0],"worldAxis":[1, 0, 0]},"rangeDeg":[-30, 45]})
cad = document("Lever", base, arm, units="mm")
''',
        True,
    )
    add(
        "oven",
        "Make an oven 600 mm wide with a drop-down door that opens 0 to 90 deg around +X.",
        '''
case = body("case", box("width", 850, 600, at=[0, 425, 0], name="Case", color="#d0d4d8"), motion="fixed")
door = body("door", box("width-40", 520, 30, at=[0, 320, 315], name="Door", color="#2b2f33"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[0, 60, 300],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 90]})
cad = document("Oven", case, door, units="mm", params=[param("width", 600, 500, 900, unit="mm")])
''',
        True,
    )
    add(
        "mailbox",
        "Make a mailbox 180 mm wide with a front flap that opens 0 to 100 deg around +X.",
        '''
box_body = body("box", box("width", 160, 280, at=[0, 80, 0], name="Box", color="#355c7d"), motion="fixed")
flap = body("flap", box("width", 140, 12, at=[0, 80, 146], name="Flap", color="#c0c7ce"), motion="dynamic", joint={"parent":"box","kind":"revolute","anchor":{"worldPivot":[0, 10, 140],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 100]})
cad = document("Mailbox", box_body, flap, units="mm", params=[param("width", 180, 140, 260, unit="mm")])
''',
        True,
    )
    add(
        "piano",
        "Make a piano fallboard 1200 mm wide that opens 0 to 105 deg around +X.",
        '''
case = body("case", box("width", 200, 400, at=[0, 100, 0], name="Case", color="#1a1a1a"), motion="fixed")
lid = body("lid", box("width-40", 18, 180, at=[0, 209, 80], name="Fallboard", color="#111111"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[0, 200, -10],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 105]})
cad = document("Piano", case, lid, units="mm", params=[param("width", 1200, 900, 1500, unit="mm")])
''',
        True,
    )
    add(
        "toolbox",
        "Make a toolbox 480 mm wide with a lid opening 0 to 110 deg around -X.",
        '''
case = body("case", box("width", 220, 240, at=[0, 110, 0], name="Case", color="#b33a3a"), motion="fixed")
lid = body("lid", box("width", 20, 240, at=[0, 230, 0], name="Lid", color="#8c2f2f"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[0, 220, -120],"worldAxis":[-1, 0, 0]},"rangeDeg":[0, 110]})
cad = document("Toolbox", case, lid, units="mm", params=[param("width", 480, 320, 700, unit="mm")])
''',
        True,
    )
    add(
        "fridge",
        "Make a fridge 700 mm wide with a door opening 0 to 120 deg around +Y.",
        '''
case = body("case", box("width", 1800, 700, at=[0, 900, 0], name="Case", color="#e6e8ea"), motion="fixed")
door = body("door", box("width-20", 1760, 40, at=[0, 900, 370], name="Door", color="#f4f6f7"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[-340, 0, 350],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 120]})
cad = document("Fridge", case, door, units="mm", params=[param("width", 700, 550, 900, unit="mm")])
''',
        True,
    )
    add(
        "dumpster",
        "Make a dumpster lid 1600 mm wide that opens 0 to 100 deg around -X.",
        '''
bin_body = body("bin", box("width", 1100, 900, at=[0, 550, 0], name="Bin", color="#2f6b3a"), motion="fixed")
lid = body("lid", box("width", 40, 900, at=[0, 1120, 0], name="Lid", color="#245530"), motion="dynamic", joint={"parent":"bin","kind":"revolute","anchor":{"worldPivot":[0, 1100, -450],"worldAxis":[-1, 0, 0]},"rangeDeg":[0, 100]})
cad = document("Dumpster", bin_body, lid, units="mm", params=[param("width", 1600, 1200, 2200, unit="mm")])
''',
        True,
    )
    add(
        "monitor",
        "Make a monitor 540 mm wide that tilts -5 to 20 deg around +X on a stand.",
        '''
stand = body("stand", box(180, 220, 140, at=[0, 110, 0], name="Stand", color="#333333"), motion="fixed")
panel = body("panel", box("width", 320, 24, at=[0, 380, 0], name="Panel", color="#111111"), motion="dynamic", joint={"parent":"stand","kind":"revolute","anchor":{"worldPivot":[0, 220, 0],"worldAxis":[1, 0, 0]},"rangeDeg":[-5, 20]})
cad = document("Monitor", stand, panel, units="mm", params=[param("width", 540, 400, 800, unit="mm")])
''',
        True,
    )
    add(
        "washer",
        "Make a washer 600 mm wide with a front door opening 0 to 140 deg around +Y.",
        '''
case = body("case", box("width", 850, 600, at=[0, 425, 0], name="Case", color="#dfe3e6"), motion="fixed")
door = body("door", box(420, 420, 40, at=[0, 400, 320], name="Door", color="#9bb7c9"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[-210, 400, 300],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 140]})
cad = document("Washer", case, door, units="mm", params=[param("width", 600, 540, 700, unit="mm")])
''',
        True,
    )
    add(
        "safe",
        "Make a safe 500 mm wide with a door opening 0 to 100 deg around +Y.",
        '''
case = body("case", box("width", 500, 400, at=[0, 250, 0], name="Case", color="#4d565e"), motion="fixed")
door = body("door", box("width-30", 460, 30, at=[0, 250, 215], name="Door", color="#6b747c"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[-235, 0, 200],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 100]})
cad = document("Safe", case, door, units="mm", params=[param("width", 500, 350, 800, unit="mm")])
''',
        True,
    )
    add(
        "garage",
        "Make a garage door 2400 mm wide that lifts 0 to 2000 mm along +Y.",
        '''
frame = body("frame", box(2600, 2200, 120, at=[0, 1100, 0], name="Frame", color="#8a8175"), motion="fixed")
door = body("door", box("width", 2000, 40, at=[0, 1000, 40], name="Door", color="#cfc6b8"), motion="dynamic", joint={"parent":"frame","kind":"prismatic","anchor":{"worldPivot":[0, 0, 40],"worldAxis":[0, 1, 0]},"range":[0, 2000]})
cad = document("Garage door", frame, door, units="mm", params=[param("width", 2400, 1800, 3000, unit="mm")])
''',
        True,
    )
    add(
        "elevator",
        "Make elevator doors 1200 mm wide whose leaves slide 0 to 500 mm apart along X.",
        '''
frame = body("frame", box(1400, 2200, 160, at=[0, 1100, 0], name="Frame", color="#9aa3ad"), motion="fixed")
left = body("left", box(580, 2100, 30, at=[-300, 1100, 50], name="Left leaf"), motion="dynamic", joint={"parent":"frame","kind":"prismatic","anchor":{"worldPivot":[0, 1100, 50],"worldAxis":[-1, 0, 0]},"range":[0, 500]})
right = body("right", box(580, 2100, 30, at=[300, 1100, 50], name="Right leaf"), motion="dynamic", joint={"parent":"frame","kind":"prismatic","anchor":{"worldPivot":[0, 1100, 50],"worldAxis":[1, 0, 0]},"range":[0, 500]})
cad = document("Elevator doors", frame, left, right, units="mm", params=[param("width", 1200, 900, 1800, unit="mm")])
''',
        True,
    )
    add(
        "solar",
        "Make a solar panel 1600 mm wide that tilts 10 to 60 deg around +X.",
        '''
base = body("base", box(400, 80, 400, at=[0, 40, 0], name="Base"), motion="fixed")
panel = body("panel", box("width", 30, 1000, at=[0, 200, 0], name="Panel", color="#1c3d6e"), motion="dynamic", joint={"parent":"base","kind":"revolute","anchor":{"worldPivot":[0, 80, 0],"worldAxis":[1, 0, 0]},"rangeDeg":[10, 60]})
cad = document("Solar panel", base, panel, units="mm", params=[param("width", 1600, 1000, 2200, unit="mm")])
''',
        True,
    )
    add(
        "clamp",
        "Make a clamp jaw that slides 0 to 80 mm along +X.",
        '''
body_fixed = body("anvil", box(40, 80, 60, at=[0, 40, 0], name="Anvil"), motion="fixed")
jaw = body("jaw", box(30, 70, 50, at=[50, 40, 0], name="Jaw"), motion="dynamic", joint={"parent":"anvil","kind":"prismatic","anchor":{"worldPivot":[20, 40, 0],"worldAxis":[1, 0, 0]},"range":[0, 80]})
cad = document("Clamp", body_fixed, jaw, units="mm")
''',
        True,
    )
    add(
        "visor",
        "Make a helmet visor that opens 0 to 85 deg around +X.",
        '''
shell = body("shell", box(220, 180, 240, at=[0, 90, 0], name="Shell", color="#dfe6ee"), motion="fixed")
visor = body("visor", box(200, 90, 16, at=[0, 110, 128], name="Visor", color="#88aacc"), motion="dynamic", joint={"parent":"shell","kind":"revolute","anchor":{"worldPivot":[0, 155, 120],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 85]})
cad = document("Helmet", shell, visor, units="mm")
''',
        True,
    )
    add(
        "trapdoor",
        "Make a floor trapdoor 800 mm square that opens 0 to 95 deg around +X.",
        '''
floor = body("floor", box(1000, 40, 1000, at=[0, 20, 0], name="Floor"), motion="fixed")
hatch = body("hatch", box("width", 30, "width", at=[0, 55, 0], name="Hatch", color="#8d6a45"), motion="dynamic", joint={"parent":"floor","kind":"revolute","anchor":{"worldPivot":[0, 40, -400],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 95]})
cad = document("Trapdoor", floor, hatch, units="mm", params=[param("width", 800, 600, 1200, unit="mm")])
''',
        True,
    )
    add(
        "locker",
        "Make a locker 400 mm wide with a door opening 0 to 110 deg around +Y.",
        '''
case = body("case", box("width", 1800, 450, at=[0, 900, 0], name="Case", color="#4f6d7a"), motion="fixed")
door = body("door", box("width-16", 1760, 18, at=[0, 900, 234], name="Door", color="#6d8b97"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[-192, 0, 225],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 110]})
cad = document("Locker", case, door, units="mm", params=[param("width", 400, 300, 600, unit="mm")])
''',
        True,
    )
    add(
        "microscope",
        "Make a microscope stage that slides 0 to 40 mm along +Y.",
        '''
base = body("base", box(160, 40, 180, at=[0, 20, 0], name="Base"), motion="fixed")
stage = body("stage", box(90, 12, 90, at=[0, 70, 0], name="Stage"), motion="dynamic", joint={"parent":"base","kind":"prismatic","anchor":{"worldPivot":[0, 46, 0],"worldAxis":[0, 1, 0]},"range":[0, 40]})
cad = document("Microscope", base, stage, units="mm")
''',
        True,
    )
    add(
        "awning",
        "Make an awning 2000 mm wide that drops 0 to 70 deg around +X.",
        '''
wall = body("wall", box("width", 200, 40, at=[0, 2400, 0], name="Mount"), motion="fixed")
shade = body("shade", box("width", 20, 900, at=[0, 2390, 450], name="Awning", color="#c45c26"), motion="dynamic", joint={"parent":"wall","kind":"revolute","anchor":{"worldPivot":[0, 2400, 20],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 70]})
cad = document("Awning", wall, shade, units="mm", params=[param("width", 2000, 1200, 3000, unit="mm")])
''',
        True,
    )
    add(
        "pedal",
        "Make a pedal that rotates 0 to 25 deg around +X.",
        '''
base = body("base", box(120, 20, 180, at=[0, 10, 0], name="Base"), motion="fixed")
pedal = body("pedal", box(80, 16, 140, at=[0, 28, 20], name="Pedal"), motion="dynamic", joint={"parent":"base","kind":"revolute","anchor":{"worldPivot":[0, 20, -50],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 25]})
cad = document("Pedal", base, pedal, units="mm")
''',
        True,
    )
    add(
        "barrier",
        "Make a boom barrier 3000 mm long that lifts 0 to 85 deg around +Z.",
        '''
post = body("post", box(120, 1000, 120, at=[0, 500, 0], name="Post", color="#d9d3c5"), motion="fixed")
arm = body("arm", box("width", 60, 60, at=["width/2", 980, 0], name="Arm", color="#d62828"), motion="dynamic", joint={"parent":"post","kind":"revolute","anchor":{"worldPivot":[0, 980, 0],"worldAxis":[0, 0, 1]},"rangeDeg":[0, 85]})
cad = document("Barrier", post, arm, units="mm", params=[param("width", 3000, 2000, 4500, unit="mm")])
''',
        True,
    )
    add(
        "phone",
        "Make a flip phone whose cover opens 0 to 160 deg around +X.",
        '''
base = body("base", box(70, 16, 140, at=[0, 8, 0], name="Base", color="#222222"), motion="fixed")
cover = body("cover", box(70, 12, 140, at=[0, 22, 0], name="Cover", color="#444444"), motion="dynamic", joint={"parent":"base","kind":"revolute","anchor":{"worldPivot":[0, 16, -70],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 160]})
cad = document("Flip phone", base, cover, units="mm")
''',
        True,
    )
    add(
        "shutters",
        "Make shutters 900 mm wide whose leaves open 0 to 80 deg from the outer jambs.",
        '''
frame = body("frame", box(980, 1200, 60, at=[0, 600, 0], name="Frame"), motion="fixed")
left = body("left", box(430, 1140, 24, at=[-230, 600, 30], name="Left shutter", color="#6b8f71"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[-445, 0, 30],"worldAxis":[0, 1, 0]},"rangeDeg":[0, 80]})
right = body("right", box(430, 1140, 24, at=[230, 600, 30], name="Right shutter", color="#6b8f71"), motion="dynamic", joint={"parent":"frame","kind":"revolute","anchor":{"worldPivot":[445, 0, 30],"worldAxis":[0, -1, 0]},"rangeDeg":[0, 80]})
cad = document("Shutters", frame, left, right, units="mm", params=[param("width", 900, 600, 1400, unit="mm")])
''',
        True,
    )
    add(
        "iron",
        "Make a hair straightener 110 mm long whose arms open 0 to 35 deg around +X.",
        '''
lower = body("lower", box(28, 12, "width", at=[0, 6, 0], name="Lower arm", color="#222222"), motion="fixed")
upper = body("upper", box(28, 12, "width", at=[0, 20, 0], name="Upper arm", color="#222222"), motion="dynamic", joint={"parent":"lower","kind":"revolute","anchor":{"worldPivot":[0, 12, -50],"worldAxis":[1, 0, 0]},"rangeDeg":[0, 35]})
cad = document("Straightener", lower, upper, units="mm", params=[param("width", 110, 90, 140, unit="mm")])
''',
        True,
    )
    add(
        "bin",
        "Make a pedal bin 300 mm wide with a lid opening 0 to 80 deg around -X.",
        '''
case = body("case", box("width", 420, 280, at=[0, 210, 0], name="Case", color="#cfd5d8"), motion="fixed")
lid = body("lid", box("width", 18, 280, at=[0, 429, 0], name="Lid"), motion="dynamic", joint={"parent":"case","kind":"revolute","anchor":{"worldPivot":[0, 420, -140],"worldAxis":[-1, 0, 0]},"rangeDeg":[0, 80]})
cad = document("Pedal bin", case, lid, units="mm", params=[param("width", 300, 220, 420, unit="mm")])
''',
        True,
    )
    add(
        "turntable",
        "Make a turntable platter on a 400 mm plinth. Keep the assembly static.",
        '''
plinth = body("plinth", box("width", 80, "width", at=[0, 40, 0], name="Plinth", color="#2b2b2b"), motion="fixed")
cad = document("Turntable", plinth, units="mm", params=[param("width", 400, 300, 500, unit="mm")])
''',
    )
    add(
        "bollard",
        "Make a bollard 200 mm wide and 900 mm tall.",
        '''
post = body("post", box("width", "height", "width", at=[0, "height/2", 0], name="Bollard", color="#d0a215"), motion="fixed")
cad = document("Bollard", post, units="mm", params=[param("width", 200, 120, 300, unit="mm"), param("height", 900, 600, 1200, unit="mm")])
''',
    )
    add(
        "pallet",
        "Make a pallet 1200 mm wide, 144 mm tall and 800 mm deep.",
        '''
deck = body("deck", box("width", 22, "depth", at=[0, 133, 0], name="Deck", color="#c4a574"), box("width", 22, 100, at=[0, 11, "depth/2-50"], name="Bottom front"), box("width", 22, 100, at=[0, 11, "50-depth/2"], name="Bottom back"), motion="fixed")
cad = document("Pallet", deck, units="mm", params=[param("width", 1200, 800, 1400, unit="mm"), param("depth", 800, 600, 1200, unit="mm")])
''',
    )
    add(
        "planter",
        "Make a planter 500 mm wide, 400 mm tall and 500 mm deep.",
        '''
pot = body("pot", box("width", "height", "depth", at=[0, "height/2", 0], name="Planter", color="#8c5a3c"), motion="fixed")
cad = document("Planter", pot, units="mm", params=[param("width", 500, 300, 800, unit="mm"), param("height", 400, 250, 700, unit="mm"), param("depth", 500, 300, 800, unit="mm")])
''',
    )
    add(
        "sign",
        "Make a sign board 800 mm wide, 400 mm tall and 20 mm thick on a 1800 mm post.",
        '''
post = body("post", box(60, 1800, 60, at=[0, 900, 0], name="Post"), box("width", 400, 20, at=[0, 1600, 20], name="Board", color="#f2f2f2"), motion="fixed")
cad = document("Sign", post, units="mm", params=[param("width", 800, 400, 1400, unit="mm")])
''',
    )
    add(
        "ramp",
        "Make a ramp 1000 mm wide, 200 mm tall and 1600 mm deep.",
        '''
ramp = body("ramp", box("width", 40, "depth", at=[0, 20, 0], name="Ramp", color="#9aa3ad"), motion="fixed")
cad = document("Ramp", ramp, units="mm", params=[param("width", 1000, 700, 1400, unit="mm"), param("depth", 1600, 1000, 2400, unit="mm")])
''',
    )
    add(
        "counter",
        "Make a counter 1800 mm wide, 900 mm tall and 600 mm deep.",
        '''
body_counter = body("counter", box("width", "height", "depth", at=[0, "height/2", 0], name="Counter", color="#d9d3c5"), motion="fixed")
cad = document("Counter", body_counter, units="mm", params=[param("width", 1800, 1200, 2400, unit="mm"), param("height", 900, 800, 1100, unit="mm"), param("depth", 600, 450, 800, unit="mm")])
''',
    )
    add(
        "beam",
        "Make a beam 2400 mm long, 200 mm tall and 100 mm deep.",
        '''
beam = body("beam", box("width", 200, 100, at=[0, 100, 0], name="Beam", color="#b08968"), motion="fixed")
cad = document("Beam", beam, units="mm", params=[param("width", 2400, 1200, 3600, unit="mm")])
''',
    )
    add(
        "tile",
        "Make a floor tile 600 mm square and 12 mm thick.",
        '''
tile = body("tile", box("width", 12, "width", at=[0, 6, 0], name="Tile", color="#cfc6b8"), motion="fixed")
cad = document("Tile", tile, units="mm", params=[param("width", 600, 300, 900, unit="mm")])
''',
    )
    add(
        "column",
        "Make a column 300 mm square and 3000 mm tall.",
        '''
column = body("column", box("width", "height", "width", at=[0, "height/2", 0], name="Column", color="#d9d3c5"), motion="fixed")
cad = document("Column", column, units="mm", params=[param("width", 300, 200, 500, unit="mm"), param("height", 3000, 2400, 4000, unit="mm")])
''',
    )
    add(
        "plinth",
        "Make a display plinth 400 mm wide, 900 mm tall and 400 mm deep.",
        '''
plinth = body("plinth", box("width", "height", "depth", at=[0, "height/2", 0], name="Plinth", color="#eeeeee"), motion="fixed")
cad = document("Plinth", plinth, units="mm", params=[param("width", 400, 250, 700, unit="mm"), param("height", 900, 600, 1200, unit="mm"), param("depth", 400, 250, 700, unit="mm")])
''',
    )
    return examples


def typo_prompt(prompt: str) -> str | None:
    updated = prompt
    changed = False
    for src, dst in TYPO_WORDS:
        pattern = re.compile(rf"\b{src}\b", re.I)
        if pattern.search(updated):
            updated = pattern.sub(dst, updated)
            changed = True
    return updated if changed and updated != prompt else None


def assign_splits(groups: dict[str, list[dict]]) -> dict[str, str]:
    rng = random.Random(SEED)
    keys = sorted(groups)
    rng.shuffle(keys)
    articulated = [k for k in keys if any(item.get("want_articulated") for item in groups[k])]
    static = [k for k in keys if k not in articulated]
    split_of = {}
    held_art_groups = min(len(articulated), max(HELDOUT_MIN_ARTICULATED + 6, len(articulated) // 8))
    held_static_groups = min(len(static), max(HELDOUT_MIN_PROMPTS - HELDOUT_MIN_ARTICULATED + 8, len(static) // 10))
    for key in articulated[:held_art_groups]:
        split_of[key] = "heldout"
    for key in articulated[held_art_groups:]:
        split_of[key] = "train"
    for key in static[:held_static_groups]:
        split_of[key] = "heldout"
    for key in static[held_static_groups:]:
        split_of[key] = "train"
    train_keys = [k for k, split in split_of.items() if split == "train"]
    rng.shuffle(train_keys)
    for key in train_keys[: max(8, len(train_keys) // 12)]:
        split_of[key] = "valid"
    return split_of


def row_record(item: dict, split: str, tokens: int) -> dict:
    return {
        "task": TASK,
        "prompt": item["prompt"],
        "target": item["target"],
        "group": item["group"],
        "split": split,
        "photo": None,
        "id": item["id"],
        "family": item["family"],
        "origin": item["origin"],
        "articulated": item["articulated"],
        "tokens": tokens,
        "brief": item.get("brief_status"),
    }


def write_jsonl(path: Path, rows: list[dict]) -> None:
    with path.open("w", encoding="utf8") as handle:
        for row in rows:
            handle.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")


def summarize(rows: list[dict], rejected: list[dict], overlength: list[dict], split: str) -> dict:
    accepted = [r for r in rows if r["split"] == split]
    return {
        "accepted": len(accepted),
        "rejected": sum(1 for r in rejected if r.get("split") == split),
        "overlength": sum(1 for r in overlength if r.get("split") == split),
        "articulated": sum(1 for r in accepted if r.get("articulated")),
    }


def prepare(out: Path, limit: int | None = None) -> dict:
    SourceError, interpret, normalize, compile_glb, read_glb = jamit_imports()
    processor = load_processor()
    index_rows = load_index(CUBICWAVE / "khr3-index.csv")
    documents = load_documents(CUBICWAVE / "khr3-documents.jsonl.gz")
    if limit:
        index_rows = index_rows[:limit]

    assets = []
    uf = UnionFind()
    for row in index_rows:
        asset_path = row["glb"].removeprefix("khr3/")
        doc = documents.get(asset_path) or documents.get(row["glb"])
        if doc is None:
            # documents use asset paths without the khr3/ prefix
            doc = documents.get(row["document"].removeprefix("khr3/").removesuffix(".json") + ".glb")
        if doc is None:
            continue
        family = family_of(row["id"], row["glb"])
        geom = geometry_key(doc, row)
        item = {
            "id": row["id"],
            "asset": asset_path,
            "family": family,
            "geometry": geom,
            "index": row,
            "doc": doc,
            "want_articulated": int(row.get("joints") or 0) > 0,
        }
        assets.append(item)
        uf.union("fam:" + family, "id:" + row["id"])
        uf.union("id:" + row["id"], "geo:" + geom)
        uf.union("fam:" + family, "asset:" + asset_path)

    supplements = supplement_examples()
    for item in supplements:
        uf.union("fam:" + item["family"], "id:" + item["id"])
        item["want_articulated"] = item["articulated"]
        item["group"] = uf.find("fam:" + item["family"])

    groups = defaultdict(list)
    for item in assets:
        item["group"] = uf.find("asset:" + item["asset"])
        groups[item["group"]].append(item)
    for item in supplements:
        item["group"] = uf.find("fam:" + item["family"])
        groups[item["group"]].append(item)

    split_of = assign_splits(groups)

    accepted = []
    rejected = []
    overlength = []

    def consider(item, prompt, target, expected, split):
        record_base = {
            "id": item["id"],
            "split": split,
            "family": item["family"],
            "origin": item.get("origin", "cubicwave"),
        }
        try:
            verified = verify_target(
                target, expected, interpret, normalize, compile_glb, read_glb, SourceError
            )
        except Exception as error:
            rejected.append({**record_base, "reason": str(error)[:300]})
            return None
        try:
            tokens = count_tokens(processor, prompt, target)
        except Exception as error:
            rejected.append({**record_base, "reason": f"token count failed: {error}"[:300]})
            return None
        if tokens > MAX_LENGTH:
            overlength.append({**record_base, "tokens": tokens, "reason": "overlength"})
            return None
        articulated = bool(verified["articulated"] or item.get("want_articulated"))
        return {
            "id": item["id"],
            "family": item["family"],
            "group": item["group"],
            "prompt": prompt,
            "target": target,
            "origin": item.get("origin", "cubicwave"),
            "articulated": articulated,
            "tokens": tokens,
            "brief_status": item.get("brief_status"),
            "split": split,
        }

    for index, item in enumerate(assets, 1):
        if index == 1 or index % 50 == 0 or index == len(assets):
            print(f"cubicwave {index}/{len(assets)} accepted={len(accepted)} rejected={len(rejected)} overlength={len(overlength)}", flush=True)
        split = split_of[item["group"]]
        brief, status = extract_brief(item["index"])
        item["brief_status"] = status
        if looks_like_sand3d(brief or ""):
            brief = None
            item["brief_status"] = "sand3d-brief-stripped"
        try:
            measured = measure_source(item["doc"], compile_glb, read_glb)
        except Exception as error:
            rejected.append(
                {
                    "id": item["id"],
                    "split": split,
                    "family": item["family"],
                    "origin": "cubicwave",
                    "reason": f"source compile failed: {error}"[:300],
                }
            )
            continue
        prompt = derive_prompt(item["id"], item["doc"], measured, brief)
        target = compact_target(item["id"], item["doc"], measured)
        expected = {
            "size_mm": measured["size_mm"],
            "joints": measured["joints"],
            "params": measured["params"],
            "param_specs": item["doc"].get("params") or [],
            "source_doc": item["doc"],
        }
        result = consider(item, prompt, target, expected, split)
        if result:
            accepted.append(result)

    for item in supplements:
        split = split_of[item["group"]]
        meters_doc = scale_doc_to_meters(normalize(interpret(item["target"])))
        target = emit_meters_target(meters_doc)
        prompt = meters_prompt(item["prompt"])
        result = consider(item, prompt, target, None, split)
        if result:
            accepted.append(result)

    # Augment only after the split is frozen.
    extras = []
    for item in accepted:
        if item["split"] == "heldout":
            continue
        variant = typo_prompt(item["prompt"])
        if not variant:
            continue
        tokens = count_tokens(processor, variant, item["target"])
        if tokens > MAX_LENGTH:
            overlength.append(
                {
                    "id": item["id"] + "/typo",
                    "split": item["split"],
                    "family": item["family"],
                    "origin": item["origin"],
                    "tokens": tokens,
                    "reason": "overlength",
                }
            )
            continue
        extras.append({**item, "prompt": variant, "tokens": tokens, "id": item["id"] + "/typo"})
    accepted.extend(extras)

    out.mkdir(parents=True, exist_ok=True)
    by_split = defaultdict(list)
    for item in accepted:
        by_split[item["split"]].append(row_record(item, item["split"], item["tokens"]))
    rng = random.Random(SEED)
    for split in ("train", "valid", "heldout"):
        rng.shuffle(by_split[split])
        write_jsonl(out / f"{split}.jsonl", by_split[split])
    heldout_prompts = [
        {
            "prompt": row["prompt"],
            "id": row["id"],
            "family": row["family"],
            "group": row["group"],
            "articulated": row["articulated"],
        }
        for row in by_split["heldout"]
    ]
    write_jsonl(out / "heldout_prompts.jsonl", heldout_prompts)
    write_jsonl(out / "rejected.jsonl", rejected)
    write_jsonl(out / "overlength.jsonl", overlength)

    report = {
        "base_model": BASE_MODEL,
        "revision": BASE_REVISION,
        "max_length": MAX_LENGTH,
        "system": SYSTEM,
        "counts": {
            split: summarize(accepted, rejected, overlength, split)
            for split in ("train", "valid", "heldout")
        },
        "heldout_prompts": len(heldout_prompts),
        "heldout_articulated": sum(1 for row in heldout_prompts if row["articulated"]),
        "thresholds": {
            "train_rows": TRAIN_MIN_ROWS,
            "train_articulated": TRAIN_MIN_ARTICULATED,
            "heldout_prompts": HELDOUT_MIN_PROMPTS,
            "heldout_articulated": HELDOUT_MIN_ARTICULATED,
        },
    }
    train_ok = (
        report["counts"]["train"]["accepted"] >= TRAIN_MIN_ROWS
        and report["counts"]["train"]["articulated"] >= TRAIN_MIN_ARTICULATED
    )
    held_ok = (
        report["heldout_prompts"] >= HELDOUT_MIN_PROMPTS
        and report["heldout_articulated"] >= HELDOUT_MIN_ARTICULATED
    )
    report["passed"] = bool(train_ok and held_ok)
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")
    print(json.dumps(report, indent=2), flush=True)
    if COMPILER is not None:
        COMPILER.close()
    if not report["passed"]:
        raise SystemExit("Thresholds not met; improve examples and rerun.")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=OUT_DEFAULT)
    parser.add_argument("--limit", type=int, default=0, help="Optional CubicWave asset cap for smoke tests")
    args = parser.parse_args()
    prepare(args.out, args.limit or None)


if __name__ == "__main__":
    main()
