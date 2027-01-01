"""Construct ordinary KhrCadDocument dictionaries and compile them with KHR3."""
from __future__ import annotations

import json
import struct
import subprocess
from collections.abc import Iterable, Iterator
from importlib.resources import files
from typing import Any, NotRequired, TypedDict, cast

from . import _js
from ._schema import (
    SCHEMA_VERSION,
    SOLID_KINDS,
    CadLengthUnit,
    CadParamUnit,
    KhrCadBodySpec,
    KhrCadDocument,
    KhrCadExpr,
    KhrCadParam,
    KhrCadSolid,
    KhrCadSolidBox,
    KhrCadSolidCapsule,
)

__version__ = SCHEMA_VERSION


def param(id: str, default: float, min: float, max: float, *, unit: CadParamUnit = "m",
          label: str | None = None, **options: Any) -> KhrCadParam:
    return cast(KhrCadParam, dict(id=id, label=label or id.replace("_", " ").capitalize(), unit=unit,
                default=default, min=min, max=max, **options))


def solid(kind: str, **fields: Any) -> KhrCadSolid:
    """Pass through the fields of any solid supported by this schema version."""
    if kind not in SOLID_KINDS:
        raise ValueError(f"Unknown CAD solid {kind!r}")
    return cast(KhrCadSolid, dict(kind=kind, **fields))


def box(x: KhrCadExpr, y: KhrCadExpr, z: KhrCadExpr, **fields: Any) -> KhrCadSolidBox:
    return cast(KhrCadSolidBox, solid("box", size=[x, y, z], **fields))


def capsule(height: KhrCadExpr, radius_bottom: KhrCadExpr, radius_top: KhrCadExpr | None = None,
            **fields: Any) -> KhrCadSolidCapsule:
    """Height is the distance between sphere centres. The bottom cap is on -Y."""
    if radius_top is not None:
        fields["radiusTop"] = radius_top
    return cast(KhrCadSolidCapsule, solid("capsule", height=height, radiusBottom=radius_bottom, **fields))


def body(id: str, *solids: KhrCadSolid, **fields: Any) -> KhrCadBodySpec:
    return cast(KhrCadBodySpec, dict(id=id, solids=list(solids), **fields))


def document(name: str, *bodies: KhrCadBodySpec, units: CadLengthUnit = "m",
             **fields: Any) -> KhrCadDocument:
    return cast(KhrCadDocument, dict(name=name, units=units, bodies=list(bodies), **fields))


class CadRecord(TypedDict):
    document: KhrCadDocument
    values: NotRequired[dict[str, float]]
    overrides: NotRequired[dict[str, KhrCadExpr]]


def read_glb(data: bytes) -> CadRecord:
    """Read the embedded document, values and explicit overrides without executing code."""
    if len(data) < 20:
        raise ValueError("Truncated GLB")
    magic, version, total, length, tag = struct.unpack_from("<4sIII4s", data)
    if (magic, version, total, tag) != (b"glTF", 2, len(data), b"JSON") or length % 4 or length > total - 20:
        raise ValueError("Invalid GLB 2 header")
    gltf = json.loads(data[20:20 + length])
    try:
        scene = gltf.get("scene", 0) if isinstance(gltf, dict) else None
        if type(scene) is not int or scene < 0:
            raise ValueError("Invalid GLB scene")
        cad = gltf["scenes"][scene]["extras"]["khrCad"]
        if isinstance(cad["document"]["bodies"], list) and isinstance(cad.get("values", {}), dict):
            return cast(CadRecord, cad)
    except (KeyError, IndexError, TypeError):
        pass
    raise ValueError("GLB has no embedded KhrCadDocument")


def _check(doc: KhrCadDocument) -> None:
    if not doc.get("bodies"):
        raise ValueError("CAD document has no bodies")
    for b in doc["bodies"]:
        for part in cast(list[dict[str, Any]], b["solids"]):
            while True:
                kind = part.get("kind")
                if kind not in SOLID_KINDS:
                    raise ValueError(f"Unknown CAD solid {kind!r} in body {b['id']!r}")
                if kind not in ("mirror", "repeat"):
                    break
                part = part["solid"]


def compile_many(documents: Iterable[KhrCadDocument],
                 overrides: dict[str, KhrCadExpr] | None = None) -> Iterator[bytes]:
    """Stream validated GLBs in input order through one @khr3/cad process."""
    root = _js.find_root()
    runner = files("khr3").joinpath("_runner.mjs").read_text(encoding="utf-8")
    with subprocess.Popen([_js.node(), "--input-type=module", "--eval", runner], cwd=root,
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE) as worker:
        assert worker.stdin and worker.stdout
        hello = worker.stdout.readline()
        if not hello:
            raise RuntimeError(f"KHR3 compiler failed to start from {root}")
        version = json.loads(hello)["version"]
        if not _js.compatible(version):
            raise RuntimeError(
                f"{_js.PACKAGE} {version} in {root} does not match khr3 {SCHEMA_VERSION}. "
                f"Update it with `python -m khr3 install --root {root}`, or run "
                f"`python -m khr3 install` and set ${_js.ROOT_ENV}={_js.cache_root()}.")
        for i, doc in enumerate(documents):
            try:
                request = json.dumps([doc, overrides or {}], allow_nan=False, ensure_ascii=False)
                _check(doc)
                worker.stdin.write(request.encode() + b"\n")
                worker.stdin.flush()
                header = worker.stdout.readline()
                if not header:
                    raise RuntimeError("KHR3 compiler exited before returning an asset")
                response = json.loads(header)
                if "error" in response:
                    raise ValueError(response["error"])
                data = worker.stdout.read(response["length"])
                if len(data) != response["length"]:
                    raise RuntimeError("Truncated compiler response")
            except ValueError as exc:
                raise ValueError(f"Document {i} ({doc.get('name')}): {exc}") from exc
            yield data


def compile_glb(doc: KhrCadDocument, overrides: dict[str, KhrCadExpr] | None = None) -> bytes:
    """Compile and validate one editable GLB with the installed @khr3/cad."""
    data, = compile_many([doc], overrides)
    return data
