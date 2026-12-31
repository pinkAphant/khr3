"""Find Node.js and the @khr3/cad npm package that compiles documents."""
from __future__ import annotations

import json
import os
import shutil
import subprocess
from importlib.resources import files
from collections.abc import Iterator
from pathlib import Path

from ._schema import SCHEMA_VERSION

PACKAGE = "@khr3/cad"
ROOT_ENV = "KHR3_JS_ROOT"


def node() -> str:
    """Return the Node.js 22+ executable: the khr3[node] runtime, else `node` on PATH."""
    try:
        root = files("nodejs_wheel")
    except ModuleNotFoundError:
        found = shutil.which("node")
        if not found:
            raise RuntimeError("Install khr3[node] or Node.js 22+ to compile GLBs") from None
        return found
    return str(root / "node.exe" if os.name == "nt" else root / "bin" / "node")


def cache_root(version: str = SCHEMA_VERSION) -> Path:
    """Where `python -m khr3 install` puts @khr3/cad for this package version."""
    if os.name == "nt":
        base = Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData" / "Local")
    else:
        base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    return base / "khr3" / "js" / version


def _has_cad(root: Path) -> bool:
    return (root / "node_modules" / "@khr3" / "cad" / "package.json").is_file()


def _upwards(start: Path) -> Iterator[Path]:
    start = start.resolve()
    yield start
    yield from start.parents


def find_root() -> Path:
    """Return the directory whose node_modules holds the @khr3/cad that compiles documents.

    In order: $KHR3_JS_ROOT, the current directory or a parent (a JS project or the khr3
    repo), the khr3 repo this module is checked out in, then `python -m khr3 install`.
    """
    env = os.environ.get(ROOT_ENV)
    if env:
        if not _has_cad(Path(env)):
            raise RuntimeError(f"${ROOT_ENV}={env} has no node_modules/{PACKAGE}")
        return Path(env).resolve()
    for start in (Path.cwd(), Path(__file__).parent):
        for root in _upwards(start):
            if _has_cad(root):
                return root
    cached = cache_root()
    if _has_cad(cached):
        return cached
    raise RuntimeError(
        f"KHR3 compiles with the {PACKAGE} npm package, which was not found. "
        f"Run `python -m khr3 install` to install {PACKAGE}@{SCHEMA_VERSION}, "
        f"or `npm install {PACKAGE}@{SCHEMA_VERSION}` in your project, "
        f"or set ${ROOT_ENV} to a directory whose node_modules has it.")


def _npm() -> list[str]:
    try:
        root = Path(str(files("nodejs_wheel")))
    except ModuleNotFoundError:
        found = shutil.which("npm")
        if not found:
            raise RuntimeError("Install khr3[node] or npm to install @khr3/cad") from None
        return [found]
    cli = next(root.rglob("npm/bin/npm-cli.js"), None)
    if cli is None:
        raise RuntimeError("The khr3[node] runtime has no npm")
    return [node(), str(cli)]


def install(version: str = SCHEMA_VERSION, root: Path | None = None) -> Path:
    """Install @khr3/cad at `version` (and its peer dependencies) and return the directory."""
    root = Path(root) if root else cache_root(version)
    root.mkdir(parents=True, exist_ok=True)
    manifest = root / "package.json"
    if not manifest.exists():
        manifest.write_text(json.dumps({"name": "khr3-python-runtime", "private": True}) + "\n")
    subprocess.run([*_npm(), "install", "--no-audit", "--no-fund", "--save-exact",
                    f"{PACKAGE}@{version}"], cwd=root, check=True)
    return root


def compatible(found: str, wanted: str = SCHEMA_VERSION) -> bool:
    """The generated schema matches any @khr3/cad with the same major and minor version."""
    return found.split(".")[:2] == wanted.split(".")[:2]
