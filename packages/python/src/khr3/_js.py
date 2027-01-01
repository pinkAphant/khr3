"""Node.js and the latest @khr3/cad, which compiles documents."""
from __future__ import annotations

import json
import os
import shutil
import subprocess
from importlib.resources import files
from pathlib import Path

PACKAGE = "@khr3/cad"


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


def runtime_dir() -> Path:
    """The one directory khr3 installs @khr3/cad into and compiles from."""
    if os.name == "nt":
        base = Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData" / "Local")
    else:
        base = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    return base / "khr3" / "js"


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


def install() -> Path:
    """Install or update to the latest @khr3/cad and return the runtime directory."""
    root = runtime_dir()
    root.mkdir(parents=True, exist_ok=True)
    manifest = root / "package.json"
    if not manifest.exists():
        manifest.write_text(json.dumps({"name": "khr3-python-runtime", "private": True}) + "\n")
    subprocess.run([*_npm(), "install", "--no-audit", "--no-fund", f"{PACKAGE}@latest"],
                   cwd=root, check=True)
    return root


def ensure() -> Path:
    """Return the runtime directory, installing the latest @khr3/cad there on first use."""
    root = runtime_dir()
    if (root / "node_modules" / "@khr3" / "cad" / "package.json").is_file():
        return root
    return install()
