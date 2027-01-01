"""Bundle the workspace compiler once. The sdist carries it for offline wheel builds."""
from pathlib import Path
from shutil import copyfile, which
from subprocess import run

from setuptools import setup

target = Path("src/khr3/_compiler.mjs")
if Path("compiler.mjs").exists():
    copyfile("../../node_modules/three/LICENSE", "THREE-LICENSE")
    esbuild = which("esbuild", path=str(Path("../../node_modules/.bin").resolve()))
    if not esbuild:
        raise FileNotFoundError("Run npm ci at the KHR3 repository root before building the wheel")
    run([esbuild, "compiler.mjs", "--bundle", "--platform=node",
         "--format=esm", "--minify", f"--outfile={target}"], check=True)
elif not target.exists():
    raise FileNotFoundError("Missing the KHR3 compiler")
setup()
