"""Bundle the workspace compiler once. The sdist carries it for offline wheel builds."""
from pathlib import Path
from shutil import copyfile
from subprocess import run

from setuptools import setup

target = Path("src/khr3/_compiler.mjs")
if Path("compiler.mjs").exists():
    copyfile("../../node_modules/three/LICENSE", "THREE-LICENSE")
    run(["../../node_modules/.bin/esbuild", "compiler.mjs", "--bundle", "--platform=node",
         "--format=esm", "--minify", f"--outfile={target}"], check=True)
elif not target.exists():
    raise FileNotFoundError("Missing the KHR3 compiler")
setup()
