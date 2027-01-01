import tempfile
import unittest
from pathlib import Path
from unittest import mock

from khr3 import _js, body, box, compile_glb, document


def fake_runtime(root: Path) -> None:
    """A runtime directory whose @khr3/core is nested under @khr3/cad, as npm does when it cannot hoist."""
    cad = root / "node_modules" / "@khr3" / "cad"
    cad.mkdir(parents=True)
    (cad / "package.json").write_text('{"name": "@khr3/cad", "version": "9.9.9", "type": "module", '
                                      '"exports": {".": "./index.js", "./package.json": "./package.json"}}')
    (cad / "index.js").write_text('export function compileCadDocument() { throw Error("fake compiler ran"); }\n')
    core = cad / "node_modules" / "@khr3" / "core"
    core.mkdir(parents=True)
    (core / "package.json").write_text('{"name": "@khr3/core", "type": "module", "exports": '
                                       '{"./glb": {"import": "./x.js"}, "./bundle": "./x.js"}}')
    (core / "x.js").write_text("export const validateKhrGlb = null, disposeSceneResources = null;\n")


class JsRuntimeTests(unittest.TestCase):
    def test_installed_runtime_is_used_without_reinstalling(self):
        with tempfile.TemporaryDirectory() as tmp, \
                mock.patch.object(_js, "runtime_dir", return_value=Path(tmp)), \
                mock.patch.object(_js, "install", side_effect=AssertionError("reinstalled")):
            fake_runtime(Path(tmp))
            self.assertEqual(_js.ensure(), Path(tmp))

    def test_core_nested_under_cad_is_found(self):
        with tempfile.TemporaryDirectory() as tmp, \
                mock.patch.object(_js, "runtime_dir", return_value=Path(tmp)):
            fake_runtime(Path(tmp))
            with self.assertRaisesRegex(ValueError, "fake compiler ran"):
                compile_glb(document("Crate", body("base", box(1, 1, 1))))

    def test_missing_runtime_installs_latest(self):
        with tempfile.TemporaryDirectory() as tmp, \
                mock.patch.object(_js, "runtime_dir", return_value=Path(tmp)), \
                mock.patch.object(_js, "_npm", return_value=["npm"]), \
                mock.patch.object(_js.subprocess, "run") as run:
            self.assertEqual(_js.ensure(), Path(tmp))
            args, kwargs = run.call_args
            self.assertEqual(args[0][-1], "@khr3/cad@latest")
            self.assertEqual(kwargs["cwd"], Path(tmp))
