import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from khr3 import _js, body, box, compile_glb, document


class JsRuntimeTests(unittest.TestCase):
    def test_compatible_versions(self):
        self.assertTrue(_js.compatible("0.43.0", "0.43.0"))
        self.assertTrue(_js.compatible("0.43.7", "0.43.0"))
        self.assertFalse(_js.compatible("0.42.9", "0.43.0"))
        self.assertFalse(_js.compatible("1.43.0", "0.43.0"))

    def test_root_override_must_hold_khr3_cad(self):
        with tempfile.TemporaryDirectory() as empty, mock.patch.dict(os.environ, {_js.ROOT_ENV: empty}):
            with self.assertRaisesRegex(RuntimeError, "has no node_modules/@khr3/cad"):
                _js.find_root()

    def test_mismatched_khr3_cad_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            cad = Path(tmp, "node_modules", "@khr3", "cad")
            cad.mkdir(parents=True)
            (cad / "package.json").write_text('{"name": "@khr3/cad", "version": "0.0.1", '
                                              '"type": "module", "exports": {".": "./index.js", '
                                              '"./package.json": "./package.json"}}')
            (cad / "index.js").write_text("export const compileCadDocument = null;\n")
            # Nested under @khr3/cad, as npm places it when it cannot hoist it.
            core = cad / "node_modules" / "@khr3" / "core"
            core.mkdir(parents=True)
            (core / "package.json").write_text('{"name": "@khr3/core", "type": "module", "exports": '
                                               '{"./glb": {"import": "./x.js"}, "./bundle": "./x.js"}}')
            (core / "x.js").write_text("export const validateKhrGlb = null, disposeSceneResources = null;\n")
            with mock.patch.dict(os.environ, {_js.ROOT_ENV: tmp}):
                with self.assertRaisesRegex(RuntimeError, "@khr3/cad 0.0.1 .* does not match"):
                    compile_glb(document("Crate", body("base", box(1, 1, 1))))
