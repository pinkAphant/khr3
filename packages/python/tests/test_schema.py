import json
import shutil
import subprocess
import unittest
from pathlib import Path
from typing import get_args, get_type_hints

from khr3 import _schema as schema


class SchemaTests(unittest.TestCase):
    def test_release_version(self):
        root = Path(__file__).resolve().parents[3]
        self.assertEqual(schema.SCHEMA_VERSION, json.loads((root / "package.json").read_text())["version"])

    def test_inertia_types(self):
        motion = get_type_hints(schema.KhrMotion)
        self.assertEqual(motion["mass"], float)
        self.assertEqual(motion["inertiaDiagonal"], schema.Vec3Tuple)
        self.assertEqual(motion["inertiaOrientation"], schema.QuatTuple)

    def test_implicit_shapes(self):
        self.assertEqual(set(schema.SHAPE_TYPES), {"box", "sphere", "capsule", "cylinder", "plane"})

    def test_generated_keys_and_references(self):
        self.assertEqual(schema.KhrCadDocument.__required_keys__, {"name", "bodies"})
        self.assertEqual(get_type_hints(schema.KhrColliderDesc)["geometry"], schema.KhrGeometryDesc)
        self.assertIn("shape", schema.KhrGeometryDesc.__optional_keys__)

    def test_solids_are_typed_per_kind(self):
        variants = get_args(schema.KhrCadSolid)
        kinds = [get_args(get_type_hints(v)["kind"])[0] for v in variants]
        self.assertEqual(tuple(kinds), schema.SOLID_KINDS)
        self.assertEqual(schema.KhrCadSolidBox.__required_keys__, {"kind", "size"})
        self.assertIn("color", schema.KhrCadSolidBox.__optional_keys__)
        self.assertEqual(get_type_hints(schema.KhrCadSolidRepeat)["solid"], schema.KhrCadSolid)
        self.assertEqual(get_type_hints(schema.KhrCadSolidProfile)["profile"], schema.SolidProfileExpr)

    def test_generated_schema_matches_typescript(self):
        root = Path(__file__).resolve().parents[3]
        script = root / "scripts" / "gen-python-schema.mjs"
        node = shutil.which("node")
        if not (script.is_file() and node and (root / "node_modules" / "typescript").is_dir()):
            self.skipTest("needs the khr3 repository with `npm ci`")
        result = subprocess.run([node, str(script), "--check"], cwd=root, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
