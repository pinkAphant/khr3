import json
import unittest
from pathlib import Path
from typing import get_type_hints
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
