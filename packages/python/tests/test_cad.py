import json
import struct
import unittest

from khr3 import (
    body,
    box,
    capsule,
    compile_glb,
    compile_many,
    document,
    param,
    read_glb,
    solid,
)


class CadTests(unittest.TestCase):
    def test_edited_glb(self):
        doc = document("Gate",
            body("frame", box("width", 100, 100)),
            body("leaf", box("span", 800, 20), motion={"mass": 2},
                 joint={"kind": "revolute", "parent": "frame", "rangeDeg": [0, 90]}),
            units="mm", params=[
                param("width", 1000, 500, 2000, unit="mm"),
                param("span", 960, 460, 1960, unit="mm", expression="width - 40"),
            ])
        first = read_glb(compile_glb(doc, {"width": 1200}))
        self.assertEqual(first["document"], doc)
        self.assertEqual(first["overrides"], {"width": 1200})
        self.assertEqual(first["values"]["span"], 1160)
        again = read_glb(compile_glb(first["document"], {"width": 1500}))
        self.assertEqual(again["values"]["span"], 1460)

    def test_type_and_unit_errors(self):
        with self.assertRaisesRegex(ValueError, "Unknown CAD solid"):
            solid("not-a-solid")
        with self.assertRaisesRegex(ValueError, "Unknown CAD parameter"):
            compile_glb(document("Seat", body("seat", box(1, 1, 1))), {"bad": 1})
        with self.assertRaises(ValueError):
            compile_glb(document("Crate", body("base", box("mass", 1, 1)),
                                 params=[param("mass", 12, 1, 40, unit="kg")]))

    def test_invalid_glb(self):
        for data in [b"glTF", bytes(32), b"glTF\x02\0\0\0\x16\0\0\0\x02\0\0\0JSON{}"]:
            with self.assertRaises(ValueError):
                read_glb(data)

    def test_streaming_batch(self):
        seen = []
        def assets():
            for name in ("椅子", "Door"):
                seen.append(name)
                yield document(name, body("base", box(1, 2, 3)))

        stream = compile_many(assets())
        self.assertEqual(read_glb(next(stream))["document"]["name"], "椅子")
        self.assertEqual(seen, ["椅子"])
        self.assertEqual(read_glb(next(stream))["document"]["name"], "Door")
        self.assertEqual(list(stream), [])

    def test_bad_input_cannot_silently_drop_geometry(self):
        bad = solid("repeat", mode="linear", count=2, solid={"kind": "boox"})
        with self.assertRaisesRegex(ValueError, "Unknown CAD solid"):
            compile_glb(document("Broken", body("base", bad)))
        with self.assertRaisesRegex(ValueError, "Document 1 .*Empty"):
            list(compile_many([document("OK", body("box", box(1, 1, 1))), document("Empty")]))

    def test_implicit_capsule_geometry(self):
        for top in (250, 389, 0):
            shape = capsule(549.8, radius_bottom=389, radius_top=top)
            data = compile_glb(document("Wobby", body("Base", shape), units="mm"))
            length, = struct.unpack_from("<I", data, 12)
            gltf = json.loads(data[20:20 + length])
            physics = "KHR_physics_rigid_bodies"
            geometry, = [n["extensions"][physics]["collider"]["geometry"] for n in gltf["nodes"]
                         if "collider" in n.get("extensions", {}).get(physics, {})]
            self.assertEqual(geometry, {"shape": 0})
            encoded, = gltf["extensions"]["KHR_implicit_shapes"]["shapes"]
            self.assertEqual(encoded["type"], "capsule")
            self.assertAlmostEqual(encoded["capsule"]["height"], 0.5498)
            self.assertAlmostEqual(encoded["capsule"]["radiusBottom"], 0.389)
            self.assertAlmostEqual(encoded["capsule"]["radiusTop"], top / 1000)
