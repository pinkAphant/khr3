# khr3

Author parametric CAD in Python. A document is a JSON-compatible dictionary.
Authoring and reading embedded documents use Python 3.11+ alone. GLB export
runs the latest [@khr3/cad](https://github.com/pinkAphant/khr3/tree/main/packages/cad)
npm package on Node.js 22+; the wheel carries no copy of the compiler. Install
the optional `khr3[node]` extra for a Python-managed Node 24 runtime, or use
`khr3` with Node and npm on PATH. The first compile installs the latest
@khr3/cad into the user cache and compiles from there.

```sh
python -m khr3 install   # update to the latest @khr3/cad
python -m khr3 where     # the directory @khr3/cad runs from
```

```python
from pathlib import Path
from khr3 import body, box, compile_glb, document, param, read_glb

bench = document("Bench",
    body("Seat", box("width", 40, 360, at=[0, 440, 0], color="#a67848"),
         *(box(60, 420, 320, at=[x, 210, 0]) for x in ("60-width/2", "width/2-60"))),
    units="mm", params=[param("width", 1200, 600, 2400, unit="mm")])

data = compile_glb(bench, {"width": 1600})
Path("bench.glb").write_bytes(data)
assert read_glb(data)["values"]["width"] == 1600
```

## Tapered capsules and batch export

Pass the distance between sphere centres and the bottom and top radii.
The [KHR_implicit_shapes draft](https://github.com/KhronosGroup/glTF/pull/2370)
encodes both radii on a single capsule. KHR3 mounts unequal radii as a native
Rapier tapered capsule.

```python
from pathlib import Path
from khr3 import body, capsule, compile_many, document

def wobby(top):
    part = capsule(549.8, radius_bottom=389, radius_top=top)
    return document("Wobby", body("Base", part, motion="dynamic", density=1), units="mm")

for i, data in enumerate(compile_many(wobby(r) for r in (250, 300, 389))):
    Path(f"wobby-{i}.glb").write_bytes(data)
```

`compile_many` consumes one drawing at a time, in order, using one compiler
process. Errors include the zero-based drawing index and name.

Use `solid("cylinder", height=200, radiusBottom=30)` for other solid types.
Field names, measurements, expressions, joints and handles follow
[@khr3/cad](https://github.com/pinkAphant/khr3/tree/main/packages/cad).
`read_glb` returns the full scene `khrCad` record. When rebuilding an edited
asset, pass its `document` and `overrides` to preserve derived parameters.
Compilation creates a new GLB from CAD. External glTF animations and textures
are outside the document.

To build from the repository root run `npm ci`, `npm run build` and
`python -m build packages/python`.

## Kolmo training

The optional trainer uses Python and Qwen3.5-2B at revision `15852e8c16360a2fea060d615a32b45270f8a8fc`. The CAD compiler does not require the training dependencies.
Run these commands from packages/python with the private Kolmo archive extracted into training/data.

    python -m khr3.train --data training/data --check
    python -m pip install ".[train]"
The trainer extra includes torchvision, which the Qwen3.5 processor requires.
    python -m khr3.train --data training/data --steps 32
    python -m khr3.train --probe --probe-out jamit-probe

The first command checks split groups, references and target syntax offline. Training requires CUDA and access to the model or a cached snapshot. Set BASE_MODEL to a local checkpoint directory to use it. Hub loads pin `BASE_REVISION` unless that variable is overridden. Training and Jamit CAD inference share `TASKS`, `CHAT_TEMPLATE` with `enable_thinking=False`, and the pinned revision. The `jamit_cad` task returns compact KHR3 0.43.0 constructor Python ending in `cad = document(...)`, without imports or compiler calls. Existing Kolmo tasks are unchanged. The default run is a 32-step pilot with one diagnostic loss sample per task. It writes kolmo-adapter in the working directory. Use a new working directory for separate experiments. `--probe` loads the pinned base on Apple MPS, measures first-token and completion time, and checks save/reload of a temporary untrained adapter.

For Kaggle, import training/Kolmo.ipynb and attach the extracted archive as private input. The dataset and model weights are separate from the published wheel.
