"""Build a private C12 extension from the original archive and local Sand3D records."""
import ast
import json
import random
import sys
import zipfile
from pathlib import Path

here = Path(__file__).resolve().parent
root = here / "c12-data"
aux = Path(sys.argv[1])
def read(file):
    with file.open(encoding="utf8") as f:
        return [json.loads(line) for line in f]

rows = read(root / "openings.jsonl")
plans = read(aux / "aux-c12_set_planner.jsonl")
skins = sorted([json.loads(item["messages"][-1]["content"])["skin"] for item in plans], key=len, reverse=True)
held = set(random.Random(97).sample(sorted(skins), 6))
for task, records in [("c12_skin",plans),("c12_sand3d",read(aux / "aux-c12_stage2_both_layouts.jsonl"))]:
    for record in records:
        messages = record["messages"]
        prompt, target = [m["content"] for m in messages[-2:]]
        if task == "c12_skin":
            skin = json.loads(target)["skin"]
        else:
            piece = prompt.split("`")[1]
            skin = next(k for k in skins if piece.startswith("c12_"+k+"_"))
            target = target.strip().removeprefix("```python").removesuffix("```").strip()
            ast.parse(target)
        rows.append(dict(task=task, prompt=prompt, target=target, group="skin/"+skin,
                         split="valid" if skin in held else "train", photo=None))
with zipfile.ZipFile(here / "kolmo-kaggle.zip") as z:
    for filename in z.namelist():
        if filename.startswith("views/") or filename=="catalog.json":
            z.extract(filename,root)
    for split in ["train","valid"]:
        merged = [json.loads(line) for line in z.read(split+".jsonl").splitlines()]
        merged.extend(r for r in rows if r["split"]==split)
        random.Random(97).shuffle(merged)
        with (root/(split+".jsonl")).open("w",encoding="utf8") as f:
            for row in merged:
                print(json.dumps(row,ensure_ascii=False,separators=(",",":")),file=f)
        print(split,len(merged))
notebook=json.loads((here/"Kolmo.ipynb").read_text())
notebook["cells"][0]["source"]=["# Kolmo C12 authoring\nAttach the extracted kolmo-c12-kaggle.zip privately and enable a GPU and Internet. The default 32 optimizer steps are a smoke test. Long programs are skipped and counted. Sand3D code targets are parsed only.\n"]
notebook["cells"][-1]["source"][-1]="import sys\nsys.argv = [str(scripts[0]), '--steps', os.environ['STEPS']]\nrunpy.run_path(str(scripts[0]),run_name='__main__')"
(here/"Kolmo-C12.ipynb").write_text(json.dumps(notebook,indent=2))
with zipfile.ZipFile(here/"kolmo-c12-kaggle.zip","w",8) as z:
    for p in sorted(root.rglob("*")):
        if p.is_file() and (p.parent.name in ("views","kit") or p.name in ("train.jsonl","valid.jsonl","catalog.json")):
            z.write(p,p.relative_to(root))
    z.write(here/"Kolmo-C12.ipynb","Kolmo-C12.ipynb")
    z.write(here.parent/"src/khr3/train.py","train_kolmo.py")
with zipfile.ZipFile(here/"kolmo-c12-kaggle.zip") as z:
    assert z.testzip() is None
    print(len(z.namelist()),sum(x.file_size for x in z.infolist()),Path(z.filename).stat().st_size)
