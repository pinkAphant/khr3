"""Supervised multimodal LoRA. Run from Kaggle or a local CUDA machine."""
from __future__ import annotations

from pathlib import Path
from typing import Any
import os, json, random, collections

BASE_MODEL = 'Qwen/Qwen3.5-2B'
BASE_REVISION = '15852e8c16360a2fea060d615a32b45270f8a8fc'
CHAT_TEMPLATE: dict[str, Any] = dict(tokenize=True, return_dict=True, return_tensors='pt', enable_thinking=False)
LORA_TARGETS = ('.*language_model\\.layers\\.\\d+\\.'
                '(self_attn\\.(q|k|v|o)_proj|'
                'linear_attn\\.(in_proj_qkv|in_proj_z|in_proj_a|in_proj_b|out_proj)|'
                'mlp\\.(up|down|gate)_proj)')

TASKS = {'c12': 'Return a kolmo.c12-layout v1 JSON document.',
 'c12_insert': 'Return a C12 kit binding as JSON with frame and insert filenames, kind, position in meters and yawStep. Keep the structural GLB separate.',
 'c12_skin': 'Return the C12 skin plan as JSON, including materials, palette and piece templates.',
 'c12_sand3d': 'Author a Sand3D 1.7 Python building piece in integer millimeters. Return Python only.',
 'edit': 'Apply the edit and return the complete Kolmo recipe as JSON.',
 'jamit_cad': 'Return compact KHR3 0.43.0 constructor Python only. Do not import modules, '
              'call the compiler, or wrap the program in markdown. Constructors body, box, '
              'capsule, document, param and solid are already in scope, along with range, abs, '
              'min, max, sin, cos, sqrt, radians, pi and tau. Use assignments, for loops, list '
              'comprehensions, append, literals and arithmetic. Create named parts with '
              'real-scale dimensions in meters, +Y up, front +Z and floor Y=0. End with '
              'cad = document("Name", *bodies).',
 'physics': 'Return JSON counts for meshes and colliders.',
 'python': 'Return Python using khr3 0.43.0. Define doc in SI meters and glb = '
           'compile_glb(doc).',
 'recipe': 'Produce an editable Kolmo asset recipe as JSON.',
 'sculpt': 'Return a Kolmo additive terrain stroke as JSON.',
 'vision_python': 'Return executable khr3 Python matching the rendered asset in SI meters. Define doc and glb = compile_glb(doc).',
 'vision': 'Identify the Kolmo drawing and return an editable JSON recipe.',
 'world': 'Return a Kolmo world recipe as JSON.'}


def load(root: Path, split: str) -> list[dict[str, Any]]:
    with (root / (split + '.jsonl')).open(encoding='utf8') as f:
        return [json.loads(l) for l in f]

def hub_id() -> str:
    return os.environ.get('BASE_MODEL', BASE_MODEL)

def hub_kwargs(model_id: str | None = None) -> dict[str, str]:
    model_id = hub_id() if model_id is None else model_id
    if Path(model_id).exists():
        return {}
    return {'revision': os.environ.get('BASE_REVISION', BASE_REVISION)}

def messages(root: Path | None, r: dict[str, Any]) -> list[dict[str, Any]]:
    content: list[dict[str, Any]] = []
    if r['photo']:
        from PIL import Image  # type: ignore[import-not-found]
        assert root is not None
        with Image.open(root / r['photo']) as im:
            content.append({'type': 'image', 'image': im.convert('RGB')})
    content.append({'type': 'text', 'text': r['prompt']})
    return [{'role': 'system', 'content': [{'type': 'text', 'text': TASKS[r['task']]}]}, {'role': 'user', 'content': content}]

def prompt_messages(task: str, prompt: str) -> list[dict[str, Any]]:
    return messages(None, {'task': task, 'prompt': prompt, 'photo': None})

def apply_chat(processor: Any, conversation: list[dict[str, Any]], add_generation_prompt: bool) -> Any:
    return processor.apply_chat_template(conversation, add_generation_prompt=add_generation_prompt, **CHAT_TEMPLATE)

def load_processor_and_model(dtype: Any, device: str | None = None, device_map: dict[str, int] | None = None) -> tuple[Any, Any, str]:
    import transformers as tf  # type: ignore[import-not-found]
    model_id = hub_id()
    kw = hub_kwargs(model_id)
    processor = tf.AutoProcessor.from_pretrained(model_id, **kw)
    cls = getattr(tf, 'AutoModelForMultimodalLM', None) or tf.AutoModelForImageTextToText
    load_kw: dict[str, Any] = dict(dtype=dtype, attn_implementation='sdpa', **kw)
    if device_map is not None:
        load_kw['device_map'] = device_map
    model = cls.from_pretrained(model_id, **load_kw)
    if device is not None:
        model = model.to(device)
    return processor, model, model_id

def lora_config() -> Any:
    from peft import LoraConfig  # type: ignore[import-not-found]
    return LoraConfig(task_type='CAUSAL_LM', r=16, lora_alpha=32, lora_dropout=0.05, target_modules=LORA_TARGETS)

def train(root: Path, steps_limit: int) -> None:
    import torch  # type: ignore[import-not-found]
    from peft import get_peft_model
    if not torch.cuda.is_available():
        raise RuntimeError('Enable GPU acceleration')
    torch.manual_seed(97)
    dtype = torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    processor, model, model_id = load_processor_and_model(dtype, device_map={'': 0})
    model = get_peft_model(model, lora_config())
    model.gradient_checkpointing_enable(gradient_checkpointing_kwargs={'use_reentrant': False})
    model.print_trainable_parameters()
    trainable = [p for p in model.parameters() if p.requires_grad]
    for p in trainable:
        p.data = p.data.float()
    opt = torch.optim.AdamW(trainable, lr=5e-05)
    scaler = torch.amp.GradScaler('cuda', enabled=dtype == torch.float16)
    skipped: collections.Counter[str] = collections.Counter()

    def encode(r: dict[str, Any]) -> Any:
        m = messages(root, r)
        prefix = apply_chat(processor, m, True)['input_ids']
        m.append({'role': 'assistant', 'content': [{'type': 'text', 'text': r['target']}]})
        b = apply_chat(processor, m, False)
        n = prefix.shape[1]
        if not torch.equal(prefix, b['input_ids'][:, :n]):
            raise ValueError('Prompt token boundary mismatch. Check the installed Qwen chat template.')
        if b['input_ids'].shape[1] > int(os.getenv('MAX_LENGTH', '3072')):
            skipped[r['task']] += 1
            return None
        b['labels'] = b['input_ids'].clone()
        b['labels'][:, :n] = -100
        assert (b['labels'] != -100).any()
        return b.to('cuda')

    def objective(batch: Any) -> Any:
        with torch.autocast('cuda', dtype=dtype):
            loss = model(**batch, use_cache=False).loss
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite loss')
        return loss
    valid = load(root, 'valid')
    validation_tasks = {r['task'] for r in valid}

    @torch.no_grad()  # type: ignore[untyped-decorator]
    def evaluate() -> dict[str, float]:
        model.eval()
        result: dict[str, float] = {}
        for r in valid:
            if r['task'] in result:
                continue
            b = encode(r)
            if b is not None:
                result[r['task']] = float(objective(b).item())
            if len(result) == len(validation_tasks):
                break
        model.train()
        return result
    report: dict[str, Any] = {'base': model_id, 'revision': hub_kwargs(model_id).get('revision'), 'pilot_loss_before': evaluate()}
    rows = load(root, 'train')
    random.Random(97).shuffle(rows)
    seen: collections.Counter[str] = collections.Counter()
    count = steps = 0
    for r in rows:
        b = encode(r)
        if b is None:
            continue
        loss = objective(b)
        scaler.scale(loss / 4).backward()
        seen[r['task']] += 1
        count += 1
        if count % 4:
            continue
        scaler.unscale_(opt)
        torch.nn.utils.clip_grad_norm_(trainable, 1.0)
        scale = scaler.get_scale()
        scaler.step(opt)
        scaler.update()
        opt.zero_grad(set_to_none=True)
        if scaler.get_scale() < scale:
            continue
        steps += 1
        print('step', steps, 'last example loss', loss.item(), flush=True)
        if steps % 100 == 0:
            model.save_pretrained('kolmo-checkpoint')
        if steps >= steps_limit:
            break
    if not steps:
        raise RuntimeError('No optimizer steps')
    report.update(steps=steps, examples=dict(seen), overlength=dict(skipped), pilot_loss_after=evaluate())
    model.save_pretrained('kolmo-adapter')
    processor.save_pretrained('kolmo-adapter')
    Path('kolmo-adapter/run.json').write_text(json.dumps(report, indent=2))
    print(report)

def check_jamit_cad(target: str, split: str, index: int) -> None:
    import ast
    tree = ast.parse(target)
    for node in ast.walk(tree):
        if isinstance(node, (ast.Import, ast.ImportFrom)):
            raise ValueError(f'jamit_cad target imports a module in {split} row {index}')
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id in (
                'compile_glb', 'compile_many', 'read_glb'):
            raise ValueError(f'jamit_cad target calls the compiler in {split} row {index}')
    last = tree.body[-1] if tree.body else None
    if not (isinstance(last, ast.Assign) and len(last.targets) == 1
            and isinstance(last.targets[0], ast.Name) and last.targets[0].id == 'cad'
            and isinstance(last.value, ast.Call) and isinstance(last.value.func, ast.Name)
            and last.value.func.id == 'document'):
        raise ValueError(f'jamit_cad target must end with cad = document(...) in {split} row {index}')

def check(root: Path) -> dict[str, Any]:
    """Validate the two splits and their references without loading model weights."""
    import ast
    result: dict[str, Any] = {}
    groups: set[str] = set()
    for split in ('train', 'valid'):
        rows = load(root, split)
        if not rows:
            raise ValueError(f'Empty split: {split}')
        current: set[str] = set()
        counts: collections.Counter[str] = collections.Counter()
        for i, row in enumerate(rows, 1):
            task = row['task']
            if task not in TASKS or row['split'] != split or not row['prompt'].strip():
                raise ValueError(f'Invalid task, split or prompt in {split} row {i}')
            if bool(row['photo']) != (task in ('vision','vision_python')):
                raise ValueError(f'Invalid photo field in {split} row {i}')
            if row['photo']:
                path = (root / row['photo']).resolve()
                if not path.is_relative_to(root.resolve()) or not path.is_file():
                    raise ValueError(f'Invalid photo path in {split} row {i}')
            if task in ('python', 'vision_python', 'c12_sand3d'):
                ast.parse(row['target'])
            elif task == 'jamit_cad':
                check_jamit_cad(row['target'], split, i)
            elif task == 'c12_insert':
                binding = json.loads(row['target'])
                if binding['frame'] == binding['insert']:
                    raise ValueError('An insert must use a separate GLB')
                for field in ('frame', 'insert'):
                    name = binding[field]
                    if Path(name).name != name or not (root / 'kit' / name).is_file():
                        raise ValueError(f'Invalid kit asset: {name}')
            else:
                json.loads(row['target'])
            current.add(row['group'])
            counts[task] += 1
        if groups & current:
            raise ValueError('Groups overlap across training and validation')
        groups.update(current)
        result[split] = {'rows': len(rows), 'tasks': dict(counts)}
    return result


def _mps_memory() -> dict[str, int]:
    import torch
    torch.mps.synchronize()
    return {'allocated_bytes': int(torch.mps.current_allocated_memory()),
            'driver_bytes': int(torch.mps.driver_allocated_memory())}


def _generate(model: Any, processor: Any, prompt: str, max_new_tokens: int) -> dict[str, Any]:
    import time
    import torch
    encoded = apply_chat(processor, prompt_messages('jamit_cad', prompt), True)
    encoded = {k: v.to(model.device) if hasattr(v, 'to') else v for k, v in encoded.items()}
    torch.mps.synchronize()
    started = time.perf_counter()
    with torch.no_grad():
        first = model.generate(**encoded, max_new_tokens=1, do_sample=False)
    torch.mps.synchronize()
    first_token_s = time.perf_counter() - started
    torch.mps.synchronize()
    started = time.perf_counter()
    with torch.no_grad():
        output = model.generate(**encoded, max_new_tokens=max_new_tokens, do_sample=False)
    torch.mps.synchronize()
    completion_s = time.perf_counter() - started
    prompt_len = encoded['input_ids'].shape[1]
    text = processor.decode(output[0, prompt_len:], skip_special_tokens=True)
    return {'first_token_s': first_token_s, 'completion_s': completion_s,
            'new_tokens': int(output.shape[1] - prompt_len), 'text': text,
            'memory': _mps_memory(),
            'first_token_id': int(first[0, -1])}


def probe(out: Path, prompt: str, max_new_tokens: int) -> dict[str, Any]:
    """Load the pinned base on MPS, then save and reload a temporary untrained adapter."""
    import gc, tempfile, time
    import torch
    from peft import PeftModel, get_peft_model
    if not torch.backends.mps.is_available():
        raise RuntimeError('PyTorch MPS is required for the Mac probe')
    out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(97)
    dtype = torch.bfloat16
    load_started = time.perf_counter()
    processor, model, model_id = load_processor_and_model(dtype, device='mps')
    model.eval()
    torch.mps.synchronize()
    load_s = time.perf_counter() - load_started
    loaded = _mps_memory()
    base_gen = _generate(model, processor, prompt, max_new_tokens)
    peak = dict(base_gen['memory'])
    model = get_peft_model(model, lora_config())
    trainable = sum(p.numel() for p in model.parameters() if p.requires_grad)
    if not trainable:
        raise RuntimeError('LoRA attached to no trainable parameters')
    adapter_dir = Path(tempfile.mkdtemp(prefix='jamit-adapter-', dir=out))
    model.save_pretrained(str(adapter_dir))
    processor.save_pretrained(str(adapter_dir))
    del model
    gc.collect()
    torch.mps.empty_cache()
    _, base_model, _ = load_processor_and_model(dtype, device='mps')
    reloaded = PeftModel.from_pretrained(base_model, str(adapter_dir))
    reloaded.to('mps')
    reloaded.eval()
    adapted = _generate(reloaded, processor, prompt, max_new_tokens)
    peak['allocated_bytes'] = max(peak['allocated_bytes'], adapted['memory']['allocated_bytes'], loaded['allocated_bytes'])
    peak['driver_bytes'] = max(peak['driver_bytes'], adapted['memory']['driver_bytes'], loaded['driver_bytes'])
    report = {
        'model': model_id,
        'revision': hub_kwargs(model_id).get('revision'),
        'device': 'mps',
        'dtype': str(dtype).replace('torch.', ''),
        'instruction': TASKS['jamit_cad'],
        'enable_thinking': False,
        'prompt': prompt,
        'load_s': load_s,
        'load_memory': loaded,
        'base_generation': base_gen,
        'adapter_dir': str(adapter_dir),
        'trainable_parameters': int(trainable),
        'reload_generation': adapted,
        'reload_matches_base': adapted['text'] == base_gen['text'],
        'peak_memory': peak,
        'time_to_first_token_s': base_gen['first_token_s'],
        'time_to_completion_s': base_gen['completion_s'],
    }
    (out / 'probe.json').write_text(json.dumps(report, indent=2))
    print(json.dumps({k: report[k] for k in report if k not in ('base_generation', 'reload_generation')}, indent=2))
    print('base_text:', base_gen['text'])
    print('reload_text:', adapted['text'])
    return report


def main() -> None:
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=os.getenv('KOLMO_DATA', 'training/data'))
    parser.add_argument('--steps', type=int, default=32)
    parser.add_argument('--check', action='store_true', help='Validate only. No GPU or model required.')
    parser.add_argument('--probe', action='store_true', help='Measure the pinned base on Apple MPS. No training data required.')
    parser.add_argument('--probe-out', type=Path, default=Path('jamit-probe'))
    parser.add_argument('--probe-prompt', default='A 0.4 m wooden cube sitting on the floor.')
    parser.add_argument('--probe-tokens', type=int, default=256)
    args = parser.parse_args()
    if args.probe:
        probe(args.probe_out, args.probe_prompt, args.probe_tokens)
        return
    if args.steps < 1:
        parser.error('--steps must be positive')
    if not (args.data / 'train.jsonl').is_file():
        parser.error('Pass --data pointing to the extracted Kolmo training directory')
    print(json.dumps(check(args.data), indent=2))
    if not args.check:
        train(args.data, args.steps)


if __name__ == '__main__':
    main()
