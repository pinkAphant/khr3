"""Supervised multimodal LoRA. Run from Kaggle or a local CUDA machine."""
from pathlib import Path
import os, json, random, collections

TASKS = {'c12': 'Return a kolmo.c12-layout v1 JSON document.',
 'c12_insert': 'Return a C12 kit binding as JSON with frame and insert filenames, kind, position in meters and yawStep. Keep the structural GLB separate.',
 'c12_skin': 'Return the C12 skin plan as JSON, including materials, palette and piece templates.',
 'c12_sand3d': 'Author a Sand3D 1.7 Python building piece in integer millimeters. Return Python only.',
 'edit': 'Apply the edit and return the complete Kolmo recipe as JSON.',
 'physics': 'Return JSON counts for meshes and colliders.',
 'python': 'Return Python using khr3 0.43.0. Define doc in SI meters and glb = '
           'compile_glb(doc).',
 'recipe': 'Produce an editable Kolmo asset recipe as JSON.',
 'sculpt': 'Return a Kolmo additive terrain stroke as JSON.',
 'vision': 'Identify the Kolmo drawing and return an editable JSON recipe.',
 'world': 'Return a Kolmo world recipe as JSON.'}


def load(root, split):
    with (root / (split + '.jsonl')).open(encoding='utf8') as f:
        return [json.loads(l) for l in f]

def messages(root, r):
    content = []
    if r['photo']:
        from PIL import Image
        with Image.open(root / r['photo']) as im:
            content.append({'type': 'image', 'image': im.convert('RGB')})
    content.append({'type': 'text', 'text': r['prompt']})
    return [{'role': 'system', 'content': [{'type': 'text', 'text': TASKS[r['task']]}]}, {'role': 'user', 'content': content}]

def train(root, steps_limit):
    import torch, transformers as tf
    from peft import LoraConfig, get_peft_model
    if not torch.cuda.is_available():
        raise RuntimeError('Enable GPU acceleration')
    model_id = os.environ.get('BASE_MODEL', 'Qwen/Qwen3.5-2B')
    torch.manual_seed(97)
    dtype = torch.bfloat16 if torch.cuda.is_bf16_supported() else torch.float16
    processor = tf.AutoProcessor.from_pretrained(model_id)
    cls = getattr(tf, 'AutoModelForMultimodalLM', None) or tf.AutoModelForImageTextToText
    model = cls.from_pretrained(model_id, dtype=dtype, device_map={'': 0}, attn_implementation='sdpa')
    model = get_peft_model(model, LoraConfig(task_type='CAUSAL_LM', r=16, lora_alpha=32, lora_dropout=0.05, target_modules='.*language_model\\.layers\\.\\d+\\.(self_attn\\.(q|k|v|o)_proj|mlp\\.(up|down|gate)_proj)'))
    model.gradient_checkpointing_enable(gradient_checkpointing_kwargs={'use_reentrant': False})
    model.print_trainable_parameters()
    trainable = [p for p in model.parameters() if p.requires_grad]
    for p in trainable:
        p.data = p.data.float()
    opt = torch.optim.AdamW(trainable, lr=5e-05)
    scaler = torch.amp.GradScaler('cuda', enabled=dtype == torch.float16)
    skipped = collections.Counter()

    def encode(r):
        m = messages(root, r)
        kw = dict(tokenize=True, return_dict=True, return_tensors='pt', enable_thinking=False)
        prefix = processor.apply_chat_template(m, add_generation_prompt=True, **kw)['input_ids']
        m.append({'role': 'assistant', 'content': [{'type': 'text', 'text': r['target']}]})
        b = processor.apply_chat_template(m, add_generation_prompt=False, **kw)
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

    def objective(batch):
        with torch.autocast('cuda', dtype=dtype):
            loss = model(**batch, use_cache=False).loss
        if not torch.isfinite(loss):
            raise ValueError('Nonfinite loss')
        return loss
    valid = load(root, 'valid')

    @torch.no_grad()
    def evaluate():
        model.eval()
        result = {}
        for r in valid:
            if r['task'] in result:
                continue
            b = encode(r)
            if b is not None:
                result[r['task']] = objective(b).item()
            if len(result) == len(TASKS):
                break
        model.train()
        return result
    report = {'base': model_id, 'pilot_loss_before': evaluate()}
    train = load(root, 'train')
    random.Random(97).shuffle(train)
    seen = collections.Counter()
    count = steps = 0
    for r in train:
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

def check(root: Path) -> dict:
    """Validate the two splits and their references without loading model weights."""
    import ast
    result = {}
    groups = set()
    for split in ('train', 'valid'):
        rows = load(root, split)
        if not rows:
            raise ValueError(f'Empty split: {split}')
        current = set()
        counts = collections.Counter()
        for i, row in enumerate(rows, 1):
            task = row['task']
            if task not in TASKS or row['split'] != split or not row['prompt'].strip():
                raise ValueError(f'Invalid task, split or prompt in {split} row {i}')
            if bool(row['photo']) != (task == 'vision'):
                raise ValueError(f'Invalid photo field in {split} row {i}')
            if row['photo']:
                path = (root / row['photo']).resolve()
                if not path.is_relative_to(root.resolve()) or not path.is_file():
                    raise ValueError(f'Invalid photo path in {split} row {i}')
            if task in ('python', 'c12_sand3d'):
                ast.parse(row['target'])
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


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=os.getenv('KOLMO_DATA', 'training/data'))
    parser.add_argument('--steps', type=int, default=32)
    parser.add_argument('--check', action='store_true', help='Validate only. No GPU or model required.')
    args = parser.parse_args()
    if args.steps < 1:
        parser.error('--steps must be positive')
    if not (args.data / 'train.jsonl').is_file():
        parser.error('Pass --data pointing to the extracted Kolmo training directory')
    print(json.dumps(check(args.data), indent=2))
    if not args.check:
        train(args.data, args.steps)


if __name__ == '__main__':
    main()
