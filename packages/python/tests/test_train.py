import json
import tempfile
import unittest
from pathlib import Path

from khr3.train import (BASE_MODEL, BASE_REVISION, CHAT_TEMPLATE, LORA_TARGETS, TASKS, check,
                        check_jamit_cad, hub_kwargs, prompt_messages)


CUBE = 'cad = document("Cube", body("Cube", box(0.4, 0.4, 0.4, at=[0, 0.2, 0])))'


class TrainContractTests(unittest.TestCase):
    def test_jamit_cad_instruction_matches_jamit_output(self):
        text = TASKS['jamit_cad']
        self.assertIn('KHR3 0.43.0', text)
        self.assertIn('cad = document("Name", *bodies)', text)
        self.assertIn('Do not import modules', text)
        self.assertIn('call the compiler', text)
        self.assertEqual(TASKS['python'],
                         'Return Python using khr3 0.43.0. Define doc in SI meters and glb = '
                         'compile_glb(doc).')
        self.assertEqual(set(TASKS), {'jamit_cad', 'physics', 'python', 'vision_python'})
        self.assertEqual(BASE_MODEL, 'Qwen/Qwen3.5-2B')
        self.assertEqual(BASE_REVISION, '15852e8c16360a2fea060d615a32b45270f8a8fc')
        self.assertIs(CHAT_TEMPLATE['enable_thinking'], False)
        self.assertEqual(hub_kwargs(BASE_MODEL), {'revision': BASE_REVISION})
        self.assertIn('linear_attn', LORA_TARGETS)
        self.assertIn('self_attn', LORA_TARGETS)
        messages = prompt_messages('jamit_cad', 'a cube')
        self.assertEqual(messages[0]['content'][0]['text'], text)
        self.assertEqual(messages[1]['content'][0]['text'], 'a cube')

    def test_jamit_cad_target_rules(self):
        check_jamit_cad(CUBE, 'train', 1)
        with self.assertRaisesRegex(ValueError, 'imports'):
            check_jamit_cad('import khr3\n' + CUBE, 'train', 1)
        with self.assertRaisesRegex(ValueError, 'compiler'):
            check_jamit_cad(CUBE + '\nglb = compile_glb(cad)', 'train', 1)
        with self.assertRaisesRegex(ValueError, 'cad = document'):
            check_jamit_cad('doc = document("Cube", body("Cube", box(1, 1, 1)))', 'train', 1)

    def test_check_accepts_jamit_cad_and_python(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            rows = {
                'train': [
                    {'task': 'jamit_cad', 'prompt': 'cube', 'target': CUBE, 'group': 'cube',
                     'split': 'train', 'photo': None},
                    {'task': 'python', 'prompt': 'legacy', 'target': 'doc = {}\nglb = compile_glb(doc)',
                     'group': 'legacy', 'split': 'train', 'photo': None},
                ],
                'valid': [
                    {'task': 'physics', 'prompt': 'asset', 'target': '{"meshes": 1}',
                     'group': 'asset', 'split': 'valid', 'photo': None},
                ],
            }
            for split, items in rows.items():
                (root / f'{split}.jsonl').write_text(
                    ''.join(json.dumps(row) + '\n' for row in items), encoding='utf8')
            result = check(root)
            self.assertEqual(result['train']['tasks']['jamit_cad'], 1)
            self.assertEqual(result['train']['tasks']['python'], 1)
            self.assertEqual(result['valid']['tasks']['physics'], 1)


if __name__ == '__main__':
    unittest.main()
