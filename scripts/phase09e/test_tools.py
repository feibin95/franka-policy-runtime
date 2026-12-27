"""Offline RPent tool dispatch tests. Scene, motion and SDK receipts are simulated."""

from base64 import b64encode
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from PIL import Image
from rpent.dashboard.events import NullDashboardEventSink
from rpent.utils.logging import init_output_dir

from scripts.phase09e.planner import SceneTools


ARGS = dict(instruction='pick up the black bowl and place it on the plate',
            evidence='黑碗和盘子都在当前桌面画面中。')


def png(color):
    data = BytesIO()
    Image.new('RGB', (8, 8), color).save(data, format='PNG')
    return data.getvalue()


class FakeScene:
    pair = False
    stopped = False

    def __init__(self, out):
        self.out = out
        self.read_id = 0
        self.frame = png('black')
        self.reads = []
        self.motions = []
        self.step = 0
        self.credit = 1

    def state(self):
        return dict(step=self.step, time_s=self.step / 20, physical=self.image_hash(),
                    queue=0, pending=0, executions=len(self.motions), recovery_left=self.credit)

    def image_hash(self):
        return sha256(self.frame).hexdigest()

    def read_frame(self):
        return self.frame

    def read(self, op, instruction):
        self.read_id += 1
        self.reads.append(op)
        if op == 'observe':
            image = self.out / f'view-{self.read_id}.png'
            image.write_bytes(self.frame)
            return dict(image=image.name, image_sha256=self.image_hash())
        folder = self.out / f'view-{self.read_id}'
        folder.mkdir()
        (folder / 'primary-now.png').write_bytes(self.frame)
        (folder / 'primary-forecast.png').write_bytes(png('white'))
        return dict(folder=folder.name, forecast=dict(prediction_steps=16, prediction_s=0.8))

    def execute(self, instruction, visible):
        self.motions.append((instruction, visible))
        self.step += 16
        self.credit -= 1
        return dict(native_success=False, steps=16, stop='call_budget')


class ToolBoundaryTest(unittest.TestCase):
    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        root = Path(scratch.name)
        init_output_dir(root / 'log')
        self.scene = FakeScene(root)
        self.tools = SceneTools(self.scene, NullDashboardEventSink())
        self.addCleanup(self.tools.close)
        self.turn = 0

    def begin(self, scope):
        self.turn += 1
        self.stream = self.scene.out / f'turn-{self.turn}.jsonl'
        self.stream.touch()
        self.tools.begin(scope, self.stream)

    def reply(self, tool, images, status='completed'):
        # Use the SDK event shape consumed by the real receipt parser.
        item = dict(type='mcpToolCall', server='rpent', tool=tool, id='fake', status=status,
                    result=dict(content=[dict(type='image', data=b64encode(i).decode()) for i in images]))
        with self.stream.open('a') as f:
            f.write(json.dumps(dict(method='item/completed', payload=dict(item=item))) + '\n')

    def observe(self, record=True):
        before = self.scene.state()
        result = self.tools.execute_tool('observe_scene', {})
        self.assertFalse(result.is_error, result.data)
        self.assertEqual(result.images, [self.scene.frame])
        self.assertEqual(self.scene.state(), before)
        if record:
            self.reply('observe_scene', result.images)
        return result

    def reject(self, tool, args=ARGS):
        before, reads = self.scene.state(), list(self.scene.reads)
        result = self.tools.execute_tool(tool, args)
        self.assertTrue(result.is_error, result.data)
        self.assertFalse(self.tools.calls[-1]['admitted'])
        self.assertEqual(self.scene.state(), before)
        self.assertEqual(self.scene.reads, reads)
        self.assertEqual(self.scene.motions, [])
        self.assertEqual(self.scene.credit, 1)
        self.assertEqual(self.scene.step, 0)

    def test_observation_only_rejects_motion_and_preview(self):
        self.begin('observe')
        self.observe()
        self.reject('execute_wam')
        self.reject('preview_wam')

    def test_no_authorization_rejects_motion_and_preview(self):
        self.begin('observe')
        self.observe()
        self.begin('none')
        self.reject('execute_wam')
        self.reject('preview_wam')

    def test_preview_only_rejects_motion_and_repeat_preview(self):
        self.begin('preview')
        self.observe()
        self.reject('execute_wam')
        before = self.scene.state()
        result = self.tools.execute_tool('preview_wam', ARGS)
        self.assertFalse(result.is_error, result.data)
        self.assertEqual(len(result.images), 2)
        self.assertEqual(self.scene.state(), before)
        self.reply('preview_wam', result.images)
        self.reject('execute_wam')
        self.observe()
        self.reject('preview_wam')
        self.assertEqual(self.scene.reads.count('preview'), 1)

    def test_previous_turn_image_cannot_authorize_motion(self):
        self.begin('observe')
        self.observe()
        self.begin('execute')
        self.reject('execute_wam')

    def test_missing_observation_or_receipt(self):
        self.begin('execute')
        self.reject('execute_wam')
        self.observe(record=False)
        self.reject('execute_wam')

    def test_bad_sdk_receipts(self):
        for images, status, tool in (([png('red')], 'completed', 'observe_scene'),
                                     ([], 'completed', 'observe_scene'),
                                     ([self.scene.frame], 'failed', 'observe_scene'),
                                     ([self.scene.frame], 'completed', 'preview_wam')):
            with self.subTest(status=status, tool=tool, images=len(images)):
                self.begin('execute')
                self.observe(record=False)
                self.reply(tool, images, status)
                self.reject('execute_wam')

    def test_stale_picture_is_rejected(self):
        self.begin('execute')
        self.observe()
        self.scene.frame = png('red')
        self.reject('execute_wam')

    def test_recovery_requires_two_explicit_visibility_flags(self):
        for target, basket in ((True, True), (True, False), (False, True)):
            self.begin('execute')
            self.observe()
            self.tools.execute_tool('execute_wam', dict(ARGS, target_visible=target, basket_visible=basket))
            self.assertEqual(self.scene.motions[-1], (ARGS['instruction'], target and basket))

    def test_motion_requires_current_receipt_and_both_arguments(self):
        self.begin('execute')
        self.observe()
        self.reject('execute_wam', dict(ARGS, evidence=' '))
        self.reject('execute_wam', dict(ARGS, instruction=' '))
        result = self.tools.execute_tool('execute_wam', ARGS)
        self.assertFalse(result.is_error, result.data)
        self.assertEqual(self.scene.motions, [(ARGS['instruction'], False)])
        self.assertEqual(self.scene.step, 16)


if __name__ == '__main__':
    unittest.main()
