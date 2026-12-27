"""Offline evidence checks using only temporary files and the standard library."""

from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from scripts.tabletop.verify import verify


class VerifyEvidenceTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.directory = Path(tmp.name)
        hashes = {}
        for name in ('initial.png', 'final.png', 'episode.mp4'):
            content = name.encode()
            (self.directory / name).write_bytes(content)
            hashes[name] = sha256(content).hexdigest()

        targets = ['cream_cheese', 'butter', 'tomato_sauce', 'milk',
                   'alphabet_soup', 'orange_juice', 'ketchup']
        submission = dict(decision='plan', targets=targets.copy(), evidence='篮子在左侧。')
        self.plan = dict(
            accepted=True, request='清空桌面', image_sha256=hashes['initial.png'], targets=targets,
            evidence=submission['evidence'], stop_reason='finish',
            object_vocabulary=sorted(targets), model_finish=submission.copy(),
            sdk={'finish_started_ms': 2, 'events': [
                dict(tool='observe_scene', status='completed', completed_at_ms=1,
                     image_sha256=[hashes['initial.png']]),
                dict(tool='finish', status='completed', completed_at_ms=3, arguments=submission.copy()),
            ]},
        )
        visits = []
        for index, target in enumerate(targets):
            start = 12 * index + 1
            visits.append(dict(target=target, start_step=start, grasp_step=start + 1, lift_step=start + 2,
                               release_step=start + 3, end_step=start + 11, settled=targets[:index + 1]))
        self.episode = dict(
            episode_id='clear-table', request='清空桌面', fps=20, frames=109, steps=108, sim_s=5.4, park_steps=24,
            initial_sha256=hashes['initial.png'], final_sha256=hashes['final.png'],
            video='episode.mp4', video_sha256=hashes['episode.mp4'],
            success=True, resets=1, initial_inside=[], visits=visits,
            final={target: dict(inside=True, released=True, stable_steps=5) for target in targets},
        )

    def check(self):
        for name, data in (('plan.json', self.plan), ('episode.json', self.episode)):
            (self.directory / name).write_text(json.dumps(data))
        return verify(self.directory)

    def test_complete_public_package(self):
        self.assertEqual(self.check(), self.episode)

    def test_plan_must_observe_current_image(self):
        self.plan['sdk']['events'][0]['image_sha256'] = ['different']
        with self.assertRaisesRegex(ValueError, 'Observed image hash'):
            self.check()

    def test_sdk_arguments_must_match_plan_order(self):
        arguments = self.plan['sdk']['events'][1]['arguments']
        arguments['targets'] = arguments['targets'][::-1]
        with self.assertRaisesRegex(ValueError, 'finish arguments'):
            self.check()

    def test_release_must_follow_lift(self):
        visit = self.episode['visits'][3]
        visit['release_step'] = visit['lift_step']
        with self.assertRaisesRegex(ValueError, 'step numbers'):
            self.check()

    def test_final_state_must_still_be_stable(self):
        self.episode['final']['butter']['stable_steps'] = 4
        with self.assertRaisesRegex(ValueError, 'stable in the basket'):
            self.check()

    def test_video_hash_detects_modified_file(self):
        (self.directory / 'episode.mp4').write_bytes(b'replaced')
        with self.assertRaisesRegex(ValueError, 'video hash'):
            self.check()


if __name__ == '__main__':
    unittest.main()
