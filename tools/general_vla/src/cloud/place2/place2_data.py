"""place2 data: place_side 35 + ALL 857 lerobot857 old grasps with view masks and augmentation."""
from __future__ import annotations
import json
from pathlib import Path
import av
import numpy as np
import pyarrow.parquet as pq
import jax
from openpi import transforms as tr
from openpi.models import model as om
from openpi.training.data_loader import WeightedMixedDataset
from openpi_client import image_tools

H = 50
CAMERAS = ('cam_high', 'cam_left_wrist', 'cam_right_wrist')
PLACE = 'put the red block on the left side of the green block'
GRASP = 'grasp the object on the table'
PLACE_DIR = Path('/root/autodl-tmp/sla/place2/data/place')
VAL_DIR = Path('/root/autodl-tmp/sla/place2/data/val')
OLD_DIR = Path('/root/autodl-tmp/sla/data/lerobot857')


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def video(path, length):
    with av.open(str(path)) as clip:
        clip.streams.video[0].thread_count = 1
        frames = [image_tools.resize_with_pad(f.to_ndarray(format='rgb24'), 224, 224)
                  for f in clip.decode(video=0)]
    require(len(frames) == length, f'{path}: {len(frames)} != {length}')
    return np.stack(frames)


class BaseSource:
    def __init__(self, root, prompt, cfg):
        self.root = Path(root)
        self.name = 'source'
        self.prompt = prompt
        self.samples = []
        self.episodes = []
        self.transforms = tr.compose([
            *cfg.repack_transforms.inputs, *cfg.data_transforms.inputs,
            tr.Normalize(cfg.norm_stats, use_quantiles=True),
            *[x for x in cfg.model_transforms.inputs if not isinstance(x, tr.ResizeImages)]])
        self.tokenizer = next(x for x in cfg.model_transforms.inputs if isinstance(x, tr.TokenizePrompt))

    def __len__(self):
        return len(self.samples)

    def make_sample(self, rec, states, actions, cams, t, weight=1.0):
        indices = np.arange(H) + t
        pad = indices >= len(actions)
        raw = {k: cams[k][t] for k in CAMERAS}
        raw.update({'observation.state': states[t],
                    'action': actions[np.minimum(indices, len(actions)-1)], 'prompt': self.prompt})
        sample = self.transforms(raw)
        sample['actions'][pad] = 0
        return sample, ~pad, self.name, (self.samples.index((rec.get('idx'), t)) if False else 0), weight


class PlaceSource(BaseSource):
    def __init__(self, root, name, cfg, phase_weight=False):
        super().__init__(root, PLACE, cfg)
        self.name = name
        self.phase_weight = phase_weight
        tasks = json.loads((self.root/'meta/tasks.jsonl').read_text())
        require(tasks == {'task_index': 0, 'task': PLACE}, 'place tasks')
        self.episodes = []
        self.episode_index = {}
        for i, line in enumerate((self.root/'meta/episodes.jsonl').read_text().splitlines()):
            rec = json.loads(line); n = rec['length']; rec['idx'] = i
            parquet = np.asarray(pq.read_table(self.root/'data/chunk-000'/f'episode_{i:06d}.parquet')['observation.state'].to_pylist(), np.float32)
            action = np.asarray(pq.read_table(self.root/'data/chunk-000'/f'episode_{i:06d}.parquet')['action'].to_pylist(), np.float32)
            cams = {k: video(self.root/'videos/chunk-000'/f'observation.images.{k}'/f'episode_{i:06d}.mp4', n) for k in CAMERAS}
            require(np.array_equal(action[:-1], parquet[1:]), rec.get('episode_id', i))
            self.episodes.append((rec, parquet, action, cams))
            start = len(self.samples)
            self.samples.extend((i, t) for t in range(n))
            self.episode_index[i] = (start, len(self.samples))
        print(f'SOURCE {name}: {len(self.episodes)} eps {len(self.samples)} frames', flush=True)

    def __getitem__(self, idx):
        i, t = self.samples[idx]
        rec, states, actions, cams = self.episodes[i]
        w = 1.0
        if self.phase_weight and 'phases' in rec:
            ph = rec['phases']
            if ph['close'] - 1 <= t <= ph['release'] + 1:
                w = 2.5
        sample, valid, name, _, _ = self.make_sample(rec, states, actions, cams, t, w)
        return sample, valid, name, idx, w


class OldSource(BaseSource):
    def __init__(self, root, cfg):
        super().__init__(root, GRASP, cfg)
        self.name = 'grasp'
        meta = [json.loads(x) for x in (self.root/'meta/episodes.jsonl').read_text().splitlines() if x.strip()]
        require(len(meta) == 857, f'expected 857 old grasps, got {len(meta)}')
        self.episodes = []
        self.missing = {'ext': 0, 'depth': 0}
        for i, rec in enumerate(meta):
            n = rec['length']
            tb = pq.read_table(self.root/'data/chunk-000'/f'episode_{i:06d}.parquet')
            states = np.asarray(tb['observation.state'].to_pylist(), np.float32)
            actions = np.asarray(tb['action'].to_pylist(), np.float32)
            require(states.shape == actions.shape == (n, 6), f'old shape {i}')
            cams = {k: video(self.root/'videos/chunk-000'/f'observation.images.{k}'/f'episode_{i:06d}.mp4', n) for k in CAMERAS}
            if float(cams['cam_high'].mean()) < 4.0:
                cams['cam_high'][:] = 0
                self.missing['ext'] += 1
            # to_lerobot duplicates wrist into cam_right_wrist when depth is absent
            if float(np.abs(cams['cam_right_wrist'].astype(np.int16) - cams['cam_left_wrist'].astype(np.int16)).mean()) < 1.0:
                cams['cam_right_wrist'][:] = 0
                self.missing['depth'] += 1
            self.episodes.append(({'idx': i, 'episode_id': f'old_{i:06d}'}, states, actions, cams))
            self.samples.extend((i, t) for t in range(n))
        print(f'SOURCE old: {len(self.episodes)} eps {len(self.samples)} frames missing={self.missing}', flush=True)

    def __getitem__(self, idx):
        i, t = self.samples[idx]
        rec, states, actions, cams = self.episodes[i]
        return (*self.make_sample(rec, states, actions, cams, t, 1.0)[:4], 1.0)


def mixed(place, old, ratio=0.7, seed=42):
    # ratio = probability of a sampled window from place
    mix = WeightedMixedDataset([place, old], [ratio/len(place), (1-ratio)/len(old)], seed=seed)
    np.testing.assert_allclose(mix._weights, [ratio, 1-ratio], atol=1e-8)
    return mix


def camera_dropout(item, rng, p=0.20):
    """Randomly hide external/depth for both tasks so camera availability is not a clue."""
    sample = item[0]
    for key in ('base_0_rgb', 'right_wrist_0_rgb'):
        if sample['image_mask'].get(key, False) and rng.random() < p:
            sample['image'][key] = np.zeros_like(sample['image'][key])
            sample['image_mask'][key] = False
    return item


def batch(items):
    x = jax.tree.map(lambda *xs: np.stack(xs), *(i[0] for i in items))
    return (om.Observation.from_dict(x), x['actions'].astype(np.float32),
            np.stack([i[1] for i in items]), np.asarray([i[4] for i in items], np.float32))


def train_batch(mix, step, cfg, phase_weight=False, camera_drop=0.20):
    items = []
    rng = np.random.default_rng([cfg.seed, step, 101])
    drop = 0
    for index in range(step*cfg.batch_size, (step+1)*cfg.batch_size):
        epoch, local = divmod(index, len(mix))
        mix.set_epoch(epoch)
        item = mix[local]
        if rng.random() < cfg.state_dropout_prob:
            drop += 1
            src = mix._datasets[0 if item[2] == 'place' else 1]
            tokens = src.tokenizer({'prompt': src.prompt, 'state_mask': False})
            item[0].update(tokens)
        item = camera_dropout(item, rng, camera_drop)
        items.append(item)
    return batch(items), sum(i[2] == 'place' for i in items), drop
