"""Read the frozen four-way LeRobot export, keeping the action mask outside repacking."""
import hashlib
import json

import av
import jax
import numpy as np
import pyarrow.parquet as pq
from openpi import transforms as tr
from openpi.models import model as om
from openpi.training.data_loader import WeightedMixedDataset
from openpi_client import image_tools

H = 50
CAMERAS = ('cam_high', 'cam_left_wrist', 'cam_right_wrist')
COUNTS = {'place': (30, 867, 13620), 'val': (5, 134, 1935),
          'grasp': (220, 3892, 38390), 'edge': (60, 980, 8710)}
PLACE = 'put the red block on the left side of the green block'
GRASP = 'grasp the object on the table'


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def verify(root):
    checksums = (root / 'SHA256SUMS').read_text().splitlines()
    require(len(checksums) == 1278, 'incomplete place1 bundle')
    for line in checksums:
        digest, path = line.split(maxsplit=1)
        require(hashlib.sha256((root / path).read_bytes()).hexdigest() == digest, path)
    manifest = json.loads((root / 'manifest.json').read_text())
    require(manifest['order'] == list('234561') and manifest['horizon'] == H, 'action convention')
    ids = set()
    for name, expected in COUNTS.items():
        src = manifest['sources'][name]
        require((src['episodes'], src['frames'], src['valid_slots']) == expected, name)
        require(len(set(src['ids'])) == expected[0] and ids.isdisjoint(src['ids']), 'split overlap')
        ids.update(src['ids'])
        require(src['prompt'] == (PLACE if name in ('place', 'val') else GRASP), 'unexpected task')
    print(f'CHECKSUMS OK {len(checksums)} files, {len(ids)} unique episodes', flush=True)
    return manifest['sources']


def video(path, length):
    # Decode once in temporal order. No random seeks, temporary files or network lookups.
    with av.open(str(path)) as clip:
        clip.streams.video[0].thread_count = 1
        frames = [image_tools.resize_with_pad(f.to_ndarray(format='rgb24'), 224, 224)
                  for f in clip.decode(video=0)]
    require(len(frames) == length, f'{path}: {len(frames)} != {length}')
    return np.stack(frames)


class Source:
    def __init__(self, data, name, spec, cfg):
        root = data / name
        self.name = name
        self.prompt = spec['prompt']
        self.samples = []
        self.episodes = []
        tasks = json.loads((root / 'meta/tasks.jsonl').read_text())
        require(tasks == {'task_index': 0, 'task': self.prompt}, 'tasks.jsonl')
        self.transforms = tr.compose([*cfg.repack_transforms.inputs, *cfg.data_transforms.inputs,
                                     tr.Normalize(cfg.norm_stats, use_quantiles=True),
                                     *[x for x in cfg.model_transforms.inputs if not isinstance(x, tr.ResizeImages)]])
        # Use the same image resize and tokenization as deployment. Only the state may drop.
        self.tokenizer = next(x for x in cfg.model_transforms.inputs if isinstance(x, tr.TokenizePrompt))
        valid = 0
        for i, line in enumerate((root / 'meta/episodes.jsonl').read_text().splitlines()):
            rec = json.loads(line)
            n = rec['length']
            require(rec['episode_id'] == spec['ids'][i] and rec['tasks'] == [self.prompt]
                    and rec['episode_index'] == i, 'episode metadata mismatch')
            filename = f'episode_{i:06d}'
            table = pq.read_table(root / 'data/chunk-000' / (filename+'.parquet'))
            require(table.num_rows == n and set(table['task_index'].to_pylist()) == {0}
                    and set(table['episode_index'].to_pylist()) == {i}
                    and table['frame_index'].to_pylist() == list(range(n)), filename)
            state, action = [np.asarray(table[k].to_pylist(), np.float32) for k in ('observation.state', 'action')]
            require(state.shape == action.shape == (n, 6) and np.isfinite(action).all()
                    and np.array_equal(action[:-1], state[1:]), filename)
            if 'phases' in rec:
                t = rec['phases']['release'] - 1
                require(rec['relation'] == 'left' and action[t, 5] < state[t, 5], filename)
            frames = {f'observation.images.{c}': video(root / 'videos/chunk-000' /
                      f'observation.images.{c}' / (filename+'.mp4'), n) for c in CAMERAS}
            self.episodes.append((rec, state, action, frames))
            self.samples.extend((i, t) for t in range(n))
            valid += sum(min(H, n-t) for t in range(n))
        require((len(self.episodes), len(self), valid) == COUNTS[name], f'{name} lengths')
        print(f'SOURCE {name}: {len(self.episodes)} eps, {len(self)} frames, valid={valid}/{H*len(self)}', flush=True)

    def __len__(self):
        return len(self.samples)

    def __getitem__(self, idx):
        i, t = self.samples[idx]
        rec, states, actions, cams = self.episodes[i]
        indices = np.arange(H) + t
        pad = indices >= len(actions)
        raw = {key: frames[t] for key, frames in cams.items()}
        raw.update({'observation.state': states[t], 'action': actions[np.minimum(indices, len(actions)-1)],
                    'prompt': self.prompt})
        sample = self.transforms(raw)
        require(all(sample['image_mask'].values()), 'blank camera: '+rec['episode_id'])
        sample['actions'][pad] = 0
        return sample, ~pad, self.name, idx


def mixed(sources, seed):
    datasets = [sources['place'], sources['grasp']]
    mix = WeightedMixedDataset(datasets, [p/len(d) for p, d in zip((.70, .30), datasets)], seed=seed)
    np.testing.assert_allclose(mix._weights, [.70, .30], atol=1e-8)
    return mix


def batch(items):
    x = jax.tree.map(lambda *xs: np.stack(xs), *(item[0] for item in items))
    return om.Observation.from_dict(x), x['actions'].astype(np.float32), np.stack([i[1] for i in items])


def train_batch(mix, step, cfg):
    # Stateless addressing makes both sampling and dropout reproducible after resume.
    items = []
    rng = np.random.default_rng([cfg.seed, step, 101])
    dropped = 0
    for index in range(step*cfg.batch_size, (step+1)*cfg.batch_size):
        epoch, local = divmod(index, len(mix))
        mix.set_epoch(epoch)
        item = mix[local]
        if rng.random() < cfg.state_dropout_prob:
            dropped += 1
            # Tokenizer normally runs before padding. A dropped state contributes no bins.
            src = mix._datasets[0 if item[2] == 'place' else 1]
            tokens = src.tokenizer({'prompt': src.prompt, 'state_mask': False})
            item[0].update(tokens)
        items.append(item)
    return batch(items), sum(i[2] == 'place' for i in items), dropped


def check_roundtrip(sources, norm):
    for src in sources.values():
        for i, (r, state, action, _) in enumerate(src.episodes):
            for t in {0, len(state)-1, r.get('phases', {}).get('release', 1)-1}:
                item, valid, _, _ = src[src.samples.index((i, t))]
                require(valid.sum() == min(H, len(state)-t), 'bad temporal mask')
                restored = tr.Unnormalize(norm, use_quantiles=True)({'state': item['state'], 'actions': item['actions']})
                restored = tr.AbsoluteActions(tr.make_bool_mask(5, -1))(restored)
                np.testing.assert_allclose(restored['actions'][valid, :6], action[t:t+H], atol=2e-6)
    print('ROUNDTRIP OK: prompts, cameras, first/release/last targets, temporal mask', flush=True)
