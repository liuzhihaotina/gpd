"""Evaluate place2 checkpoints on place val, eval_episodes (116), eval_newobj (5)."""
from __future__ import annotations
import argparse, json, os, sys, time
from pathlib import Path
import numpy as np
from PIL import Image
from flax import nnx
import jax
import jax.numpy as jnp
from openpi import transforms as tr
from openpi.models import model as om
from openpi_client import image_tools
import train as sla
from openpi.training import sharding
import place2_data as p2

ROOT = Path('/root/autodl-tmp/sla/place2')
ORDER = ('2','3','4','5','6','1')
PLACE = p2.PLACE
GRASP = p2.GRASP

def load_img(path, fallback=None):
    p = Path(path)
    if p.is_file():
        return image_tools.resize_with_pad(np.asarray(Image.open(p).convert('RGB')), 224, 224)
    return np.zeros((224,224,3), np.uint8)

class RawEvalSource:
    def __init__(self, root, cfg, prompt, max_episodes=None):
        self.name = Path(root).name
        self.prompt = prompt
        self.transforms = tr.compose([
            *cfg.repack_transforms.inputs, *cfg.data_transforms.inputs,
            tr.Normalize(cfg.norm_stats, use_quantiles=True),
            *[x for x in cfg.model_transforms.inputs if not isinstance(x, tr.ResizeImages)]])
        dirs = sorted(d for d in Path(root).iterdir() if d.is_dir() and (d/'steps.jsonl').is_file())
        if max_episodes: dirs = dirs[:max_episodes]
        self.samples = []
        self.episodes = []
        for i, ep in enumerate(dirs):
            steps = [json.loads(x) for x in (ep/'steps.jsonl').read_text().splitlines() if x.strip()]
            steps = [s for s in steps if s.get('axes') and s.get('delta') and s.get('frame')]
            if not steps: continue
            states = np.asarray([[float(s['axes'][k])/1000 for k in ORDER] for s in steps], np.float32)
            actions = np.asarray([[float(s['axes'][k]+s['delta'][k])/1000 for k in ORDER] for s in steps], np.float32)
            cams = {k: [] for k in p2.CAMERAS}
            for s in steps:
                fr = ep/'frames'
                wrist = load_img(fr/s['frame'])
                ext_name = s.get('frame_ext') or s.get('image_ext')
                high = load_img(fr/ext_name) if ext_name else np.zeros((224,224,3), np.uint8)
                depth_name = Path(s['frame']).stem + '_depth_rgb.png'
                right = load_img(fr/depth_name)
                cams['cam_high'].append(high); cams['cam_left_wrist'].append(wrist); cams['cam_right_wrist'].append(right)
            cams = {k: np.stack(v) for k, v in cams.items()}
            self.episodes.append(({'episode_id': ep.name}, states, actions, cams))
            self.samples.extend((len(self.episodes)-1, t) for t in range(len(steps)))
        print(f'RAW {self.name}: {len(self.episodes)} eps {len(self.samples)} frames', flush=True)

    def __len__(self): return len(self.samples)

    def __getitem__(self, idx):
        i, t = self.samples[idx]
        rec, states, actions, cams = self.episodes[i]
        n = len(actions); ind = np.arange(p2.H) + t; pad = ind >= n
        raw = {k: cams[k][t] for k in p2.CAMERAS}
        raw.update({'observation.state': states[t], 'action': actions[np.minimum(ind, n-1)],
                    'prompt': self.prompt})
        s = self.transforms(raw); s['actions'][pad] = 0
        return s, ~pad, self.name, idx, 1.0

def masked_mean(values, valid):
    return jnp.mean(jnp.where(valid, values, 0.).sum(-1) / valid.sum(-1).clip(min=1))

def evaluate_state(state, cfg, cf, sources, outfile):
    model_def = state.model_def; params = state.params
    @jax.jit
    def infer(p, obs):
        model = nnx.merge(model_def, p); model.deterministic = True
        return model.sample_actions(jax.random.key(0), obs, num_steps=10)
    summary = {'step': int(state.step), 'sources': {}}
    for name, src in sources.items():
        rows = []
        for start in range(0, len(src), 8):
            obs_list = []; refs = []
            for k in range(start, min(start+8, len(src))):
                sample = src[k][0]; ep_i, t = src.samples[k]
                rec, states, actions, cams = src.episodes[ep_i]
                obsd = jax.tree.map(lambda v: np.asarray(v),
                                    {key: val for key, val in sample.items() if key != 'actions'})
                obs_list.append(om.Observation.from_dict(obsd)); refs.append((sample, actions[t], rec, t))
            obs = jax.device_put(jax.tree.map(lambda *x: np.stack(x), *obs_list))
            noise = jax.random.normal(jax.random.key(12345+start), (len(obs_list), 50, 32))
            pred = np.asarray(jax.device_get(infer(params, obs, noise)))
            for j, (sample, target_raw, rec, t) in enumerate(refs):
                restored = tr.Unnormalize(cf.norm_stats, use_quantiles=True)(
                    {'state': np.asarray(sample['state']), 'actions': pred[j]})
                restored = tr.AbsoluteActions(tr.make_bool_mask(5, -1))(restored)
                predicted = np.asarray(restored['actions'][0, :6], np.float32) * 1000.0
                truth = target_raw.astype(np.float32) * 1000.0
                err = np.abs(predicted - truth)
                row = {'episode': rec.get('episode_id', ''), 't': int(t), 'mae': float(err.mean()),
                       'dim': [float(x) for x in err]}
                if 'phases' in rec:
                    ph = rec['phases']
                    row['stage'] = 'pre' if t < ph['close'] else ('pre_release' if t < ph['release'] else 'post')
                rows.append(row)
        arr = np.asarray([r['dim'] for r in rows], np.float64)
        out = {'frames': len(rows), 'episodes': len(src.episodes), 'mae_pulse': float(arr.mean()),
               'dim_pulse': {k: float(arr[:, i].mean()) for i, k in enumerate('ID2 ID3 ID4 ID5 ID6 ID1'.split())}}
        if name == 'val':
            out['stages'] = {}
            for st in ('pre','pre_release','post'):
                sel = [r for r in rows if r.get('stage') == st]
                out['stages'][st] = {'frames': len(sel),
                    'mae_pulse': float(np.mean([r['mae'] for r in sel])) if sel else None,
                    'ID1_mae': float(np.mean([r['dim'][5] for r in sel])) if sel else None}
        summary['sources'][name] = out
        print('RESULT', name, json.dumps(out), flush=True)
    Path(outfile).parent.mkdir(parents=True, exist_ok=True)
    Path(outfile).write_text(json.dumps(summary, indent=2)+'\n')
    print('saved', outfile, flush=True)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--steps', required=True)
    args = ap.parse_args()
    steps = [int(x) for x in args.steps.split(',')]
    import train_place2 as tp
    os.environ.setdefault('P2_EXP', 'expA')
    cfg = tp.config(); cf = cfg.data.create(cfg.assets_dirs, cfg.model)
    sources = {}
    sources['val'] = p2.PlaceSource(p2.VAL_DIR, 'val', cf, False)
    sources['eval_episodes'] = RawEvalSource('/root/autodl-tmp/sla/data/eval/eval_episodes', cfg, GRASP)
    sources['eval_newobj'] = RawEvalSource('/root/autodl-tmp/sla/data/eval/eval_newobj', cfg, GRASP)
    mesh = sharding.make_mesh(1); key, init_key = jax.random.split(jax.random.key(cfg.seed))
    state, layout = sla.init_train_state(cfg, init_key, mesh, resume=False)
    for s in steps:
        st = tp.restore(state, cfg, s)
        evaluate_state(st, cfg, cf, sources, ROOT/'eval'/f'{os.environ.get("P2_EXP")}_{s}.json')

if __name__ == '__main__':
    main()
