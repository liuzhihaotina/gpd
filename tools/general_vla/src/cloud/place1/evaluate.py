"""Offline validation: first predicted action (10 denoise steps) vs held-out recorded action, in pulses."""
import json
from pathlib import Path

from flax import nnx
import jax
import jax.numpy as jnp
import numpy as np
from openpi import transforms as tr
from openpi.models import model as om

BATCH = 8
ORDER = '234561'


def evaluate(state, sources, norm_stats, outdir):
    model_def = state.model_def
    params = state.params

    @jax.jit
    def infer(p, obs_dict, noise):
        model = nnx.merge(model_def, p)
        model.deterministic = True
        outputs = model.sample_actions(jax.random.key(0), obs_dict, num_steps=10, noise=noise)
        return outputs

    results = {'step': int(state.step), 'sources': {}}
    for name in ('val', 'edge'):
        if name not in sources:
            continue
        src = sources[name]
        rows = []
        for start in range(0, len(src), BATCH):
            ids = list(range(start, min(start + BATCH, len(src))))
            samples, obss = [], []
            for k in ids:
                sample, valid, _, _ = src[k]
                ep_i, t = src.samples[k]
                rec, raw_state, raw_action, _ = src.episodes[ep_i]
                obs_dict = jax.tree.map(lambda v: np.asarray(v),
                                        {key: val for key, val in sample.items() if key != 'actions'})
                observation = om.Observation.from_dict(obs_dict)
                obss.append(observation)
                samples.append((k, ep_i, t, sample['state'], raw_action, rec))
            obs = jax.tree.map(lambda *x: np.stack(x), *obss)
            obs = jax.device_put(obs)
            noise = jax.random.normal(jax.random.key(100000 + start), (len(ids), 50, 32))
            pred = np.asarray(jax.device_get(infer(params, obs, noise)))  # normalized, (B,50,32)
            # Unnormalize + absolute action with exactly the training stats/mask.
            for j, (k, ep_i, t, s_norm, raw_action, rec) in enumerate(samples):
                restored = tr.Unnormalize(norm_stats, use_quantiles=True)(
                    {'state': s_norm, 'actions': pred[j]})
                restored = tr.AbsoluteActions(tr.make_bool_mask(5, -1))(restored)
                predicted = np.asarray(restored['actions'][0, :6], dtype=np.float32) * 1000.0
                truth = raw_action[t].astype(np.float32) * 1000.0
                err = np.abs(predicted - truth)
                row = {'episode': rec['episode_id'], 't': int(t), 'mae': float(err.mean()),
                       'dim': [float(v) for v in err]}
                if 'phases' in rec:
                    ph = rec['phases']
                    row['stage'] = ('pre' if t < ph['close'] else
                                    'pre_release' if t < ph['release'] else 'post')
                    row['release_id1'] = float(predicted[5])
                    row['truth_id1'] = float(truth[5])
                rows.append(row)
            print(name, start + len(ids), '/', len(src), flush=True)
        arr = np.array([r['dim'] for r in rows], dtype=np.float64)
        summary = {'frames': len(rows), 'mae_pulse': float(arr.mean()),
                   'dim_pulse': {k: float(arr[:, i].mean()) for i, k in enumerate('ID2 ID3 ID4 ID5 ID6 ID1'.split())}}
        if name == 'val':
            summary['stages'] = {}
            for stage in ('pre', 'pre_release', 'post'):
                sel = [r for r in rows if r.get('stage') == stage]
                summary['stages'][stage] = {'frames': len(sel),
                                            'mae_pulse': float(np.mean([r['mae'] for r in sel])) if sel else None,
                                            'ID1_mae': float(np.mean([r['dim'][5] for r in sel])) if sel else None}
        results['sources'][name] = summary
        print('RESULT', name, json.dumps(summary), flush=True)
    out = Path(outdir) / 'eval.json'
    out.write_text(json.dumps(results, indent=2) + '\n')
    print('saved', out, flush=True)
    return results
