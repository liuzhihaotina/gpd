"""Single-5090 SLA_base LoRA. Compact restartable checkpoints; no shared files modified."""
import argparse
import dataclasses
import functools
import hashlib
import json
import math
from pathlib import Path
import shutil
import time

from flax import nnx
import jax
import jax.numpy as jnp
import numpy as np
import orbax.checkpoint as ocp
import train as sla
from openpi.external_config.train_ours_lang import make_config
from openpi.models import model as om, pi0
from openpi.training import sharding
from openpi.training.config import AssetsConfig
import place_data as data

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'data'
CKPT = ROOT / 'ckpt'
STEPS = (500, 1000, 2000)


def config():
    base = make_config(use_alignment=False)
    factory = dataclasses.replace(base.data, repo_id=str(DATA/'place'),
                                  assets=AssetsConfig(assets_dir=str(DATA/'assets'), asset_id='place1'))
    return dataclasses.replace(base, data=factory, name='train_ours_task', exp_name='place1',
                               wandb_enabled=False, num_train_steps=STEPS[-1], batch_size=8, seed=42)


def masked_mean(values, valid):
    return jnp.mean(jnp.where(valid, values, 0.).sum(-1) / valid.sum(-1).clip(min=1))


def objective(model, rng, obs, actions, valid):
    # Equivalent to pi0.Pi0.compute_loss for pi05, with time padding excluded from
    # the noisy targets, the bidirectional action attention and the loss reduction.
    aug, noise_key, time_key = jax.random.split(rng, 3)
    obs = om.preprocess_observation(aug, obs, train=True)
    noise = jax.random.normal(noise_key, actions.shape)
    t = jax.random.beta(time_key, 1.5, 1, (actions.shape[0],)) * 0.999 + 0.001
    x = t[:, None, None] * noise + (1-t[:, None, None]) * actions
    prefix, pm, pa = model.embed_prefix(obs)
    suffix, sm, sa, cond = model.embed_suffix(obs, jnp.where(valid[..., None], x, 0.), t)
    mask = jnp.concatenate([pm, sm & valid], axis=1)
    attn = pi0.make_attn_mask(mask, jnp.concatenate([pa, sa]))
    (_, out), _ = model.PaliGemma.llm([prefix, suffix], mask=attn,
        positions=jnp.cumsum(mask, axis=1)-1, adarms_cond=[None, cond])
    v = model.action_out_proj(out[:, -model.action_horizon:])
    return masked_mean(jnp.square(v - (noise-actions)).mean(-1), valid)


def update(cfg, schedule, key, state, batch):
    model = nnx.merge(state.model_def, state.params)
    model.train()
    diff = nnx.DiffState(0, cfg.trainable_filter)
    loss, grads = nnx.value_and_grad(objective, argnums=diff)(
        model, jax.random.fold_in(key, state.step), *batch)
    state, info = sla._apply_gradients(cfg, schedule, state, model, grads)
    return state, (loss, info['grad_norm'], info['learning_rate'])


def disk_check(extra_gib):
    free = shutil.disk_usage(ROOT).free / 2**30
    data.require(free > 10 + extra_gib and shutil.disk_usage('/').free > 3*2**30,
                 f'Insufficient disk reserve ({free:.1f} GiB before write)')
    return round(free, 2)


def compact(state, cfg):
    # Frozen weights come from the immutable SLA_base. Keep ALL updated leaves,
    # not only names matching 'lora': the official freeze filter also trains vision.
    return dataclasses.replace(state, params=state.params.filter(cfg.trainable_filter))


def identity(cfg):
    return {'bundle': hashlib.sha256((DATA / 'SHA256SUMS').read_bytes()).hexdigest(),
            'seed': cfg.seed, 'batch': cfg.batch_size, 'base': str(cfg.weight_loader.params_path),
            'model': str(cfg.model), 'schedule': str(cfg.lr_schedule), 'state_dropout': cfg.state_dropout_prob}


def save(state, cfg):
    step = int(state.step)
    out = CKPT/str(step)
    pending = CKPT/f'.pending-{step}-{time.time_ns()}'
    data.require(not out.exists(), f'refusing to overwrite {out}')
    print(f'SAVING step={step} free_gib={disk_check(5)}')
    pending.mkdir()
    with ocp.PyTreeCheckpointer() as saver:
        saver.save(pending/'train_state', args=ocp.args.PyTreeSave(compact(state, cfg)))
    shutil.copytree(DATA/'assets', pending/'assets')
    (pending/'recipe.json').write_text(json.dumps(identity(cfg), indent=2))
    pending.rename(out)
    print(f'SAVED step={step} free_gib={disk_check(0)}')


def restore(state, cfg, step):
    path = CKPT / str(step)
    data.require(json.loads((path/'recipe.json').read_text()) == identity(cfg), 'resume recipe mismatch')
    target = compact(state, cfg)
    with ocp.PyTreeCheckpointer() as reader:
        restored = reader.restore(path/'train_state', args=ocp.args.PyTreeRestore(item=target))
    data.require(int(restored.step) == step, 'resume step mismatch')
    model = nnx.merge(state.model_def, state.params)
    nnx.update(model, restored.params)
    print(f'RESTORED step={step}')
    return dataclasses.replace(restored, params=nnx.state(model))


def export(state, step):
    out = CKPT / str(step) / 'params'
    data.require(not out.exists(), f'already exported {out}')
    disk_check(7)
    with ocp.PyTreeCheckpointer() as saver:
        saver.save(out, args=ocp.args.PyTreeSave({'params': state.params}))
    print('EXPORTED', out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check', action='store_true')
    mode.add_argument('--start', action='store_true')
    mode.add_argument('--resume', action='store_true')
    mode.add_argument('--export', type=int, choices=STEPS)
    mode.add_argument('--eval', type=int, choices=STEPS)
    args = parser.parse_args()
    cfg = config()
    done = [s for s in STEPS if (CKPT/str(s)).is_dir()]
    if args.start:
        data.require(not done, 'use --resume for an existing run')
    if args.resume:
        data.require(done and max(done) < STEPS[-1], 'no incomplete checkpointed run')
    print('CONFIG', identity(cfg), 'devices', jax.devices())
    if not args.check:
        data.require(len(jax.devices()) == 1 and jax.devices()[0].platform == 'gpu', 'need one GPU')
    specs = data.verify(DATA)
    cf = cfg.data.create(cfg.assets_dirs, cfg.model)
    data.require(cf.norm_stats is not None and cf.asset_id == 'place1', 'missing place1 stats')
    sources = {}
    if not args.export:
        for name, spec in specs.items():
            if not args.eval or name in ('val', 'edge'):
                sources[name] = data.Source(DATA, name, spec, cf)
        data.check_roundtrip(sources, cf.norm_stats)
    if not args.eval and not args.export:
        mix = data.mixed(sources, cfg.seed)
        # Exercise the actual camera/token path, not just the analytical probabilities.
        probe = [data.train_batch(mix, step, cfg)[1:] for step in range(100)]
        ratio, dropout = np.mean(probe, axis=0)/cfg.batch_size
        print(f'PREFLIGHT n=800 place={ratio:.4f} dropout={dropout:.4f}')
        data.require(.63 < ratio < .77 and .18 < dropout < .32, 'sampling mismatch')
        disk_check(5 * (len(STEPS)-len(done)))
    if args.check:
        m = jnp.array([[True, True], [True, False]])
        v = jnp.array([[1., 3.], [4., 999.]])
        np.testing.assert_allclose(masked_mean(v, m), 3.)
        np.testing.assert_allclose(jax.grad(masked_mean)(v, m), [[.25, .25], [.5, 0.]])
        print('CHECK OK')
        return
    mesh = sharding.make_mesh(1)
    key, init_key = jax.random.split(jax.random.key(cfg.seed))
    state, state_layout = sla.init_train_state(cfg, init_key, mesh, resume=False)
    n = sum(x.size for x in jax.tree.leaves(state.params.filter(cfg.trainable_filter)))
    print('TRAINABLE', n)
    data.require(0 < n < 600_000_000, 'unexpected freeze filter')
    if args.resume or args.eval or args.export:
        state = restore(state, cfg, args.eval or args.export or max(done))
    if args.export:
        export(state, args.export)
        return
    if args.eval:
        from evaluate import evaluate
        evaluate(state, sources, cf.norm_stats, CKPT/str(args.eval))
        return
    replicated = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec())
    data_layout = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec(sharding.DATA_AXIS))
    step_fn = jax.jit(functools.partial(update, cfg, cfg.lr_schedule.create()),
                      in_shardings=(replicated, state_layout, data_layout),
                      out_shardings=(state_layout, replicated), donate_argnums=(1,))
    start = int(state.step)
    t0 = time.monotonic()
    place = drop = seen = 0
    print(f'TRAIN step={start} target={STEPS[-1]} checkpoints={STEPS}')
    for i in range(start, STEPS[-1]):
        batch, p, d = data.train_batch(mix, i, cfg)
        with sharding.set_mesh(mesh):
            state, info = step_fn(key, state, batch)
        loss, grad, lr = map(float, info)
        if not math.isfinite(loss + grad):
            raise FloatingPointError(f'nonfinite loss/gradient at {i+1}')
        place += p
        drop += d
        seen += cfg.batch_size
        step = i+1
        if step <= start+3 or step % 25 == 0:
            msg = dict(step=step, loss=loss, grad=grad, lr=lr, place=place/seen, dropout=drop/seen,
                       elapsed_s=round(time.monotonic()-t0, 2), free_gib=disk_check(0))
            print(json.dumps(msg))
            with (ROOT/'logs/train.jsonl').open('a') as f:
                print(json.dumps(msg), file=f)
        if step in STEPS:
            save(state, cfg)
    print('TRAIN DONE')


if __name__ == '__main__':
    main()
