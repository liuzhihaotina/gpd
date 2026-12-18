"""place2: all 857 old grasps + 30 place_side; long LoRA training with masked views."""
from __future__ import annotations
import argparse, dataclasses, functools, json, math, os, shutil, time
from pathlib import Path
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
import place2_data as data

ROOT = Path('/root/autodl-tmp/sla/place2')
DATA = ROOT / 'data'
EXP = os.environ.get('P2_EXP', 'expA')
CKPT = Path(os.environ.get('P2_CKPT', str(ROOT / 'ckpt' / EXP)))
STEPS = tuple(int(x) for x in os.environ.get('P2_STEPS', '2000,5000,10000').split(','))
RATIO = float(os.environ.get('P2_RATIO', '0.7'))
PHASE = os.environ.get('P2_PHASE', '0') == '1'
CAM_DROP = float(os.environ.get('P2_CAM_DROP', '0.20'))
SEED = int(os.environ.get('P2_SEED', '42'))


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def config():
    base = make_config(use_alignment=False)
    factory = dataclasses.replace(
        base.data, repo_id=str(DATA / 'place'),
        assets=AssetsConfig(assets_dir=str(DATA / 'assets'), asset_id='place1'))
    return dataclasses.replace(
        base, data=factory, name='train_place2', exp_name=EXP,
        wandb_enabled=False, num_train_steps=STEPS[-1], batch_size=8, seed=SEED)


def masked_mean(values, valid):
    return jnp.mean(jnp.where(valid, values, 0.).sum(-1) / valid.sum(-1).clip(min=1))


def objective(model, rng, obs, actions, valid, weights):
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
    per_window = masked_mean(jnp.square(v - (noise-actions)).mean(-1), valid)
    return jnp.sum(per_window * weights) / jnp.maximum(jnp.sum(weights), 1e-6)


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
    require(free > 10 + extra_gib and shutil.disk_usage('/').free > 3*2**30,
            f'Insufficient disk reserve ({free:.1f} GiB before write)')
    return round(free, 2)


def compact(state, cfg):
    return dataclasses.replace(state, params=state.params.filter(cfg.trainable_filter))


def identity(cfg):
    return {'exp': EXP, 'steps': STEPS, 'ratio': RATIO, 'phase': PHASE, 'cam_drop': CAM_DROP,
            'seed': SEED, 'batch': cfg.batch_size, 'base': str(cfg.weight_loader.params_path),
            'old': str(data.OLD_DIR), 'old_eps': 857, 'place_eps': 30,
            'model': str(cfg.model), 'schedule': str(cfg.lr_schedule)}


def save(state, cfg):
    step = int(state.step); out = CKPT/str(step); pending = CKPT/f'.pending-{step}-{time.time_ns()}'
    require(not out.exists(), f'refusing overwrite {out}')
    print(f'SAVING step={step} free_gib={disk_check(5)}', flush=True)
    pending.mkdir(parents=True)
    with ocp.PyTreeCheckpointer() as saver:
        saver.save(pending/'train_state', args=ocp.args.PyTreeSave(compact(state, cfg)))
    shutil.copytree('/root/autodl-tmp/sla/place1/data/assets', pending/'assets')
    (pending/'recipe.json').write_text(json.dumps(identity(cfg), indent=2))
    pending.rename(out)
    print(f'SAVED step={step} free_gib={disk_check(0)}', flush=True)


def restore(state, cfg, step):
    path = CKPT/str(step)
    require(json.loads((path/'recipe.json').read_text()) == identity(cfg), 'resume/identity mismatch')
    target = compact(state, cfg)
    with ocp.PyTreeCheckpointer() as reader:
        restored = reader.restore(path/'train_state', args=ocp.args.PyTreeRestore(item=target))
    require(int(restored.step) == step, 'step mismatch')
    model = nnx.merge(state.model_def, state.params)
    nnx.update(model, restored.params)
    print(f'RESTORED step={step}', flush=True)
    return dataclasses.replace(restored, params=nnx.state(model))


def load_sources(cfg, phase):
    cf = cfg.data.create(cfg.assets_dirs, cfg.model)
    require(cf.norm_stats is not None and cf.asset_id == 'place1', 'missing norm stats')
    place = data.PlaceSource(data.PLACE_DIR, 'place', cf, phase_weight=phase)
    val = data.PlaceSource(data.VAL_DIR, 'val', cf, phase_weight=False)
    old = data.OldSource(data.OLD_DIR, cf)
    return cf, {'place': place, 'val': val, 'old': old}


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--check', action='store_true'); g.add_argument('--start', action='store_true')
    g.add_argument('--resume', action='store_true')
    args = ap.parse_args()
    cfg = config(); done = [s for s in STEPS if (CKPT/str(s)).is_dir()]
    print('CONFIG', json.dumps(identity(cfg)), 'devices', jax.devices(), flush=True)
    if not args.check:
        require(len(jax.devices()) == 1 and jax.devices()[0].platform == 'gpu', 'need one GPU')
    cf, sources = load_sources(cfg, PHASE)
    mix = data.mixed(sources['place'], sources['old'], RATIO, cfg.seed)
    print('SOURCE LENGTHS', len(sources['place']), len(sources['old']), 'mix', mix._weights.tolist(), flush=True)
    # Probe actual sampling/dropout and camera masks.
    probe = [data.train_batch(mix, s, cfg, PHASE, CAM_DROP) for s in range(10)]
    place_frac = np.mean([p[1] for p in probe]) / cfg.batch_size
    drop_frac = np.mean([p[2] for p in probe]) / cfg.batch_size
    obs_sample = probe[0][0][0]
    masks = {k: float(np.mean(v)) for k, v in obs_sample.image_masks.items()}
    print(f'PREFLIGHT place={place_frac:.4f} dropout={drop_frac:.4f} masks={masks}', flush=True)
    require(abs(place_frac - RATIO) < 0.08, 'sampling ratio mismatch')
    require(0.15 < drop_frac < 0.35, 'dropout mismatch')
    if args.check:
        m = jnp.array([[True, True], [True, False]]); v = jnp.array([[1., 3.], [4., 999.]])
        np.testing.assert_allclose(masked_mean(v, m), 3.)
        np.testing.assert_allclose(jax.grad(masked_mean)(v, m), [[.25, .25], [.5, 0.]])
        print('CHECK OK', flush=True); return
    if args.start:
        require(not done, 'use --resume if checkpoints exist')
        disk_check(5 * len(STEPS))
    mesh = sharding.make_mesh(1)
    key, init_key = jax.random.split(jax.random.key(cfg.seed))
    state, state_layout = sla.init_train_state(cfg, init_key, mesh, resume=False)
    n = sum(x.size for x in jax.tree.leaves(state.params.filter(cfg.trainable_filter)))
    print('TRAINABLE', n, flush=True)
    require(0 < n < 600_000_000, 'unexpected freeze filter')
    start = 0
    if done and args.resume:
        start = max(done)
        state = restore(state, cfg, start)
    elif done:
        raise SystemExit('already has checkpoints')
    replicated = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec())
    data_layout = jax.sharding.NamedSharding(mesh, jax.sharding.PartitionSpec(sharding.DATA_AXIS))
    step_fn = jax.jit(functools.partial(update, cfg, cfg.lr_schedule.create()),
        in_shardings=(replicated, state_layout, data_layout),
        out_shardings=(state_layout, replicated), donate_argnums=(1,))
    t0 = time.monotonic(); place = drop = seen = 0
    print(f'TRAIN start={start} target={STEPS[-1]} checkpoints={STEPS}', flush=True)
    for i in range(start, STEPS[-1]):
        batch, p, d = data.train_batch(mix, i, cfg, PHASE, CAM_DROP)
        with sharding.set_mesh(mesh):
            state, info = step_fn(key, state, batch)
        loss, grad, lr = map(float, info)
        if not math.isfinite(loss + grad):
            raise FloatingPointError(f'nonfinite at {i+1}')
        place += p; drop += d; seen += cfg.batch_size; step = i + 1
        if step <= start + 3 or step % 25 == 0:
            msg = dict(step=step, loss=loss, grad=grad, lr=lr, place=place/seen, dropout=drop/seen,
                       elapsed_s=round(time.monotonic()-t0, 2), free_gib=disk_check(0))
            print(json.dumps(msg), flush=True)
            with (ROOT/'logs'/f'{EXP}-train.jsonl').open('a') as f: print(json.dumps(msg), file=f)
        if step in STEPS:
            save(state, cfg)
    print('TRAIN DONE', flush=True)


if __name__ == '__main__':
    main()
