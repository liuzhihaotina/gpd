"""Small CPU-only mask/gradient and Orbax resume round-trip in a private scratch directory."""
import dataclasses
from pathlib import Path
import tempfile

from flax import nnx
import jax
import jax.numpy as jnp
import numpy as np
import optax

import fit
from openpi.training.utils import TrainState


def main():
    mask = jnp.array([[True, True], [True, False]])
    values = jnp.array([[1., 3.], [4., 999.]])
    np.testing.assert_allclose(fit.masked_mean(values, mask), 3.)
    np.testing.assert_allclose(jax.grad(fit.masked_mean)(values, mask), [[.25, .25], [.5, 0.]])
    print('MASK OK: per-window reduction, zero padded gradient')
    cfg = dataclasses.replace(fit.config(), freeze_filter=nnx.PathContains('bias'))
    model = nnx.Linear(6, 2, rngs=nnx.Rngs(22))
    graph, params = nnx.split(model)
    tx = optax.adam(1e-4)
    state = TrainState(step=jnp.array(0), params=params, model_def=graph,
                       opt_state=tx.init(params.filter(cfg.trainable_filter)), tx=tx, ema_decay=None)
    trained = dataclasses.replace(state, step=jnp.array(500),
                                  params=jax.tree.map(lambda v: v + 1, params))
    with tempfile.TemporaryDirectory(dir=fit.ROOT/'tmp') as scratch:
        fit.CKPT = Path(scratch)
        fit.save(trained, cfg)
        restored = fit.restore(state, cfg, 500)
        result = restored.params.to_pure_dict()
        for name in ('kernel', 'bias'):
            expected = params.to_pure_dict()[name] + (1 if name == 'kernel' else 0)
            np.testing.assert_allclose(result[name], expected)
        assert int(restored.step) == 500
        for x, y in zip(jax.tree.leaves(state.opt_state), jax.tree.leaves(restored.opt_state), strict=True):
            np.testing.assert_equal(np.asarray(x), np.asarray(y))
    print('RESUME OK: compact trainable params + optimizer + frozen base')


if __name__ == '__main__':
    main()
