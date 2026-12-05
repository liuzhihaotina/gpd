import json
import numpy as np
import onnxruntime as ort

SH = "/root/autodl-tmp/sla/distill"
NS = json.load(open(f"{SH}/student_shards15d/norm_stats.json"))
dlo = np.array(NS["delta"]["min"], np.float32)
dhi = np.array(NS["delta"]["max"], np.float32)
glo, ghi = NS["grip"]["min"], NS["grip"]["max"]


def dec(y, s):
    o = np.empty((len(y), 6), np.float32)
    o[:, :5] = s[:5] + (y[:, :5] + 1) / 2 * (dhi - dlo) + dlo
    o[:, 5] = (y[:, 5] + 1) / 2 * (ghi - glo) + glo
    return o


sess = ort.InferenceSession(f"{SH}/ckpt15d/student_safe_15ch_160_w128_innorm.onnx",
                            providers=["CPUExecutionProvider"])
iname = sess.get_inputs()[0].name
z = np.load(f"{SH}/student_shards15d/shard_0026.npz", allow_pickle=True)
print("rows", len(z["x"]), "x", z["x"].shape, flush=True)


def build15(x9, sn, S=160):
    planes = np.round((sn + 1.0) * 127.5).clip(0, 255).astype(np.uint8)   # (6,)
    p3 = np.broadcast_to(planes[:, None, None], (6, S, S))
    return np.concatenate([x9, p3], 0).astype(np.uint8)
errs = []
for i in range(60):
    x = build15(z["x"][i], z["state_norm"][i])
    state, ygt = z["state"][i], z["y_gt"][i]
    raw = sess.run(None, {iname: x[None]})[0][0]
    errs.append(np.abs(dec(raw, state) - dec(ygt, state)).mean(0) * 1000)
    if i < 2:
        print(f"row{i} state", np.round(state, 3).tolist(), flush=True)
        print("   ygt0", np.round(ygt[0], 3).tolist(), flush=True)
        print("   raw0", np.round(raw[0], 3).tolist(), flush=True)
        print("   pred0", np.round(dec(raw, state)[0], 3).tolist(),
              " gt0", np.round(dec(ygt, state)[0], 3).tolist(), flush=True)

E = np.array(errs)
print("per-dim", np.round(E.mean(0), 2).tolist(), "overall", round(float(E.mean()), 2), flush=True)
# 常见错法一：忘记把 state 加回前 5 维
wrong = np.abs(dec(raw, np.zeros(6)) - dec(z["y_gt"][0], z["state"][0])).mean() * 1000
print("错法A 忘记加 state:", round(float(wrong), 1), "pulse", flush=True)
# 常见错法二：把归一化值直接当 pulse 比
wrong2 = np.abs(raw[0] - z["y_gt"][0]).mean() * 1000
print("错法B 归一化直接*1000:", round(float(wrong2), 1), "pulse", flush=True)
