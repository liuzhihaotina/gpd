#!/usr/bin/env python3
"""Record what the servo sounds like while it jumps, then describe the sound numerically.

    python3 scripts/servo_audio_probe.py              # gripper 300 ↔ 350, 4 jumps
    python3 scripts/servo_audio_probe.py --control     # same recording, but a big ID3 move
    python3 scripts/servo_audio_probe.py --what idle   # baseline: no motion at all

Why: "有电流一样的声音" cannot be diagnosed by ear alone. The spectrum separates the three
usual causes:
  50/100 Hz peak      -> power supply hum / brown-out
  1–4 kHz whine       -> motor rotating under load (normal for a jump, but should last only
                         while moving)
  broadband + rattle  -> gears / mechanical interference
  nothing above noise -> the noise is not acoustic from the servo

Writes /tmp/servo_<what>_<stamp>.wav and prints RMS + the strongest frequencies inside the
motion windows versus the quiet windows.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import time
import wave
from pathlib import Path

import numpy as np

sys.path.insert(0, '/ws/tools/pure_vision_grasp/scripts')


def record_start(path: Path) -> subprocess.Popen:
    return subprocess.Popen(['arecord', '-D', 'default', '-f', 'cd', '-t', 'wav', str(path)],
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def load(path: Path):
    with wave.open(str(path)) as w:
        n, sr, ch = w.getnframes(), w.getframerate(), w.getnchannels()
        data = np.frombuffer(w.readframes(n), dtype=np.int16).astype(np.float32) / 32768.0
    if ch > 1:
        data = data.reshape(-1, ch).mean(axis=1)
    return data, sr


def band_energy(x, sr, lo, hi):
    if len(x) < 256:
        return 0.0
    win = np.hanning(len(x))
    spec = np.abs(np.fft.rfft(x * win))
    freqs = np.fft.rfftfreq(len(x), 1 / sr)
    sel = (freqs >= lo) & (freqs < hi)
    return float(np.sqrt((spec[sel] ** 2).sum()))


def describe(wav: Path, events: list[tuple[float, float]], t_start: float):
    """Print band energies per motion window, with the first second subtracted as noise."""
    x, sr = load(wav)
    total = len(x) / sr
    print(f'\n录音 {total:.1f}s  {sr} Hz  文件 {wav}')
    floor = float(np.sqrt((x[:int(1.0 * sr)] ** 2).mean()))       # first second = idle
    print(f'底噪 RMS {floor:.5f}（取前 1 秒）')
    base = band_energy(x[:int(1.0 * sr)], sr, 150, 12000)
    print(f'底噪 150Hz-12kHz 能量 {base:.4f}')
    for i, (t0, t1) in enumerate(events, 1):
        a, b = int((t0 - t_start) * sr), int((t1 - t_start) * sr)
        seg = x[max(0, a):min(len(x), b)]
        if len(seg) < sr // 20:
            continue
        rms = float(np.sqrt((seg ** 2).mean()))
        e_hum = band_energy(seg, sr, 40, 150)
        e_mid = band_energy(seg, sr, 150, 1000)
        e_whine = band_energy(seg, sr, 1000, 5000)
        e_hi = band_energy(seg, sr, 5000, 12000)
        spec = np.abs(np.fft.rfft(seg * np.hanning(len(seg))))
        freqs = np.fft.rfftfreq(len(seg), 1 / sr)
        top = freqs[np.argsort(spec)[-3:][::-1]]
        snr = rms / max(floor, 1e-6)
        ratio = (e_mid + e_whine + e_hi) / max(base, 1e-6)
        verdict = '信噪比太低，判不了' if snr < 8 else (
            '宽频噪声为主' if e_mid + e_hi > 2 * e_whine else '电机啸叫为主')
        print(f'  事件{i} t={t0 - t_start:5.2f}-{t1 - t_start:5.2f}s  时长 {t1 - t0:.2f}s  '
              f'RMS {rms:.4f} ({snr:4.1f}× 底噪)  中高频/底噪 {ratio:4.1f}×  → {verdict}')
        print(f'      频段能量  低频(<150Hz) {e_hum:8.4f}  中频 {e_mid:8.4f}  '
              f'电机啸叫(1-5k) {e_whine:8.4f}  高频 {e_hi:8.4f}')
        print(f'      最强频率  ' + '  '.join(f'{f:.0f} Hz' for f in top if f > 150))
    print('\n判读：50/100 Hz 突出 → 电源；1–5 kHz 突出且只持续运动期间 → 电机负载（正常）；'
          '\n      中频+高频都很大且持续 → 齿轮/干涉；事件与底噪同一量级 → 没录到声音')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--what', choices=('gripper', 'axis3', 'idle'), default='gripper')
    ap.add_argument('--from', dest='lo', type=int, default=300)
    ap.add_argument('--to', dest='hi', type=int, default=350)
    ap.add_argument('--jumps', type=int, default=4)
    ap.add_argument('--seconds', type=float, default=12.0)
    ap.add_argument('--control', action='store_true', help='same as --what axis3')
    ap.add_argument('--out', type=Path)
    args = ap.parse_args()
    what = 'axis3' if args.control else args.what
    wav = args.out or Path(f'/tmp/servo_{what}_{time.strftime("%Y%m%d_%H%M%S")}.wav')
    wav.parent.mkdir(parents=True, exist_ok=True)

    from step_client import StepChannel

    rec = record_start(wav)
    t0 = time.time()
    events: list[tuple[float, float]] = []
    time.sleep(1.0)                                  # baseline
    with StepChannel() as ch:
        cur = (ch.call({'cmd': 'state'}).get('axes') or {})
        print('起点', cur)
        for i in range(args.jumps):
            if what == 'idle':
                time.sleep(0.8)
                continue
            t_start = time.time()
            if what == 'gripper':
                tgt = args.hi if i % 2 == 0 else args.lo
                ch.call({'cmd': 'open', 'to': tgt, 'tolerance': 8})
            else:
                d = 60 if i % 2 == 0 else -60
                ch.call({'cmd': 'apply', 'deltas': {'3': d}, 'max_step': 80, 'tolerance': 10})
            events.append((t_start, time.time()))
            time.sleep(0.8)
    time.sleep(0.5)
    rec.terminate()
    rec.wait(timeout=5)

    describe(wav, events, t0)


if __name__ == '__main__':
    main()
