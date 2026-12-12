#!/usr/bin/env python3
"""本地：合成多机位同屏 / 10 秒长视频 / 真实-仿真同步对比。

用法：python3 isaac/33_compose_videos.py --replica /tmp/frames_replica300 --reach /tmp/frames_reach300 \
        --real-ep /home/dir/ws/tools/diffusion_grasp/data/episodes/20261202_011553_manual
"""
import argparse
import subprocess
from pathlib import Path

from PIL import Image, ImageDraw

SIM = Path(__file__).resolve().parent.parent
OUT = SIM / "docs/assets"


def ff():
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def to_mp4(frames_dir, out, fps, pattern="f*.png"):
    subprocess.run([ff(), "-y", "-framerate", str(fps), "-pattern_type", "glob",
                    "-i", str(Path(frames_dir) / pattern),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", str(out)], capture_output=True)
    print("MP4:", out)


def gif(files, out, fps):
    ims = [Image.open(f).convert("RGB") for f in files]
    ims[0].save(out, save_all=True, append_images=ims[1:], duration=int(1000 / fps), loop=0)
    print("GIF:", out, len(ims))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--replica", required=True)
    ap.add_argument("--reach", required=True)
    ap.add_argument("--real-ep", required=True)
    args = ap.parse_args()
    rep = Path(args.replica)
    reach = Path(args.reach)
    OUT.mkdir(parents=True, exist_ok=True)

    # 1) 外部视角 10 秒
    to_mp4(rep / "ext", OUT / "replica_ext_10s.mp4", 30)
    gif(sorted((rep / "ext").glob("f*.png"))[::3], OUT / "replica_ext_10s.gif", 10)
    # 2) reach 彩色 10 秒
    to_mp4(reach, OUT / "reach_color_10s.mp4", 30)
    gif(sorted(reach.glob("f*.png"))[::3], OUT / "reach_color_10s.gif", 10)
    # 3) 三机位同屏
    multi = Path("/tmp/multi_frames"); multi.mkdir(exist_ok=True)
    exts = sorted((rep / "ext").glob("f*.png"))
    kept = 0
    for i, fe in enumerate(exts):
        try:
            e = Image.open(fe).convert("RGB")
            t = Image.open(rep / "third" / fe.name).convert("RGB").resize((640, 240))
            w = Image.open(rep / "wrist" / fe.name).convert("RGB").resize((640, 240))
        except Exception:
            continue
        canvas = Image.new("RGB", (1488, 480), (255, 255, 255))
        canvas.paste(e, (0, 0)); canvas.paste(t, (848, 0)); canvas.paste(w, (848, 240))
        d = ImageDraw.Draw(canvas)
        d.text((5, 5), f"ext D435i-view  t={i/30:.2f}s", fill=(255, 255, 0))
        d.text((853, 5), "third", fill=(255, 255, 0))
        d.text((853, 245), "wrist", fill=(255, 255, 0))
        canvas.save(multi / f"f{kept:03d}.png")
        kept += 1
    print("multicam frames kept:", kept)
    to_mp4(multi, OUT / "replica_multicam_10s.mp4", 30)
    gif(sorted(multi.glob("f*.png"))[::3], OUT / "replica_multicam_10s.gif", 10)
    # 4) 真实 vs 仿真 同步（按步序号对齐）
    real_frames = sorted(Path(args.real_ep, "frames").glob("*_ext.jpg"))
    n = len(real_frames)
    sim_exts = sorted((rep / "ext").glob("f*.png"))
    sync = Path("/tmp/sync_frames"); sync.mkdir(exist_ok=True)
    for k, rf in enumerate(real_frames):
        si = int(k * (len(sim_exts) - 1) / max(n - 1, 1))
        r = Image.open(rf).convert("RGB").resize((848, 480))
        s = Image.open(sim_exts[si]).convert("RGB")
        canvas = Image.new("RGB", (1696, 500), (255, 255, 255))
        canvas.paste(r, (0, 20)); canvas.paste(s, (848, 20))
        d = ImageDraw.Draw(canvas)
        d.text((5, 2), f"REAL D435i  step {k:02d}", fill=(0, 0, 0))
        d.text((853, 2), f"SIM replica  frame {si:03d} (step-aligned, not time-synced)", fill=(0, 0, 0))
        canvas.save(sync / f"f{k:03d}.png")
    to_mp4(sync, OUT / "real_vs_sim_sync.mp4", 2)
    gif(sorted(sync.glob("f*.png")), OUT / "real_vs_sim_sync.gif", 2)


if __name__ == "__main__":
    main()
