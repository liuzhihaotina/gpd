#!/usr/bin/env python3
"""本地：帧序列 -> GIF（PIL）/ MP4（若有 ffmpeg）。

用法：python3 isaac/30_make_gif.py --frames <dir> --out docs/assets/reach_video.gif
"""
import argparse
import shutil
import subprocess
from pathlib import Path

from PIL import Image

SIM = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--out", default=str(SIM / "docs/assets/reach_video.gif"))
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--step", type=int, default=1)
    args = ap.parse_args()
    files = sorted(Path(args.frames).glob("f*.png"))[::args.step]
    imgs = [Image.open(f).convert("RGB") for f in files]
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    imgs[0].save(out, save_all=True, append_images=imgs[1:],
                 duration=int(1000 / args.fps), loop=0)
    print("GIF:", out, len(imgs), "frames")
    if shutil.which("ffmpeg"):
        ff = "ffmpeg"
    else:
        try:
            import imageio_ffmpeg
            ff = imageio_ffmpeg.get_ffmpeg_exe()
        except ImportError:
            ff = None
    if ff:
        mp4 = out.with_suffix(".mp4")
        subprocess.run([ff, "-y", "-framerate", str(args.fps),
                        "-pattern_type", "glob", "-i", str(Path(args.frames) / "f*.png"),
                        "-c:v", "libx264", "-pix_fmt", "yuv420p", str(mp4)],
                       capture_output=True)
        if mp4.exists():
            print("MP4:", mp4)


if __name__ == "__main__":
    main()
