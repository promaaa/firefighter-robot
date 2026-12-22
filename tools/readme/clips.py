"""Cut the three README clips from the original videos (they are not in git). Needs ffmpeg and pillow.

    python tools/readme/clips.py extinguish IMG_7690_sdr.mov docs/img/demo-extinguish.webp
    python tools/readme/clips.py walk       <lab walk video>  docs/img/demo-walk.webp
    python tools/readme/clips.py turn       <lab turn video>  docs/img/demo-turn.webp

The phone recorded IMG_7690.MOV in HDR. Export seconds 140 to 150 to SDR first (we used avconvert on macOS).
"""
import glob
import subprocess
import sys
import tempfile

from PIL import Image

# start (s), length (s), frames per second, hold of the last frame (ms), ffmpeg filter
CLIPS = {
    "extinguish": (5.6, 3.2, 20, 1500,
                   "[0:v]fps=20,split[a][b];[a]crop=1440:1080:380:0,scale=1200:900:flags=lanczos[m];"
                   "[b]crop=380:285:450:795,scale=480:360:flags=lanczos,pad=488:368:4:4:white[i];[m][i]overlay=24:24"),
    "walk": (17.0, 8.4, 15, 1000, "[0:v]fps=15,scale=720:720:flags=lanczos"),
    "turn": (45.9, 6.7, 15, 250, "[0:v]fps=15,crop=920:920:80:160,scale=720:720:flags=lanczos"),
}

name, src, out = sys.argv[1:4]
start, length, fps, hold, graph = CLIPS[name]
with tempfile.TemporaryDirectory() as tmp:
    subprocess.run(["ffmpeg", "-v", "error", "-ss", str(start), "-t", str(length), "-i", src,
                    "-filter_complex", graph, f"{tmp}/%03d.png"], check=True)
    frames = [Image.open(f).convert("RGB") for f in sorted(glob.glob(f"{tmp}/*.png"))]
durations = [round(1000 / fps)] * (len(frames) - 1) + [hold]
frames[0].save(out, save_all=True, append_images=frames[1:], duration=durations, loop=0, quality=78, method=3)
print(out, len(frames), "frames")
