"""Step 5 of the README video: add a glow around the flames and write the looping WebP. Needs pillow and numpy.

python tools/readme/hero/encode.py WORK docs/img/hero.webp
"""

from PIL import Image, ImageFilter
from multiprocessing import Pool
import numpy as np, sys

WORK, OUT = sys.argv[1:3]
H, W = 570, 1200
y, x = np.mgrid[-1 : 1 : H * 1j, -1 : 1 : W * 1j]
VG = (1 - 0.25 * np.clip(x * x * 0.75 + y * y * 0.6 - 0.35, 0, 1))[..., None]


def g(i):
    a = np.asarray(Image.open(f"{WORK}/frames/{i:04d}.png").convert("RGB")).astype(np.float32) / 255
    hot = np.clip((a - 0.55) / 0.45, 0, 1) * np.clip((a[..., :1] - a[..., 2:]) * 2.2, 0, 1)
    h = Image.fromarray((hot * 255).astype("uint8"))
    k = sum(
        w * np.asarray(h.filter(ImageFilter.GaussianBlur(r))).astype(np.float32) / 255
        for r, w in ((7, 0.2), (27, 0.26), (78, 0.28))
    )
    return Image.fromarray(
        ((1 - (1 - a) * (1 - np.clip(k * np.array([1, 0.55, 0.25]), 0, 1))) * VG * 255).clip(0, 255).astype("uint8")
    )


if __name__ == "__main__":
    F = Pool(6).map(g, range(24, 206))
    F[0].save(
        OUT, save_all=True, append_images=F[1:], duration=[42] * (len(F) - 1) + [1800], loop=0, quality=82, method=3
    )
