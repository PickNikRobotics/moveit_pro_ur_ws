"""Generate a seamless blue polypropylene texture set for the calibrated_bin totes.

Replaces a grey albedo-only texture. Two things were wrong with that one and both are
visible under a path tracer:

    - It supplied only a colour map, so roughness and surface relief had nothing to read
      and the plastic rendered as flat tinted cardboard.
    - It was shared with calibrated_table and wrapped with MuJoCo's default 2D projection,
      so its moulded ribs stretched to whatever each face happened to measure. On the
      table's large faces that reads as banding rather than as moulding. The table now has
      its own materials and this set is `texuniform="true"` with a world-scaled repeat, so
      one rib is one rib everywhere.

Surface properties are taken from photographs of the real tote (a grey straight-wall
container); the colour is not, because a grey bin makes an already grey scene duller. The
photographs settled two things that were previously guessed:

    - The wall is *smooth*. The earlier version moulded six reinforcement ribs into the
      normal map; the real container has none on its inner faces, just a rounded fillet at
      the bottom and a rim. Ribs were inventing relief that is not there.
    - It is satin, not matte. A cracker box sitting in the tote reflects clearly enough to
      read its lettering, which is nothing like the 0.42 roughness it had. 0.32 matches.

Maps written:
    - albedo: injection-moulded blue with low-frequency shade drift and fine speckle.
    - orm: red 255 (Nyx ignores baked AO -- measured), green ~0.42 roughness for a matte
      sheen that still catches the overhead fixtures, blue 0 (dielectric).
    - normal: the moulded reinforcement ribs, plus a faint orange-peel texture that
      injection moulding always leaves.

Run from anywhere; outputs next to this script:
    python3 generate_tote_plastic.py
"""

from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent

SIZE = 512
BASE_RGB = (30, 74, 148)       # Uline-style container blue
SHADE_DRIFT = 1.2              # peak-to-peak levels; the real container is near-uniform
SPECKLE = 4                    # fine pigment speckle, greyscale so hue never drifts
ROUGHNESS = 0.32               # satin: the real tote mirrors a box well enough to read it
ROUGHNESS_VARIATION = 0.010
SCUFF_TILT_DEG = 0.5           # the fine scuffing a used tote carries
ORANGE_PEEL_DEG = 1.1
SEED = 20260916


def _tileable_noise(rng: np.random.Generator, size: int, cycles: int) -> np.ndarray:
    """Smooth field in [-1, 1] that wraps exactly, built from integer-cycle sinusoids."""
    u = np.linspace(0.0, 2.0 * np.pi, size, endpoint=False)
    x, y = np.meshgrid(u, u, indexing="xy")
    field = np.zeros((size, size), dtype=np.float64)
    for _ in range(6):
        kx, ky = rng.integers(1, cycles + 1, size=2)
        phase = rng.uniform(0.0, 2.0 * np.pi)
        field += np.sin(kx * x + ky * y + phase) / (1.0 + kx + ky)
    peak = np.abs(field).max()
    return field / peak if peak > 0 else field


def main() -> None:
    rng = np.random.default_rng(SEED)

    # High cycle count on purpose. A tote wall is 0.185 m and one tile is 0.33 m, so a
    # wall shows well under a tile: a few low-frequency lobes read as a gradient painted
    # down the side rather than as moulding variation.
    shade = _tileable_noise(rng, SIZE, cycles=14)
    speckle = rng.normal(0.0, 1.0, size=(SIZE, SIZE))
    albedo = np.empty((SIZE, SIZE, 3), dtype=np.uint8)
    for channel, value in enumerate(BASE_RGB):
        level = value + 0.5 * SHADE_DRIFT * shade + SPECKLE * speckle
        albedo[:, :, channel] = np.clip(np.rint(level), 0, 255).astype(np.uint8)
    Image.fromarray(albedo).save(HERE / "tote_plastic_albedo.png")

    # High cycles, tiny amplitude. Broad lobes of roughness became visible rectangular
    # patches once the surface was glossy enough to reflect the sky, because texuniform
    # tiles them per face: the lobe pattern reads as the tile grid.
    gloss = _tileable_noise(rng, SIZE, cycles=22)
    orm = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)
    orm[:, :, 0] = 255
    rough = np.clip(ROUGHNESS + ROUGHNESS_VARIATION * gloss, 0.0, 1.0)
    orm[:, :, 1] = np.rint(rough * 255.0).astype(np.uint8)
    orm[:, :, 2] = 0
    Image.fromarray(orm).save(HERE / "tote_plastic_orm.png")

    # Scuffing: fine, faintly directional scratches from handling and stacking. This is the
    # only relief the real container has on its inner faces.
    scuff = rng.normal(0.0, 1.0, size=(SIZE, SIZE))
    scuff = 0.65 * scuff + 0.35 * np.roll(scuff, 1, axis=1)
    sdy, sdx = np.gradient(scuff)
    sscale = np.tan(np.deg2rad(SCUFF_TILT_DEG)) / max(np.abs(sdx).max(), np.abs(sdy).max(), 1e-12)
    nx, ny = -sdx * sscale, -sdy * sscale

    peel = _tileable_noise(rng, SIZE, cycles=48)
    pdy, pdx = np.gradient(peel)
    pscale = np.tan(np.deg2rad(ORANGE_PEEL_DEG)) / max(np.abs(pdx).max(), np.abs(pdy).max(), 1e-12)
    nx, ny = nx - pdx * pscale, ny - pdy * pscale

    nz = np.ones_like(nx)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz)
    normal = np.empty((SIZE, SIZE, 3), dtype=np.uint8)
    # OpenGL convention (`nor_gl`): G above 128 tilts the normal toward +V. Measured.
    normal[:, :, 0] = np.rint((nx / norm * 0.5 + 0.5) * 255.0).astype(np.uint8)
    normal[:, :, 1] = np.rint((ny / norm * 0.5 + 0.5) * 255.0).astype(np.uint8)
    normal[:, :, 2] = np.rint((nz / norm * 0.5 + 0.5) * 255.0).astype(np.uint8)
    Image.fromarray(normal).save(HERE / "tote_plastic_normal.png")

    print(f"wrote tote_plastic_albedo.png, tote_plastic_orm.png, tote_plastic_normal.png ({SIZE}x{SIZE})")


if __name__ == "__main__":
    main()
