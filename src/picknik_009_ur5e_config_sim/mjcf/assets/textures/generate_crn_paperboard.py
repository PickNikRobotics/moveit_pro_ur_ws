"""Generate the shared surface maps for coated recycled paperboard (CRN) cartons.

CRN is the stock grocery cartons are printed on: recycled fibre with a clay coating that
takes the litho print. What matters visually is that it is *coated* -- it has a real satin
sheen and a broad soft highlight, not the dead matte the cartons were rendered with
(`specular="0.0"` and no roughness at all, so they fell back to name heuristics).

Only roughness and surface relief are generated here. Each carton keeps its own printed
artwork as the albedo; this pair is shared by all of them.

The maps are authored at 1:1 with the artwork rather than tiled, because MuJoCo applies
`texrepeat` to every layer of a material at once -- tiling the grain would tile the print
with it. So the grain is carried at high frequency inside the map instead.

Maps written:
    - crn_orm: red 255 (Nyx ignores baked AO -- measured), green the roughness, blue 0.
      Roughness 0.36 with a little variation: coated stock, not uncoated kraft.
    - crn_normal: fibre texture through the coating, plus the faint broad undulation a
      sheet takes from being folded and filled.

Run from anywhere; outputs next to this script:
    python3 generate_crn_paperboard.py
"""

from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent

SIZE = 1024
ROUGHNESS = 0.36
ROUGHNESS_VARIATION = 0.035
FIBRE_TILT_DEG = 0.7
SHEET_TILT_DEG = 0.25
SEED = 20260918


def _tileable_noise(rng: np.random.Generator, size: int, cycles: int) -> np.ndarray:
    """Smooth field in [-1, 1] that wraps exactly, from integer-cycle sinusoids."""
    u = np.linspace(0.0, 2.0 * np.pi, size, endpoint=False)
    x, y = np.meshgrid(u, u, indexing="xy")
    field = np.zeros((size, size), dtype=np.float64)
    for _ in range(6):
        kx, ky = rng.integers(1, cycles + 1, size=2)
        phase = rng.uniform(0.0, 2.0 * np.pi)
        field += np.sin(kx * x + ky * y + phase) / (1.0 + kx + ky)
    peak = np.abs(field).max()
    return field / peak if peak > 0 else field


def _encode_normal(nx: np.ndarray, ny: np.ndarray) -> np.ndarray:
    nz = np.ones_like(nx)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz)
    out = np.empty(nx.shape + (3,), dtype=np.uint8)
    # OpenGL convention (`nor_gl`): G above 128 tilts the normal toward +V. Measured.
    out[:, :, 0] = np.rint((nx / norm * 0.5 + 0.5) * 255.0).astype(np.uint8)
    out[:, :, 1] = np.rint((ny / norm * 0.5 + 0.5) * 255.0).astype(np.uint8)
    out[:, :, 2] = np.rint((nz / norm * 0.5 + 0.5) * 255.0).astype(np.uint8)
    return out


def main() -> None:
    rng = np.random.default_rng(SEED)

    gloss = _tileable_noise(rng, SIZE, cycles=9)
    orm = np.zeros((SIZE, SIZE, 3), dtype=np.uint8)
    orm[:, :, 0] = 255
    rough = np.clip(ROUGHNESS + ROUGHNESS_VARIATION * gloss, 0.0, 1.0)
    orm[:, :, 1] = np.rint(rough * 255.0).astype(np.uint8)
    orm[:, :, 2] = 0
    Image.fromarray(orm).save(HERE / "crn_orm.png")

    # Fibre: high frequency and slightly directional, the way a paper web lies.
    fibre = rng.normal(0.0, 1.0, size=(SIZE, SIZE))
    fibre = 0.6 * fibre + 0.4 * np.roll(fibre, 1, axis=1)
    fdy, fdx = np.gradient(fibre)
    fscale = np.tan(np.deg2rad(FIBRE_TILT_DEG)) / max(np.abs(fdx).max(), np.abs(fdy).max(), 1e-12)

    sheet = _tileable_noise(rng, SIZE, cycles=3)
    sdy, sdx = np.gradient(sheet)
    sscale = np.tan(np.deg2rad(SHEET_TILT_DEG)) / max(np.abs(sdx).max(), np.abs(sdy).max(), 1e-12)

    nx = -(fdx * fscale) - (sdx * sscale)
    ny = -(fdy * fscale) - (sdy * sscale)
    Image.fromarray(_encode_normal(nx, ny)).save(HERE / "crn_normal.png")

    print(f"wrote crn_orm.png, crn_normal.png ({SIZE}x{SIZE})")
    print(f"  roughness {ROUGHNESS} +/- {ROUGHNESS_VARIATION} -> green {orm[:, :, 1].min()}..{orm[:, :, 1].max()}")


if __name__ == "__main__":
    main()
