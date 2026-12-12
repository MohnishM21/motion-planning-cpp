"""Download the Moving AI 2D grid benchmarks into data/movingai/.

    python scripts/download_data.py

N. Sturtevant, "Benchmarks for Grid-Based Pathfinding", IEEE Transactions on
Computational Intelligence and AI in Games 4(2), 2012. https://movingai.com/benchmarks/grids.html
Not all maps may be redistributed, so they are fetched here instead of being
committed. Each scenario line gives a start, a goal and the optimal path length
for 8-connected movement without corner cutting.
"""

import shutil
import urllib.request
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "data" / "movingai"
SETS = ("street", "maze", "dao")
BASE = "https://movingai.com/benchmarks"


def fetch(url, dest):
    if dest.exists():
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    print(f"fetch {url}")
    tmp = dest.with_suffix(".part")
    with urllib.request.urlopen(url, timeout=300) as response, open(tmp, "wb") as fh:
        shutil.copyfileobj(response, fh)
    tmp.replace(dest)


def extract(archive, out_dir):
    """Keep only .map and .scen files, flattened, refusing paths that escape out_dir."""
    out_dir.mkdir(parents=True, exist_ok=True)
    root = out_dir.resolve()
    n = 0
    with zipfile.ZipFile(archive) as zf:
        for info in zf.infolist():
            name = Path(info.filename).name
            if info.is_dir() or not name.endswith((".map", ".scen")):
                continue
            target = (out_dir / name).resolve()
            if target.parent != root:
                raise RuntimeError(f"unsafe path in archive: {info.filename}")
            with zf.open(info) as src, open(target, "wb") as dst:
                shutil.copyfileobj(src, dst)
            n += 1
    return n


def main():
    for s in SETS:
        for kind in ("map", "scen"):
            archive = OUT / "downloads" / f"{s}-{kind}.zip"
            fetch(f"{BASE}/{s}/{s}-{kind}.zip", archive)
            print(f"{s}-{kind}: {extract(archive, OUT / s)} files")


if __name__ == "__main__":
    main()
