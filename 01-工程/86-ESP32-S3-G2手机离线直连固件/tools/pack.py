from pathlib import Path
import gzip
root = Path(__file__).resolve().parents[1]
src = (root / 'web/dashboard.html').read_bytes()
dst = root / 'main/dashboard.gz'
compressed = gzip.compress(src, compresslevel=9, mtime=0)
if not dst.exists() or dst.read_bytes()!=compressed:
    dst.write_bytes(compressed)
