import gzip
import sys
from pathlib import Path


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: gzip_file.py <src> <dst> <gzip-name>", file=sys.stderr)
        return 2

    src = Path(sys.argv[1])
    dst = Path(sys.argv[2])
    gzip_name = sys.argv[3]

    dst.parent.mkdir(parents=True, exist_ok=True)
    with src.open("rb") as f_in, dst.open("wb") as raw_out:
        with gzip.GzipFile(
            filename=gzip_name,
            mode="wb",
            fileobj=raw_out,
            compresslevel=9,
            mtime=0,
        ) as f_out:
            f_out.write(f_in.read())

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
