import argparse
import shutil
from pathlib import Path


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--src", required=True, help="Root directory containing nested raw JSON logs")
    parser.add_argument("--dst", required=True, help="Flat output directory for bam.process")
    args = parser.parse_args()

    src = Path(args.src)
    dst = Path(args.dst)
    dst.mkdir(parents=True, exist_ok=True)

    count = 0
    for json_file in sorted(src.rglob("*.json")):
        target = dst / f"{json_file.parent.name}__{json_file.name}"
        shutil.copy2(json_file, target)
        count += 1

    print(f"copied={count}")
    print(f"dst={dst}")


if __name__ == "__main__":
    main()
