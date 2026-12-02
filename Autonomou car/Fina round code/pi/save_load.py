#!/usr/bin/env python3
"""Auto-path SAVE/LOAD for the UAMC Pi code.

Auto-selected base path:
  1. $UAMC_HOME  (if set)
  2. ~/uamc_car  (default, created if missing)

Commands:
  save   -> snapshot pi/*.py + config.yaml into <base>/snapshots/<timestamp>/
            and refresh <base>/latest/
  load   -> copy the newest snapshot's files back into this pi/ folder
  where  -> print the auto-selected base path
"""
import os
import sys
import shutil
import glob
import time
from pathlib import Path


def base_path() -> Path:
    env = os.environ.get("UAMC_HOME")
    base = Path(env).expanduser() if env else (Path.home() / "uamc_car")
    (base / "snapshots").mkdir(parents=True, exist_ok=True)
    (base / "latest").mkdir(parents=True, exist_ok=True)
    return base


def source_dir() -> Path:
    # pi/ next to this script, or current dir if we're already inside pi/
    here = Path(__file__).resolve().parent
    if (here / "pi").is_dir():
        return here / "pi"
    return here


def files_to_copy(src: Path):
    pats = ["*.py", "config.yaml", "requirements.txt"]
    out = []
    for p in pats:
        out += [Path(f) for f in glob.glob(str(src / p))]
    return [f for f in out if f.name != Path(__file__).name]


def do_save():
    base = base_path()
    src = source_dir()
    stamp = time.strftime("%Y%m%d_%H%M%S")
    snap = base / "snapshots" / stamp
    snap.mkdir(parents=True, exist_ok=True)
    n = 0
    for f in files_to_copy(src):
        shutil.copy2(f, snap / f.name)
        shutil.copy2(f, base / "latest" / f.name)
        n += 1
    print(f"[save] {n} files -> {snap}")
    print(f"[save] latest copy -> {base / 'latest'}")


def do_load():
    base = base_path()
    snaps = sorted((base / "snapshots").glob("*"))
    chosen = snaps[-1] if snaps else (base / "latest")
    dst = source_dir()
    dst.mkdir(parents=True, exist_ok=True)
    n = 0
    for f in chosen.glob("*"):
        if f.is_file():
            shutil.copy2(f, dst / f.name)
            n += 1
    print(f"[load] restored {n} files")
    print(f"[load] from -> {chosen}")
    print(f"[load] into -> {dst}")


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "where"
    if cmd == "save":
        do_save()
    elif cmd == "load":
        do_load()
    elif cmd == "where":
        print(base_path())
    else:
        print("usage: python3 save_load.py {save|load|where}")
        sys.exit(1)


if __name__ == "__main__":
    main()
