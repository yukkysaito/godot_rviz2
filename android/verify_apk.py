"""Check that a debug export contains the selected native builds and DDS profile."""
import argparse
from pathlib import Path
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
PROFILE = "addons/godot_rviz2/android/dds.cfg"


def verify(apk, require_both=False):
    with ZipFile(apk) as archive:
        if archive.read("assets/" + PROFILE) != (ROOT / "godot-project" / PROFILE).read_bytes():
            raise ValueError("APK DDS profile differs from the prepared project")
        for abi, arch in (("x86_64", "x86_64"), ("arm64-v8a", "arm64")):
            library = ROOT / ".android" / abi / "libviewer.so"
            member = f"lib/{abi}/libviewer.{arch}.so"
            if not require_both and not library.exists() and member not in archive.namelist():
                continue
            if archive.read(member) != library.read_bytes():
                raise ValueError(f"Stale native library for {abi}")
            print(f"Verified {abi} viewer")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("apk", type=Path)
    parser.add_argument("--require-both", action="store_true")
    args = parser.parse_args()
    verify(args.apk, args.require_both)
