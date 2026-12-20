"""Install the tested Windows x64 environment in an isolated Python 3.12 venv."""
import hashlib
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import sysconfig
import tempfile
import venv
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[1]
PYTHON = ROOT / ".venv/Scripts/python.exe"
ORIGINAL = "harfang-3.2.7-py3-none-win_amd64.whl"
SHA256 = "56e03f01a2bd034e04dab98e197c226621574b50c07b08e55b11c6b9199d2f6f"


def run(module, *args):
    subprocess.run([PYTHON, "-m", module, *args], check=True)


def main():
    if (sys.version_info[:2] != (3, 12) or platform.python_implementation() != "CPython"
            or sysconfig.get_platform() != "win-amd64"):
        sys.exit("Run with 64-bit Windows CPython 3.12.")
    if not PYTHON.exists():
        venv.create(PYTHON.parents[1], with_pip=True)
    subprocess.run([PYTHON, "-c", "import sys; sys.exit(sys.version_info[:2] != (3, 12))"], check=True)
    run("pip", "install", "wheel==0.48.0")
    with tempfile.TemporaryDirectory() as folder:
        run("pip", "download", "--no-deps", "--only-binary=:all:", "-d", folder, "harfang==3.2.7")
        original = Path(folder, ORIGINAL)
        if hashlib.sha256(original.read_bytes()).hexdigest() != SHA256:
            sys.exit("Unexpected Harfang wheel. Check the upstream package before rebuilding.")
        # The published filename says py3-none, but WHEEL says cp38-cp38.
        # Match the internal name first, then build only for our tested interpreter.
        named = Path(folder, "harfang-3.2.7-cp38-cp38-win_amd64.whl")
        shutil.copyfile(original, named)
        run("wheel", "tags", "--python-tag", "cp312", "--abi-tag", "cp312", "--build", "1", named)
        rebuilt = Path(folder, "harfang-3.2.7-1-cp312-cp312-win_amd64.whl")
        with ZipFile(original) as old, ZipFile(rebuilt) as new:
            for name in old.namelist():
                if not name.endswith(("/WHEEL", "/RECORD", "/")) and old.read(name) != new.read(name):
                    sys.exit(f"Unexpected change to {name}")
        run("pip", "install", "--force-reinstall", "--no-deps", rebuilt)
    run("pip", "install", "-r", ROOT / "source/requirements.txt", "pytest")
    run("pip", "check")
    subprocess.run([PYTHON, "-c", "import harfang as hg; hg.Scene()"], check=True)


if __name__ == "__main__":
    main()
