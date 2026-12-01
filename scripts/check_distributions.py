#!/usr/bin/env python3
"""Check that source, wheel and sdist ship identical Python modules and versions."""

import argparse
import configparser
from email.parser import BytesParser
from pathlib import Path
import re
import tarfile
import xml.etree.ElementTree as ET
import zipfile


def check_distributions(root, dist):
    source = {p.relative_to(root / "src").as_posix(): p.read_bytes()
              for p in (root / "src" / "dataloader").rglob("*.py")}
    wheels = list(dist.glob("*.whl"))
    sdists = list(dist.glob("*.tar.gz"))
    if len(wheels) != 1 or len(sdists) != 1:
        raise ValueError("use a clean dist directory with exactly one wheel and one sdist")
    with zipfile.ZipFile(wheels[0]) as archive:
        wheel = {name: archive.read(name) for name in archive.namelist()
                 if name.startswith("dataloader/") and name.endswith(".py")}
        metadata_name = next(name for name in archive.namelist() if name.endswith(".dist-info/METADATA"))
        metadata = BytesParser().parsebytes(archive.read(metadata_name))
        entry_name = next(name for name in archive.namelist() if name.endswith(".dist-info/entry_points.txt"))
        entries = configparser.ConfigParser()
        entries.read_string(archive.read(entry_name).decode())
        if any("player" in name for name in entries["console_scripts"]):
            raise ValueError("Python installation must not expose a ROS-dependent player command")
        if not any(Path(name).name == "LICENSE" for name in archive.namelist()):
            raise ValueError("wheel is missing LICENSE")
    with tarfile.open(sdists[0]) as archive:
        members = {"/".join(Path(m.name).parts[1:]): m for m in archive.getmembers() if m.isfile()}
        sdist = {name[4:]: archive.extractfile(m).read()
                 for name, m in members.items() if name.startswith("src/dataloader/") and name.endswith(".py")}
        forbidden = {"CMakeLists.txt", "package.xml", "config", "docs", "launch", "scripts", "tests"}
        unexpected = sorted(name for name in members if Path(name).parts[0] in forbidden)
        if unexpected:
            raise ValueError("unexpected files in Python sdist: {}".format(unexpected))
        if not {"README.md", "LICENSE"}.issubset(members):
            raise ValueError("sdist must include README.md and LICENSE")
        sdist_metadata = BytesParser().parsebytes(archive.extractfile(members["PKG-INFO"]).read())
    for label, modules in (("wheel", wheel), ("sdist", sdist)):
        if modules != source:
            changed = sorted(set(source) ^ set(modules) | {k for k in source.keys() & modules.keys() if source[k] != modules[k]})
            raise ValueError("{} modules differ from source: {}".format(label, changed))
    versions = {
        re.search(r'version="([^"]+)"', (root / "setup.py").read_text()).group(1),
        re.search(r'__version__ = "([^"]+)"', (root / "src/dataloader/__init__.py").read_text()).group(1),
        ET.parse(root / "package.xml").getroot().findtext("version"),
        metadata["Version"], sdist_metadata["Version"],
    }
    if len(versions) != 1:
        raise ValueError("source and package versions differ: {}".format(versions))
    print("{} modules match source, wheel and sdist; version {}".format(len(source), versions.pop()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dist", type=Path, default=Path("dist"))
    args = parser.parse_args()
    check_distributions(Path(__file__).resolve().parents[1], args.dist)


if __name__ == "__main__":
    main()
