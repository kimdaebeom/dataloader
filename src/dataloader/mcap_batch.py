"""Recursive batch conversion for supported ROS 2 MCAP bags."""

import argparse
import os
import shutil
import tempfile
from pathlib import Path

from .converter import convert_dataset
from .validation import validate_dataset


def discover_mcap_bags(source_root):
    """Return ``(sequence_name, bag_directory)`` pairs below a source root."""
    source_root = Path(source_root).expanduser().resolve()
    if not source_root.is_dir():
        raise FileNotFoundError("source root not found: {}".format(source_root))
    discovered = []
    names = set()
    for metadata_path in sorted(source_root.rglob("metadata.yaml")):
        bag_dir = metadata_path.parent
        relative = bag_dir.relative_to(source_root)
        sequence = "__".join(relative.parts)
        if not sequence:
            sequence = source_root.name
        if sequence in names:
            raise ValueError("duplicate generated sequence name: {}".format(sequence))
        names.add(sequence)
        discovered.append((sequence, bag_dir))
    if not discovered:
        raise FileNotFoundError(
            "no ROS 2 bag metadata found under {}".format(source_root)
        )
    return discovered


def _publish_from_scratch(source, destination, overwrite):
    destination.parent.mkdir(parents=True, exist_ok=True)
    transfer_root = Path(
        tempfile.mkdtemp(
            prefix=".{}.transfer-".format(destination.name),
            dir=str(destination.parent),
        )
    )
    payload = transfer_root / "payload"
    backup = transfer_root / "previous"
    try:
        shutil.copytree(str(source), str(payload))
        report = validate_dataset(payload)
        if not report.ok:
            raise RuntimeError(
                "copied sequence failed validation: {}".format(
                    "; ".join(issue.message for issue in report.errors)
                )
            )
        if destination.exists():
            if not overwrite:
                raise FileExistsError(
                    "destination already exists: {}".format(destination)
                )
            os.replace(str(destination), str(backup))
        try:
            os.replace(str(payload), str(destination))
        except Exception:
            if backup.exists() and not destination.exists():
                os.replace(str(backup), str(destination))
            raise
        if backup.exists():
            shutil.rmtree(str(backup))
    finally:
        shutil.rmtree(str(transfer_root), ignore_errors=True)


def convert_mcap_bags(
    source_root,
    output_root,
    overwrite=False,
    verbose=False,
    scratch_root=None,
):
    """Recursively convert supported MCAP bags and return result dictionaries."""
    results = []
    output_root = Path(output_root).expanduser().resolve()
    scratch_root = (
        Path(scratch_root).expanduser().resolve() if scratch_root is not None else None
    )
    if scratch_root is not None and (
        scratch_root == output_root
        or scratch_root in output_root.parents
        or output_root in scratch_root.parents
    ):
        raise ValueError("scratch root and output root must not overlap")
    existing_output_parent = output_root
    while (
        not existing_output_parent.exists()
        and existing_output_parent != existing_output_parent.parent
    ):
        existing_output_parent = existing_output_parent.parent
    if os.statvfs(str(existing_output_parent)).f_flag & os.ST_RDONLY:
        raise OSError("output filesystem is read-only: {}".format(output_root))
    for sequence, bag_dir in discover_mcap_bags(source_root):
        destination = output_root / "ros2_mcap" / sequence
        if destination.exists() and not overwrite:
            if verbose:
                print("skip existing: {}".format(destination), flush=True)
            continue
        conversion_root = scratch_root or output_root
        converted = convert_dataset(
            dataset="ros2_mcap",
            source=bag_dir,
            output_root=conversion_root,
            sequence=sequence,
            link_mode="copy",
            overwrite=True if scratch_root is not None else overwrite,
            verbose=verbose,
        )
        if not converted["ok"]:
            raise RuntimeError(
                "conversion incomplete for {}: {} missing files".format(
                    sequence,
                    len(converted["missing_files"]),
                )
            )
        report = validate_dataset(converted["sequence_dir"])
        if not report.ok:
            raise RuntimeError(
                "converted sequence failed validation: {}".format(
                    "; ".join(issue.message for issue in report.errors)
                )
            )
        if scratch_root is not None:
            if verbose:
                print("publish       : {}".format(destination), flush=True)
            _publish_from_scratch(
                converted["sequence_dir"],
                destination,
                overwrite,
            )
            shutil.rmtree(str(converted["sequence_dir"]))
            converted["sequence_dir"] = destination
            converted["timeline_path"] = destination / "timeline.csv"
            converted["manifest_path"] = destination / "manifest.yaml"
        results.append(converted)
    return results


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="Recursively convert supported ROS 2 MCAP bags."
    )
    parser.add_argument("--source-root", required=True)
    parser.add_argument(
        "--output-root",
        required=True,
        help="Converted root; sequences are written below <root>/ros2_mcap/.",
    )
    parser.add_argument("--overwrite", action="store_true")
    parser.add_argument(
        "--scratch-root",
        help="Decode on a fast local disk, validate, then atomically copy to output.",
    )
    parser.add_argument("--verbose", action="store_true")
    return parser


def main(argv=None):
    args = build_arg_parser().parse_args(argv)
    results = convert_mcap_bags(
        args.source_root,
        args.output_root,
        overwrite=args.overwrite,
        verbose=args.verbose,
        scratch_root=args.scratch_root,
    )
    print("")
    print("ROS 2 MCAP batch conversion: OK")
    print("converted sequences: {}".format(len(results)))
    for result in results:
        print(
            "  - {}: {} lidar, {} events".format(
                result["sequence"],
                result["primary_lidar_frames"],
                result["events"],
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
