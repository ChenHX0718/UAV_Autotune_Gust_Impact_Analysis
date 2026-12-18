"""Record before/after SHA-256 of copied project inputs and original evidence."""

import argparse
import csv
import hashlib
import json
from pathlib import Path


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def content_list(root, exclude_tracking=False):
    return sorted(str(path.relative_to(root)) for path in root.rglob("*")
                  if path.is_file() and (not exclude_tracking or path.relative_to(root).parts[0] != "tracking_test"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source_project", type=Path)
    parser.add_argument("tracking_root", type=Path)
    parser.add_argument("audit_folder", type=Path)
    parser.add_argument("phase", choices=("before", "after"))
    args = parser.parse_args()
    audit = args.audit_folder.resolve()
    tracking = args.tracking_root.resolve(strict=True)
    source = args.source_project.resolve(strict=True)
    copied = tracking.parent
    if source == copied or not audit.is_relative_to(tracking):
        raise SystemExit("Select a distinct copy and a tracking_test output directory")
    audit.mkdir(parents=True, exist_ok=True)
    known = read_csv(tracking / "configs" / "工程_SHA256_测试前.csv")
    log = read_csv(tracking / "configs" / "实飞日志_SHA256_测试前.csv")[0]
    expected = {row["RelativePath"] for row in known}
    rows = [
        {"path": path, "source_sha256": digest(source/path) if (source/path).is_file() else "MISSING",
         "copy_sha256": digest(copied/path) if (copied/path).is_file() else "MISSING"}
        for path in sorted(expected)
    ]
    log_check = {"path": "00000015.BIN (desktop / copy)",
                 "source_sha256": digest(Path(log["Original"])), "copy_sha256": digest(Path(log["Copy"]))}
    rows.append(log_check)
    with (audit / f"sha256_{args.phase}.csv").open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    extra = {"source": sorted(set(content_list(source))-expected),
             "copy": sorted(set(content_list(copied,exclude_tracking=True))-expected)}
    (audit / f"additional_files_{args.phase}.json").write_text(json.dumps(extra, indent=2), encoding="utf-8")
    if args.phase == "before":
        if any(r["source_sha256"] != r["copy_sha256"] for r in rows if not r["path"].startswith(".git\\")):
            raise SystemExit("Source/copy mismatch outside Git metadata before replay")
    else:
        before = {r["path"]: r for r in read_csv(audit/"sha256_before.csv")}
        summary = {
            "records_checked": len(rows),
            "source_modifications": [r["path"] for r in rows if before[r["path"]]["source_sha256"] != r["source_sha256"]],
            "copy_modifications": [r["path"] for r in rows if before[r["path"]]["copy_sha256"] != r["copy_sha256"]],
            "additional_files_added": {key: sorted(set(paths) - set(json.loads(
                (audit/"additional_files_before.json").read_text(encoding="utf-8"))[key])) for key, paths in extra.items()},
            "original_bin_same_as_copy": log_check["source_sha256"] == log_check["copy_sha256"],
        }
        (audit/"integrity.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(summary, ensure_ascii=False))
