#!/usr/bin/env python3
"""Stream selected DataFlash records with the project's installed pymavlink reader."""

import argparse
import csv
import importlib.metadata
import json
from contextlib import ExitStack
from pathlib import Path

from pymavlink import DFReader, dfindexer


# None preserves every field. Exclude precise location from the position and GPS extracts.
COLUMNS = {
    "ATT": None,
    "VER": None,
    "MSG": None,
    "MODE": None,
    "ARM": None,
    "EV": None,
    "ERR": None,
    "DSF": None,
    "PARM": None,
    "CTUN": None,
    "NTUN": ("TimeUS", "Dist", "TBrg", "NavBrg", "AltE", "XT", "XTi", "AsE", "TAW", "TAT", "TAsp"),
    "RATE": None,
    "PIDR": None,
    "PIDP": None,
    "ARSP": None,
    "BARO": None,
    "IMU": ("TimeUS", "I", "GyrX", "GyrY", "GyrZ", "GH", "AH"),
    "POS": ("TimeUS", "Alt", "RelHomeAlt", "RelOriginAlt"),
    "GPS": ("TimeUS", "I", "Status", "GMS", "GWk", "NSats", "HDop", "Alt", "Spd", "GCrs", "VZ", "Yaw", "U"),
    "RCIN": None,
    "RCOU": None,
    "UNIT": None,
    "MULT": None,
    "FMTU": None,
}


def csv_value(value):
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("utf-8", errors="replace")
    return value


def export(input_log, output):
    if output.exists() and any(output.iterdir()):
        raise ValueError(f"Refusing to mix records in nonempty directory {output}")
    output.mkdir(parents=True, exist_ok=True)
    reader = DFReader.DFReader_binary(str(input_log), zero_time_base=True)
    formats = {fmt.name: fmt for fmt in reader.formats.values()}
    names = [name for name in COLUMNS if name in formats]
    summary = {
        "input_file": input_log.name,
        "input_bytes": input_log.stat().st_size,
        "parser": f"pymavlink {importlib.metadata.version('pymavlink')}",
        "compiled_indexer_available": dfindexer.available,
        "time_basis": "Raw DataFlash TimeUS (microseconds since autopilot boot)",
        "formats": {
            name: {
                "type_id": fmt.type,
                "format": fmt.format,
                "fields": fmt.columns,
                "units": fmt.units,
                "record_bytes": fmt.len,
            }
            for name, fmt in sorted(formats.items())
        },
        "records_exported": {name: 0 for name in names},
        "min_max_time_us": {},
    }
    with ExitStack() as stack:
        writers = {}
        for name in names:
            columns = COLUMNS[name]
            fields = [field for field in formats[name].columns if columns is None or field in columns]
            stream = stack.enter_context((output / f"flight_{name}.csv").open("x", encoding="utf-8", newline=""))
            writer = csv.writer(stream)
            writer.writerow(["ByteOffset", *fields])
            writers[name] = writer, fields
        while message := reader.recv_match(type=names, strict=True):
            name = message.get_type()
            writer, fields = writers[name]
            offset = reader.offset - message.fmt.len
            writer.writerow([offset, *(csv_value(getattr(message, field)) for field in fields)])
            summary["records_exported"][name] += 1
            if "TimeUS" in fields:
                time_us = int(message.TimeUS)
                bounds = summary["min_max_time_us"].setdefault(name, [time_us, time_us])
                bounds[0] = min(bounds[0], time_us)
                bounds[1] = max(bounds[1], time_us)
    with (output / "dataflash_summary.json").open("x", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
    print(json.dumps({"parser": summary["parser"], "records_exported": summary["records_exported"]}))
    for name in ("VER", "MODE", "ARM"):
        file = output / f"flight_{name}.csv"
        if file.exists():
            print(file.read_text(encoding="utf-8"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    export(args.input, args.output)


if __name__ == "__main__":
    main()
