"""Prepare small, read-only replay extracts from the already decoded BIN copy."""

import argparse
import csv
import json
from pathlib import Path


WINDOWS = {
    "cruise": (1460_000_000, 1470_000_000, 1510_000_000),
    "turn": (1503_000_000, 1513_000_000, 1530_000_000),
}


def slice_csv(path, start, end):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        rows = [row for row in reader if start <= int(row["TimeUS"]) <= end]
        if not rows:
            raise ValueError(f"No replay rows in {path}")
        return rows


def nearest(rows, timestamp, instance=None):
    samples = rows if instance is None else [r for r in rows if r["I"] == str(instance)]
    return min(samples, key=lambda row: abs(int(row["TimeUS"])-timestamp))


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        out = csv.DictWriter(stream, fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def make_windows(tracking):
    parsed = tracking / "data" / "flightlog_parsed"
    folder = tracking / "data" / "flightlog_replay"
    folder.mkdir(parents=True, exist_ok=True)
    earliest, latest = min(w[0] for w in WINDOWS.values()), max(w[-1] for w in WINDOWS.values())
    att = slice_csv(parsed / "flight_ATT.csv", earliest-200_000, latest+200_000)
    ctun = slice_csv(parsed / "flight_CTUN.csv", earliest-200_000, latest+200_000)
    pos = slice_csv(parsed / "flight_POS.csv", earliest-200_000, latest+200_000)
    arsp = slice_csv(parsed / "flight_ARSP.csv", earliest-200_000, latest+200_000)
    modes = slice_csv(parsed / "flight_MODE.csv", 0, latest)
    manifests = {}
    for label, (origin, start, end) in WINDOWS.items():
        mode = [r for r in modes if int(r["TimeUS"]) <= origin][-1]
        if mode["ModeNum"] != "10" or any(origin < int(r["TimeUS"]) <= end for r in modes):
            raise ValueError(f"{label}: unexpected mode history")
        seed = [r for r in att if int(r["TimeUS"]) <= origin][-1]
        command = [seed, *(r for r in att if origin < int(r["TimeUS"]) <= end)]
        times = [int(r["TimeUS"]) for r in command]
        max_gap = max(b-a for a, b in zip(times, times[1:]))
        if (min(b-a for a, b in zip(times, times[1:])) <= 0
                or max(origin-times[0], end-times[-1], max_gap) > 80_000
                or any(r["AEKF"] != "3" for r in command)):
            raise ValueError(f"{label}: invalid timestamp continuity or estimator")
        stem = f"flight_replay_{label}"
        write_csv(folder / f"{stem}_ATT.csv", command)
        auxiliaries = (
            ("CTUN", ctun), ("POS", pos),
            ("ARSP", [r for r in arsp if r["I"] == "0" and r["U"] == "1" and r["H"] == "1"]),
        )
        for kind, dataset in auxiliaries:
            write_csv(folder / f"{stem}_{kind}.csv",
                      [r for r in dataset if origin-100_000 <= int(r["TimeUS"]) <= end+100_000])

        def conditions(sample_time):
            at = nearest(att, sample_time)
            ct = nearest(ctun, sample_time)
            altitude = nearest(pos, sample_time)
            air = nearest(auxiliaries[-1][1], sample_time)
            return {
                "att_time_us": int(at["TimeUS"]), "flight_target_roll_deg": float(at["DesRoll"]),
                "flight_target_pitch_deg": float(at["DesPitch"]), "flight_estimate_roll_deg": float(at["Roll"]),
                "flight_estimate_pitch_deg": float(at["Pitch"]), "flight_estimate_yaw_deg": float(at["Yaw"]),
                "ctun_time_us": int(ct["TimeUS"]), "ctun_eas_mps": float(ct["As"]), "ctun_e2t": float(ct["E2T"]),
                "ctun_tas_mps": float(ct["As"])*float(ct["E2T"]), "ctun_throttle_pct": float(ct["ThO"]),
                "arsp_time_us": int(air["TimeUS"]), "arsp_indicated_mps": float(air["Airspeed"]),
                "pos_time_us": int(altitude["TimeUS"]), "pos_msl_m": float(altitude["Alt"]),
                "pos_rel_home_m": float(altitude["RelHomeAlt"]),
            }

        preroll = conditions(origin)
        analysis = conditions(start)
        manifests[label] = {
            "output_label": label,
            "flight_att_csv": f"data/flightlog_replay/{stem}_ATT.csv",
            "flight_ctun_csv": f"data/flightlog_replay/{stem}_CTUN.csv",
            "flight_pos_csv": f"data/flightlog_replay/{stem}_POS.csv",
            "flight_arsp_csv": f"data/flightlog_replay/{stem}_ARSP.csv",
            "flight_replay_origin_time_us": origin, "flight_start_time_us": start, "flight_end_time_us": end,
            "preroll_s": (start-origin)/1e6, "flight_mode_number": 10,
            "flight_preroll_conditions": preroll, "flight_analysis_start_conditions": analysis,
            "att_source_rows": len(command), "att_max_gap_s": max_gap/1e6,
        }
    common_tas = round(sum(m["flight_analysis_start_conditions"]["ctun_tas_mps"] for m in manifests.values()) / 2, 2)
    common_alt = round(sum(m["flight_analysis_start_conditions"]["pos_msl_m"] for m in manifests.values()) / 2)
    for config in manifests.values():
        config["initial_tas_mps"] = common_tas
        config["initial_altitude_m"] = common_alt
        config["initial_heading_deg"] = config["flight_preroll_conditions"]["flight_estimate_yaw_deg"]
    manifest = folder / "replay_windows.json"
    manifest.write_text(json.dumps(manifests, indent=2), encoding="utf-8")
    print(f"Replay input: Va={common_tas:.2f} m/s, model altitude={common_alt} m; {manifest}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tracking_root", type=Path)
    make_windows(parser.parse_args().tracking_root.resolve(strict=True))
