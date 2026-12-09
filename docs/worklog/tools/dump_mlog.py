#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Dump mlog header + parse frames to csv without GUI dialogs."""
import sys, csv
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "utils" / "python_mlog_parser"))
import parse_mlog as pm

bin_path = Path(sys.argv[1])
out_dir = Path(sys.argv[2]) if len(sys.argv) > 2 else bin_path.parent / (bin_path.stem + "_out")

data = bin_path.read_bytes()
(version, ts, max_name_len, max_desc_len, max_model_info_len, num_bus, bus_map,
 param_groups, description, model_info, off) = pm.parse_header(data)

print(f"version={version} ts={ts} name_len={max_name_len} desc_len={max_desc_len} model_len={max_model_info_len} num_bus={num_bus} header_end={off}")
print("DESCRIPTION:", description)
print("MODEL_INFO:")
print(model_info)
print(f"PARAM GROUPS: {len(param_groups)}")
for pg in param_groups:
    print(f"  [{pg.name}] n={len(pg.params)}")
    for p in pg.params:
        print(f"    {p.name:28s} {p.type_name():8s} = {p.value_str()}")
print("\nBUSES:")
for bid, b in bus_map.items():
    print(f"  msg_id={bid} '{b.name}' elems={len(b.elems)} payload={b.payload_size()}")
    for name, tname, total in b.element_descriptions():
        print(f"      - {name}: {tname} bytes={total}")

report = []
frames = pm.parse_frames(data, off, bus_map, out_dir, report)
print("\nFRAME SUMMARY:")
for line in report:
    if line.startswith("msg_id") and "帧数" in line:
        print(line)
print("out_dir=", out_dir)
