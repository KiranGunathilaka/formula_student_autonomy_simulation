import json, sys
for r in sys.argv[1:]:
    d = json.load(open(f"runs/{r}/localization.json"))
    s, dr, m = d["slam"]["position_m"], d["dead_reckoning"]["position_m"], d["map"]
    print(f'{r:28s} dur {d["duration_s"]:6.1f} odo p95 {dr["p95"]:.2f} max {dr["max"]:.2f} | map p50 {s["p50"]:.3f} '
          f'p95 {s["p95"]:.3f} max {s["max"]:.3f} | mapped {m["mapped"]}/{m["true_cones"]} false {m["false"]} '
          f'map err p95 {m["error_m"]["p95"]:.3f} | complete {d.get("complete")}')
