# NAP Developer Docs

Documentation for contributors working on NotAutopilot. These are NAP-specific — upstream openpilot docs live in `docs/` (comma.ai).

## Start here

- **[contributing.md](contributing.md)** — branch structure, pre-push checklist, submodules, how to submit bugs
- **[architecture.md](architecture.md)** — Pre-AP Model S design overview: standalone safety model, radar emulation, pedal interceptor
- **[safety-model.md](safety-model.md)** — panda safety invariants for the Pre-AP target
- **[map-speed.md](map-speed.md)** — OSM map speed → HUD MAX / cruise set speed (comma 3X)
- **[force-offroad.md](force-offroad.md)** — Settings → triple-tap NAP → Force Offroad / Go Offline (started=false while moving)
- **[speed-sign-log.md](speed-sign-log.md)** — on-drive MUTCD speed-sign JSONL logger (log-only, default off)
- **[engagement.md](engagement.md)** — stalk FSM, pedal-vs-no-pedal engagement paths, brake behavior, driver-wheel lateral handoff (default On; intent-to-steer yield; emergency hard-brake full cancel; Settings can disable)
- **[hypermile.md](hypermile.md)** — Hypermile eco snap + Hill Climb (nap-dev experimental, default Off). Stock Follow Distance 1–7 is shared; Hypermile does not own follow.
- **[nap-dash.md](nap-dash.md)** — comma web UI at `http://100.99.9.1/` (Params + `/api/software`, no cereal). Hotspot `100.99.9.0/24`. Optional process. Flash `cursor/mcu-web-ui-c588`. Do not merge until Justin confirms.
- **[stoplight-green.md](stoplight-green.md)** — Ding when a red light turns green while stopped in Drive; HUD RED LIGHT / GREEN - GO chip. Road camera only, `stoplightd`, default On. Never brakes or steers.
- **[red-light-path-exp.md](red-light-path-exp.md)** — nap-dev experiment: once a second, log a red light in our lane along the planned path (`redlightpathd`, `NAPRedLightPathExp`, default On on nap-dev; speed gate 70 mph, map gate). Log only.

## Layout

```
openpilot-nap/
├── docs/            # upstream openpilot docs (comma.ai)
├── docs-nap/        # ← you are here
├── opendbc_repo/    # submodule: NotAutopilot/opendbc fork
├── panda/           # submodule: commaai/panda (tracked upstream)
├── selfdrive/
└── ...
```

The Pre-AP car port lives in `opendbc_repo/opendbc/car/tesla/preap/` and the standalone panda safety mode in `opendbc_repo/opendbc/safety/modes/tesla_preap.h`.
