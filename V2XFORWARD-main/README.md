# V2XFORWARD
*A modular, SUMO‑driven V2X forwarding simulator for research‑grade experiments.*

V2XFORWARD couples **SUMO** mobility (via **TraCI**) with a **Python** PHY/MAC/Network stack so you can prototype, compare, and reproduce V2X broadcast forwarding strategies—**Flooding**, **CBF**, and **CBF + Store‑and‑Carry (SCF)**—under realistic motion and channel assumptions.

---

## Highlights
- **Real mobility**: Pulls vehicle positions/velocities from SUMO each step.
- **Layered stack**: Separate `physicallayer.py`, `maclayer.py`, and `networklayer.py` for clear experimentation.
- **Algorithm switchability**: Compare Flooding, CBF, and CBF+SCF with the same scenario.
- **Rich metrics**: Drop rate, delivery ratio, hop count, time‑to‑alert, latency, reached vehicles, and channel overhead.
- **Reproducible runs**: Centralized config (`SIMULATOR/configs.yaml`) + deterministic `random_seed`.

---

## Repository Layout
```
V2XFORWARD/
├── SIMULATOR/                 # Communication stack & runner
│   ├── main.py                # Entry point
│   ├── cars.py                # Vehicle objects & mobility bridge
│   ├── events.py              # Event generation & logging
│   ├── maclayer.py            # CSMA/suppression & timers
│   ├── networklayer.py        # Flooding / CBF / CBF+SCF logic
│   ├── physicallayer.py       # Propagation & PHY
│   ├── packet.py              # Packet types & helpers
│   └── configs.yaml           # All simulation parameters
├── SUMO/                      # SUMO networks, routes, and *.sumo.cfg
├── e2e_event_latency.csv      # Sample output: per‑event latency
├── e2e_first_rx.csv           # Sample output: first reception logs
├── event_channel_overhead_*.csv # Sample output: channel overhead
├── sim_*.log                  # Simulation trace logs
└── README.md / README_suggested.md
```

---

## Requirements
- **Python** 3.8+
- **SUMO** (Simulation of Urban MObility) with TraCI enabled
- Python packages:
  ```bash
  pip install numpy pandas matplotlib pyyaml
  # TraCI is packaged with SUMO; ensure SUMO's Python bindings are on PYTHONPATH
  ```

> **Tip:** On many systems, `sumo` installs a `traci` Python module. If `import traci` fails, add SUMO's `tools/` folder to your `PYTHONPATH`.

---

## Quick Start
1. **Edit the configuration** in `SIMULATOR/configs.yaml` (see *Key Parameters* below).
2. **Run**:
   ```bash
   cd SIMULATOR
   python main.py
   ```
3. **Inspect outputs** (`.csv` metrics and `.log` traces) in the repo root.

---

## Key Parameters (`SIMULATOR/configs.yaml`)
Commonly tuned fields (names based on the current config schema):
```yaml
# Simulation
simulation_duration: 200.0     # seconds
step_length: 0.1               # SUMO time step (s)
random_seed: 42

# SUMO / TraCI
sumo_cfg_file: "SUMO/map.sumo.cfg"
sumo_gui: true                 # true to visualize via sumo-gui
traci_port: 8813

# PHY (Log‑Distance defaults)
noise_dbm: -100.0
tx_power_dbm: 20.0             # try 15/17/20/25
sensitivity_dbm: -85.0
tx_antenna_gain_dbm: 0
rx_antenna_gain_dbm: 0
tx_range: 20.0                 # optional hard cap (if used)
propagation_model: "LogDistance"
log_distance_exponent: 2.0
path_loss_at_reference: 50.0   # dB @ reference_distance
reference_distance: 1.0        # meters
channel_frequency_ghz: 5.9

# Forwarding (example key; adjust to your codebase)
# forwarding_mode: "FLOODING"   # or "CBF", "CBF_SCF"
```

> **Note:** If your version uses a different switch for the forwarding algorithm, check `networklayer.py` for the selector (e.g., an enum/string or dedicated class).

---

## What Gets Logged
| File                               | Description                                                      |
|------------------------------------|------------------------------------------------------------------|
| `e2e_event_latency.csv`            | End‑to‑end event latency stats                                   |
| `e2e_first_rx.csv`                 | First reception (time‑to‑alert) per packet/event                 |
| `event_channel_overhead_*.csv`     | Channel overhead: (rebroadcasts − unique first receipts)/TX      |
| `sim_*.log`                        | Human‑readable simulation trace (per‑packet / per‑hop details)   |

These CSVs are designed for direct plotting in Python/MATLAB.

---

## Typical Experiments
- **Algorithm bake‑off**: Fix mobility & PHY; toggle Flooding → CBF → CBF+SCF and compare drop rate / reach / hops.
- **Power sweep**: Vary `tx_power_dbm` ∈ {15, 17, 20, 25} and observe connectivity thresholds & plateaus.
- **Sparsity stress**: Reduce vehicle density or enlarge map to study SCF benefits (carry distance vs. delay).

---

## Reproducibility Tips
- Set `random_seed` in `configs.yaml`.
- Commit both `SIMULATOR/configs.yaml` and your SUMO files under `SUMO/`.
- Save the generated CSVs with run‑specific timestamps for auditability.

---

## Troubleshooting
- **SUMO doesn’t start / TraCI refuses connection**  
  Ensure the `sumo`/`sumo-gui` binary is in PATH and the `traci_port` is free. Try `sumo_gui: false` for headless runs.
- **`import traci` fails**  
  Add SUMO’s `tools/` directory to `PYTHONPATH`, e.g.:
  ```bash
  export PYTHONPATH="$PYTHONPATH:/usr/share/sumo/tools"
  ```
- **Slow or memory‑heavy runs**  
  Prefer headless mode, lower `simulation_duration`, or increase `step_length` slightly (e.g., 0.2s).

---

## Extend the Simulator
- **Add a new forwarding strategy**: create a class/function in `networklayer.py`, expose it via the selector, and log via `events.py`.
- **Change channel model**: extend `physicallayer.py` (e.g., add Nakagami/Rayleigh or shadowing terms).
- **Tune MAC**: adjust timers/suppression logic in `maclayer.py`.

---
