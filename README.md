# Advanced Wireless Networking 2026 Final Project

### Requirements

> tested under Ubuntu 26.04

- gcc 13
- Python 3.13
- OMNeT++ 5.6.2
- SUMO 1.9.2
- ComFASE (commit `d450671`), including Veins 5.2 and Plexe 3.0a2
- Python packages (`requirements.txt`): `sgp4`, `numpy`, `pandas`, `matplotlib`, `tqdm`

### Quick Start

```bash
SIM_ROOT=/opt/awn_sim ./setup.sh # everything is built under $SIM_ROOT
source scripts/env.sh        # written by setup.sh: PATH, SUMO_HOME, LD_LIBRARY_PATH
python3 run_campaign.py smoke   # 2 runs: "TN only" should be severe, "LEO regen." negligible
```

Or with Docker (Ubuntu 24.04 image, Python tools in a venv at `/opt/venv`):

```bash
docker build -t awn-ntn .                       # runs setup.sh inside the image
mkdir -p results figures
docker run --rm --user "$(id -u):$(id -g)" \
  -v "$PWD/results:/work/src/results" \
  -v "$PWD/figures:/work/src/figures" \
  awn-ntn python3 run_campaign.py smoke         # any command below works the same way
```

Reproduce the results and the figures:

```bash
python3 run_campaign.py main    --jobs 2   # 2,040 runs (~80 min on 2 cores) -> results/main.csv
python3 run_campaign.py latency --jobs 2   #   200 runs -> results/latency.csv
python3 run_campaign.py detect  --jobs 2   #   165 runs -> results/detect.csv
python3 analysis/make_figures.py           # -> figures/*.png, *.pdf, summary_*.csv
```

`--jobs` defaults to the number of CPU cores. Add `--keep` to keep the raw
OMNeT++ `.vec`/`.sca` files of every run.

Baseline only (ComFASE barrage/deceptive jamming, no failover; 255 runs, ~40 s on 16 cores):

```bash
python3 run_campaign.py main --policy "TN only"   # -> results/main_tn-only.csv
```

This applies ComFASE's attack models to the braking scenario above. It is not
ComFASE's own campaign (`configure_campaign.xml`: sinusoidal scenario, other
attack times and noise sweep), so its numbers are not those of the ComFASE paper.

Check the reproduction against unmodified ComFASE (85 pairs, ~30 s on 16 cores):

```bash
python3 compare_comfase.py   # -> results/comfase_comparison.csv
```

It runs every baseline configuration (seed 0, plus the no-attack run) both on
ComFASE's own `platooning_comfase` example with an unpatched Plexe
(`setup.sh reference`, included in the Docker image) and on this project's
setup, then compares SUMO's trajectories of all cars at every 10 ms step and
the outcome classes.

Real Starlink orbits instead of the synthetic constellation: `setup.sh` (stage
`tle`) builds `leo/leo_trace_real.csv` from the newest TLE snapshot in
`leo/tle/` (downloaded from CelesTrak if there is none; `leo/fetch_tle.sh
--refresh` gets a new one). Use it with any campaign:

```bash
python3 run_campaign.py main --policy "LEO regen." --leo-trace leo/leo_trace_real.csv
#   -> results/main_leo-regen_trace-leo-trace-real.csv
```

Figures only, if you already have the campaign CSVs in `results/` (they are not
in git; no simulator needed):

```bash
pip install -r requirements.txt
python3 leo/gen_leo_trace.py --out leo/leo_trace.csv   # needed for fig6 (~1 min)
python3 analysis/make_figures.py
```
