# Aircraft platform

The terminal workflow uses Python 3.13. AVL runs inside Docker Compose.

## Start AVL

```sh
docker compose up --build -d --wait
docker compose exec avl sh
```

Use `docker-compose` if your installation provides Compose as a standalone command.
The first start downloads and builds AVL 3.52. The named `avl_cache` volume
holds the archive, executable, and MIT examples across restarts, container
recreation, and image rebuilds. Keep the volume when stopping the service with
`docker compose down`.

The checkout is mounted at `/workspace`, so reports written under it are
available on the host.

## Evaluate the Bubble Dancer

```sh
docker compose exec -T avl python -m aircraft_platform geometry examples/bubble-dancer/bd.geom.txt
docker compose exec -T avl python -m aircraft_platform native --out runs/bd-native
docker compose exec -T avl python -m aircraft_platform evaluate \
  examples/bubble-dancer/bd.flightcase.txt --out runs/bd-stock
```

Choose a fresh output directory for each run. Evaluations save AVL's total-force
and stability reports and a structured `evaluation.json`. Glide and replay runs
also save AVL eigenvalues.
The native command replays MIT's supplied input files. The evaluate command
exports the platform's JSON inputs and solves the steady glide at the configured
airspeed. It adjusts the lift target until the resultant of lift and drag
balances weight, then gives AVL the corresponding pitch attitude for the
eigenmode calculation. Use `evaluate --replay-trim` to reproduce the historical
coefficient-target case for comparison.

To solve straight and level flight at the configured airspeed, use:

```sh
docker compose exec -T avl python -m aircraft_platform evaluate \
  examples/bubble-dancer/bd.flightcase.txt --trim level --out runs/bd-level
```

Level trim targets lift equal to weight and zero roll, pitch, and yaw moments,
with zero bank and sideslip. The model assumes ideal thrust along the flight
path through the center of gravity. The required thrust equals drag and is
reported in newtons as `level_trim.required_thrust_n`. For the unpowered Bubble
Dancer, this is a hypothetical thrust requirement. This mode saves AVL's
aerodynamic derivatives and leaves dynamic stability unevaluated. The sweep,
optimization, and MATLAB stability workflows continue to use steady glide.

Use the three-point sweep to check that the evaluator preserves wing area
and reproduces the standalone stock result at the center point.

```sh
docker compose exec -T avl python -m aircraft_platform sweep \
  examples/bubble-dancer/bd.flightcase.txt --out runs/bd-sweep
```

## Optimize trimmed lift-to-drag ratio

```sh
docker compose exec -T avl python -m aircraft_platform optimize \
  examples/bubble-dancer/bd.flightcase.txt --out runs/bd-optimization
```

Differential evolution starts with the stock Bubble Dancer and searches span
and taper factors. The defaults are 0.90–1.10 for span, 0.80–1.20 for taper,
eight generations, and random seed 42. Use `--span-bounds`, `--taper-bounds`,
`--generations`, and `--seed` to change them.

The study holds the projected wing area, mass, CG, inertia, flight speed,
density, and profile-drag input fixed. Every candidate runs in AVL and is
re-trimmed. The AVL shortlist includes only candidates that pass trim and the
static and dynamic stability checks, ranked by trimmed L/D. Stall speed remains
unevaluated because the sample provides no applicable maximum lift coefficient.
`comparison.json` records each trial, the baseline, and the preliminary AVL leader.

## Check stability in MATLAB

Run this command **on the host** with Python 3.13 and MATLAB R2026a or newer
with Aerospace Toolbox. It checks the stock aircraft for comparison, then
checks the AVL shortlist in L/D order until a candidate passes. It also
accepts a single directory produced by `evaluate`.

```sh
PYTHONPATH=src venv/bin/python -m aircraft_platform matlab-stability \
  runs/bd-optimization --matlab-root /Applications/MATLAB_R2026b.app
```

The command saves the final winner and the results of each attempted check in
`matlab-stability.json`. If no candidate passes, it saves a null winner and
exits with status 1. It uses the AVL trim coefficients and derivatives to
construct an `Aero.FixedWing` model at the same airspeed and pitch attitude.
It checks force and moment balance, the static restoring derivatives in pitch,
roll and yaw, and the eight rigid-body eigenvalues. Generate a new study for
this command if the saved cases predate fixed-speed glide trim.

The dynamic check perturbs Aerospace Toolbox's `nonlinearDynamics` to obtain
the state matrix. It runs with Aerospace Toolbox and base MATLAB. The controls
are held at trim and the model uses the same AVL aerodynamic data.
