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

Choose a fresh output directory for each run. Each evaluation saves AVL's total-force
and stability reports, its eigenvalues, and a structured `evaluation.json`.
The native command replays MIT's supplied input files. The evaluate command
exports the platform's JSON inputs and uses the same trim targets.

Use the three-point sweep to check that the evaluator preserves wing area
and reproduces the standalone stock result at the center point.

```sh
docker compose exec -T avl python -m aircraft_platform sweep \
  examples/bubble-dancer/bd.flightcase.txt --out runs/bd-sweep
```
