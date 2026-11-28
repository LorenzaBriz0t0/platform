# Aircraft platform

The terminal workflow uses Python 3.13. AVL runs inside Docker Compose.

## Repository structure

File access lives in `src/aircraft_platform/repositories`. `GeometryRepository`,
`FlightCaseRepository`, and `MassRepository` load the three input documents.
`AvlCaseRepository` assembles them for AVL, and `AvlRunRepository` manages the
solver's input files, profiles, and reports. `RunResultsRepository` reads and
saves the evaluation, study comparison, and MATLAB stability JSON files.
Entity constructors derive geometry, the pipeline chooses the equilibrium
method, and the solver adapters execute AVL and MATLAB.

## Run the complete optimization on the host

From the checkout root, use Python 3.13 with MATLAB Engine and Aerospace
Toolbox available, and start Docker. Choose a new output directory inside the
checkout. Geometry and flight-case validation happen automatically during the run.
The first run downloads and builds AVL 3.52 in the cached Compose volume.

```sh
PYTHONPATH=src venv/bin/python -m aircraft_platform run \
  examples/bubble-dancer/bd.flightcase.txt --out runs/bd-full \
  --matlab-root /Applications/MATLAB_R2026b.app
```

`run` starts the AVL Compose service, runs the optimization worker in the container, and
passes the study directory to the host MATLAB check. `comparison.json` records
the AVL study, `matlab-stability.json` records the final selection and checks,
and `comparison.md` compares the baseline, the AVL leader, and the candidates
checked in MATLAB. Each completed study report includes the confirmed winner's
force and moment coefficients, static stability derivatives, trim attitude,
absolute and percentage L/D change, wing dimensions and section-by-section
geometry changes, and the numerical AVL and MATLAB poles.

MATLAB generates `poles.png` for the report and an editable `poles.fig`.
The pole maps compare stock and the confirmed winner in the complex plane,
with separate AVL and MATLAB panels and close-up views near the imaginary
axis. Open `poles.fig` in MATLAB to inspect the figure interactively.
When no winner is confirmed, the plots show available stock results.

New studies save each trial's wing geometry in `comparison.json`. Reports
for older studies recover wing dimensions from their exported `aircraft.avl`
and `aircraft.mass` files. Running `matlab-stability` regenerates the plots
and report alongside the saved study. When no candidate passes both solvers, the command writes
the comparison and exits with status 1. Use `matlab-stability` on the saved
study directory to repeat that phase after a MATLAB setup issue.

## Optimization settings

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
accepts a saved single-case evaluation directory.

```sh
PYTHONPATH=src venv/bin/python -m aircraft_platform matlab-stability \
  runs/bd-full --matlab-root /Applications/MATLAB_R2026b.app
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

## Report and reference study

The versioned reference comparison is [reports/bubble-dancer/comparison.md](reports/bubble-dancer/comparison.md).
Its folder includes the saved study, MATLAB confirmation, pole image, and editable MATLAB figure.
These are snapshots of the common-glide study; new runs continue to write their own reports under `runs/`.

The complete Portuguese report sources are under [reports/relatorio](reports/relatorio),
with `USPSC-TCC-modelo-EESC.tex` as the main file. Compile from that directory using
pdfLaTeX, BibTeX, then pdfLaTeX twice, or import the folder into Overleaf.
The report ends with exercises on the pipeline, differential evolution, and glider stability.
Its appendix traces the full CLI workflow through arguments, paths, domain objects, repositories, AVL, and MATLAB.

A dinâmica MATLAB inclui os tensores de massa e inércia aparentes de `avl.stdout`, com ajuste de densidade e eixos, e recompõe a contribuição de `CDo` ausente em `CYb` na saída ST do AVL 3.52. A massa física continua sendo usada no balanço de peso. A validação registrada em `reports/bubble-dancer/dynamics-validation.json` pareia os polos complexos: erro relativo máximo de 0,00736% no original e 0,00441% no vencedor. O passo da diferenciação foi conferido entre 1e-4 e 1e-6. Repetir `matlab-stability` em um estudo existente atualiza seus resultados e gráficos.
