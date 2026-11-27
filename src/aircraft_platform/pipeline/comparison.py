"""Summarize saved AVL and Aerospace Toolbox results side by side."""

from math import hypot

from aircraft_platform.pipeline.study_models import StudyResult
from aircraft_platform.solvers.matlab.models import StabilitySelection


def comparison_markdown(study: StudyResult, selection: StabilitySelection) -> str:
    stock = study.baseline.directory.name
    leader = study.best.directory.name if study.best is not None else None
    winner = selection.winner.directory.name if selection.winner is not None else None
    checks = {check.directory.name: check for check in selection.checks}
    if selection.stock is not None:
        checks[stock] = selection.stock

    trials = {stock: study.baseline, **{trial.directory.name: trial for trial in study.trials}}
    candidates = dict.fromkeys(name for name in (stock, leader, winner, *checks) if name is not None)
    performance = [
        "## Geometria e desempenho no AVL",
        "",
        "| Configuração | Envergadura (m) | Área projetada (m²) | Fator de afilamento | C_L | C_D | L/D |",
        "|---|---:|---:|---:|---:|---:|---:|",
    ]
    stability = [
        "## Estabilidade no ponto de planeio",
        "",
        "| Configuração | AVL estática | AVL dinâmica | Maior Re(λ), AVL (s⁻¹) | MATLAB trimagem | "
        "MATLAB estática | MATLAB dinâmica | Maior Re(λ), MATLAB (s⁻¹) | Norma da força residual, MATLAB (N) |",
        "|---|---|---|---:|---|---|---|---:|---:|",
    ]
    errors = []

    def status(passed: bool | None) -> str:
        if passed is None:
            return "—"
        return "Passou" if passed else "Falhou"

    def pole(value: float | None) -> str:
        return "—" if value is None else f"{value:.5f}"

    for name in candidates:
        trial = trials[name]
        avl = trial.evaluation
        check = checks.get(name)
        matlab = check.toolbox if check is not None else None
        if check is not None and check.error is not None:
            message = " ".join(check.error.split())
            errors.append(f"- `{name}` teve um erro na verificação do MATLAB. {message}")
        geometry = [f"`{name}`", f"{trial.span_m:.5f}", f"{trial.wing_area_m2:.5f}", f"{trial.taper_factor:.5f}"]
        aero = [f"{avl.forces.cl:.5f}", f"{avl.forces.cd:.5f}", f"{avl.lift_to_drag:.4f}"] if avl else ["—"] * 3
        avl_stability = [
            status(avl.static_stability_passed), status(avl.dynamic_stability_passed), pole(avl.largest_real_eigenvalue),
        ] if avl else ["—"] * 3
        toolbox_stability = [
            status(matlab.trim_passed), status(matlab.static_stability_passed), status(matlab.dynamic_stability_passed),
            pole(matlab.largest_real_eigenvalue), f"{hypot(*matlab.force_residual_n):.3e}",
        ] if matlab else ["—"] * 5
        performance.append("| " + " | ".join([*geometry, *aero]) + " |")
        stability.append("| " + " | ".join([f"`{name}`", *avl_stability, *toolbox_stability]) + " |")

    outcome = (
        f"Vencedor confirmado pelos dois solvers **{winner}**."
        if winner is not None else "Nenhum candidato foi confirmado pelos dois solvers."
    )
    return "\n".join([
        "# Comparação da otimização",
        "",
        f"Configuração original `{stock}`. Líder da triagem no AVL `{leader or '—'}`. {outcome}",
        "",
        *performance,
        "",
        *stability,
        "",
        "O MATLAB avalia o resíduo de força no trim usando os coeficientes do AVL. "
        "Os polos completos ficam nos arquivos `evaluation.json` e `matlab-stability.json`. "
        "O símbolo — indica que a coluna não tem resultado para aquela configuração.",
        "",
        *errors,
        "",
    ])
