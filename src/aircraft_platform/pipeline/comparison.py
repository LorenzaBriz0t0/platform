"""Summarize saved AVL and Aerospace Toolbox results side by side."""

from math import hypot

from scipy.optimize import linear_sum_assignment

from aircraft_platform.geometry.factories import surface_dimensions

from aircraft_platform.pipeline.study_models import StudyResult
from aircraft_platform.solvers.matlab.models import StabilitySelection


def comparison_markdown(
    study: StudyResult, selection: StabilitySelection, *, pole_plot: str | None = None,
) -> str:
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
        *winner_markdown(study, selection),
        "",
        *([f"![Polos no plano complexo]({pole_plot})", "", "[Abrir figura no MATLAB](poles.fig)", ""] if pole_plot else []),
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


def pole_plot_data(study: StudyResult | None, selection: StabilitySelection) -> dict:
    """Collect stock and confirmed-winner poles for MATLAB plotting."""
    series = []
    if study is not None and study.baseline.evaluation is not None:
        series.append({
            "label": "Stock", "solver": "AVL",
            "poles": [pole.model_dump() for pole in study.baseline.evaluation.eigenvalues],
        })
    if selection.stock is not None and selection.stock.toolbox is not None:
        series.append({
            "label": "Stock", "solver": "MATLAB",
            "poles": [pole.model_dump() for pole in selection.stock.toolbox.eigenvalues],
        })
    winner = selection.winner
    if winner is not None:
        if study is not None:
            trial = next(trial for trial in study.trials if trial.directory.name == winner.directory.name)
            series.append({
                "label": "Winner", "solver": "AVL",
                "poles": [pole.model_dump() for pole in trial.evaluation.eigenvalues],
            })
        series.append({
            "label": "Winner", "solver": "MATLAB",
            "poles": [pole.model_dump() for pole in winner.toolbox.eigenvalues],
        })
    return {"series": series}


def winner_markdown(study: StudyResult, selection: StabilitySelection) -> list[str]:
    """Compare the confirmed winner against stock using saved candidate data."""
    if selection.winner is None:
        return []
    winner = next(
        trial for trial in study.trials
        if trial.directory.name == selection.winner.directory.name
    )
    stock = study.baseline
    baseline, optimized = stock.evaluation, winner.evaluation
    change = optimized.lift_to_drag - baseline.lift_to_drag
    percent = 100 * change / baseline.lift_to_drag
    lines = [
        "## Resultado do vencedor",
        "",
        f"Candidato confirmado **{winner.directory.name}**.",
        "",
        f"L/D original **{baseline.lift_to_drag:.4f}**, L/D do vencedor **{optimized.lift_to_drag:.4f}**.",
        f"Variação absoluta **{change:+.4f}**, variação percentual **{percent:+.2f}%**.",
        "",
        "Área projetada, massa, CG, inércia rígida, velocidade, densidade e entrada de arrasto de perfil "
        "foram mantidos constantes durante a busca. Os termos aparentes acompanham a geometria. "
        "O resultado corresponde ao ponto de planeio avaliado.",
        "",
        "### Coeficientes e trimagem",
        "",
        "| Grandeza | Original | Vencedor | Variação |",
        "|---|---:|---:|---:|",
    ]
    quantities = [
        ("C_L", baseline.forces.cl, optimized.forces.cl),
        ("C_D", baseline.forces.cd, optimized.forces.cd),
        ("C_Y", baseline.forces.side, optimized.forces.side),
        ("C_l (eixos do relatório FT)", baseline.forces.roll, optimized.forces.roll),
        ("C_m", baseline.forces.pitch, optimized.forces.pitch),
        ("C_n (eixos do relatório FT)", baseline.forces.yaw, optimized.forces.yaw),
        ("C_mα", baseline.derivatives.cm_alpha, optimized.derivatives.cm_alpha),
        ("C_lβ", baseline.derivatives.cl_beta, optimized.derivatives.cl_beta),
        ("C_nβ", baseline.derivatives.cn_beta, optimized.derivatives.cn_beta),
        ("Alpha (°)", baseline.forces.alpha_deg, optimized.forces.alpha_deg),
        ("Beta (°)", baseline.forces.beta_deg, optimized.forces.beta_deg),
        ("Elevador (°)", baseline.forces.elevator_deg, optimized.forces.elevator_deg),
    ]
    if baseline.glide_trim is not None and optimized.glide_trim is not None:
        quantities.extend([
            ("Velocidade (m/s)", baseline.glide_trim.airspeed_m_s, optimized.glide_trim.airspeed_m_s),
            ("Ângulo de planeio (°)", baseline.glide_trim.flight_path_angle_deg, optimized.glide_trim.flight_path_angle_deg),
            ("Atitude de arfagem (°)", baseline.glide_trim.pitch_deg, optimized.glide_trim.pitch_deg),
        ])
    lines.extend(
        f"| {label} | {before:.6f} | {after:.6f} | {after - before:+.6f} |"
        for label, before, after in quantities
    )
    lines.extend([
        "",
        "### Alterações na geometria da asa",
        "",
        "| Grandeza | Original | Vencedor | Variação |",
        "|---|---:|---:|---:|",
    ])
    geometry = [
        ("Envergadura (m)", stock.span_m, winner.span_m),
        ("Área projetada (m²)", stock.wing_area_m2, winner.wing_area_m2),
        ("Alongamento", stock.span_m**2 / stock.wing_area_m2, winner.span_m**2 / winner.wing_area_m2),
        ("Fator de envergadura", stock.span_factor, winner.span_factor),
        ("Fator de afilamento", stock.taper_factor, winner.taper_factor),
    ]
    if stock.wing_geometry is not None and winner.wing_geometry is not None:
        original, changed = stock.wing_geometry, winner.wing_geometry
        geometry.extend([
            ("Corda na raiz (m)", original.root_chord, changed.root_chord),
            ("Corda na ponta (m)", original.tip_chord, changed.tip_chord),
            ("Razão de afilamento ponta/raiz", original.taper_ratio, changed.taper_ratio),
            (
                "Corda aerodinâmica média (m)",
                surface_dimensions(original).mean_aerodynamic_chord_m,
                surface_dimensions(changed).mean_aerodynamic_chord_m,
            ),
            ("Enflechamento (°)", original.sweep_angle, changed.sweep_angle),
            ("Diedro (°)", original.dihedral_angle, changed.dihedral_angle),
            ("Incidência na raiz (°)", original.incidence_angle, changed.incidence_angle),
        ])
    lines.extend(
        f"| {label} | {before:.6f} | {after:.6f} | {after - before:+.6f} |"
        for label, before, after in geometry
    )
    if stock.wing_geometry is not None and winner.wing_geometry is not None:
        lines.extend([
            "",
            "### Seções da asa",
            "",
            "| Seção | x original / vencedor (m) | y original / vencedor (m) | z original / vencedor (m) | Corda original / vencedor (m) | Incidência original / vencedor (°) |",
            "|---|---:|---:|---:|---:|---:|",
        ])
        section_pairs = zip(
            stock.wing_geometry.airfoil_distribution,
            winner.wing_geometry.airfoil_distribution,
        )
        for index, (before, after) in enumerate(section_pairs):
            values = [
                f"{left:.6f} / {right:.6f}"
                for left, right in zip(
                    (*before.leading_edge_xyz_coordinates, before.chord_m, before.incidence_deg),
                    (*after.leading_edge_xyz_coordinates, after.chord_m, after.incidence_deg),
                )
            ]
            lines.append("| " + " | ".join([str(index), *values]) + " |")
    lines.extend([
        "",
        "### Polos do vencedor",
        "",
        "Pareamento um a um pela menor soma das distâncias no plano complexo, "
        "independente da ordem de saída. Para modos próximos ou degenerados, "
        "a identificação física também exige examinar os autovetores.",
        "",
        "| Par | Polo AVL (s⁻¹) | Polo MATLAB (s⁻¹) | Erro relativo (%) |",
        "|---:|---:|---:|---:|",
    ])
    avl_poles = [complex(p.real, p.imag) for p in optimized.eigenvalues]
    matlab_poles = [complex(p.real, p.imag) for p in selection.winner.toolbox.eigenvalues]
    rows, columns = linear_sum_assignment([
        [abs(avl - matlab) for matlab in matlab_poles] for avl in avl_poles
    ])
    for index, (row, column) in enumerate(zip(rows, columns), start=1):
        avl, matlab = avl_poles[row], matlab_poles[column]
        error = f"{100 * abs(avl - matlab) / abs(avl):.6f}" if avl else "indefinido (polo AVL nulo)"
        lines.append(
            f"| {index} | {avl.real:.7f} {avl.imag:+.7f}i | "
            f"{matlab.real:.7f} {matlab.imag:+.7f}i | {error} |"
        )
    return lines
