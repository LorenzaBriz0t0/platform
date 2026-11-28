# Comparação da otimização

Configuração original `candidate-000`. Líder da triagem no AVL `candidate-088`. Vencedor confirmado pelos dois solvers **candidate-088**.

## Resultado do vencedor

Candidato confirmado **candidate-088**.

L/D original **24.8171**, L/D do vencedor **26.6913**.
Variação absoluta **+1.8742**, variação percentual **+7.55%**.

Área projetada, massa, CG, inércia rígida, velocidade, densidade e entrada de arrasto de perfil foram mantidos constantes durante a busca. Os termos aparentes acompanham a geometria. O resultado corresponde ao ponto de planeio avaliado.

### Coeficientes e trimagem

| Grandeza | Original | Vencedor | Variação |
|---|---:|---:|---:|
| C_L | 0.714980 | 0.715060 | +0.000080 |
| C_D | 0.028810 | 0.026790 | -0.002020 |
| C_Y | 0.000000 | -0.000000 | -0.000000 |
| C_l (eixos do relatório FT) | -0.000000 | -0.000000 | +0.000000 |
| C_m | -0.000000 | -0.000000 | +0.000000 |
| C_n (eixos do relatório FT) | -0.000000 | -0.000000 | +0.000000 |
| C_mα | -0.908144 | -0.981098 | -0.072954 |
| C_lβ | -0.232505 | -0.232433 | +0.000072 |
| C_nβ | 0.055059 | 0.049220 | -0.005839 |
| Alpha (°) | 2.934750 | 2.720610 | -0.214140 |
| Beta (°) | -0.000000 | 0.000000 | +0.000000 |
| Elevador (°) | -0.628790 | -0.230610 | +0.398180 |
| Velocidade (m/s) | 5.648060 | 5.648060 | +0.000000 |
| Ângulo de planeio (°) | -2.307476 | -2.145605 | +0.161871 |
| Atitude de arfagem (°) | 0.627274 | 0.575005 | -0.052269 |

### Alterações na geometria da asa

| Grandeza | Original | Vencedor | Variação |
|---|---:|---:|---:|
| Envergadura (m) | 2.961640 | 3.257629 | +0.295989 |
| Área projetada (m²) | 0.650926 | 0.650926 | +0.000000 |
| Alongamento | 13.475126 | 16.303152 | +2.828026 |
| Fator de envergadura | 1.000000 | 1.099941 | +0.099941 |
| Fator de afilamento | 1.000000 | 1.186769 | +0.186769 |

### Polos do vencedor

Pareamento um a um pela menor soma das distâncias no plano complexo, independente da ordem de saída. Para modos próximos ou degenerados, a identificação física também exige examinar os autovetores.

| Par | Polo AVL (s⁻¹) | Polo MATLAB (s⁻¹) | Erro relativo (%) |
|---:|---:|---:|---:|
| 1 | -27.3469750 +0.0000000i | -27.3458791 +0.0000000i | 0.004007 |
| 2 | -1.6618785 +3.1297244i | -1.6617953 +3.1297454i | 0.002422 |
| 3 | -1.6618785 -3.1297244i | -1.6617953 -3.1297454i | 0.002422 |
| 4 | -0.1576619 +0.0000000i | -0.1576688 +0.0000000i | 0.004405 |
| 5 | -11.2007600 +4.2685921i | -11.2007868 +4.2686215i | 0.000332 |
| 6 | -11.2007600 -4.2685921i | -11.2007868 -4.2686215i | 0.000332 |
| 7 | -0.1288239 +1.0829481i | -0.1288245 +1.0829451i | 0.000278 |
| 8 | -0.1288239 -1.0829481i | -0.1288245 -1.0829451i | 0.000278 |

![Polos no plano complexo](poles.png)

[Abrir figura no MATLAB](poles.fig)

## Geometria e desempenho no AVL

| Configuração | Envergadura (m) | Área projetada (m²) | Fator de afilamento | C_L | C_D | L/D |
|---|---:|---:|---:|---:|---:|---:|
| `candidate-000` | 2.96164 | 0.65093 | 1.00000 | 0.71498 | 0.02881 | 24.8171 |
| `candidate-088` | 3.25763 | 0.65093 | 1.18677 | 0.71506 | 0.02679 | 26.6913 |

## Estabilidade no ponto de planeio

| Configuração | AVL estática | AVL dinâmica | Maior Re(λ), AVL (s⁻¹) | MATLAB trimagem | MATLAB estática | MATLAB dinâmica | Maior Re(λ), MATLAB (s⁻¹) | Norma da força residual, MATLAB (N) |
|---|---|---|---:|---|---|---|---:|---:|
| `candidate-000` | Passou | Passou | -0.12528 | Passou | Passou | Passou | -0.12530 | 5.042e-05 |
| `candidate-088` | Passou | Passou | -0.12882 | Passou | Passou | Passou | -0.12882 | 3.200e-05 |

O MATLAB avalia o resíduo de força no trim usando os coeficientes do AVL. Os polos completos ficam nos arquivos `evaluation.json` e `matlab-stability.json`. O símbolo — indica que a coluna não tem resultado para aquela configuração.

