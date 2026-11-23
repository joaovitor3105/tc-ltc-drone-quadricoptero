"""Gera o preview estático de referência dos gráficos temporais e retângulo de requisitos.

Referência: Issue #2 — Entrega 1: Design Congelado (LTC — Tema 1: Drone Quadricóptero).
Responsável: @JohnPss (Pessoa 2).

Este script simula a planta linear do eixo de pitch G(s) = 40 / s² com um controlador
PID **ilustrativo** (derivada sobre a medida, saturação simétrica em ±2,943 N·m e
anti-windup por clamping), calcula automaticamente as 5 métricas de desempenho conforme
a especificação em `design/especificacao_graficos_e_requisitos.md` e salva a figura
estática em `design/preview_graficos_requisitos.png`.

NOTA: Os ganhos PID usados aqui são apenas ilustrativos para gerar a imagem de referência
do Design Congelado; os ganhos definitivos virão da issue #7 (@hugnarok).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from matplotlib.patches import FancyBboxPatch
import numpy as np

# Garante importação das constantes compartilhadas em simulador/parametros.py
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (  # noqa: E402
    INERCIA_PITCH,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_INICIAL_DEG,
    THETA_REF_DEG,
    THETA_REF_RAD,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)

# ---------------------------------------------------------------------------
# Paleta oficial da especificação (compartilhada com #3 e #10)
# ---------------------------------------------------------------------------
COR_FUNDO_FIGURA = "#F8FAFC"
COR_FUNDO_EIXO = "#FFFFFF"
COR_BORDA = "#CBD5E1"
COR_GRADE = "#CBD5E1"
COR_TEXTO_PRIMARIO = "#0F172A"
COR_TEXTO_SECUNDARIO = "#475569"

COR_THETA = "#2563EB"         # Curva θ(t) — azul royal
COR_REFERENCIA = "#111827"    # Referência 10° — grafite escuro
COR_FAIXA_2PCT = "#22C55E"    # Faixa de acomodação ±2% — verde suave
COR_SOBRESSINAL = "#D97706"   # Limite sobressinal 11° — âmbar
COR_MARCAS_TR = "#64748B"     # Marcas 10% e 90% — cinza-ardósia

COR_PERTURBACAO = "#EA580C"   # Linha/degrau perturbação — laranja queimado
COR_ZONA_PERT = "#FB923C"     # Região sombreada 4–10 s — laranja claro

COR_TC_APLICADO = "#0F766E"   # Tc aplicado — azul-petróleo (teal)
COR_TC_SOLICITADO = "#7C3AED" # Tc solicitado — roxo pontilhado
COR_SATURACAO = "#DC2626"     # Linhas/trechos de saturação — vermelho
COR_ZONA_SAT = "#EF4444"      # Regiões além da saturação — vermelho suave

COR_PASS_BG = "#DCFCE7"
COR_PASS_FG = "#15803D"
COR_PASS_BD = "#16A34A"

COR_FAIL_BG = "#FEE2E2"
COR_FAIL_FG = "#B91C1C"
COR_FAIL_BD = "#DC2626"

COR_WAIT_BG = "#F1F5F9"
COR_WAIT_FG = "#475569"
COR_WAIT_BD = "#94A3B8"

# ---------------------------------------------------------------------------
# Ganhos PID ilustrativos (valores finais virão da issue #7)
# ---------------------------------------------------------------------------
KP_ILUSTRATIVO: float = 8.00   # [N·m / rad]
KI_ILUSTRATIVO: float = 8.00   # [N·m / (rad·s)]
KD_ILUSTRATIVO: float = 0.90   # [N·m·s / rad]

# Critério objetivo de recuperação da perturbação (Seção 4 da especificação)
REQ_TEMPO_RECUPERACAO_MAX_S: float = REQ_TEMPO_ACOMODACAO_MAX_S  # 2,00 s após t = 4 s
FAIXA_ACOMODACAO_PCT: float = 0.02                                # ±2% de 10° = ±0,20°
JANELA_ERRO_REGIME_INICIO_S: float = 3.5                          # [3,5; 4,0) s


@dataclass(frozen=True)
class ResultadoSimulacao:
    """Séries temporais da simulação (contrato compatível com #9 e #10)."""

    t: np.ndarray
    theta_deg: np.ndarray
    theta_ref_deg: np.ndarray
    tc_solicitado: np.ndarray
    tc_aplicado: np.ndarray
    saturado: np.ndarray
    t_pert: np.ndarray


@dataclass(frozen=True)
class MetricasDesempenho:
    """Métricas de desempenho avaliadas conforme a Seção 4 da especificação."""

    t_10: float | None
    t_90: float | None
    t_r: float | None
    pass_tr: bool

    t_s: float | None
    pass_ts: bool

    theta_pico_deg: float
    m_p_pct: float
    pass_mp: bool

    e_ss_deg: float
    pass_ess: bool

    t_rec: float | None
    e_fim_deg: float
    desvio_max_pert_deg: float
    pass_rec: bool

    tc_pico_abs_nm: float
    houve_saturacao: bool
    margem_fase_deg: float

    @property
    def total_aprovados(self) -> int:
        return sum([self.pass_tr, self.pass_ts, self.pass_mp, self.pass_ess, self.pass_rec])


def fmt_br(valor: float, casas: int = 2) -> str:
    """Formata número decimal com vírgula (padrão pt-BR)."""
    return f"{valor:.{casas}f}".replace(".", ",")


def simular_pid_ilustrativo(
    kp: float = KP_ILUSTRATIVO,
    ki: float = KI_ILUSTRATIVO,
    kd: float = KD_ILUSTRATIVO,
    dt: float = 0.0005,
) -> ResultadoSimulacao:
    """Simula G(s) = 40/s² com PID (derivada na medida), saturação ±2,943 N·m e vento em 4–10 s.

    Convenção oficial do relatório (Seções 1 e 2): perturbação aditiva
    I * d²theta/dt² = Tc_aplicado(t) + T_pert(t), com T_pert = +0,05 N·m para t >= 4 s.
    """
    n_passos = int(round(TEMPO_TOTAL_S / dt)) + 1
    t = np.linspace(0.0, TEMPO_TOTAL_S, n_passos)

    theta_rad = np.zeros(n_passos)
    tc_sol = np.zeros(n_passos)
    tc_apl = np.zeros(n_passos)
    saturado = np.zeros(n_passos, dtype=bool)
    t_pert = np.where(t >= TEMPO_PERTURBACAO_S, TORQUE_PERTURBACAO_NM, 0.0)
    theta_ref_deg = np.full(n_passos, THETA_REF_DEG)

    th = math.radians(THETA_INICIAL_DEG)
    om = 0.0
    integral_erro = 0.0

    for k in range(n_passos):
        erro = THETA_REF_RAD - th
        # PID com derivada sobre a medida (-kd * omega) para evitar pico derivativo no degrau
        u_sol = kp * erro + ki * integral_erro - kd * om
        u_apl = float(np.clip(u_sol, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM))
        sat = (u_sol > TORQUE_MAX_HOVER_NM) or (u_sol < TORQUE_MIN_HOVER_NM)

        theta_rad[k] = th
        tc_sol[k] = u_sol
        tc_apl[k] = u_apl
        saturado[k] = sat

        if k < n_passos - 1:
            # Anti-windup por clamping condicional
            nao_satura_mais = (
                (not sat)
                or (u_sol > TORQUE_MAX_HOVER_NM and erro < 0.0)
                or (u_sol < TORQUE_MIN_HOVER_NM and erro > 0.0)
            )
            if nao_satura_mais:
                integral_erro += erro * dt

            # Integração exata para aceleração angular constante no passo dt
            acc = (u_apl + t_pert[k]) / INERCIA_PITCH
            th = th + om * dt + 0.5 * acc * (dt ** 2)
            om = om + acc * dt

    return ResultadoSimulacao(
        t=t,
        theta_deg=np.degrees(theta_rad),
        theta_ref_deg=theta_ref_deg,
        tc_solicitado=tc_sol,
        tc_aplicado=tc_apl,
        saturado=saturado,
        t_pert=t_pert,
    )


def _primeiro_cruzamento_linear(t: np.ndarray, y: np.ndarray, nivel: float) -> float | None:
    """Retorna o primeiro instante em que y cruza `nivel` para cima, com interpolação linear."""
    indices = np.where(y >= nivel)[0]
    if len(indices) == 0:
        return None
    i = int(indices[0])
    if i == 0:
        return float(t[0])
    y0, y1 = float(y[i - 1]), float(y[i])
    t0, t1 = float(t[i - 1]), float(t[i])
    if y1 == y0:
        return t1
    frac = (nivel - y0) / (y1 - y0)
    return t0 + frac * (t1 - t0)


def calcular_metricas(
    sim: ResultadoSimulacao,
    kp: float = KP_ILUSTRATIVO,
    ki: float = KI_ILUSTRATIVO,
    kd: float = KD_ILUSTRATIVO,
) -> MetricasDesempenho:
    """Calcula as 5 métricas de desempenho exatamente conforme a Seção 4 da especificação."""
    t = sim.t
    th = sim.theta_deg
    tol_2pct = FAIXA_ACOMODACAO_PCT * THETA_REF_DEG  # 0,20°

    # 1) Janela do degrau: 0 <= t < 4,0 s
    mask_degrau = t < TEMPO_PERTURBACAO_S
    t_deg = t[mask_degrau]
    th_deg = th[mask_degrau]

    # Tempo de subida (10% -> 90%: 1,0° -> 9,0°)
    t_10 = _primeiro_cruzamento_linear(t_deg, th_deg, 0.10 * THETA_REF_DEG)
    t_90 = _primeiro_cruzamento_linear(t_deg, th_deg, 0.90 * THETA_REF_DEG)
    t_r = (t_90 - t_10) if (t_10 is not None and t_90 is not None) else None
    pass_tr = (t_r is not None) and (t_r <= REQ_TEMPO_SUBIDA_MAX_S)

    # Tempo de acomodação (±2%: [9,8°; 10,2°]) — último instante fora da faixa em [0, 4) s
    fora_degrau = np.where(np.abs(th_deg - THETA_REF_DEG) > tol_2pct)[0]
    entrou_no_fim = abs(float(th_deg[-1]) - THETA_REF_DEG) <= tol_2pct
    if not entrou_no_fim:
        t_s = None
    elif len(fora_degrau) == 0:
        t_s = 0.0
    else:
        t_s = float(t_deg[fora_degrau[-1]])
    pass_ts = (t_s is not None) and (t_s <= REQ_TEMPO_ACOMODACAO_MAX_S)

    # Máximo sobressinal em [0, 4) s
    theta_pico = float(np.max(th_deg))
    m_p_pct = max(0.0, (theta_pico - THETA_REF_DEG) / THETA_REF_DEG * 100.0)
    pass_mp = m_p_pct <= REQ_SOBRESSINAL_MAX_PCT

    # Erro em regime permanente: média de |10° - theta| em [3,5; 4,0) s
    mask_ss = (t >= JANELA_ERRO_REGIME_INICIO_S) & (t < TEMPO_PERTURBACAO_S)
    e_ss_deg = float(np.mean(np.abs(THETA_REF_DEG - th[mask_ss])))
    pass_ess = e_ss_deg <= REQ_ERRO_REGIME_MAX_DEG

    # Recuperação da perturbação em [4,0; 10,0] s
    mask_pert = t >= TEMPO_PERTURBACAO_S
    t_p = t[mask_pert]
    th_p = th[mask_pert]
    desvio_max_pert = float(np.max(np.abs(th_p - THETA_REF_DEG)))
    e_fim_deg = float(abs(THETA_REF_DEG - th_p[-1]))

    fora_pert = np.where(np.abs(th_p - THETA_REF_DEG) > tol_2pct)[0]
    dentro_no_fim = abs(float(th_p[-1]) - THETA_REF_DEG) <= tol_2pct
    if not dentro_no_fim:
        t_rec = None
    elif len(fora_pert) == 0:
        t_rec = 0.0
    else:
        t_rec = float(t_p[fora_pert[-1]] - TEMPO_PERTURBACAO_S)
    pass_rec = (
        (t_rec is not None)
        and (t_rec <= REQ_TEMPO_RECUPERACAO_MAX_S)
        and (e_fim_deg <= REQ_ERRO_REGIME_MAX_DEG)
    )

    # Margem de fase da malha aberta L(s) = C(s) * G(s)
    w = np.logspace(-2, 3, 25000)
    s = 1j * w
    l_jw = (kp + ki / s + kd * s) * ((1.0 / INERCIA_PITCH) / (s ** 2))
    idx_gc = int(np.argmin(np.abs(np.abs(l_jw) - 1.0)))
    margem_fase_deg = float(180.0 + np.degrees(np.angle(l_jw[idx_gc])))

    return MetricasDesempenho(
        t_10=t_10,
        t_90=t_90,
        t_r=t_r,
        pass_tr=pass_tr,
        t_s=t_s,
        pass_ts=pass_ts,
        theta_pico_deg=theta_pico,
        m_p_pct=m_p_pct,
        pass_mp=pass_mp,
        e_ss_deg=e_ss_deg,
        pass_ess=pass_ess,
        t_rec=t_rec,
        e_fim_deg=e_fim_deg,
        desvio_max_pert_deg=desvio_max_pert,
        pass_rec=pass_rec,
        tc_pico_abs_nm=float(np.max(np.abs(sim.tc_solicitado))),
        houve_saturacao=bool(np.any(sim.saturado)),
        margem_fase_deg=margem_fase_deg,
    )


def _desenhar_badge(
    ax: plt.Axes,
    x: float,
    y: float,
    largura: float,
    altura: float,
    texto: str,
    bg: str,
    fg: str,
    bd: str,
    fontsize: float = 10.5,
) -> None:
    """Desenha uma pílula de status (PASS / FAIL / AGUARD.) em coordenadas do eixo."""
    caixa = FancyBboxPatch(
        (x, y),
        largura,
        altura,
        boxstyle="round,pad=0.008,rounding_size=0.018",
        facecolor=bg,
        edgecolor=bd,
        linewidth=1.4,
        zorder=4,
    )
    ax.add_patch(caixa)
    ax.text(
        x + largura / 2.0,
        y + altura / 2.0,
        texto,
        color=fg,
        fontsize=fontsize,
        fontweight="bold",
        ha="center",
        va="center",
        zorder=5,
    )


def gerar_figura_preview(
    sim: ResultadoSimulacao,
    met: MetricasDesempenho,
    destino: Path,
) -> Path:
    """Renderiza e salva a figura estática de preview (1800 × 1125 px, 150 dpi)."""
    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "axes.edgecolor": COR_BORDA,
            "axes.linewidth": 1.1,
            "xtick.color": COR_TEXTO_PRIMARIO,
            "ytick.color": COR_TEXTO_PRIMARIO,
        }
    )

    fig = plt.figure(figsize=(12.0, 7.5), dpi=150, facecolor=COR_FUNDO_FIGURA)

    # Cabeçalho superior da figura
    fig.text(
        0.045,
        0.968,
        "Drone Quadricóptero (Tema 1) — Preview dos Gráficos Temporais e Retângulo de Requisitos",
        fontsize=13.5,
        fontweight="bold",
        color=COR_TEXTO_PRIMARIO,
        ha="left",
        va="top",
    )
    fig.text(
        0.045,
        0.932,
        (
            f"Planta G(s) = 40/s²  |  Degrau {fmt_br(THETA_INICIAL_DEG, 0)}° → {fmt_br(THETA_REF_DEG, 0)}°  |  "
            f"Perturbação +{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m ({fmt_br(TEMPO_PERTURBACAO_S, 0)}–{fmt_br(TEMPO_TOTAL_S, 0)} s)  |  "
            f"PID ilustrativo (Kp={fmt_br(KP_ILUSTRATIVO)}, Ki={fmt_br(KI_ILUSTRATIVO)}, Kd={fmt_br(KD_ILUSTRATIVO)}) — ganhos finais virão da issue #7"
        ),
        fontsize=9.3,
        color=COR_TEXTO_SECUNDARIO,
        ha="left",
        va="top",
    )

    gs = GridSpec(
        2,
        2,
        figure=fig,
        width_ratios=[1.78, 1.04],
        height_ratios=[1.04, 1.0],
        left=0.068,
        right=0.980,
        top=0.855,
        bottom=0.080,
        hspace=0.24,
        wspace=0.065,
    )

    ax1 = fig.add_subplot(gs[0, 0])
    ax2 = fig.add_subplot(gs[1, 0], sharex=ax1)
    ax_req = fig.add_subplot(gs[:, 1])

    # =========================================================================
    # GRÁFICO 1 — Variável Controlada: Ângulo de Pitch θ(t)
    # =========================================================================
    ax1.set_facecolor(COR_FUNDO_EIXO)
    ax1.set_title(
        "Gráfico 1 — Variável Controlada: Ângulo de Pitch θ(t)",
        fontsize=12.0,
        fontweight="bold",
        color=COR_TEXTO_PRIMARIO,
        loc="left",
        pad=8,
    )

    tol_2 = FAIXA_ACOMODACAO_PCT * THETA_REF_DEG
    lim_mp = THETA_REF_DEG * (1.0 + REQ_SOBRESSINAL_MAX_PCT / 100.0)

    # Regiões sombreadas estáticas
    ax1.axvspan(
        TEMPO_PERTURBACAO_S,
        TEMPO_TOTAL_S,
        color=COR_ZONA_PERT,
        alpha=0.09,
        zorder=0,
    )
    ax1.axhspan(
        THETA_REF_DEG - tol_2,
        THETA_REF_DEG + tol_2,
        color=COR_FAIXA_2PCT,
        alpha=0.18,
        zorder=1,
        label=f"Faixa de acomodação ±2% ({fmt_br(THETA_REF_DEG - tol_2, 1)}° a {fmt_br(THETA_REF_DEG + tol_2, 1)}°)",
    )

    # Linhas de referência, sobressinal e perturbação
    ax1.axhline(
        THETA_REF_DEG,
        color=COR_REFERENCIA,
        linestyle="--",
        linewidth=1.4,
        zorder=2,
        label=f"Referência θ_ref = {fmt_br(THETA_REF_DEG, 1)}°",
    )
    ax1.axhline(
        lim_mp,
        color=COR_SOBRESSINAL,
        linestyle=":",
        linewidth=1.5,
        zorder=2,
        label=f"Limite de sobressinal (+{fmt_br(REQ_SOBRESSINAL_MAX_PCT, 0)}% = {fmt_br(lim_mp, 1)}°)",
    )
    ax1.axvline(
        TEMPO_PERTURBACAO_S,
        color=COR_PERTURBACAO,
        linestyle="-.",
        linewidth=1.5,
        zorder=2,
    )

    # Marcas discretas de 10% (1°) e 90% (9°) para leitura do tempo de subida
    for nivel_pct, nivel_deg in [(10, 0.10 * THETA_REF_DEG), (90, 0.90 * THETA_REF_DEG)]:
        ax1.plot(
            [0.0, 0.85],
            [nivel_deg, nivel_deg],
            color=COR_MARCAS_TR,
            linestyle=":",
            linewidth=1.0,
            alpha=0.75,
            zorder=2,
        )
        ax1.text(
            0.90,
            nivel_deg,
            f"{nivel_pct}% ({fmt_br(nivel_deg, 0)}°)",
            fontsize=8.6,
            color=COR_MARCAS_TR,
            va="center",
            ha="left",
            zorder=3,
        )

    # Pontos discretos t_10 e t_90 na curva
    if met.t_10 is not None and met.t_90 is not None:
        ax1.scatter(
            [met.t_10, met.t_90],
            [0.10 * THETA_REF_DEG, 0.90 * THETA_REF_DEG],
            s=28,
            color="#FFFFFF",
            edgecolor=COR_THETA,
            linewidth=1.5,
            zorder=5,
        )

    # Curva principal θ(t) e marcador de ponto atual (no preview: t = 10 s)
    ax1.plot(
        sim.t,
        sim.theta_deg,
        color=COR_THETA,
        linewidth=2.4,
        zorder=4,
        label="Ângulo de pitch θ(t)",
    )
    ax1.scatter(
        [sim.t[-1]],
        [sim.theta_deg[-1]],
        s=56,
        color=COR_THETA,
        edgecolor="#FFFFFF",
        linewidth=1.5,
        clip_on=False,
        zorder=6,
    )

    # Rótulo da perturbação no topo da região 4–10 s
    ax1.text(
        7.95,
        13.00,
        f"Perturbação: +{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m (t ≥ {fmt_br(TEMPO_PERTURBACAO_S, 0)} s)",
        fontsize=9.4,
        fontweight="bold",
        color="#C2410C",
        ha="center",
        va="center",
        bbox=dict(
            boxstyle="round,pad=0.3",
            facecolor="#FFF7ED",
            edgecolor="#FDBA74",
            linewidth=1.0,
        ),
        zorder=5,
    )

    # Anotação discreta do desvio pós-perturbação (t ≈ 4,25 s)
    mask_pert = sim.t >= TEMPO_PERTURBACAO_S
    idx_pert_rel = int(np.argmax(np.abs(sim.theta_deg[mask_pert] - THETA_REF_DEG)))
    idx_pert_offset = int(np.argmax(mask_pert)) + idx_pert_rel
    desvio_sinal = float(sim.theta_deg[idx_pert_offset] - THETA_REF_DEG)
    sinal_str = "+" if desvio_sinal >= 0.0 else "−"
    ax1.annotate(
        f"Desvio: {sinal_str}{fmt_br(abs(desvio_sinal), 2)}°\n(rec. em {fmt_br(met.t_rec or 0.0, 2)} s)",
        xy=(float(sim.t[idx_pert_offset]), float(sim.theta_deg[idx_pert_offset])),
        xytext=(4.35, 12.50),
        fontsize=8.6,
        color="#9A3412",
        ha="left",
        va="center",
        arrowprops=dict(arrowstyle="->", color="#EA580C", lw=1.1, connectionstyle="arc3,rad=0.14"),
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFFFFF", edgecolor="#FDBA74", alpha=0.94),
        zorder=5,
    )

    ax1.set_xlim(0.0, TEMPO_TOTAL_S)
    ax1.set_ylim(-2.0, 14.0)
    ax1.set_yticks([-2, 0, 2, 4, 6, 8, 10, 12, 14])
    ax1.set_ylabel("Ângulo de Pitch θ [°]", fontsize=12.0, fontweight="bold", color=COR_TEXTO_PRIMARIO)
    ax1.tick_params(axis="both", labelsize=10.5)
    plt.setp(ax1.get_xticklabels(), visible=False)
    ax1.grid(True, linestyle=":", color=COR_GRADE, linewidth=0.9, alpha=0.8)
    ax1.legend(
        loc="lower right",
        fontsize=8.9,
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=COR_BORDA,
        framealpha=0.95,
        borderpad=0.5,
    )

    # =========================================================================
    # GRÁFICO 2 — Variável Manipulada: Torque de Controle Tc(t)
    # =========================================================================
    ax2.set_facecolor(COR_FUNDO_EIXO)
    ax2.set_title(
        "Gráfico 2 — Variável Manipulada: Torque de Controle Tc(t)",
        fontsize=12.0,
        fontweight="bold",
        color=COR_TEXTO_PRIMARIO,
        loc="left",
        pad=8,
    )

    # Regiões além da saturação e linha zero
    ax2.axhspan(TORQUE_MAX_HOVER_NM, 3.5, color=COR_ZONA_SAT, alpha=0.14, zorder=1)
    ax2.axhspan(-3.5, TORQUE_MIN_HOVER_NM, color=COR_ZONA_SAT, alpha=0.14, zorder=1)
    ax2.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color=COR_ZONA_PERT, alpha=0.09, zorder=0)
    ax2.axhline(0.0, color="#94A3B8", linewidth=0.9, alpha=0.8, zorder=1)

    # Linhas de saturação ±2,943 N·m
    ax2.axhline(
        TORQUE_MAX_HOVER_NM,
        color=COR_SATURACAO,
        linestyle="--",
        linewidth=1.6,
        zorder=2,
        label=f"Saturação (±{fmt_br(TORQUE_MAX_HOVER_NM, 3)} N·m)",
    )
    ax2.axhline(
        TORQUE_MIN_HOVER_NM,
        color=COR_SATURACAO,
        linestyle="--",
        linewidth=1.6,
        zorder=2,
    )
    ax2.axvline(
        TEMPO_PERTURBACAO_S,
        color=COR_PERTURBACAO,
        linestyle="-.",
        linewidth=1.5,
        zorder=2,
    )

    # Rótulos diretos nas faixas de saturação
    ax2.text(
        9.85,
        3.21,
        f"Saturação superior (+{fmt_br(TORQUE_MAX_HOVER_NM, 3)} N·m)",
        fontsize=8.8,
        fontweight="bold",
        color="#B91C1C",
        ha="right",
        va="center",
        zorder=3,
    )
    ax2.text(
        9.85,
        -3.22,
        f"Saturação inferior (−{fmt_br(TORQUE_MAX_HOVER_NM, 3)} N·m)",
        fontsize=8.8,
        fontweight="bold",
        color="#B91C1C",
        ha="right",
        va="center",
        zorder=3,
    )

    # Degrau fino do torque de perturbação T_pert(t) = +0,05 N·m (t >= 4 s)
    ax2.plot(
        sim.t,
        sim.t_pert,
        color=COR_PERTURBACAO,
        linestyle="--",
        linewidth=1.3,
        alpha=0.85,
        zorder=3,
        label=f"Perturbação T_pert (+{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m)",
    )

    # Curvas Tc aplicado (sólida) e Tc solicitado (pontilhada)
    ax2.plot(
        sim.t,
        sim.tc_aplicado,
        color=COR_TC_APLICADO,
        linewidth=2.3,
        zorder=4,
        label="Tc aplicado (após saturação)",
    )
    ax2.plot(
        sim.t,
        sim.tc_solicitado,
        color=COR_TC_SOLICITADO,
        linestyle=":",
        linewidth=1.9,
        alpha=0.9,
        zorder=5,
        label="Tc solicitado (controlador)",
    )

    # Destaque automático caso existam trechos saturados
    if met.houve_saturacao:
        tc_sat_destaque = np.where(sim.saturado, sim.tc_aplicado, np.nan)
        ax2.plot(
            sim.t,
            tc_sat_destaque,
            color=COR_SATURACAO,
            linewidth=3.2,
            zorder=6,
            label="Trecho saturado",
        )

    # Marcador de ponto atual (no preview: t = 10 s)
    ax2.scatter(
        [sim.t[-1]],
        [sim.tc_aplicado[-1]],
        s=56,
        color=COR_TC_APLICADO,
        edgecolor="#FFFFFF",
        linewidth=1.5,
        clip_on=False,
        zorder=6,
    )

    # Anotação do esforço em regime sob perturbação e pico inicial
    ax2.annotate(
        f"Pico inicial: +{fmt_br(met.tc_pico_abs_nm, 2)} N·m\n(sem saturação no nominal)",
        xy=(0.0, float(sim.tc_aplicado[0])),
        xytext=(0.75, 1.90),
        fontsize=8.8,
        color="#0F766E",
        ha="left",
        va="center",
        arrowprops=dict(arrowstyle="->", color="#0F766E", lw=1.1, connectionstyle="arc3,rad=0.12"),
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFFFFF", edgecolor="#99F6E4", alpha=0.94),
        zorder=5,
    )
    ax2.annotate(
        f"Regime c/ vento:\nTc → −{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m",
        xy=(7.4, -TORQUE_PERTURBACAO_NM),
        xytext=(6.9, -1.55),
        fontsize=8.8,
        color="#9A3412",
        ha="left",
        va="center",
        arrowprops=dict(arrowstyle="->", color="#EA580C", lw=1.1, connectionstyle="arc3,rad=-0.10"),
        bbox=dict(boxstyle="round,pad=0.25", facecolor="#FFF7ED", edgecolor="#FDBA74", alpha=0.94),
        zorder=5,
    )

    ax2.set_xlim(0.0, TEMPO_TOTAL_S)
    ax2.set_xticks(np.arange(0, int(TEMPO_TOTAL_S) + 1, 1))
    ax2.set_ylim(-3.5, 3.5)
    ax2.set_yticks([-3, -2, -1, 0, 1, 2, 3])
    ax2.set_xlabel("Tempo t [s]", fontsize=12.0, fontweight="bold", color=COR_TEXTO_PRIMARIO)
    ax2.set_ylabel("Torque de Controle Tc [N·m]", fontsize=12.0, fontweight="bold", color=COR_TEXTO_PRIMARIO)
    ax2.tick_params(axis="both", labelsize=10.5)
    ax2.grid(True, linestyle=":", color=COR_GRADE, linewidth=0.9, alpha=0.8)
    ax2.legend(
        loc="lower left",
        bbox_to_anchor=(0.012, 0.135),
        ncol=2,
        fontsize=8.4,
        frameon=True,
        facecolor="#FFFFFF",
        edgecolor=COR_BORDA,
        framealpha=0.96,
        columnspacing=1.0,
        handlelength=1.8,
        borderpad=0.45,
    )

    # =========================================================================
    # RETÂNGULO DE REQUISITOS (PASS / FAIL)
    # =========================================================================
    ax_req.set_xlim(0.0, 1.0)
    ax_req.set_ylim(0.0, 1.0)
    ax_req.axis("off")

    # Cartão principal externo
    cartao = FancyBboxPatch(
        (0.015, 0.01),
        0.97,
        0.98,
        boxstyle="round,pad=0.01,rounding_size=0.025",
        facecolor="#FFFFFF",
        edgecolor="#94A3B8",
        linewidth=1.5,
        zorder=1,
    )
    ax_req.add_patch(cartao)

    # Cabeçalho escuro do cartão
    cabecalho = FancyBboxPatch(
        (0.015, 0.885),
        0.97,
        0.105,
        boxstyle="round,pad=0.01,rounding_size=0.025",
        facecolor="#0F172A",
        edgecolor="#0F172A",
        linewidth=1.0,
        zorder=2,
    )
    ax_req.add_patch(cabecalho)
    ax_req.text(
        0.50,
        0.952,
        "REQUISITOS DE DESEMPENHO",
        fontsize=11.8,
        fontweight="bold",
        color="#FFFFFF",
        ha="center",
        va="center",
        zorder=3,
    )
    ax_req.text(
        0.50,
        0.910,
        "Avaliação Automática (PASS / FAIL)",
        fontsize=9.3,
        color="#CBD5E1",
        ha="center",
        va="center",
        zorder=3,
    )

    # As 5 linhas de requisitos (valores 100% calculados pela simulação)
    linhas_req = [
        (
            "1. Tempo de subida (10–90%)",
            f"Limite: ≤ {fmt_br(REQ_TEMPO_SUBIDA_MAX_S, 2)} s",
            f"Medido: {fmt_br(met.t_r, 2)} s" if met.t_r is not None else "Medido: N/A",
            met.pass_tr,
        ),
        (
            "2. Tempo de acomodação (±2%)",
            f"Limite: ≤ {fmt_br(REQ_TEMPO_ACOMODACAO_MAX_S, 2)} s",
            f"Medido: {fmt_br(met.t_s, 2)} s" if met.t_s is not None else "Medido: N/A",
            met.pass_ts,
        ),
        (
            "3. Máximo sobressinal",
            f"Limite: ≤ {fmt_br(REQ_SOBRESSINAL_MAX_PCT, 1)} %",
            f"Medido: {fmt_br(met.m_p_pct, 1)} %",
            met.pass_mp,
        ),
        (
            "4. Erro em regime permanente",
            f"Limite: ≤ {fmt_br(REQ_ERRO_REGIME_MAX_DEG, 2)} °",
            f"Medido: {fmt_br(met.e_ss_deg, 2)} °",
            met.pass_ess,
        ),
        (
            "5. Recuperação (pert. t ≥ 4 s)",
            f"Limite: ≤ {fmt_br(REQ_TEMPO_RECUPERACAO_MAX_S, 2)} s (e_f ≤ {fmt_br(REQ_ERRO_REGIME_MAX_DEG, 2)}°)",
            f"Medido: {fmt_br(met.t_rec, 2)} s (e_f = {fmt_br(met.e_fim_deg, 2)}°)"
            if met.t_rec is not None
            else "Medido: N/A",
            met.pass_rec,
        ),
    ]

    y_topo = 0.752
    passo_y = 0.123
    altura_linha = 0.104

    for idx, (titulo, limite, medido, aprovado) in enumerate(linhas_req):
        y0 = y_topo - idx * passo_y
        bloco = FancyBboxPatch(
            (0.048, y0),
            0.904,
            altura_linha,
            boxstyle="round,pad=0.008,rounding_size=0.018",
            facecolor="#F8FAFC",
            edgecolor="#E2E8F0",
            linewidth=1.1,
            zorder=2,
        )
        ax_req.add_patch(bloco)

        # Título ocupando a largura superior do card (sem colisão com o badge)
        ax_req.text(
            0.072,
            y0 + 0.081,
            titulo,
            fontsize=10.2,
            fontweight="bold",
            color=COR_TEXTO_PRIMARIO,
            ha="left",
            va="center",
            zorder=3,
        )
        # Limite e valor medido à esquerda; badge alinhado à direita abaixo do título
        ax_req.text(
            0.072,
            y0 + 0.045,
            limite,
            fontsize=8.7,
            color=COR_TEXTO_SECUNDARIO,
            ha="left",
            va="center",
            zorder=3,
        )
        ax_req.text(
            0.072,
            y0 + 0.016,
            medido,
            fontsize=9.2,
            fontweight="bold",
            color="#1E293B",
            ha="left",
            va="center",
            zorder=3,
        )

        if aprovado:
            _desenhar_badge(
                ax_req,
                x=0.715,
                y=y0 + 0.013,
                largura=0.215,
                altura=0.044,
                texto="✔ PASS",
                bg=COR_PASS_BG,
                fg=COR_PASS_FG,
                bd=COR_PASS_BD,
                fontsize=9.4,
            )
        else:
            _desenhar_badge(
                ax_req,
                x=0.715,
                y=y0 + 0.013,
                largura=0.215,
                altura=0.044,
                texto="✘ FAIL",
                bg=COR_FAIL_BG,
                fg=COR_FAIL_FG,
                bd=COR_FAIL_BD,
                fontsize=9.4,
            )

    # Banner de veredito geral
    tudo_ok = met.total_aprovados == 5
    _desenhar_badge(
        ax_req,
        x=0.048,
        y=0.180,
        largura=0.904,
        altura=0.052,
        texto=(
            f"✔ TODOS OS REQUISITOS ATENDIDOS ({met.total_aprovados}/5)"
            if tudo_ok
            else f"✘ REQUISITOS PENDENTES ({met.total_aprovados}/5)"
        ),
        bg=COR_PASS_BG if tudo_ok else COR_FAIL_BG,
        fg=COR_PASS_FG if tudo_ok else COR_FAIL_FG,
        bd=COR_PASS_BD if tudo_ok else COR_FAIL_BD,
        fontsize=9.5,
    )

    # Legenda dos 3 estados visuais (referência para o Design Congelado e animação #10)
    ax_req.text(
        0.50,
        0.145,
        "Estados visuais durante a simulação:",
        fontsize=8.6,
        fontweight="bold",
        color=COR_TEXTO_SECUNDARIO,
        ha="center",
        va="center",
        zorder=3,
    )
    _desenhar_badge(ax_req, 0.055, 0.090, 0.255, 0.036, "✔ PASS", COR_PASS_BG, COR_PASS_FG, COR_PASS_BD, 8.6)
    _desenhar_badge(ax_req, 0.352, 0.090, 0.255, 0.036, "✘ FAIL", COR_FAIL_BG, COR_FAIL_FG, COR_FAIL_BD, 8.6)
    _desenhar_badge(ax_req, 0.650, 0.090, 0.295, 0.036, "… AGUARD.", COR_WAIT_BG, COR_WAIT_FG, COR_WAIT_BD, 8.6)

    # Rodapé informativo do controlador ilustrativo
    ax_req.text(
        0.50,
        0.045,
        (
            f"Margem de fase: {fmt_br(met.margem_fase_deg, 1)}° (≥ {fmt_br(REQ_MARGEM_FASE_MIN_DEG, 0)}°)  |  "
            f"Pico |Tc|: {fmt_br(met.tc_pico_abs_nm, 2)} N·m\n"
            "Ganhos ilustrativos — valores finais virão da issue #7"
        ),
        fontsize=8.1,
        color=COR_TEXTO_SECUNDARIO,
        ha="center",
        va="center",
        linespacing=1.35,
        zorder=3,
    )

    destino.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(destino, dpi=150, facecolor=COR_FUNDO_FIGURA)
    plt.close(fig)
    return destino


def main() -> None:
    sim = simular_pid_ilustrativo()
    met = calcular_metricas(sim)
    out_path = Path(__file__).resolve().parent / "preview_graficos_requisitos.png"
    gerar_figura_preview(sim, met, out_path)

    print("=" * 72)
    print("PREVIEW DOS GRÁFICOS TEMPORAIS E RETÂNGULO DE REQUISITOS (ISSUE #2)")
    print("=" * 72)
    print(
        f"Ganhos PID ilustrativos (derivada na medida): "
        f"Kp = {KP_ILUSTRATIVO:.2f}, Ki = {KI_ILUSTRATIVO:.2f}, Kd = {KD_ILUSTRATIVO:.2f}"
    )
    print(f"  1. Tempo de subida (10–90%)    : {met.t_r:.3f} s  (<= {REQ_TEMPO_SUBIDA_MAX_S:.2f} s) -> {'PASS' if met.pass_tr else 'FAIL'}")
    print(f"  2. Tempo de acomodação (±2%)   : {met.t_s:.3f} s  (<= {REQ_TEMPO_ACOMODACAO_MAX_S:.2f} s) -> {'PASS' if met.pass_ts else 'FAIL'}")
    print(f"  3. Máximo sobressinal          : {met.m_p_pct:.2f} %  (<= {REQ_SOBRESSINAL_MAX_PCT:.1f} %) -> {'PASS' if met.pass_mp else 'FAIL'}")
    print(f"  4. Erro em regime [3,5; 4,0) s : {met.e_ss_deg:.4f} ° (<= {REQ_ERRO_REGIME_MAX_DEG:.2f} °) -> {'PASS' if met.pass_ess else 'FAIL'}")
    print(
        f"  5. Recuperação (t >= 4 s)      : {met.t_rec:.3f} s  (<= {REQ_TEMPO_RECUPERACAO_MAX_S:.2f} s; "
        f"e_fim = {met.e_fim_deg:.4f} °; desvio = {met.desvio_max_pert_deg:.2f} °) -> {'PASS' if met.pass_rec else 'FAIL'}"
    )
    print(f"  - Margem de fase               : {met.margem_fase_deg:.1f} °  (>= {REQ_MARGEM_FASE_MIN_DEG:.0f} °)")
    print(
        f"  - Torque de controle pico      : {met.tc_pico_abs_nm:.3f} N·m  "
        f"(limite ±{TORQUE_MAX_HOVER_NM:.3f} N·m; saturação: {'SIM' if met.houve_saturacao else 'NÃO'})"
    )
    print(f"\nImagem salva em: {out_path.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
