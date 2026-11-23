"""Itens 11 a 24 — Teoria de Controle (Tema 1: Drone Quadricóptero).

Parte 1 (Itens 11 a 15): Lugar Geométrico das Raízes (LGR) com controlador
proporcional K e análise de estabilidade/desempenho.
Parte 2 (Itens 16 a 24): Projeto e análise completa dos controladores P e PI
no duplo integrador G(s) = 40 / s^2, incluindo LGR, resposta ao degrau de 10°,
diagramas de Bode, torque de controle vs. limites de empuxo dos motores,
rejeição de perturbação constante (0,05 N·m a partir de t = 4 s) e demonstração
das limitações matemáticas/computacionais.

Convenção de sinais (idêntica à Seção 1 — itens 1 a 10):
    I * d²theta/dt² = Tc_aplicado(t) + T_pert(t),
    com T_pert(t) = +0,05 N·m para 4 s <= t <= 10 s.

Gera as figuras fig04 a fig11 em `relatorio/figuras/` e salva o resumo
estruturado em `teoria/resultados_P_PI.json` (consumido nos itens 25 e 26).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp

# Garante importação de simulador.parametros
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (
    BRACO_MOTOR_M,
    EMPUXO_MOTOR_HOVER_N,
    EMPUXO_MOTOR_MAX_N,
    EMPUXO_MOTOR_MIN_N,
    EMPUXO_PAR_HOVER_N,
    EMPUXO_TOTAL_HOVER_N,
    INERCIA_PITCH,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    THETA_REF_RAD,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = Path(__file__).resolve().parent / "resultados_P_PI.json"

# Ganho da planta G(s) = K_PLANTA / s^2 = (1 / I) / s^2 = 40 / s^2
K_PLANTA: float = 1.0 / INERCIA_PITCH

# Configurações selecionadas
GANHOS_P: list[float] = [0.1, 0.4, 1.0]
GANHOS_PI: list[tuple[float, float, str]] = [
    (0.4, 0.2, "PI-1 ($K_P=0{,}4$, $K_I=0{,}2$)"),
    (1.0, 1.0, "PI-2 ($K_P=1{,}0$, $K_I=1{,}0$)"),
]

# Estilo global consistente com fig01–fig03 e especificação visual
plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "font.size": 11,
        "axes.titlesize": 12.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 11.5,
        "xtick.labelsize": 10.5,
        "ytick.labelsize": 10.5,
        "legend.fontsize": 10,
        "figure.facecolor": "#FFFFFF",
        "axes.facecolor": "#FFFFFF",
        "axes.edgecolor": "#475569",
        "axes.linewidth": 1.0,
        "grid.color": "#CBD5E1",
        "grid.linestyle": ":",
        "grid.linewidth": 0.9,
    }
)

CORES_P = ["#2563EB", "#16A34A", "#DC2626"]
CORES_PI = ["#7C3AED", "#EA580C"]


# ============================================================================
# Funções auxiliares de simulação, distribuição de empuxo e métricas
# ============================================================================


def empuxos_motores(tc_nm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Calcula empuxo por motor dianteiro (Fd) e traseiro (Ft) [N].

    Mantém empuxo total de voo estacionário (Td + Tt = m*g = 14,715 N):
        Fd = 3,67875 + Tc / (4*L) = 3,67875 + 1,25 * Tc
        Ft = 3,67875 - Tc / (4*L) = 3,67875 - 1,25 * Tc
    """
    fator = 1.0 / (4.0 * BRACO_MOTOR_M)  # 1,25 N/(N·m)
    fd = EMPUXO_MOTOR_HOVER_N + fator * tc_nm
    ft = EMPUXO_MOTOR_HOVER_N - fator * tc_nm
    return fd, ft


def simular_controlador(
    kp: float,
    ki: float = 0.0,
    saturar: bool = True,
    com_perturbacao: bool = True,
    t_final: float = TEMPO_TOTAL_S,
    dt: float = 0.001,
) -> dict[str, np.ndarray]:
    """Integra numericamente a malha fechada com controlador P (ki=0) ou PI.

    Equação da planta (convenção da Seção 1):
        I * theta'' = Tc_aplicado(t) + T_pert(t)
    Lei de controle ideal:
        Tc_solicitado(t) = Kp * e(t) + Ki * integral(e(t) dt),  e(t) = theta_ref - theta(t)
    """
    t_eval = np.round(np.arange(0.0, t_final + dt * 0.5, dt), 6)

    def rhs(t: float, y: np.ndarray) -> list[float]:
        theta, omega, int_e = y
        erro = THETA_REF_RAD - theta
        tc_sol = kp * erro + ki * int_e
        if saturar:
            tc_apl = float(np.clip(tc_sol, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM))
        else:
            tc_apl = tc_sol
        t_pert = TORQUE_PERTURBACAO_NM if (com_perturbacao and t >= TEMPO_PERTURBACAO_S) else 0.0
        alpha = (tc_apl + t_pert) / INERCIA_PITCH
        return [omega, alpha, erro]

    # Integra por trechos para tratar exatamente a descontinuidade em t = 4 s
    if com_perturbacao and t_final > TEMPO_PERTURBACAO_S:
        t1 = t_eval[t_eval <= TEMPO_PERTURBACAO_S]
        t2 = t_eval[t_eval >= TEMPO_PERTURBACAO_S]
        sol1 = solve_ivp(
            rhs,
            (0.0, TEMPO_PERTURBACAO_S),
            [0.0, 0.0, 0.0],
            t_eval=t1,
            method="RK45",
            rtol=1e-9,
            atol=1e-11,
            max_step=0.005,
        )
        y0_2 = sol1.y[:, -1].tolist()
        sol2 = solve_ivp(
            rhs,
            (TEMPO_PERTURBACAO_S, t_final),
            y0_2,
            t_eval=t2,
            method="RK45",
            rtol=1e-9,
            atol=1e-11,
            max_step=0.005,
        )
        # Concatena sem duplicar t = 4,0 s
        t = np.concatenate([sol1.t, sol2.t[1:]])
        theta_rad = np.concatenate([sol1.y[0], sol2.y[0, 1:]])
        omega_rad_s = np.concatenate([sol1.y[1], sol2.y[1, 1:]])
        int_e = np.concatenate([sol1.y[2], sol2.y[2, 1:]])
    else:
        sol = solve_ivp(
            rhs,
            (0.0, t_final),
            [0.0, 0.0, 0.0],
            t_eval=t_eval,
            method="RK45",
            rtol=1e-9,
            atol=1e-11,
            max_step=0.005,
        )
        t = sol.t
        theta_rad = sol.y[0]
        omega_rad_s = sol.y[1]
        int_e = sol.y[2]

    erro_rad = THETA_REF_RAD - theta_rad
    tc_sol = kp * erro_rad + ki * int_e
    if saturar:
        tc_apl = np.clip(tc_sol, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM)
    else:
        tc_apl = tc_sol.copy()
    saturado = np.abs(tc_sol) > (TORQUE_MAX_HOVER_NM + 1e-12)
    fd, ft = empuxos_motores(tc_apl)

    return {
        "t": t,
        "theta_rad": theta_rad,
        "theta_deg": np.degrees(theta_rad),
        "omega_deg_s": np.degrees(omega_rad_s),
        "tc_sol": tc_sol,
        "tc_apl": tc_apl,
        "saturado": saturado,
        "fd": fd,
        "ft": ft,
    }


def _primeiro_cruzamento(t: np.ndarray, y: np.ndarray, nivel: float) -> float | None:
    """Retorna o primeiro instante (com interpolação linear) em que y(t) >= nivel."""
    idx = np.where(y >= nivel)[0]
    if len(idx) == 0:
        return None
    i = int(idx[0])
    if i == 0:
        return float(t[0])
    y0, y1 = float(y[i - 1]), float(y[i])
    t0, t1 = float(t[i - 1]), float(t[i])
    if abs(y1 - y0) < 1e-15:
        return t1
    return t0 + (nivel - y0) * (t1 - t0) / (y1 - y0)


def calcular_metricas_especificacao(sim: dict[str, np.ndarray]) -> dict[str, float | None]:
    """Calcula métricas exatamente segundo design/especificacao_graficos_e_requisitos.md (§4.3)."""
    t = sim["t"]
    th = sim["theta_deg"]
    ref = THETA_REF_DEG
    banda = 0.02 * ref  # 0,20°

    mask_deg = (t >= 0.0) & (t < TEMPO_PERTURBACAO_S)
    t_deg = t[mask_deg]
    th_deg = th[mask_deg]

    t10 = _primeiro_cruzamento(t_deg, th_deg, 0.10 * ref)
    t90 = _primeiro_cruzamento(t_deg, th_deg, 0.90 * ref)
    t_r = (t90 - t10) if (t10 is not None and t90 is not None) else None

    fora_deg = np.abs(th_deg - ref) > banda
    if fora_deg[-1]:
        t_s = None
    elif not np.any(fora_deg):
        t_s = 0.0
    else:
        t_s = float(t_deg[np.where(fora_deg)[0][-1]])

    pico = float(np.max(th_deg))
    m_p = max(0.0, (pico - ref) / ref * 100.0)

    mask_ss = (t >= 3.5) & (t < TEMPO_PERTURBACAO_S)
    e_ss = float(np.mean(np.abs(ref - th[mask_ss])))

    mask_pert = t >= TEMPO_PERTURBACAO_S
    t_pert = t[mask_pert]
    th_pert = th[mask_pert]
    fora_pert = np.abs(th_pert - ref) > banda
    if not np.any(fora_pert):
        t_rec = 0.0
    elif fora_pert[-1]:
        t_rec = None
    else:
        t_rec = float(t_pert[np.where(fora_pert)[0][-1]] - TEMPO_PERTURBACAO_S)

    e_fim = float(abs(ref - th_pert[-1]))

    return {
        "t_r_s": t_r,
        "t_s_s": t_s,
        "M_p_pct": m_p,
        "e_ss_deg": e_ss,
        "t_rec_s": t_rec,
        "e_fim_deg": e_fim,
    }


def frequencia_cruzamento_ganho_pi(kp: float, ki: float) -> float:
    """Resolve |40*(Kp*j*w + Ki) / (j*w)^3| = 1 exatamente por raízes polinomiais."""
    # w^6 - (40*Kp)^2 * w^2 - (40*Ki)^2 = 0
    coefs = [1.0, 0.0, 0.0, 0.0, -((K_PLANTA * kp) ** 2), 0.0, -((K_PLANTA * ki) ** 2)]
    raizes = np.roots(coefs)
    reais_pos = [float(r.real) for r in raizes if abs(r.imag) < 1e-8 and r.real > 0]
    return reais_pos[0]


def formatar_polos(polos: np.ndarray) -> list[str]:
    """Formata vetor de polos complexos para impressão e JSON."""
    res = []
    for p in polos:
        re, im = float(p.real), float(p.imag)
        if abs(re) < 1e-10:
            re = 0.0
        if abs(im) < 1e-10:
            res.append(f"{re:+.4f}")
        else:
            sinal = "+" if im >= 0 else "-"
            res.append(f"{re:+.4f} {sinal} j{abs(im):.4f}")
    return res


# ============================================================================
# Geração das Figuras (fig04 a fig11)
# ============================================================================


def gerar_fig04_lgr_P() -> Path:
    """Itens 11 a 15 e 19(P): LGR da planta com controlador proporcional K."""
    fig, ax = plt.subplots(figsize=(9.2, 5.8), dpi=180)

    # Região desejada de polos (Item 15 / 16): sigma <= -2,0 e zeta >= 0,5912
    zeta_req = abs(math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) / math.sqrt(
        math.pi**2 + (math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) ** 2
    )
    sigma_req = -4.0 / REQ_TEMPO_ACOMODACAO_MAX_S  # -2,0 s^-1
    tan_theta_req = math.sqrt(1.0 - zeta_req**2) / zeta_req

    sig_grid = np.linspace(-6.5, sigma_req, 300)
    w_cone = -sig_grid * tan_theta_req
    ax.fill_between(
        sig_grid,
        -w_cone,
        w_cone,
        color="#22C55E",
        alpha=0.16,
        label=r"Região desejada ($\sigma \leq -2{,}0\;\mathrm{s}^{-1}$ e $\zeta \geq 0{,}591$)",
        zorder=1,
    )
    ax.plot(sig_grid, w_cone, color="#15803D", ls="--", lw=1.2, alpha=0.85)
    ax.plot(sig_grid, -w_cone, color="#15803D", ls="--", lw=1.2, alpha=0.85)
    ax.plot(
        [sigma_req, sigma_req],
        [-abs(sigma_req) * tan_theta_req, abs(sigma_req) * tan_theta_req],
        color="#15803D",
        ls="--",
        lw=1.3,
        alpha=0.85,
    )
    ax.text(
        -4.4,
        0.0,
        "Região de Desempenho\nDesejada (SPE)\n$t_s \\leq 2{,}0$ s, $M_p \\leq 10\\%$\n(Interseção vazia c/ LGR)",
        color="#166534",
        fontsize=10,
        fontweight="bold",
        ha="center",
        va="center",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F0FDF4", edgecolor="#86EFAC"),
    )

    # Semiplano direito sombreado (instável)
    ax.axvspan(0.0, 3.2, color="#EF4444", alpha=0.07, zorder=0)
    ax.text(1.65, 7.15, "Semiplano Direito\n(Instável: $\\sigma > 0$)", color="#B91C1C", fontsize=9.8, ha="center", va="center")

    # Eixos coordenados
    ax.axhline(0, color="#64748B", lw=1.0, zorder=2)
    ax.axvline(0, color="#64748B", lw=1.0, zorder=2)

    # Ramos do LGR: todo o eixo imaginário (s = +-j*sqrt(40K))
    ax.plot([0, 0], [0, 8.0], color="#0F172A", lw=3.0, zorder=3, label=r"Ramos do LGR ($s = \pm j\sqrt{40K}$, $K > 0$)")
    ax.plot([0, 0], [0, -8.0], color="#0F172A", lw=3.0, zorder=3)

    # Setas indicando direção de crescimento de K
    for y_arr, dy in [(1.1, 0.45), (5.0, 0.45), (-1.1, -0.45), (-5.0, -0.45)]:
        ax.annotate(
            "",
            xy=(0, y_arr + dy),
            xytext=(0, y_arr),
            arrowprops=dict(arrowstyle="-|>", color="#0F172A", lw=2.2, mutation_scale=15),
            zorder=4,
        )

    # Polo duplo de malha aberta na origem
    ax.scatter(
        [0],
        [0],
        marker="x",
        s=190,
        linewidths=3.0,
        color="#111827",
        zorder=6,
        label="Polo duplo de MA: $p_1 = p_2 = 0$",
    )
    ax.annotate(
        "Polos de MA ($s=0$, mult. 2)\nPartida: $\\pm 90^\\circ$ | Centroide $\\sigma_a = 0$",
        xy=(0.0, 0.0),
        xytext=(0.32, -0.95),
        fontsize=9.5,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )

    # Polos de malha fechada para os 3 valores de K
    offsets_x = [0.22, 0.22, 0.22]
    for K, cor, dx in zip(GANHOS_P, CORES_P, offsets_x):
        wn = math.sqrt(K_PLANTA * K)
        ax.scatter(
            [0, 0],
            [wn, -wn],
            marker="s",
            s=85,
            color=cor,
            edgecolor="#FFFFFF",
            linewidth=1.1,
            zorder=7,
            label=f"$K = {K:.1f} \\Rightarrow s = \\pm j{wn:.2f}$ rad/s",
        )
        ax.text(dx, wn, f"$K={K:.1f}$ ($+j{wn:.2f}$)", color=cor, fontsize=9.8, fontweight="bold", va="center")
        ax.text(dx, -wn, f"$K={K:.1f}$ ($-j{wn:.2f}$)", color=cor, fontsize=9.8, fontweight="bold", va="center")

    ax.set_xlim(-6.5, 3.2)
    ax.set_ylim(-7.8, 8.0)
    ax.set_xlabel(r"Parte Real $\sigma$ [s$^{-1}$]")
    ax.set_ylabel(r"Parte Imaginária $j\omega$ [rad/s]")
    ax.set_title(r"Lugar Geométrico das Raízes (LGR) — Controlador P: $L_P(s) = \frac{40K}{s^2}$")
    ax.grid(True)
    ax.legend(loc="upper left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.2)

    out_path = FIG_DIR / "fig04_lgr_controlador_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig05_resposta_degrau_P(sims_p_sem_pert: dict[float, dict[str, np.ndarray]]) -> Path:
    """Item 20(P): Resposta ao degrau de 10° com controlador P (3 valores de K)."""
    fig, ax = plt.subplots(figsize=(10.2, 5.8), dpi=180)

    # Faixa de acomodação +-2% (9,8° a 10,2°)
    ax.axhspan(
        0.98 * THETA_REF_DEG,
        1.02 * THETA_REF_DEG,
        color="#22C55E",
        alpha=0.22,
        label=r"Faixa de acomodação $\pm 2\%$ ($9{,}8^\circ$ a $10{,}2^\circ$)",
    )
    ax.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.5, label=r"Referência $\theta_{\mathrm{ref}} = 10{,}0^\circ$")
    ax.axhline(
        1.10 * THETA_REF_DEG,
        color="#D97706",
        ls=":",
        lw=1.6,
        label=r"Limite de sobressinal $+10\%$ ($11{,}0^\circ$)",
    )
    ax.axvline(
        TEMPO_PERTURBACAO_S,
        color="#EA580C",
        ls="-.",
        lw=1.5,
        label=r"Fim da janela de degrau ($t = 4{,}0$ s)",
    )

    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_sem_pert[K]
        wn = math.sqrt(K_PLANTA * K)
        periodo = 2.0 * math.pi / wn
        mask = sim["t"] <= 5.0
        ax.plot(
            sim["t"][mask],
            sim["theta_deg"][mask],
            color=cor,
            lw=2.0,
            label=f"$K_P = {K:.1f}$ ($\\omega_n = {wn:.2f}$ rad/s, $T = {periodo:.2f}$ s)",
        )

    ax.annotate(
        "Pico permanente: $20{,}0^\\circ$ ($M_p = 100\\%$)\nNunca acomoda ($\\zeta = 0$)",
        xy=(1.57, 20.0),
        xytext=(0.15, 22.8),
        fontsize=9.8,
        fontweight="bold",
        color="#991B1B",
        arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.3),
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
    )

    ax.set_xlim(0.0, 5.0)
    ax.set_ylim(-1.2, 26.2)
    ax.set_xlabel("Tempo $t$ [s]")
    ax.set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    ax.grid(True)
    ax.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, 1.02),
        ncol=2,
        framealpha=0.95,
        edgecolor="#CBD5E1",
        fontsize=9.3,
    )
    fig.suptitle(
        r"Resposta ao Degrau de Referência ($10^\circ$) — Controlador P (Sem Perturbação)",
        fontsize=12.8,
        fontweight="bold",
        y=0.985,
    )

    out_path = FIG_DIR / "fig05_resposta_degrau_P.png"
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig06_bode_P() -> Path:
    """Item 21(P): Diagrama de Bode de malha aberta compensada L_P(s) = 40K/s^2."""
    w = np.logspace(-1, 2, 1000)
    fig, (ax_mag, ax_ph) = plt.subplots(2, 1, figsize=(9.6, 6.4), dpi=180, sharex=True)

    ax_mag.axhline(0.0, color="#111827", ls="--", lw=1.2, label="0 dB (ganho unitário)")
    for K, cor in zip(GANHOS_P, CORES_P):
        mag_db = 20.0 * np.log10((K_PLANTA * K) / (w**2))
        w_cg = math.sqrt(K_PLANTA * K)
        ax_mag.semilogx(w, mag_db, color=cor, lw=2.1, label=f"$K_P = {K:.1f}$ ($\\omega_{{cg}} = {w_cg:.2f}$ rad/s)")
        ax_mag.scatter([w_cg], [0.0], color=cor, s=55, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)
        ax_mag.axvline(w_cg, color=cor, ls=":", lw=1.0, alpha=0.7)
        ax_ph.axvline(w_cg, color=cor, ls=":", lw=1.0, alpha=0.7)

    ax_mag.annotate(
        "Inclinação constante:\n$-40$ dB/década (duplo integrador)",
        xy=(0.3, 20.0 * math.log10(16.0 / 0.09)),
        xytext=(0.14, -45.0),
        fontsize=9.8,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.2),
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )
    ax_mag.set_ylabel("Magnitude $|L_P(j\\omega)|$ [dB]")
    ax_mag.set_ylim(-65, 65)
    ax_mag.set_title(r"Diagrama de Bode da Malha Aberta Compensada — Controlador P: $L_P(s) = \frac{40K_P}{s^2}$")
    ax_mag.grid(True, which="both")
    ax_mag.legend(loc="upper right", framealpha=0.95, edgecolor="#CBD5E1")

    # Fase constante em -180° para todos os K > 0
    fase = np.full_like(w, -180.0)
    ax_ph.axhline(-180.0, color="#DC2626", ls="--", lw=1.3, alpha=0.8)
    ax_ph.semilogx(w, fase, color="#0F172A", lw=2.4, label=r"$\angle L_P(j\omega) = -180^\circ$ (idêntica para todo $K_P > 0$)")
    for K, cor in zip(GANHOS_P, CORES_P):
        w_cg = math.sqrt(K_PLANTA * K)
        ax_ph.scatter([w_cg], [-180.0], color=cor, s=55, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)

    ax_ph.text(
        0.13,
        -156.0,
        "Margem de Fase: $\\mathrm{MF} = 180^\\circ + (-180^\\circ) = 0^\\circ$ (< $45^\\circ$)\n"
        "Margem de Ganho: indefinida (fase idêntica a $-180^\\circ$, sem cruzamento)",
        fontsize=9.5,
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
    )
    ax_ph.set_xlabel(r"Frequência $\omega$ [rad/s]")
    ax_ph.set_ylabel(r"Fase $\angle L_P(j\omega)$ [graus]")
    ax_ph.set_ylim(-225, -135)
    ax_ph.set_yticks([-225, -200, -180, -160, -135])
    ax_ph.grid(True, which="both")
    ax_ph.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1")

    out_path = FIG_DIR / "fig06_bode_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig07_torque_empuxo_P(sims_p_com_pert: dict[float, dict[str, np.ndarray]]) -> Path:
    """Item 22(P): Torque de controle Tc(t) vs saturação e empuxo por motor Fd/Ft."""
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10.2, 8.6), dpi=180, sharex=True)

    # Painel 1: Escala completa mostrando folga em relação à saturação +-2,943 N·m
    ax1.axhline(TORQUE_MAX_HOVER_NM, color="#DC2626", ls="--", lw=1.6, label=f"Saturação ($\\pm {TORQUE_MAX_HOVER_NM:.3f}$ N·m)")
    ax1.axhline(TORQUE_MIN_HOVER_NM, color="#DC2626", ls="--", lw=1.6)
    ax1.axhspan(TORQUE_MAX_HOVER_NM, 3.5, color="#EF4444", alpha=0.12)
    ax1.axhspan(-3.5, TORQUE_MIN_HOVER_NM, color="#EF4444", alpha=0.12)
    ax1.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.3)
    ax1.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.08)

    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_com_pert[K]
        ax1.plot(sim["t"], sim["tc_apl"], color=cor, lw=1.8, label=f"$K_P = {K:.1f}$ ($|T_c|_{{\\max}} = {np.max(np.abs(sim['tc_apl'])):.3f}$ N·m)")

    ax1.text(
        0.25,
        1.75,
        "Folga ampla em relação à saturação: mesmo para $K_P = 1{,}0$, $|T_c|_{\\max} = 0{,}274$ N·m ($9{,}3\\%$ do limite)\n"
        "Saturação no degrau só ocorreria para $K_P > 2{,}943 / 0{,}1745 \\approx 16{,}86$ N·m/rad",
        fontsize=9.4,
        color="#1E293B",
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )
    ax1.set_ylim(-3.45, 3.45)
    ax1.set_ylabel(r"$T_c(t)$ [N$\cdot$m] (escala total)")
    ax1.set_title("Esforço de Controle $T_c(t)$ e Empuxo por Motor — Controlador P (com Perturbação em $t = 4$ s)")
    ax1.grid(True)
    ax1.legend(loc="lower left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    # Painel 2: Zoom em Tc(t) para leitura nítida das formas de onda
    ax2.axhline(0.0, color="#64748B", lw=1.0)
    ax2.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.3, label=r"Perturbação $+0{,}05$ N$\cdot$m ($t \geq 4$ s)")
    ax2.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.08)
    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_com_pert[K]
        ax2.plot(sim["t"], sim["tc_apl"], color=cor, lw=1.8, label=f"$K_P = {K:.1f}$")
    ax2.set_ylim(-0.39, 0.26)
    ax2.set_ylabel(r"$T_c(t)$ [N$\cdot$m] (detalhe)")
    ax2.grid(True)
    ax2.legend(loc="lower left", ncol=4, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    # Painel 3: Empuxo por motor individual Fd(t) e Ft(t) para K_P = 1,0 (pior caso entre os 3)
    sim_k1 = sims_p_com_pert[1.0]
    ax3.axhline(EMPUXO_MOTOR_MAX_N, color="#DC2626", ls="--", lw=1.5, label=f"Limites por motor ($0$ a $8$ N)")
    ax3.axhline(EMPUXO_MOTOR_MIN_N, color="#DC2626", ls="--", lw=1.5)
    ax3.axhline(EMPUXO_MOTOR_HOVER_N, color="#475569", ls=":", lw=1.2, label=f"Voo estacionário ($F_0 = {EMPUXO_MOTOR_HOVER_N:.3f}$ N)")
    ax3.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.3)
    ax3.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.08)

    ax3.plot(sim_k1["t"], sim_k1["fd"], color="#16A34A", lw=2.0, label=r"$F_d(t)$ — motor dianteiro ($K_P = 1{,}0$)")
    ax3.plot(sim_k1["t"], sim_k1["ft"], color="#0284C7", lw=2.0, ls="--", label=r"$F_t(t)$ — motor traseiro ($K_P = 1{,}0$)")
    ax3.text(
        5.5,
        6.1,
        f"Para $K_P = 1{{,}}0$: $F_d, F_t \\in [{np.min(sim_k1['fd']):.2f};\\; {np.max(sim_k1['ft']):.2f}]$ N\n"
        f"Totalmente compatível com $[0;\\; 8]$ N (sem saturação)",
        fontsize=9.4,
        color="#14532D",
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#F0FDF4", edgecolor="#86EFAC"),
    )
    ax3.set_xlim(0.0, TEMPO_TOTAL_S)
    ax3.set_ylim(-0.5, 8.6)
    ax3.set_xlabel("Tempo $t$ [s]")
    ax3.set_ylabel("Empuxo por Motor $F_i(t)$ [N]")
    ax3.grid(True)
    ax3.legend(loc="lower left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    out_path = FIG_DIR / "fig07_torque_empuxo_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig08_perturbacao_P(sims_p_com_pert: dict[float, dict[str, np.ndarray]]) -> Path:
    """Item 23(P): Efeito da perturbação constante (+0,05 N·m em t >= 4 s) com P."""
    fig, (ax_top, ax_bot) = plt.subplots(2, 1, figsize=(10.2, 6.8), dpi=180, sharex=True)

    # Painel superior: todos os 3 valores de K (mostra o grande deslocamento de K = 0,1)
    ax_top.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.5)
    ax_top.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.10, label=r"Perturbação $+0{,}05$ N$\cdot$m ($t \geq 4$ s)")
    ax_top.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.3, label=r"Referência $\theta_{\mathrm{ref}} = 10{,}0^\circ$")

    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_com_pert[K]
        centro_deg = THETA_REF_DEG + math.degrees(TORQUE_PERTURBACAO_NM / K)
        ax_top.plot(sim["t"], sim["theta_deg"], color=cor, lw=1.9, label=f"$K_P = {K:.1f}$ (novo centro: ${centro_deg:.2f}^\\circ$)")
        ax_top.plot([TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S], [centro_deg, centro_deg], color=cor, ls=":", lw=1.5, alpha=0.85)

    ax_top.text(
        0.22,
        36.0,
        r"Deslocamento do centro ($t \geq 4$ s):" + "\n" + r"$\Delta\theta_{\mathrm{eq}} = +\frac{T_{\mathrm{pert}}}{K_P}$ (sem amortecimento)",
        fontsize=9.5,
        fontweight="bold",
        color="#9A3412",
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#FFF7ED", edgecolor="#FDBA74"),
    )
    ax_top.set_ylim(-5.0, 76.0)
    ax_top.set_ylabel(r"Ângulo $\theta(t)$ [graus]")
    ax_top.set_title(r"Resposta à Perturbação Externa ($T_{\mathrm{pert}} = +0{,}05$ N$\cdot$m em $t \geq 4$ s) — Controlador P")
    ax_top.grid(True)
    ax_top.legend(loc="upper left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    # Painel inferior: zoom em K = 0,4 e K = 1,0 para visualizar claramente os centros deslocados
    ax_bot.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.5)
    ax_bot.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.10)
    ax_bot.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.3, label=r"Referência ($10{,}0^\circ$)")
    ax_bot.axhspan(9.8, 10.2, color="#22C55E", alpha=0.20, label=r"Faixa $\pm 2\%$")

    for K, cor in zip(GANHOS_P[1:], CORES_P[1:]):
        sim = sims_p_com_pert[K]
        centro_deg = THETA_REF_DEG + math.degrees(TORQUE_PERTURBACAO_NM / K)
        ax_bot.plot(sim["t"], sim["theta_deg"], color=cor, lw=2.0, label=f"$K_P = {K:.1f}$")
        ax_bot.plot(
            [TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S],
            [centro_deg, centro_deg],
            color=cor,
            ls=":",
            lw=1.8,
            label=f"Centro $K_P={K:.1f}$: ${centro_deg:.2f}^\\circ$ ($+{centro_deg - THETA_REF_DEG:.2f}^\\circ$)",
        )

    ax_bot.set_xlim(0.0, TEMPO_TOTAL_S)
    ax_bot.set_ylim(-2.0, 35.5)
    ax_bot.set_xlabel("Tempo $t$ [s]")
    ax_bot.set_ylabel(r"Ângulo $\theta(t)$ [graus] (detalhe)")
    ax_bot.grid(True)
    ax_bot.legend(loc="upper left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    out_path = FIG_DIR / "fig08_perturbacao_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig09_lgr_PI() -> Path:
    """Item 19(PI): LGR do sistema compensado com controlador PI (dois zeros z0 = Ki/Kp)."""
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 5.4), dpi=180, sharey=True)

    for ax, (kp_sel, ki_sel, rotulo), cor in zip(axes, GANHOS_PI, CORES_PI):
        z0 = ki_sel / kp_sel
        sigma_a = z0 / 2.0

        # Sombreado do semiplano direito (instável)
        ax.axvspan(0.0, 2.2, color="#EF4444", alpha=0.10, zorder=0)
        ax.axhline(0, color="#64748B", lw=1.0, zorder=1)
        ax.axvline(0, color="#64748B", lw=1.0, zorder=1)

        # Calcula ramos do LGR variando Kp de 0+ até um ganho elevado
        k_vals = np.concatenate([np.logspace(-5, 0.8, 1200), np.linspace(6.3, 30.0, 300)])
        ramo_real = []
        ramo_pos = []
        ramo_neg = []
        for k in k_vals:
            raizes = np.roots([1.0, 0.0, K_PLANTA * k, K_PLANTA * k * z0])
            # Separa raiz real (menor |imag|) e par complexo conjugado
            idx_real = int(np.argmin(np.abs(raizes.imag)))
            r_real = raizes[idx_real]
            outros = [raizes[i] for i in range(3) if i != idx_real]
            outros.sort(key=lambda c: c.imag)
            ramo_real.append(r_real)
            ramo_neg.append(outros[0])
            ramo_pos.append(outros[1])

        ramo_real = np.array(ramo_real)
        ramo_pos = np.array(ramo_pos)
        ramo_neg = np.array(ramo_neg)

        ax.plot(ramo_real.real, ramo_real.imag, color="#0F172A", lw=2.4, zorder=3, label="Ramo real (SPE)")
        ax.plot(ramo_pos.real, ramo_pos.imag, color="#DC2626", lw=2.4, zorder=3, label="Ramos instáveis (SPD)")
        ax.plot(ramo_neg.real, ramo_neg.imag, color="#DC2626", lw=2.4, zorder=3)

        # Assíntota vertical em sigma_a = +z0/2
        ax.axvline(
            sigma_a,
            color="#D97706",
            ls="--",
            lw=1.5,
            zorder=2,
            label=f"Assíntotas $\\pm 90^\\circ$ ($\\sigma_a = +{sigma_a:.2f}$)",
        )
        ax.scatter([sigma_a], [0.0], marker="D", s=45, color="#D97706", zorder=5)

        # Polo triplo na origem e zero em -z0
        ax.scatter([0.0], [0.0], marker="x", s=180, linewidths=2.8, color="#111827", zorder=6, label="Polo triplo MA ($s=0$)")
        ax.scatter(
            [-z0],
            [0.0],
            marker="o",
            s=110,
            facecolor="#FFFFFF",
            edgecolor="#2563EB",
            linewidth=2.4,
            zorder=6,
            label=f"Zero MA ($s = -{z0:.2f}$)",
        )

        # Polos de malha fechada para o par escolhido (kp_sel, ki_sel)
        polos_mf = np.roots([1.0, 0.0, K_PLANTA * kp_sel, K_PLANTA * ki_sel])
        ax.scatter(
            polos_mf.real,
            polos_mf.imag,
            marker="s",
            s=85,
            color=cor,
            edgecolor="#FFFFFF",
            linewidth=1.1,
            zorder=7,
            label=f"Polos MF ({rotulo})",
        )

        # Anota polos complexos instáveis
        p_pos = polos_mf[np.argmax(polos_mf.imag)]
        p_real = polos_mf[np.argmin(np.abs(polos_mf.imag))]
        ax.annotate(
            f"$s_{{2,3}} = {p_pos.real:+.3f} \\pm j{abs(p_pos.imag):.2f}$\n(SPD — Instável!)",
            xy=(p_pos.real, p_pos.imag),
            xytext=(p_pos.real + 0.20, min(p_pos.imag + 0.3, 5.7)),
            fontsize=9.3,
            fontweight="bold",
            color="#991B1B",
            arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.2),
            bbox=dict(boxstyle="round,pad=0.28", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
        )
        ax.annotate(
            f"$s_1 = {p_real.real:.3f}$",
            xy=(p_real.real, 0.0),
            xytext=(p_real.real - 0.55, -1.55),
            fontsize=9.3,
            color="#1E293B",
            arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        )

        ax.text(1.35, -7.2, "SPD (Instável)", color="#B91C1C", fontsize=9.8, fontweight="bold", ha="center")
        ax.set_xlim(-2.1, 2.2)
        ax.set_ylim(-8.2, 8.2)
        ax.set_xlabel(r"Parte Real $\sigma$ [s$^{-1}$]")
        ax.set_title(f"LGR — {rotulo}\n$z_0 = K_I/K_P = {z0:.2f}$ rad/s | $\\sigma_a = +{sigma_a:.2f}$ s$^{{-1}}$")
        ax.grid(True)
        ax.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=8.7)

    axes[0].set_ylabel(r"Parte Imaginária $j\omega$ [rad/s]")
    fig.suptitle(r"Lugar Geométrico das Raízes (LGR) — Controlador PI: $L_{PI}(s) = \frac{40K_P(s + z_0)}{s^3}$", fontsize=13, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])

    out_path = FIG_DIR / "fig09_lgr_controlador_PI.png"
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig10_resposta_e_torque_PI(
    sims_pi_lin: dict[tuple[float, float], dict[str, np.ndarray]],
    sims_pi_sat: dict[tuple[float, float], dict[str, np.ndarray]],
) -> Path:
    """Itens 20 e 22(PI): Resposta ao degrau divergente (com/sem saturação) e torque saturando."""
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 7.6), dpi=180, sharex=True)

    for col, (kp, ki, rotulo) in enumerate(GANHOS_PI):
        sim_l = sims_pi_lin[(kp, ki)]
        sim_s = sims_pi_sat[(kp, ki)]
        ax_th = axes[0, col]
        ax_tc = axes[1, col]

        # Ângulo theta(t)
        ax_th.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.2, label=r"Referência ($10^\circ$)")
        ax_th.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.2, alpha=0.8)
        ax_th.plot(sim_s["t"], sim_s["theta_deg"], color="#DC2626", lw=2.3, label=r"Com saturação ($\pm 2{,}943$ N$\cdot$m)")
        ax_th.plot(sim_l["t"], sim_l["theta_deg"], color="#2563EB", lw=1.7, ls="--", zorder=4, label="Sem saturação (linear)")

        sat_idx = np.where(sim_s["saturado"])[0]
        if len(sat_idx) > 0:
            t_sat = float(sim_s["t"][sat_idx[0]])
            ax_th.axvline(t_sat, color="#7C3AED", ls=":", lw=1.6, label=f"1ª saturação ($t = {t_sat:.2f}$ s)")
            ax_tc.axvline(t_sat, color="#7C3AED", ls=":", lw=1.6)
            ax_th.text(
                0.25,
                1150.0,
                f"Divergência rápida + integral windup\n"
                f"Linear: $|\\theta|_{{\\max}} = {np.max(np.abs(sim_l['theta_deg'])):.0f}^\\circ$\n"
                f"Saturado: $|\\theta|_{{\\max}} = {np.max(np.abs(sim_s['theta_deg'])):.0f}^\\circ$",
                fontsize=9.2,
                color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.3", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
            )
        else:
            ax_th.text(
                0.25,
                58.0,
                f"Oscilação exponencialmente crescente\n"
                f"$\\sigma = +0{{,}}246$ s$^{{-1}}$ (curvas coincidem\n"
                f"em $t \\leq 10$ s pois $|T_c| < 2{{,}}943$ N·m)",
                fontsize=9.2,
                color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.3", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
            )

        ax_th.set_title(f"Resposta ao Degrau — {rotulo}")
        ax_th.grid(True)
        ax_th.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=8.8)

        # Torque Tc(t)
        ax_tc.axhline(TORQUE_MAX_HOVER_NM, color="#DC2626", ls="--", lw=1.5, label=r"Saturação ($\pm 2{,}943$ N$\cdot$m)")
        ax_tc.axhline(TORQUE_MIN_HOVER_NM, color="#DC2626", ls="--", lw=1.5)
        ax_tc.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.2, alpha=0.8)

        if len(sat_idx) > 0:
            ax_tc.axhspan(TORQUE_MAX_HOVER_NM, 12.0, color="#EF4444", alpha=0.11)
            ax_tc.axhspan(-12.0, TORQUE_MIN_HOVER_NM, color="#EF4444", alpha=0.11)
            ax_tc.plot(sim_s["t"], sim_s["tc_sol"], color="#7C3AED", lw=1.8, ls=":", label=r"$T_{c,\mathrm{solicitado}}$ (c/ windup)")
            ax_tc.plot(sim_s["t"], sim_s["tc_apl"], color="#0F766E", lw=2.2, label=r"$T_{c,\mathrm{aplicado}}$ (grampeado)")
            # Destaca trechos saturados em vermelho
            tc_sat_only = np.where(sim_s["saturado"], sim_s["tc_apl"], np.nan)
            ax_tc.plot(sim_s["t"], tc_sat_only, color="#DC2626", lw=3.0, label="Trecho saturado")
            ax_tc.set_ylim(-10.5, 10.5)
            ax_tc.text(
                0.25,
                6.2,
                f"Pico solicitado (com sat.): $|T_{{c,\\mathrm{{sol}}}}|_{{\\max}} = {np.max(np.abs(sim_s['tc_sol'])):.1f}$ N·m\n"
                f"Atuador trava em $\\pm 2{{,}}943$ N·m (eixo cortado em $\\pm 10{{,}}5$)",
                fontsize=8.9,
                color="#5B21B6",
                bbox=dict(boxstyle="round,pad=0.28", facecolor="#F5F3FF", edgecolor="#C4B5FD"),
            )
        else:
            ax_tc.axhspan(TORQUE_MAX_HOVER_NM, 3.6, color="#EF4444", alpha=0.11)
            ax_tc.axhspan(-3.6, TORQUE_MIN_HOVER_NM, color="#EF4444", alpha=0.11)
            ax_tc.plot(sim_s["t"], sim_s["tc_apl"], color="#0F766E", lw=2.1, label=r"$T_c(t)$ (cresce rumo à saturação)")
            ax_tc.set_ylim(-3.5, 3.5)
            ax_tc.text(
                0.25,
                1.7,
                f"$|T_c|_{{\\max}}(t \\leq 10\\,\\mathrm{{s}}) = {np.max(np.abs(sim_s['tc_apl'])):.3f}$ N·m\n"
                f"(atinge $\\pm 2{{,}}943$ N·m em $t \\approx 16{{,}}7$ s)",
                fontsize=9.1,
                color="#0F766E",
                bbox=dict(boxstyle="round,pad=0.28", facecolor="#F0FDFA", edgecolor="#99F6E4"),
            )

        ax_tc.set_xlim(0.0, TEMPO_TOTAL_S)
        ax_tc.set_xlabel("Tempo $t$ [s]")
        ax_tc.grid(True)
        ax_tc.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=8.6)

    axes[0, 0].set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    axes[1, 0].set_ylabel(r"Torque de Controle $T_c(t)$ [N$\cdot$m]")
    fig.suptitle("Instabilidade e Saturação do Atuador — Controlador PI (Degrau de $10^\\circ$ + Perturbação em $t = 4$ s)", fontsize=13, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])

    out_path = FIG_DIR / "fig10_resposta_degrau_e_torque_PI.png"
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig11_bode_PI() -> Path:
    """Item 21(PI): Diagrama de Bode de malha aberta compensada L_PI(s) = 40(Kp*s + Ki)/s^3."""
    w = np.logspace(-1.5, 2.0, 1200)
    fig, (ax_mag, ax_ph) = plt.subplots(2, 1, figsize=(9.8, 6.6), dpi=180, sharex=True)

    ax_mag.axhline(0.0, color="#111827", ls="--", lw=1.2, label="0 dB (ganho unitário)")

    # Sombreado da região de fase abaixo de -180° (MF negativa)
    ax_ph.axhspan(-280.0, -180.0, color="#EF4444", alpha=0.10, label=r"Fase $< -180^\circ$ ($\mathrm{MF} < 0^\circ$)")
    ax_ph.axhline(-180.0, color="#DC2626", ls="--", lw=1.5, label=r"$-180^\circ$ (limite crítico)")
    ax_ph.axhline(-270.0, color="#64748B", ls=":", lw=1.1)

    for (kp, ki, rotulo), cor in zip(GANHOS_PI, CORES_PI):
        jw = 1j * w
        L_jw = K_PLANTA * (kp * jw + ki) / (jw**3)
        mag_db = 20.0 * np.log10(np.abs(L_jw))
        # Fase exata contínua em (-270°, -180°): -270° + atan(Kp*w/Ki)
        fase_deg = -270.0 + np.degrees(np.arctan2(kp * w, ki))

        w_cg = frequencia_cruzamento_ganho_pi(kp, ki)
        fase_cg = -270.0 + math.degrees(math.atan2(kp * w_cg, ki))
        mf_deg = 180.0 + fase_cg
        z0 = ki / kp

        ax_mag.semilogx(w, mag_db, color=cor, lw=2.2, label=f"{rotulo} ($z_0={z0:.1f}$, $\\omega_{{cg}}={w_cg:.2f}$ rad/s)")
        ax_mag.scatter([w_cg], [0.0], color=cor, s=60, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)
        ax_mag.axvline(w_cg, color=cor, ls=":", lw=1.1, alpha=0.75)

        ax_ph.semilogx(w, fase_deg, color=cor, lw=2.2, label=f"{rotulo} ($\\mathrm{{MF}} = {mf_deg:.2f}^\\circ$)")
        ax_ph.scatter([w_cg], [fase_cg], color=cor, s=60, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)
        ax_ph.axvline(w_cg, color=cor, ls=":", lw=1.1, alpha=0.75)

        # Seta vertical mostrando a margem de fase negativa
        ax_ph.annotate(
            "",
            xy=(w_cg, fase_cg),
            xytext=(w_cg, -180.0),
            arrowprops=dict(arrowstyle="<->", color=cor, lw=1.8),
        )

    ax_mag.annotate(
        "Baixas freq. ($\\omega \\ll z_0$):\n$-60$ dB/década",
        xy=(0.08, 20.0 * math.log10(40.0 * 0.2 / (0.08**3))),
        xytext=(0.04, 15.0),
        fontsize=9.4,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )
    ax_mag.annotate(
        "Altas freq. ($\\omega \\gg z_0$):\n$-40$ dB/década",
        xy=(25.0, 20.0 * math.log10(40.0 * 1.0 / (25.0**2))),
        xytext=(12.0, 28.0),
        fontsize=9.4,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )

    ax_mag.set_ylabel("Magnitude $|L_{PI}(j\\omega)|$ [dB]")
    ax_mag.set_ylim(-65, 115)
    ax_mag.set_title(r"Diagrama de Bode da Malha Aberta Compensada — Controlador PI: $L_{PI}(s) = \frac{40(K_P s + K_I)}{s^3}$")
    ax_mag.grid(True, which="both")
    ax_mag.legend(loc="upper right", framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.2)

    ax_ph.text(
        0.036,
        -186.0,
        "Fase sempre estritamente em $(-270^\\circ, -180^\\circ)$:\n"
        "• $\\mathrm{MF} < 0^\\circ$ para quaisquer $K_P, K_I > 0$\n"
        "• $\\mathrm{MG}$ indefinida (fase nunca cruza $-180^\\circ$)",
        fontsize=9.2,
        va="top",
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.30", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
    )
    ax_ph.set_xlabel(r"Frequência $\omega$ [rad/s]")
    ax_ph.set_ylabel(r"Fase $\angle L_{PI}(j\omega)$ [graus]")
    ax_ph.set_ylim(-278, -162)
    ax_ph.set_yticks([-270, -240, -210, -180])
    ax_ph.grid(True, which="both")
    ax_ph.legend(loc="lower right", framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    out_path = FIG_DIR / "fig11_bode_PI.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


# ============================================================================
# Execução principal organizada por item (Itens 11 a 24)
# ============================================================================


def main() -> None:
    print("=" * 78)
    print("TEORIA DE CONTROLE — TEMA 1 (DRONE QUADRICÓPTERO) — ITENS 11 A 24 (P e PI)")
    print("=" * 78)
    print(f"Planta: G(s) = 1/(I*s²) = {K_PLANTA:.1f}/s²  (I = {INERCIA_PITCH} kg·m²)")
    print(f"Referência: theta_ref = {THETA_REF_DEG:.1f}° ({THETA_REF_RAD:.6f} rad)")
    print(f"Perturbação: T_pert = +{TORQUE_PERTURBACAO_NM:.2f} N·m para t in [{TEMPO_PERTURBACAO_S:.1f}, {TEMPO_TOTAL_S:.1f}] s")
    print(f"Saturação (hover): Tc in [{TORQUE_MIN_HOVER_NM:.3f}, +{TORQUE_MAX_HOVER_NM:.3f}] N·m | Motores: [{EMPUXO_MOTOR_MIN_N:.0f}, {EMPUXO_MOTOR_MAX_N:.0f}] N")
    print(f"Hover por motor: F0 = {EMPUXO_MOTOR_HOVER_N:.5f} N | Par: T0 = {EMPUXO_PAR_HOVER_N:.4f} N | Total: {EMPUXO_TOTAL_HOVER_N:.3f} N")

    # ------------------------------------------------------------------------
    # PARTE 1: ITENS 11 A 15 — LGR COM CONTROLADOR PROPORCIONAL
    # ------------------------------------------------------------------------
    print("\n" + "-" * 78)
    print("ITEM 11 & ITEM 12 — LGR com Controlador Proporcional K: L(s) = 40K / s²")
    print("-" * 78)
    print("Polos de MA: n = 2 (polo duplo na origem s = 0); Zeros de MA: m = 0.")
    print("Assíntotas: n - m = 2, ângulos = ±90°, centroide sigma_a = 0.")
    print("Ponto de partida: s = 0 (K = 0), ângulos de partida = ±90°.")
    print("Trajetória exata dos polos de MF: s_1,2(K) = ±j*sqrt(40*K) (todo o eixo jw).")

    print("\n" + "-" * 78)
    print("ITEM 13 & ITEM 14 — Três valores de K, polos, wn, zeta, período e t_r (1ª subida)")
    print("-" * 78)
    k_sat_degrau = TORQUE_MAX_HOVER_NM / THETA_REF_RAD
    print(f"Ganho máximo sem saturar no degrau de 10°: K_sat = {TORQUE_MAX_HOVER_NM:.3f} / {THETA_REF_RAD:.6f} = {k_sat_degrau:.2f} N·m/rad")
    for K in GANHOS_P:
        wn = math.sqrt(K_PLANTA * K)
        periodo = 2.0 * math.pi / wn
        freq_hz = 1.0 / periodo
        tr_ana = (math.acos(0.1) - math.acos(0.9)) / wn
        print(
            f"  K = {K:4.1f} -> s = ±j{wn:6.4f} rad/s | wn = {wn:.4f} rad/s | zeta = 0 | "
            f"T = {periodo:.4f} s (f = {freq_hz:.4f} Hz) | t_r (1ª subida) = {tr_ana:.4f} s"
        )

    print("\n" + "-" * 78)
    print("ITEM 15 — Região desejada de polos vs. LGR do controlador P")
    print("-" * 78)
    zeta_req = abs(math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) / math.sqrt(
        math.pi**2 + (math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) ** 2
    )
    sigma_req = -4.0 / REQ_TEMPO_ACOMODACAO_MAX_S
    wn_min_req = abs(sigma_req) / zeta_req
    print(f"Requisitos: M_p <= {REQ_SOBRESSINAL_MAX_PCT:.0f}% => zeta >= {zeta_req:.4f} (cone ±{math.degrees(math.acos(zeta_req)):.2f}°)")
    print(f"            t_s(2%) <= {REQ_TEMPO_ACOMODACAO_MAX_S:.1f} s => sigma <= {sigma_req:.2f} s^-1 (=> wn >= {wn_min_req:.2f} rad/s)")
    print("Conclusão Item 15: LGR tem Re(s) = 0 para todo K > 0 -> interseção VAZIA com região desejada.")

    # ------------------------------------------------------------------------
    # PARTE 2: ITENS 16 A 24 — CONTROLADORES P E PI
    # ------------------------------------------------------------------------
    print("\n" + "-" * 78)
    print("ITENS 16 A 24 — Simulação, Bode, Torque/Empuxo e Perturbação (P e PI)")
    print("-" * 78)

    sims_p_sem_pert: dict[float, dict[str, np.ndarray]] = {}
    sims_p_com_pert: dict[float, dict[str, np.ndarray]] = {}
    sims_pi_lin: dict[tuple[float, float], dict[str, np.ndarray]] = {}
    sims_pi_sat: dict[tuple[float, float], dict[str, np.ndarray]] = {}

    resultados_json: dict[str, Any] = {
        "metadados": {
            "tema": "Tema 1 — Drone Quadricóptero (Eixo de Pitch)",
            "planta": f"G(s) = {K_PLANTA:.0f}/s^2",
            "inercia_pitch_kg_m2": INERCIA_PITCH,
            "convencao_sinais": "I * theta'' = Tc_aplicado + T_pert (idêntica à Seção 1, itens 1-10)",
            "referencia_deg": THETA_REF_DEG,
            "referencia_rad": round(THETA_REF_RAD, 6),
            "perturbacao_Nm": TORQUE_PERTURBACAO_NM,
            "tempo_perturbacao_s": TEMPO_PERTURBACAO_S,
            "tempo_total_s": TEMPO_TOTAL_S,
            "saturacao_torque_hover_Nm": TORQUE_MAX_HOVER_NM,
            "limites_empuxo_motor_N": [EMPUXO_MOTOR_MIN_N, EMPUXO_MOTOR_MAX_N],
            "empuxo_hover_motor_N": EMPUXO_MOTOR_HOVER_N,
            "requisitos": {
                "t_r_max_s": REQ_TEMPO_SUBIDA_MAX_S,
                "t_s_max_s": REQ_TEMPO_ACOMODACAO_MAX_S,
                "M_p_max_pct": REQ_SOBRESSINAL_MAX_PCT,
                "e_ss_max_deg": REQ_ERRO_REGIME_MAX_DEG,
                "MF_min_deg": REQ_MARGEM_FASE_MIN_DEG,
            },
        },
        "configuracoes": [],
    }

    # --- Controlador P (3 valores de K) ---
    print("\n[CONTROLADOR P] C_P(s) = K_P | T_P(s) = 40*K_P / (s² + 40*K_P) | G_d,P(s) = 40 / (s² + 40*K_P)")
    for K in GANHOS_P:
        sim_sem = simular_controlador(kp=K, ki=0.0, saturar=True, com_perturbacao=False)
        sim_com = simular_controlador(kp=K, ki=0.0, saturar=True, com_perturbacao=True)
        sims_p_sem_pert[K] = sim_sem
        sims_p_com_pert[K] = sim_com

        met = calcular_metricas_especificacao(sim_com)
        wn = math.sqrt(K_PLANTA * K)
        periodo = 2.0 * math.pi / wn
        polos = np.array([1j * wn, -1j * wn])

        mask_deg = sim_com["t"] < TEMPO_PERTURBACAO_S
        tc_max_degrau = float(np.max(np.abs(sim_com["tc_sol"][mask_deg])))
        tc_max_total_sol = float(np.max(np.abs(sim_com["tc_sol"])))
        tc_max_total_apl = float(np.max(np.abs(sim_com["tc_apl"])))
        fd_min = float(min(np.min(sim_com["fd"]), np.min(sim_com["ft"])))
        fd_max = float(max(np.max(sim_com["fd"]), np.max(sim_com["ft"])))
        desloc_centro_deg = math.degrees(TORQUE_PERTURBACAO_NM / K)
        amp_pos_deg = math.degrees(
            math.sqrt(
                THETA_REF_RAD**2
                + (TORQUE_PERTURBACAO_NM / K) ** 2
                + 2.0 * THETA_REF_RAD * (TORQUE_PERTURBACAO_NM / K) * math.cos(TEMPO_PERTURBACAO_S * wn)
            )
        )

        print(
            f"  P (K_P={K:.1f}): polos=±j{wn:.4f} | t_r(1ª)={met['t_r_s']:.4f} s | t_s=N/A | "
            f"M_p={met['M_p_pct']:.1f}% | e_ss=N/A (|e|_méd={met['e_ss_deg']:.2f}°) | "
            f"MG=indefinida | MF=0.00° (w_cg={wn:.4f}) | "
            f"|Tc|_degrau={tc_max_degrau:.5f} N·m | |Tc|_total={tc_max_total_sol:.5f} N·m | "
            f"F_i in [{fd_min:.3f}, {fd_max:.3f}] N | pert: centro={THETA_REF_DEG + desloc_centro_deg:.2f}° (+{desloc_centro_deg:.2f}°), A_pós={amp_pos_deg:.2f}°"
        )

        resultados_json["configuracoes"].append(
            {
                "id": f"P_K{K:.1f}",
                "controlador": "P",
                "rotulo": f"P (K_P = {K:.1f})",
                "ganhos": {"K_P": K, "K_I": 0.0, "K_D": 0.0},
                "estabilidade": "marginalmente estável",
                "polos_malha_fechada": formatar_polos(polos),
                "polos_numericos": [{"real": 0.0, "imag": round(wn, 6)}, {"real": 0.0, "imag": round(-wn, 6)}],
                "wn_rad_s": round(wn, 4),
                "zeta": 0.0,
                "periodo_oscilacao_s": round(periodo, 4),
                "t_r_s": round(float(met["t_r_s"]), 4),
                "t_r_observacao": "1º cruzamento 10%-90% de oscilação permanente não amortecida",
                "t_s_s": "não se aplica",
                "M_p_pct": round(float(met["M_p_pct"]), 2),
                "e_ss_deg": "não se aplica",
                "e_ss_observacao": f"oscilação permanente entre 0° e 20° (média de |e| em [3,5; 4,0) s = {met['e_ss_deg']:.2f}°)",
                "margem_ganho_dB": "não se aplica",
                "margem_ganho_observacao": "fase identicamente -180° para todo w > 0 (não há cruzamento de fase)",
                "margem_fase_deg": 0.0,
                "omega_cg_rad_s": round(wn, 4),
                "omega_cf_rad_s": "não se aplica",
                "torque_max_solicitado_degrau_Nm": round(tc_max_degrau, 5),
                "torque_max_solicitado_total_Nm": round(tc_max_total_sol, 5),
                "torque_max_aplicado_Nm": round(tc_max_total_apl, 5),
                "saturacao_ocorre": False,
                "instante_primeira_saturacao_s": None,
                "empuxo_motor_min_N": round(fd_min, 4),
                "empuxo_motor_max_N": round(fd_max, 4),
                "perturbacao_deslocamento_centro_deg": round(desloc_centro_deg, 4),
                "perturbacao_novo_centro_deg": round(THETA_REF_DEG + desloc_centro_deg, 4),
                "perturbacao_amplitude_pos_deg": round(amp_pos_deg, 4),
                "t_rec_s": "não se aplica",
                "e_fim_deg": "não se aplica",
                "atende_requisitos": False,
                "motivo_reprovacao": "Amortecimento nulo (zeta = 0) para todo K > 0; oscilação perpétua de 0° a 20° (M_p = 100%, MF = 0°); sem recuperação após perturbação.",
            }
        )

    # --- Controlador PI (2 pares de ganhos) ---
    print("\n[CONTROLADOR PI] C_PI(s) = K_P + K_I/s | Eq. caract.: s³ + 0·s² + 40*K_P*s + 40*K_I = 0")
    print("Routh-Hurwitz (termo s² nulo -> epsilon -> 0+): 1ª col = [1, +eps, 40Kp - 40Ki/eps (<0), +40Ki] -> 2 trocas de sinal -> INSTÁVEL para todos Kp, Ki > 0.")
    for kp, ki, rotulo in GANHOS_PI:
        sim_l = simular_controlador(kp=kp, ki=ki, saturar=False, com_perturbacao=True)
        sim_s = simular_controlador(kp=kp, ki=ki, saturar=True, com_perturbacao=True)
        sims_pi_lin[(kp, ki)] = sim_l
        sims_pi_sat[(kp, ki)] = sim_s

        polos = np.roots([1.0, 0.0, K_PLANTA * kp, K_PLANTA * ki])
        # Ordena: par complexo conjugado primeiro, depois raiz real negativa
        polos = sorted(polos, key=lambda p: (-p.real, -p.imag))
        polos_arr = np.array(polos)

        z0 = ki / kp
        sigma_a = z0 / 2.0
        w_cg = frequencia_cruzamento_ganho_pi(kp, ki)
        fase_cg = -270.0 + math.degrees(math.atan2(kp * w_cg, ki))
        mf_deg = 180.0 + fase_cg

        sat_idx = np.where(sim_s["saturado"])[0]
        sat_ocorre = len(sat_idx) > 0
        t_first_sat = float(sim_s["t"][sat_idx[0]]) if sat_ocorre else None

        mask_deg = sim_s["t"] < TEMPO_PERTURBACAO_S
        tc_max_degrau = float(np.max(np.abs(sim_s["tc_sol"][mask_deg])))
        tc_max_total_sol_sat = float(np.max(np.abs(sim_s["tc_sol"])))
        tc_max_total_sol_lin = float(np.max(np.abs(sim_l["tc_sol"])))
        tc_max_total_apl = float(np.max(np.abs(sim_s["tc_apl"])))
        fd_min = float(min(np.min(sim_s["fd"]), np.min(sim_s["ft"])))
        fd_max = float(max(np.max(sim_s["fd"]), np.max(sim_s["ft"])))

        print(
            f"  PI (K_P={kp:.1f}, K_I={ki:.1f} | z0={z0:.2f}, sigma_a=+{sigma_a:.2f}):\n"
            f"     Polos MF = {formatar_polos(polos_arr)}\n"
            f"     Bode: w_cg={w_cg:.4f} rad/s | fase={fase_cg:.2f}° | MF={mf_deg:.2f}° | MG=não se aplica\n"
            f"     Linear [0-10 s]: max|theta|={np.max(np.abs(sim_l['theta_deg'])):.1f}° | max|Tc_sol|={tc_max_total_sol_lin:.3f} N·m\n"
            f"     Saturado [0-10 s]: max|theta|={np.max(np.abs(sim_s['theta_deg'])):.1f}° | max|Tc_sol|={tc_max_total_sol_sat:.3f} N·m | "
            f"max|Tc_apl|={tc_max_total_apl:.3f} N·m | satura={sat_ocorre} (t_sat={t_first_sat}) | F_i in [{fd_min:.3f}, {fd_max:.3f}] N"
        )

        resultados_json["configuracoes"].append(
            {
                "id": f"PI_Kp{kp:.1f}_Ki{ki:.1f}",
                "controlador": "PI",
                "rotulo": f"PI (K_P = {kp:.1f}, K_I = {ki:.1f})",
                "ganhos": {"K_P": kp, "K_I": ki, "K_D": 0.0},
                "zero_controlador_rad_s": round(-z0, 4),
                "centroide_lgr_s_inv": round(sigma_a, 4),
                "estabilidade": "instável",
                "polos_malha_fechada": formatar_polos(polos_arr),
                "polos_numericos": [
                    {"real": round(float(p.real), 6), "imag": round(float(p.imag), 6)} for p in polos_arr
                ],
                "wn_rad_s": "não se aplica",
                "zeta": "não se aplica",
                "periodo_oscilacao_s": "não se aplica",
                "t_r_s": "não se aplica",
                "t_s_s": "não se aplica",
                "M_p_pct": "não se aplica",
                "e_ss_deg": "não se aplica",
                "margem_ganho_dB": "não se aplica",
                "margem_ganho_observacao": "fase estritamente em (-270°, -180°); nunca cruza -180°",
                "margem_fase_deg": round(mf_deg, 2),
                "omega_cg_rad_s": round(w_cg, 4),
                "omega_cf_rad_s": "não se aplica",
                "torque_max_solicitado_degrau_Nm": round(tc_max_degrau, 5),
                "torque_max_solicitado_total_Nm": round(tc_max_total_sol_sat, 4),
                "torque_max_solicitado_linear_Nm": round(tc_max_total_sol_lin, 4),
                "torque_max_aplicado_Nm": round(tc_max_total_apl, 4),
                "saturacao_ocorre": sat_ocorre,
                "instante_primeira_saturacao_s": round(t_first_sat, 3) if t_first_sat is not None else None,
                "empuxo_motor_min_N": round(fd_min, 4),
                "empuxo_motor_max_N": round(fd_max, 4),
                "theta_max_linear_10s_deg": round(float(np.max(np.abs(sim_l["theta_deg"]))), 2),
                "theta_max_saturado_10s_deg": round(float(np.max(np.abs(sim_s["theta_deg"]))), 2),
                "perturbacao_deslocamento_centro_deg": "não se aplica",
                "t_rec_s": "não se aplica",
                "e_fim_deg": "não se aplica",
                "atende_requisitos": False,
                "motivo_reprovacao": "Termo s² ausente na equação característica s³ + 40K_P s + 40K_I = 0 -> 2 polos no SPD por Routh-Hurwitz para quaisquer K_P, K_I > 0 (MF < 0°; divergência exponencial e integral windup sob saturação).",
            }
        )

    # Salva JSON
    with JSON_OUT.open("w", encoding="utf-8") as fp:
        json.dump(resultados_json, fp, ensure_ascii=False, indent=2)
    print(f"\nJSON salvo com sucesso em: {JSON_OUT.relative_to(ROOT_DIR)}")

    # Gera todas as figuras (fig04 a fig11)
    figs = [
        gerar_fig04_lgr_P(),
        gerar_fig05_resposta_degrau_P(sims_p_sem_pert),
        gerar_fig06_bode_P(),
        gerar_fig07_torque_empuxo_P(sims_p_com_pert),
        gerar_fig08_perturbacao_P(sims_p_com_pert),
        gerar_fig09_lgr_PI(),
        gerar_fig10_resposta_e_torque_PI(sims_pi_lin, sims_pi_sat),
        gerar_fig11_bode_PI(),
    ]
    print("\nFiguras geradas com sucesso:")
    for f in figs:
        print(f" - {f.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
