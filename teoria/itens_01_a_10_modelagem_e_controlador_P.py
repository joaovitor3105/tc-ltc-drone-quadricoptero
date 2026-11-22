"""Itens 1 a 10 — Teoria de Controle (Tema 1: Drone Quadricóptero).

Executa os cálculos analíticos/numéricos de modelagem (Itens 1 a 5) e
análise em malha fechada com controlador proporcional K (Itens 6 a 10),
além de gerar as figuras para o relatório técnico em `relatorio/figuras/`.
"""

from pathlib import Path
import sys
import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch, Arc

# Garante importação de simulador.parametros
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (
    MASSA_KG,
    INERCIA_PITCH,
    GRAVIDADE,
    BRACO_MOTOR_M,
    EMPUXO_TOTAL_HOVER_N,
    EMPUXO_PAR_HOVER_N,
    EMPUXO_MOTOR_HOVER_N,
    TORQUE_MAX_HOVER_NM,
    THETA_REF_DEG,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def gerar_figura_dcl() -> Path:
    """Item 1: Gera o Diagrama de Corpo Livre (DCL) do drone no eixo de pitch."""
    fig, ax = plt.subplots(figsize=(9, 5.2), dpi=180)
    ax.set_xlim(-3.2, 3.2)
    ax.set_ylim(-2.0, 2.2)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(
        "Item 1 — Diagrama de Corpo Livre (DCL) do Drone Quadricóptero (Eixo de Pitch)",
        fontsize=12.5,
        fontweight="bold",
        pad=12,
    )

    # Linha horizontal de referência (theta = 0 deg)
    ax.plot([-2.7, 2.7], [0, 0], linestyle="--", color="#666666", linewidth=1.3, label="Referência horizontal (θ = 0°)")

    # Ângulo ilustrativo de inclinação pitch
    theta_deg = 16.0
    theta_rad = math.radians(theta_deg)
    cos_t, sin_t = math.cos(theta_rad), math.sin(theta_rad)

    # Braço longitudinal do drone (comprimento visual +-1.8)
    L_vis = 1.8
    x_tras, y_tras = -L_vis * cos_t, -L_vis * sin_t
    x_diant, y_diant = L_vis * cos_t, L_vis * sin_t

    # Corpo e braço do drone
    ax.plot([x_tras, x_diant], [y_tras, y_diant], color="#1f2937", linewidth=5.5, solid_capstyle="round")
    body = FancyBboxPatch(
        (-0.45, -0.15),
        0.90,
        0.30,
        boxstyle="round,pad=0.06,rounding_size=0.08",
        facecolor="#3b82f6",
        edgecolor="#1d4ed8",
        linewidth=2,
    )
    import matplotlib.transforms as mtransforms
    trans = mtransforms.Affine2D().rotate(theta_rad) + ax.transData
    body.set_transform(trans)
    ax.add_patch(body)

    # Centro de massa (CM)
    cm = Circle((0, 0), 0.08, facecolor="#facc15", edgecolor="#111827", linewidth=1.8, zorder=6)
    ax.add_patch(cm)
    ax.text(0.10, -0.26, "CM\n(m = 1,5 kg, I = 0,025 kg·m²)", fontsize=9.5, fontweight="bold", color="#111827")

    # Motores / hélices (traseiro e dianteiro)
    for (xm, ym, nome) in [(x_tras, y_tras, "Par Traseiro\n(2 motores)"), (x_diant, y_diant, "Par Dianteiro\n(2 motores)")]:
        ax.plot([xm - 0.28 * cos_t, xm + 0.28 * cos_t], [ym - 0.28 * sin_t + 0.14, ym + 0.28 * sin_t + 0.14], color="#111827", lw=3)
        motor_dot = Circle((xm, ym), 0.09, facecolor="#374151", edgecolor="#111827", zorder=5)
        ax.add_patch(motor_dot)

    # Vetor Peso P = m*g (vertical para baixo)
    seta_peso = FancyArrowPatch((0, 0), (0, -1.35), arrowstyle="-|>", mutation_scale=18, lw=2.4, color="#dc2626", zorder=5)
    ax.add_patch(seta_peso)
    ax.text(0.12, -1.25, "Peso: P = m·g = 14,715 N", color="#dc2626", fontsize=10, fontweight="bold")

    # Vetores de empuxo Td e Tt (perpendiculares ao braço do drone)
    nx, ny = -sin_t, cos_t
    len_td, len_tt = 1.35, 0.95  # Td > Tt para ilustrar torque de pitch positivo
    seta_td = FancyArrowPatch(
        (x_diant, y_diant),
        (x_diant + len_td * nx, y_diant + len_td * ny),
        arrowstyle="-|>",
        mutation_scale=18,
        lw=2.5,
        color="#16a34a",
        zorder=5,
    )
    seta_tt = FancyArrowPatch(
        (x_tras, y_tras),
        (x_tras + len_tt * nx, y_tras + len_tt * ny),
        arrowstyle="-|>",
        mutation_scale=18,
        lw=2.5,
        color="#0284c7",
        zorder=5,
    )
    ax.add_patch(seta_td)
    ax.add_patch(seta_tt)

    ax.text(
        x_diant + len_td * nx - 0.1,
        y_diant + len_td * ny + 0.08,
        "Empuxo Dianteiro: $T_d = 2F_d$\n(Braço $L = 0,20$ m)",
        color="#15803d",
        fontsize=9.5,
        fontweight="bold",
        ha="center",
    )
    ax.text(
        x_tras + len_tt * nx - 0.1,
        y_tras + len_tt * ny + 0.08,
        "Empuxo Traseiro: $T_t = 2F_t$\n(Braço $L = 0,20$ m)",
        color="#0369a1",
        fontsize=9.5,
        fontweight="bold",
        ha="center",
    )

    # Arco indicando o ângulo de pitch theta
    arco_theta = Arc((0, 0), 1.7, 1.7, angle=0, theta1=0, theta2=theta_deg, color="#7c3aed", lw=2.0)
    ax.add_patch(arco_theta)
    ax.text(0.95, 0.14, r"$\theta(t)$ (Pitch > 0)", color="#6d28d9", fontsize=10.5, fontweight="bold")

    # Indicação do torque de controle Tc e perturbação Td_ext
    arco_tc = Arc((0, 0), 0.85, 0.85, angle=0, theta1=35, theta2=145, color="#ea580c", lw=2.2)
    ax.add_patch(arco_tc)
    ax.text(0.0, 0.56, r"Torque líquido: $T_c(t) = L(T_d - T_t)$" + "\n" + r"Perturbação: $T_{\mathrm{pert}}(t)$ (a partir de $t=4$ s)",
            color="#c2410c", fontsize=9.5, fontweight="bold", ha="center")

    # Caixa resumo da equação de 2º grau
    resumo = (
        "Equação Diferencial (2º Grau):\n"
        r"$I\,\ddot{\theta}(t) = T_c(t) = L\,(T_d - T_t)$" + "\n"
        r"$0,025\,\ddot{\theta}(t) = T_c(t) \;\Rightarrow\; G(s) = \frac{\Theta(s)}{T_c(s)} = \frac{1}{0,025\,s^2} = \frac{40}{s^2}$"
    )
    ax.text(
        -3.0,
        -1.85,
        resumo,
        fontsize=9.5,
        bbox=dict(boxstyle="round,pad=0.5", facecolor="#f8fafc", edgecolor="#94a3b8"),
    )

    out_path = FIG_DIR / "fig01_diagrama_corpo_livre.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_figura_malha_aberta() -> Path:
    """Item 5: Polos/zeros de G(s) = 40/s^2 e resposta ao degrau de torque em malha aberta."""
    t = np.linspace(0, 2.0, 400)
    # Degrau de torque Tc(t) = 0.05 N.m -> theta(t) = 20 * t^2 [rad]
    torque_degrau = 0.05  # N.m
    theta_rad = 0.5 * (1.0 / INERCIA_PITCH) * torque_degrau * (t ** 2)
    theta_deg = np.degrees(theta_rad)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.3), dpi=180)

    # Subplot 1: Mapa de Polos e Zeros de G(s) = 40/s^2
    ax1.axhline(0, color="#64748b", lw=1)
    ax1.axvline(0, color="#64748b", lw=1)
    ax1.scatter([0, 0], [0, 0], marker="x", s=130, linewidths=2.5, color="#dc2626", label="Polos duplos na origem: $s_1 = s_2 = 0$")
    ax1.text(0.08, 0.12, "Polo duplo em $s = 0$\n(Multiplicidade 2)", color="#b91c1c", fontsize=9.5, fontweight="bold")
    ax1.set_xlim(-1.5, 1.5)
    ax1.set_ylim(-1.2, 1.2)
    ax1.set_xlabel(r"Eixo Real ($\sigma$)")
    ax1.set_ylabel(r"Eixo Imaginário ($j\omega$)")
    ax1.set_title(r"Mapa de Polos e Zeros — $G(s) = \frac{40}{s^2}$")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="lower left", fontsize=8.5)

    # Subplot 2: Resposta ao degrau de torque em malha aberta
    ax2.plot(t, theta_deg, color="#2563eb", lw=2.3, label=r"$\theta(t) = \frac{1}{2I} T_0 t^2$ ($T_0 = 0,05$ N·m)")
    ax2.set_xlabel("Tempo $t$ [s]")
    ax2.set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    ax2.set_title("Resposta ao Degrau de Torque em Malha Aberta (Instável)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper left", fontsize=8.5)
    ax2.text(
        0.15,
        theta_deg[-1] * 0.52,
        "Crescimento parabólico ilimitado\n($\\theta(t) \\to \\infty$ quando $t \\to \\infty$)\nPlanta Tipo 2 (duplo integrador)",
        fontsize=9,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#eff6ff", edgecolor="#93c5fd"),
    )

    out_path = FIG_DIR / "fig02_resposta_malha_aberta.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_figura_malha_fechada_P() -> Path:
    """Itens 6 a 10: Resposta em malha fechada com controlador proporcional K."""
    t = np.linspace(0, 4.0, 1000)
    valores_K = [0.1, 0.4, 1.0]
    cores = ["#2563eb", "#16a34a", "#dc2626"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.4), dpi=180)

    # Subplot 1: Resposta temporal oscilatória pura theta(t) = theta_ref * (1 - cos(wn * t))
    ax1.axhline(THETA_REF_DEG, color="#111827", linestyle="--", lw=1.4, label=f"Referência ({THETA_REF_DEG:.0f}°)")
    for K, cor in zip(valores_K, cores):
        wn = math.sqrt(40.0 * K)
        # T(s) = 40K / (s^2 + 40K) -> resposta ao degrau unitário: 1 - cos(wn*t)
        theta_t = THETA_REF_DEG * (1.0 - np.cos(wn * t))
        ax1.plot(t, theta_t, color=cor, lw=1.8, label=f"$K = {K}$ ($\\omega_n = {wn:.2f}$ rad/s, $\\zeta = 0$)")

    ax1.set_xlabel("Tempo $t$ [s]")
    ax1.set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    ax1.set_title(r"Resposta ao Degrau ($10^\circ$) com Controlador P: $T(s) = \frac{40K}{s^2 + 40K}$")
    ax1.set_ylim(-1.0, 23.0)
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper right", fontsize=8.3)

    # Subplot 2: Polos de malha fechada no eixo imaginário em função de K
    ax2.axhline(0, color="#64748b", lw=1)
    ax2.axvline(0, color="#64748b", lw=1)
    for K, cor in zip(valores_K, cores):
        wn = math.sqrt(40.0 * K)
        ax2.scatter([0, 0], [wn, -wn], marker="x", s=110, linewidths=2.3, color=cor, label=f"$K = {K} \\Rightarrow s = \\pm j{wn:.2f}$")

    ax2.set_xlim(-2.0, 2.0)
    ax2.set_ylim(-7.5, 7.5)
    ax2.set_xlabel(r"Eixo Real ($\sigma$)")
    ax2.set_ylabel(r"Eixo Imaginário ($j\omega$)")
    ax2.set_title("Polos de Malha Fechada com Controlador P (Eixo Imaginário)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper left", fontsize=8.3)
    ax2.text(
        0.15,
        -5.8,
        "Para todo $K > 0$:\n$\\zeta = 0$ (sem amortecimento)\nMarginalmente estável\n(oscilação permanente de $0^\\circ$ a $20^\\circ$)",
        fontsize=8.8,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#fef2f2", edgecolor="#fca5a5"),
    )

    out_path = FIG_DIR / "fig03_malha_fechada_controlador_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def main() -> None:
    print("=" * 72)
    print("TEORIA DE CONTROLE — TEMA 1 (DRONE QUADRICÓPTERO) — ITENS 1 A 10")
    print("=" * 72)
    print(f"1. Empuxo total em voo estacionário: T_total = m*g = {EMPUXO_TOTAL_HOVER_N:.3f} N")
    print(f"   - Empuxo por par (dianteiro/traseiro): {EMPUXO_PAR_HOVER_N:.4f} N")
    print(f"   - Empuxo por motor individual (4 motores): {EMPUXO_MOTOR_HOVER_N:.5f} N")
    print(f"2. Equação diferencial rotacional (2º grau): {INERCIA_PITCH} * d²theta/dt² = Tc(t)")
    print(f"3. Relação empuxo-torque: Tc(t) = L * (Td - Tt) = {BRACO_MOTOR_M} * (Td - Tt)")
    print(f"   - Limite de saturação mantendo voo estacionário: Tc in [{-TORQUE_MAX_HOVER_NM:.3f}, +{TORQUE_MAX_HOVER_NM:.3f}] N·m")
    print(f"4. Função de transferência em malha aberta (2º grau):")
    print(f"   G(s) = Theta(s)/Tc(s) = 1 / ({INERCIA_PITCH} * s²) = 40 / s²")
    print("5. Polos de G(s): s1 = 0, s2 = 0 (duplo integrador na origem; sem zeros finitos).")
    print("6. Malha fechada com controlador P (ganho K):")
    print("   T(s) = 40K / (s² + 40K)  |  Equação característica (2º grau): s² + 0*s + 40K = 0")
    print("7. Critério de Routh-Hurwitz: linha s¹ é identicamente nula (0).")
    print("   - Para K <= 0: instável.")
    print("   - Para K > 0: polos puramente imaginários s = ±j*sqrt(40K) (marginalmente estável).")
    print("   - Conclusão: NÃO EXISTE faixa de K que garanta estabilidade assintótica.")
    print("8. Resposta não oscilatória e assintoticamente estável com controlador P: IMPOSSÍVEL (zeta = 0 para todo K > 0).")

    f1 = gerar_figura_dcl()
    f2 = gerar_figura_malha_aberta()
    f3 = gerar_figura_malha_fechada_P()
    print("\nFiguras geradas com sucesso:")
    for f in (f1, f2, f3):
        print(f" - {f.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
