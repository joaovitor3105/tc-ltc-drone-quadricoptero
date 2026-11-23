"""Gera a imagem estática oficial do Design Congelado (Entrega 1).

Referência: Issue #3 — layout completo do simulador do drone quadricóptero.
Responsável: @hugnarok (Pessoa 3).

A figura é 16:9, sem animação e sem ligação com o backend. O quadro de variáveis
e o esboço do drone usam o instante ilustrativo t = 4,50 s (vento já ativo).
Os gráficos e o retângulo de requisitos mostram a resposta completa de 0 a 10 s,
com o mesmo PID ilustrativo da Issue #2. Os ganhos finais virão da Issue #7.
"""

from __future__ import annotations

from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec
from matplotlib.patches import (
    Circle,
    Ellipse,
    FancyBboxPatch,
    PathPatch,
    Polygon,
    Rectangle,
)
from matplotlib.path import Path as MplPath
import numpy as np

RAIZ = Path(__file__).resolve().parent.parent
PASTA_DESIGN = Path(__file__).resolve().parent
if str(RAIZ) not in sys.path:
    sys.path.insert(0, str(RAIZ))
if str(PASTA_DESIGN) not in sys.path:
    sys.path.insert(0, str(PASTA_DESIGN))

from simulador.parametros import (  # noqa: E402
    EMPUXO_MOTOR_HOVER_N,
    EMPUXO_MOTOR_MAX_N,
    EMPUXO_MOTOR_MIN_N,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_INICIAL_DEG,
    THETA_REF_DEG,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
import gerar_preview_graficos as preview  # noqa: E402

# Instante congelado do quadro de variáveis e do esboço (especificação da Issue #1).
INSTANTE_QUADRO_S = 4.50

COR_CARTAO = "#FFFFFF"
COR_TITULO_BARRA = "#0F172A"


def _amostra_no_instante(sim: preview.ResultadoSimulacao, instante: float) -> dict[str, float]:
    """Lê θ, ω, Tc e os empuxos no instante do quadro estático."""
    indice = int(np.argmin(np.abs(sim.t - instante)))
    omega = np.gradient(sim.theta_deg, sim.t)
    tc = float(sim.tc_aplicado[indice])
    fd = EMPUXO_MOTOR_HOVER_N + 1.25 * tc
    ft = EMPUXO_MOTOR_HOVER_N - 1.25 * tc
    return {
        "t": float(sim.t[indice]),
        "theta": float(sim.theta_deg[indice]),
        "omega": float(omega[indice]),
        "tc": tc,
        "fd": float(fd),
        "ft": float(ft),
        "t_pert": float(sim.t_pert[indice]),
        "indice": indice,
    }


def _disco(ax: plt.Axes, x: float, y: float, raio: float, zorder: int, **kwargs) -> None:
    ax.add_patch(Circle((x, y), raio, zorder=zorder, **kwargs))


def _curva(ax: plt.Axes, pontos: list[tuple[float, float]], cor: str, lw: float, alpha: float) -> None:
    vertices = [pontos[0], pontos[1], pontos[2]]
    codigos = [MplPath.MOVETO, MplPath.CURVE3, MplPath.CURVE3]
    caminho = MplPath(vertices, codigos)
    ax.add_patch(
        PathPatch(
            caminho,
            facecolor="none",
            edgecolor=cor,
            linewidth=lw,
            alpha=alpha,
            capstyle="round",
            zorder=3,
        )
    )


def _folha(ax: plt.Axes, x: float, y: float, angulo: float, escala: float = 1.0) -> None:
    folha = Ellipse(
        (x, y),
        7.2 * escala,
        2.6 * escala,
        angle=angulo,
        facecolor="#84CC16",
        edgecolor="#3F6212",
        linewidth=0.8,
        zorder=4,
    )
    nervura = Ellipse(
        (x, y),
        4.2 * escala,
        0.45 * escala,
        angle=angulo,
        facecolor="#3F6212",
        edgecolor="none",
        zorder=5,
    )
    ax.add_patch(folha)
    ax.add_patch(nervura)


def _projetar_voo(x: float, y: float, z: float, pitch_deg: float, ox: float, oy: float) -> tuple[float, float, float]:
    """Câmera em 3/4. O pitch inclina só o drone; o chão continua horizontal."""
    pitch = np.deg2rad(max(pitch_deg, 18.0))
    y1 = y * np.cos(pitch) - z * np.sin(pitch)
    z1 = y * np.sin(pitch) + z * np.cos(pitch)
    guinada = np.deg2rad(-48)
    x2 = x * np.cos(guinada) - y1 * np.sin(guinada)
    y2 = x * np.sin(guinada) + y1 * np.cos(guinada)
    sx = ox + 2.35 * x2 + 0.22 * y2
    sy = oy + 2.05 * z1 + 0.38 * y2
    return sx, sy, y2


def _desenhar_heliporto(ax: plt.Axes, cx: float, cy: float) -> None:
    """Círculo deitado no chão, visto em perspectiva: elipse horizontal."""
    aneis = (
        (92, 34, "#99F6E4", 0.55),
        (74, 27, "#5EEAD4", 0.32),
        (56, 20, "#D1D5DB", 1.0),
        (34, 12, "#F8FAFC", 1.0),
    )
    for largura, altura, cor, alpha in aneis:
        ax.add_patch(Ellipse((cx, cy), largura, altura, facecolor=cor, edgecolor="none", alpha=alpha, zorder=1))
    ax.add_patch(Ellipse((cx, cy), 56, 20, facecolor="none", edgecolor="#FFFFFF", linewidth=1.3, zorder=2))
    ax.plot([cx - 22, cx - 12], [cy, cy], color="#FFFFFF", lw=2.2, solid_capstyle="round", zorder=2)
    ax.plot([cx + 12, cx + 22], [cy, cy], color="#FFFFFF", lw=2.2, solid_capstyle="round", zorder=2)
    ax.plot([cx, cx], [cy - 7.2, cy - 4.2], color="#FFFFFF", lw=2.2, solid_capstyle="round", zorder=2)
    ax.plot([cx, cx], [cy + 4.2, cy + 7.2], color="#FFFFFF", lw=2.2, solid_capstyle="round", zorder=2)


def _desenhar_quadricoptero(ax: plt.Axes, cx: float, cy: float, pitch_deg: float) -> None:
    """Drone em voo, visto na diagonal, com o nariz erguido acima da base."""
    poligonos: list[tuple[float, list[tuple[float, float]], dict]] = []

    def adicionar(pontos: list[tuple[float, float, float]], mais_perto: float = 0.0, **estilo: object) -> None:
        tela = [_projetar_voo(x, y, z, pitch_deg, cx, cy) for x, y, z in pontos]
        profundidade = float(np.mean([p[2] for p in tela])) - mais_perto
        poligonos.append((profundidade, [(p[0], p[1]) for p in tela], estilo))

    hx, hy = 4.6, 6.6
    zb, zt = 3.4, 8.8
    cantos = {
        "ne": (hx, hy),
        "no": (-hx, hy),
        "so": (-hx, -hy),
        "se": (hx, -hy),
    }
    adicionar(
        [(cantos["no"][0], cantos["no"][1], zt), (cantos["ne"][0], cantos["ne"][1], zt), (cantos["se"][0], cantos["se"][1], zt), (cantos["so"][0], cantos["so"][1], zt)],
        facecolor="#111827",
        edgecolor="#020617",
        linewidth=0.6,
    )
    adicionar(
        [(cantos["no"][0], cantos["no"][1], zb), (cantos["ne"][0], cantos["ne"][1], zb), (cantos["ne"][0], cantos["ne"][1], zt), (cantos["no"][0], cantos["no"][1], zt)],
        facecolor="#334155",
        edgecolor="#020617",
        linewidth=0.5,
    )
    adicionar(
        [(cantos["ne"][0], cantos["ne"][1], zb), (cantos["se"][0], cantos["se"][1], zb), (cantos["se"][0], cantos["se"][1], zt), (cantos["ne"][0], cantos["ne"][1], zt)],
        facecolor="#1E293B",
        edgecolor="#020617",
        linewidth=0.5,
    )
    adicionar(
        [(cantos["so"][0], cantos["so"][1], zb), (cantos["no"][0], cantos["no"][1], zb), (cantos["no"][0], cantos["no"][1], zt), (cantos["so"][0], cantos["so"][1], zt)],
        facecolor="#0F172A",
        edgecolor="#020617",
        linewidth=0.5,
    )
    adicionar(
        [(-2.4, -1.6, zt + 0.08), (2.4, -1.6, zt + 0.08), (2.4, 2.4, zt + 0.08), (-2.4, 2.4, zt + 0.08)],
        mais_perto=0.4,
        facecolor="#22C55E",
        edgecolor="none",
    )
    adicionar(
        [(0.0, hy + 2.8, zt + 0.35), (-2.3, hy - 0.4, zt + 0.12), (2.3, hy - 0.4, zt + 0.12)],
        mais_perto=0.6,
        facecolor="#4ADE80",
        edgecolor="#166534",
        linewidth=0.4,
    )

    motores = ((12.0, 12.0, 20), (-12.0, 12.0, 70), (12.0, -12.0, 120), (-12.0, -12.0, 200))
    frente: list[tuple[float, float]] = []
    tras: list[tuple[float, float]] = []
    for mx, my, giro in motores:
        adicionar(
            [(0.15, 0.0, 4.0), (mx, my, 4.2)],
            facecolor="none",
            edgecolor="#111827",
            linewidth=5.2,
        )
        for angulo in np.linspace(0, 2 * np.pi, 14, endpoint=False):
            raio = 2.15
            x0 = mx + raio * np.cos(angulo)
            y0 = my + raio * np.sin(angulo)
            x1 = mx + raio * np.cos(angulo + 0.45)
            y1 = my + raio * np.sin(angulo + 0.45)
            adicionar(
                [(x0, y0, 4.3), (x1, y1, 4.3), (x1, y1, 6.5), (x0, y0, 6.5)],
                facecolor="#166534",
                edgecolor="#14532D",
                linewidth=0.3,
            )
        tampa = []
        for angulo in np.linspace(0, 2 * np.pi, 20, endpoint=False):
            tampa.append((mx + 2.3 * np.cos(angulo), my + 2.3 * np.sin(angulo), 6.55))
        adicionar(tampa, mais_perto=0.2, facecolor="#15803D", edgecolor="#BBF7D0", linewidth=1.1)
        for passo in range(3):
            base = np.deg2rad(giro + passo * 120)
            ponta = base + np.deg2rad(16)
            adicionar(
                [
                    (mx + 0.7 * np.cos(base), my + 0.7 * np.sin(base), 7.15),
                    (mx + 6.6 * np.cos(base), my + 6.6 * np.sin(base), 7.15),
                    (mx + 6.2 * np.cos(ponta), my + 6.2 * np.sin(ponta), 7.15),
                    (mx + 0.5 * np.cos(ponta), my + 0.5 * np.sin(ponta), 7.15),
                ],
                mais_perto=1.2,
                facecolor="#334155",
                edgecolor="#0F172A",
                linewidth=0.35,
                alpha=0.95,
            )
        topo = _projetar_voo(mx, my, 7.3, pitch_deg, cx, cy)
        if my > 0:
            frente.append((topo[0], topo[1]))
        else:
            tras.append((topo[0], topo[1]))

    for profundidade, pontos, estilo in sorted(poligonos, key=lambda item: item[0], reverse=True):
        if estilo.get("edgecolor") == "#111827" and estilo.get("facecolor") == "none" and len(pontos) == 2:
            ax.plot(
                [pontos[0][0], pontos[1][0]],
                [pontos[0][1], pontos[1][1]],
                color="#111827",
                linewidth=5.4,
                solid_capstyle="round",
                zorder=4,
            )
            continue
        ax.add_patch(Polygon(pontos, closed=True, zorder=5 + max(0.0, 12 - profundidade) * 0.03, **estilo))

    if frente:
        ax.text(
            float(np.mean([p[0] for p in frente])),
            float(np.mean([p[1] for p in frente])) + 8,
            "Fd",
            fontsize=11,
            color="#166534",
            fontweight="bold",
            ha="center",
            va="center",
            zorder=12,
        )
    if tras:
        ax.text(
            float(np.mean([p[0] for p in tras])),
            float(np.mean([p[1] for p in tras])) - 7,
            "Ft",
            fontsize=11,
            color="#0F766E",
            fontweight="bold",
            ha="center",
            va="center",
            zorder=12,
        )


def _desenhar_vento(ax: plt.Axes) -> None:
    traços = (
        ((116, 28), (136, 34), (154, 31)),
        ((112, 38), (138, 44), (156, 40)),
        ((118, 48), (140, 52), (158, 47)),
        ((120, 22), (142, 24), (160, 26)),
    )
    for inicio, controle, fim in traços:
        _curva(ax, [inicio, controle, fim], "#0E7490", 1.7, 0.8)
    _folha(ax, 150, 33.5, 16, 0.62)
    _folha(ax, 146, 43.0, -18, 0.5)
    _folha(ax, 142, 24.5, 24, 0.48)
    ax.text(
        114,
        58.5,
        "VENTO",
        fontsize=8.5,
        color="#9A3412",
        fontweight="bold",
        ha="left",
        va="center",
        zorder=8,
    )
    ax.text(
        114,
        54.2,
        f"+{preview.fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m",
        fontsize=8.5,
        color="#C2410C",
        ha="left",
        va="center",
        zorder=8,
    )


def _desenhar_instrumento_pitch(ax: plt.Axes, theta_deg: float) -> None:
    """Horizonte artificial: 0° pontilhado, referência de 10° e θ atual."""
    x0, y0, largura, altura = 248, 14, 68, 80
    ax.add_patch(
        FancyBboxPatch(
            (x0, y0),
            largura,
            altura,
            boxstyle="round,pad=0.3,rounding_size=3.2",
            facecolor="#111827",
            edgecolor="#1F2937",
            linewidth=0.8,
            zorder=8,
        )
    )
    ax.text(
        x0 + largura / 2,
        y0 + altura - 7.2,
        "PITCH",
        fontsize=9,
        color="#5EEAD4",
        fontweight="bold",
        ha="center",
        va="center",
        zorder=9,
    )

    base = y0 + 28
    ganho = 1.55
    y_zero = base
    y_ref = base + THETA_REF_DEG * ganho
    y_theta = base + theta_deg * ganho
    x_linha0, x_linha1 = x0 + 8, x0 + largura - 8

    ax.plot(
        [x_linha0, x_linha1],
        [y_zero, y_zero],
        color="#E5E7EB",
        linestyle=(0, (1.2, 1.5)),
        linewidth=1.3,
        zorder=9,
    )
    ax.plot(
        [x_linha0, x_linha1],
        [y_ref, y_ref],
        color="#38BDF8",
        linestyle=(0, (1.2, 1.5)),
        linewidth=1.4,
        zorder=9,
    )
    ax.plot([x0 + 18, x0 + largura - 16], [y_theta, y_theta], color="#4ADE80", linewidth=2.0, zorder=10)
    ax.add_patch(
        Polygon(
            [
                (x0 + largura - 14, y_theta),
                (x0 + largura - 18.5, y_theta - 1.8),
                (x0 + largura - 18.5, y_theta + 1.8),
            ],
            closed=True,
            facecolor="#4ADE80",
            edgecolor="none",
            zorder=10,
        )
    )
    ax.text(x_linha0, y_zero - 4.2, "0°", fontsize=8.5, color="#E5E7EB", ha="left", va="top", zorder=10)
    ax.text(x_linha0, y_ref + 3.6, "ref 10°", fontsize=8.5, color="#7DD3FC", fontweight="bold", ha="left", va="bottom", zorder=10)
    ax.text(
        x0 + largura / 2,
        y0 + 7.2,
        f"θ = {preview.fmt_br(theta_deg, 2)}°",
        fontsize=10,
        color="#FFFFFF",
        fontweight="bold",
        ha="center",
        va="center",
        zorder=10,
    )


def _desenhar_quadro_variaveis(ax: plt.Axes, quadro: dict[str, float]) -> None:
    x0, y0, largura, altura = 6, 58, 104, 46
    ax.add_patch(
        FancyBboxPatch(
            (x0, y0),
            largura,
            altura,
            boxstyle="round,pad=0.35,rounding_size=3.0",
            facecolor="#111827",
            edgecolor="#1F2937",
            linewidth=0.8,
            alpha=0.96,
            zorder=9,
        )
    )
    ax.text(
        x0 + 8,
        y0 + altura - 6.2,
        "TELEMETRIA",
        fontsize=8.5,
        color="#5EEAD4",
        fontweight="bold",
        ha="left",
        va="center",
        zorder=11,
    )
    ax.text(
        x0 + largura - 8,
        y0 + altura - 6.2,
        f"t  {preview.fmt_br(quadro['t'], 2)} s",
        fontsize=8.5,
        color="#E5E7EB",
        fontfamily="DejaVu Sans Mono",
        ha="right",
        va="center",
        zorder=11,
    )

    vento_ativo = quadro["t"] >= TEMPO_PERTURBACAO_S
    linhas = [
        ("θ", f"{preview.fmt_br(quadro['theta'], 2)} °", f"ref {preview.fmt_br(THETA_REF_DEG, 1)}°"),
        ("ω", f"{preview.fmt_br(quadro['omega'], 2)} °/s", "pitch"),
        ("Tc", f"{preview.fmt_br(quadro['tc'], 2)} N·m", f"±{preview.fmt_br(TORQUE_MAX_HOVER_NM, 2)}"),
        ("Fd", f"{preview.fmt_br(quadro['fd'], 2)} N", "0–8 N"),
        ("Ft", f"{preview.fmt_br(quadro['ft'], 2)} N", "0–8 N"),
        ("vento", f"{preview.fmt_br(quadro['t_pert'], 2)} N·m", "ON" if vento_ativo else "OFF"),
    ]
    y = y0 + altura - 12.4
    for rotulo, valor, extra in linhas:
        ax.text(x0 + 8, y, rotulo, fontsize=9, color="#94A3B8", fontfamily="DejaVu Sans Mono", ha="left", va="center", zorder=11)
        ax.text(x0 + 32, y, valor, fontsize=9.5, color="#F8FAFC", fontweight="bold", fontfamily="DejaVu Sans Mono", ha="left", va="center", zorder=11)
        ax.text(x0 + largura - 8, y, extra, fontsize=8, color="#5EEAD4", ha="right", va="center", zorder=11)
        y -= 5.15


def _desenhar_palco(ax: plt.Axes, quadro: dict[str, float]) -> None:
    ax.set_xlim(0, 322)
    ax.set_ylim(0, 108)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")
    ax.add_patch(Rectangle((0, 0), 322, 108, facecolor="#F3F4F6", edgecolor="none", zorder=0))
    _desenhar_heliporto(ax, 176, 30)
    ax.add_patch(Ellipse((178, 28), 26, 8, facecolor="#0F172A", edgecolor="none", alpha=0.18, zorder=2))
    _desenhar_vento(ax)
    _desenhar_quadricoptero(ax, 186, 54, quadro["theta"])
    _desenhar_instrumento_pitch(ax, quadro["theta"])
    _desenhar_quadro_variaveis(ax, quadro)


def _desenhar_equacao(ax: plt.Axes) -> None:
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    cartao = FancyBboxPatch(
        (0.02, 0.03),
        0.96,
        0.94,
        boxstyle="round,pad=0.012,rounding_size=0.03",
        facecolor=COR_CARTAO,
        edgecolor="#94A3B8",
        linewidth=1.3,
        transform=ax.transAxes,
        zorder=1,
    )
    ax.add_patch(cartao)
    cabecalho = FancyBboxPatch(
        (0.02, 0.78),
        0.96,
        0.19,
        boxstyle="round,pad=0.012,rounding_size=0.03",
        facecolor=COR_TITULO_BARRA,
        edgecolor=COR_TITULO_BARRA,
        transform=ax.transAxes,
        zorder=2,
    )
    ax.add_patch(cabecalho)
    ax.text(0.50, 0.905, "EQUAÇÃO DO CONTROLADOR", fontsize=12, fontweight="bold", color="#FFFFFF", ha="center", va="center", zorder=3)
    ax.text(0.50, 0.845, "Estática  ·  formato exigido na Seção 1.1", fontsize=9, color="#CBD5E1", ha="center", va="center", zorder=3)

    ax.text(
        0.50,
        0.63,
        r"$C(s)=K_P+\dfrac{K_I}{s}+K_D\,s$",
        fontsize=20,
        color="#0F172A",
        ha="center",
        va="center",
        zorder=3,
    )
    ax.plot([0.12, 0.88], [0.49, 0.49], color="#E2E8F0", linewidth=1.0, transform=ax.transAxes, zorder=3)
    ax.text(
        0.50,
        0.40,
        r"Planta:  $G(s)=40/s^{2}$",
        fontsize=13,
        color="#0F172A",
        ha="center",
        va="center",
        zorder=3,
    )
    ax.text(
        0.50,
        0.29,
        (
            f"Preview ilustrativo:   "
            f"Kp = {preview.fmt_br(preview.KP_ILUSTRATIVO, 2)}    "
            f"Ki = {preview.fmt_br(preview.KI_ILUSTRATIVO, 2)}    "
            f"Kd = {preview.fmt_br(preview.KD_ILUSTRATIVO, 2)}"
        ),
        fontsize=9.5,
        color="#334155",
        ha="center",
        va="center",
        zorder=3,
    )
    ax.text(
        0.50,
        0.18,
        "Ganhos finais do PID: Issue #7",
        fontsize=10,
        color="#1D4ED8",
        fontweight="bold",
        ha="center",
        va="center",
        zorder=3,
    )
    ax.text(
        0.50,
        0.09,
        "Derivada sobre a medida  ·  sem animação nesta entrega",
        fontsize=8.5,
        color="#64748B",
        ha="center",
        va="center",
        zorder=3,
    )


def _marcar_subida(ax: plt.Axes, met: preview.MetricasDesempenho) -> None:
    for nivel_pct, nivel_deg in ((10, 0.10 * THETA_REF_DEG), (90, 0.90 * THETA_REF_DEG)):
        ax.plot([0.0, 0.85], [nivel_deg, nivel_deg], color=preview.COR_MARCAS_TR, linestyle=":", linewidth=1.0, alpha=0.75, zorder=2)
        ax.text(0.95, nivel_deg, f"{nivel_pct}% ({preview.fmt_br(nivel_deg, 0)}°)", fontsize=8, color=preview.COR_MARCAS_TR, va="center", ha="left", zorder=3)
    if met.t_10 is not None and met.t_90 is not None:
        ax.scatter(
            [met.t_10, met.t_90],
            [0.10 * THETA_REF_DEG, 0.90 * THETA_REF_DEG],
            s=22,
            color="#FFFFFF",
            edgecolor=preview.COR_THETA,
            linewidth=1.2,
            zorder=5,
        )


def _desenhar_grafico_theta(ax: plt.Axes, sim: preview.ResultadoSimulacao, met: preview.MetricasDesempenho) -> None:
    ax.set_facecolor(preview.COR_FUNDO_EIXO)
    ax.set_title(
        "Gráfico 1 — Variável controlada: ângulo de pitch θ(t)",
        fontsize=11.5,
        fontweight="bold",
        color=preview.COR_TEXTO_PRIMARIO,
        loc="left",
        pad=6,
    )
    tol = preview.FAIXA_ACOMODACAO_PCT * THETA_REF_DEG
    lim_mp = THETA_REF_DEG * (1.0 + REQ_SOBRESSINAL_MAX_PCT / 100.0)
    ax.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color=preview.COR_ZONA_PERT, alpha=0.09, zorder=0)
    ax.axhspan(THETA_REF_DEG - tol, THETA_REF_DEG + tol, color=preview.COR_FAIXA_2PCT, alpha=0.18, zorder=1, label="Faixa ±2%")
    ax.axhline(THETA_REF_DEG, color=preview.COR_REFERENCIA, linestyle="--", linewidth=1.3, zorder=2, label=f"Referência {preview.fmt_br(THETA_REF_DEG, 0)}°")
    ax.axhline(lim_mp, color=preview.COR_SOBRESSINAL, linestyle=":", linewidth=1.4, zorder=2, label=f"Sobressinal {preview.fmt_br(lim_mp, 0)}°")
    ax.axvline(TEMPO_PERTURBACAO_S, color=preview.COR_PERTURBACAO, linestyle="-.", linewidth=1.3, zorder=2)
    _marcar_subida(ax, met)
    ax.plot(sim.t, sim.theta_deg, color=preview.COR_THETA, linewidth=2.1, zorder=4, label="θ(t)")
    ax.scatter([sim.t[-1]], [sim.theta_deg[-1]], s=36, color=preview.COR_THETA, edgecolor="#FFFFFF", linewidth=1.1, zorder=6)
    ax.text(
        7.15,
        12.55,
        f"Perturbação +{preview.fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m  (t ≥ {preview.fmt_br(TEMPO_PERTURBACAO_S, 0)} s)",
        fontsize=8.2,
        color="#C2410C",
        fontweight="bold",
        ha="center",
        va="center",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#FFF7ED", edgecolor="#FDBA74", linewidth=0.8),
        zorder=5,
    )
    ax.set_xlim(0.0, TEMPO_TOTAL_S)
    ax.set_ylim(-2.0, 14.0)
    ax.set_yticks([-2, 0, 2, 4, 6, 8, 10, 12, 14])
    ax.set_ylabel("θ  [°]", fontsize=11, fontweight="bold", color=preview.COR_TEXTO_PRIMARIO)
    ax.tick_params(axis="both", labelsize=9)
    ax.tick_params(axis="x", labelbottom=False)
    ax.grid(True, linestyle=":", color=preview.COR_GRADE, linewidth=0.8, alpha=0.8)
    ax.legend(loc="lower right", fontsize=7.6, frameon=True, facecolor="#FFFFFF", edgecolor=preview.COR_BORDA, framealpha=0.95)


def _desenhar_grafico_torque(ax: plt.Axes, sim: preview.ResultadoSimulacao, met: preview.MetricasDesempenho) -> None:
    ax.set_facecolor(preview.COR_FUNDO_EIXO)
    ax.set_title(
        "Gráfico 2 — Variável manipulada: torque de controle Tc(t)",
        fontsize=11.5,
        fontweight="bold",
        color=preview.COR_TEXTO_PRIMARIO,
        loc="left",
        pad=6,
    )
    ax.axhspan(TORQUE_MAX_HOVER_NM, 3.5, color=preview.COR_ZONA_SAT, alpha=0.14, zorder=1)
    ax.axhspan(-3.5, TORQUE_MIN_HOVER_NM, color=preview.COR_ZONA_SAT, alpha=0.14, zorder=1)
    ax.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color=preview.COR_ZONA_PERT, alpha=0.09, zorder=0)
    ax.axhline(0.0, color="#94A3B8", linewidth=0.8, zorder=1)
    ax.axhline(TORQUE_MAX_HOVER_NM, color=preview.COR_SATURACAO, linestyle="--", linewidth=1.4, zorder=2, label=f"Saturação ±{preview.fmt_br(TORQUE_MAX_HOVER_NM, 2)} N·m")
    ax.axhline(TORQUE_MIN_HOVER_NM, color=preview.COR_SATURACAO, linestyle="--", linewidth=1.4, zorder=2)
    ax.axvline(TEMPO_PERTURBACAO_S, color=preview.COR_PERTURBACAO, linestyle="-.", linewidth=1.3, zorder=2)
    ax.plot(sim.t, sim.t_pert, color=preview.COR_PERTURBACAO, linestyle="--", linewidth=1.15, alpha=0.9, zorder=3, label="Tpert")
    ax.plot(sim.t, sim.tc_aplicado, color=preview.COR_TC_APLICADO, linewidth=2.0, zorder=4, label="Tc aplicado")
    ax.plot(sim.t, sim.tc_solicitado, color=preview.COR_TC_SOLICITADO, linestyle=":", linewidth=1.6, alpha=0.9, zorder=5, label="Tc solicitado")
    if met.houve_saturacao:
        ax.plot(sim.t, np.where(sim.saturado, sim.tc_aplicado, np.nan), color=preview.COR_SATURACAO, linewidth=2.6, zorder=6, label="Saturado")
    ax.scatter([sim.t[-1]], [sim.tc_aplicado[-1]], s=36, color=preview.COR_TC_APLICADO, edgecolor="#FFFFFF", linewidth=1.1, zorder=6)
    ax.text(9.85, 3.18, f"+{preview.fmt_br(TORQUE_MAX_HOVER_NM, 2)} N·m", fontsize=8, color="#B91C1C", fontweight="bold", ha="right", va="center", zorder=4)
    ax.text(9.85, -3.18, f"−{preview.fmt_br(TORQUE_MAX_HOVER_NM, 2)} N·m", fontsize=8, color="#B91C1C", fontweight="bold", ha="right", va="center", zorder=4)
    ax.set_xlim(0.0, TEMPO_TOTAL_S)
    ax.set_xticks(np.arange(0, int(TEMPO_TOTAL_S) + 1, 1))
    ax.set_ylim(-3.5, 3.5)
    ax.set_yticks([-3, -2, -1, 0, 1, 2, 3])
    ax.set_xlabel("Tempo t  [s]", fontsize=11, fontweight="bold", color=preview.COR_TEXTO_PRIMARIO)
    ax.set_ylabel("Tc  [N·m]", fontsize=11, fontweight="bold", color=preview.COR_TEXTO_PRIMARIO)
    ax.tick_params(axis="both", labelsize=9)
    ax.grid(True, linestyle=":", color=preview.COR_GRADE, linewidth=0.8, alpha=0.8)
    ax.legend(loc="lower left", fontsize=7.4, ncol=2, frameon=True, facecolor="#FFFFFF", edgecolor=preview.COR_BORDA, framealpha=0.96, borderpad=0.35)


def _desenhar_requisitos(ax: plt.Axes, met: preview.MetricasDesempenho) -> None:
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    ax.add_patch(
        FancyBboxPatch(
            (0.015, 0.012),
            0.97,
            0.976,
            boxstyle="round,pad=0.01,rounding_size=0.02",
            facecolor="#FFFFFF",
            edgecolor="#94A3B8",
            linewidth=1.3,
            zorder=1,
        )
    )
    ax.add_patch(
        FancyBboxPatch(
            (0.015, 0.885),
            0.97,
            0.103,
            boxstyle="round,pad=0.008,rounding_size=0.02",
            facecolor=COR_TITULO_BARRA,
            edgecolor=COR_TITULO_BARRA,
            zorder=2,
        )
    )
    ax.text(0.50, 0.952, "RETÂNGULO DE REQUISITOS", fontsize=12, fontweight="bold", color="#FFFFFF", ha="center", va="center", zorder=3)
    ax.text(0.50, 0.912, "Avaliação PASS / FAIL", fontsize=9.5, color="#CBD5E1", ha="center", va="center", zorder=3)

    linhas = [
        ("1. Tempo de subida (10–90%)", f"Limite: ≤ {preview.fmt_br(REQ_TEMPO_SUBIDA_MAX_S, 2)} s", f"Medido: {preview.fmt_br(met.t_r, 2)} s" if met.t_r is not None else "Medido: N/A", met.pass_tr),
        ("2. Tempo de acomodação (±2%)", f"Limite: ≤ {preview.fmt_br(REQ_TEMPO_ACOMODACAO_MAX_S, 2)} s", f"Medido: {preview.fmt_br(met.t_s, 2)} s" if met.t_s is not None else "Medido: N/A", met.pass_ts),
        ("3. Máximo sobressinal", f"Limite: ≤ {preview.fmt_br(REQ_SOBRESSINAL_MAX_PCT, 1)} %", f"Medido: {preview.fmt_br(met.m_p_pct, 1)} %", met.pass_mp),
        ("4. Erro em regime permanente", f"Limite: ≤ {preview.fmt_br(REQ_ERRO_REGIME_MAX_DEG, 2)} °", f"Medido: {preview.fmt_br(met.e_ss_deg, 2)} °", met.pass_ess),
        (
            "5. Recuperação (pert. t ≥ 4 s)",
            f"Limite: ≤ {preview.fmt_br(REQ_TEMPO_ACOMODACAO_MAX_S, 2)} s",
            f"Medido: {preview.fmt_br(met.t_rec, 2)} s" if met.t_rec is not None else "Medido: N/A",
            met.pass_rec,
        ),
    ]
    y_topo = 0.755
    passo = 0.128
    for i, (titulo, limite, medido, ok) in enumerate(linhas):
        y0 = y_topo - i * passo
        ax.add_patch(
            FancyBboxPatch(
                (0.045, y0),
                0.91,
                0.108,
                boxstyle="round,pad=0.006,rounding_size=0.016",
                facecolor="#F8FAFC",
                edgecolor="#E2E8F0",
                linewidth=1.0,
                zorder=2,
            )
        )
        ax.text(0.07, y0 + 0.082, titulo, fontsize=10, fontweight="bold", color=preview.COR_TEXTO_PRIMARIO, ha="left", va="center", zorder=3)
        ax.text(0.07, y0 + 0.048, limite, fontsize=8.6, color=preview.COR_TEXTO_SECUNDARIO, ha="left", va="center", zorder=3)
        ax.text(0.07, y0 + 0.018, medido, fontsize=9.2, fontweight="bold", color="#1E293B", ha="left", va="center", zorder=3)
        preview._desenhar_badge(
            ax,
            x=0.72,
            y=y0 + 0.016,
            largura=0.21,
            altura=0.042,
            texto="PASS" if ok else "FAIL",
            bg=preview.COR_PASS_BG if ok else preview.COR_FAIL_BG,
            fg=preview.COR_PASS_FG if ok else preview.COR_FAIL_FG,
            bd=preview.COR_PASS_BD if ok else preview.COR_FAIL_BD,
            fontsize=9,
        )

    tudo_ok = met.total_aprovados == 5
    preview._desenhar_badge(
        ax,
        x=0.045,
        y=0.105,
        largura=0.91,
        altura=0.055,
        texto=f"TODOS ATENDIDOS ({met.total_aprovados}/5)" if tudo_ok else f"PENDENTES ({met.total_aprovados}/5)",
        bg=preview.COR_PASS_BG if tudo_ok else preview.COR_FAIL_BG,
        fg=preview.COR_PASS_FG if tudo_ok else preview.COR_FAIL_FG,
        bd=preview.COR_PASS_BD if tudo_ok else preview.COR_FAIL_BD,
        fontsize=10,
    )
    ax.text(
        0.50,
        0.055,
        f"Margem de fase {preview.fmt_br(met.margem_fase_deg, 1)}°  (≥ {preview.fmt_br(REQ_MARGEM_FASE_MIN_DEG, 0)}°)   ·   "
        f"pico |Tc| = {preview.fmt_br(met.tc_pico_abs_nm, 2)} N·m",
        fontsize=8.2,
        color=preview.COR_TEXTO_SECUNDARIO,
        ha="center",
        va="center",
        zorder=3,
    )


def gerar_layout(destino_png: Path, destino_pdf: Path) -> tuple[Path, Path]:
    sim = preview.simular_pid_ilustrativo()
    met = preview.calcular_metricas(sim)
    quadro = _amostra_no_instante(sim, INSTANTE_QUADRO_S)

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "axes.edgecolor": preview.COR_BORDA,
            "axes.linewidth": 1.0,
            "xtick.color": preview.COR_TEXTO_PRIMARIO,
            "ytick.color": preview.COR_TEXTO_PRIMARIO,
        }
    )

    fig = plt.figure(figsize=(16, 9), dpi=120, facecolor=preview.COR_FUNDO_FIGURA)
    fig.patches.append(
        FancyBboxPatch(
            (0, 0.935),
            1,
            0.065,
            boxstyle="square,pad=0",
            facecolor=COR_TITULO_BARRA,
            edgecolor=COR_TITULO_BARRA,
            transform=fig.transFigure,
            zorder=0,
        )
    )
    fig.text(0.028, 0.968, "ENTREGA 1  ·  DESIGN CONGELADO", fontsize=11, color="#93C5FD", fontweight="bold", ha="left", va="center")
    fig.text(0.50, 0.968, "Simulador LTC — Drone Quadricóptero (eixo de pitch)", fontsize=15, color="#FFFFFF", fontweight="bold", ha="center", va="center")
    fig.text(0.972, 0.968, "Imagem estática  ·  16:9", fontsize=10, color="#CBD5E1", ha="right", va="center")

    gs = GridSpec(
        2,
        2,
        figure=fig,
        height_ratios=[0.40, 0.60],
        width_ratios=[1.94, 1.0],
        left=0.045,
        right=0.985,
        top=0.915,
        bottom=0.078,
        hspace=0.16,
        wspace=0.05,
    )
    ax_palco = fig.add_subplot(gs[0, 0])
    ax_eq = fig.add_subplot(gs[0, 1])
    gs_graficos = gs[1, 0].subgridspec(2, 1, height_ratios=[1.05, 1.0], hspace=0.28)
    ax_theta = fig.add_subplot(gs_graficos[0, 0])
    ax_torque = fig.add_subplot(gs_graficos[1, 0], sharex=ax_theta)
    ax_req = fig.add_subplot(gs[1, 1])

    _desenhar_palco(ax_palco, quadro)
    _desenhar_equacao(ax_eq)
    _desenhar_grafico_theta(ax_theta, sim, met)
    _desenhar_grafico_torque(ax_torque, sim, met)
    _desenhar_requisitos(ax_req, met)

    fig.text(
        0.50,
        0.022,
        "Quadro e esboço em t = 4,50 s (vento ativo).   "
        "Gráficos: resposta completa de 0 a 10 s.   "
        "Ganhos finais na Issue #7.   Sem animação e sem backend.",
        fontsize=8.6,
        color="#64748B",
        ha="center",
        va="center",
    )

    destino_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(destino_png, dpi=120, facecolor=fig.get_facecolor())
    fig.savefig(destino_pdf, facecolor=fig.get_facecolor())
    plt.close(fig)
    return destino_png, destino_pdf


def main() -> None:
    png = PASTA_DESIGN / "layout_design_congelado.png"
    pdf = PASTA_DESIGN / "layout_design_congelado.pdf"
    gerar_layout(png, pdf)
    sim = preview.simular_pid_ilustrativo()
    quadro = _amostra_no_instante(sim, INSTANTE_QUADRO_S)
    print(f"PNG: {png.relative_to(RAIZ)}")
    print(f"PDF: {pdf.relative_to(RAIZ)}")
    print(
        "Quadro t={t:.2f}s  θ={theta:.2f}°  ω={omega:.2f}°/s  Tc={tc:.3f} N·m  Fd={fd:.2f} N  Ft={ft:.2f} N".format(
            **quadro
        )
    )


if __name__ == "__main__":
    main()
