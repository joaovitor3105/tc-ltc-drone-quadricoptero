"""Componente animado dos gráficos temporais (θ e Tc) e retângulo de requisitos.

Referência: Issue #10 — Simulação Final (LTC — Tema 1: Drone Quadricóptero).
Especificação visual e contrato de dados: `design/especificacao_graficos_e_requisitos.md`.

Projetado para funcionar de duas formas sem retrabalho:
1. **Embutido no layout principal (`simulador/main.py`, Issue #12 — @BernardoSilvaAndrade):**
   basta instanciar `PainelGraficos(ax_theta, ax_torque, ax_requisitos)` passando eixos
   já criados no `GridSpec` principal.
2. **Standalone (`simulador/demo_graficos.py`):**
   instancie `PainelGraficos()` sem eixos para criar automaticamente a figura completa
   no layout do Design Congelado.

Todos os elementos estáticos são criados uma única vez na inicialização e cada quadro
atualiza apenas os artistas dinâmicos retornados em lista, garantindo plena compatibilidade
com `matplotlib.animation.FuncAnimation(..., blit=True)`.
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

import matplotlib.pyplot as plt
from matplotlib.artist import Artist
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.gridspec import GridSpec
from matplotlib.patches import FancyBboxPatch
from matplotlib.text import Text
import numpy as np

from simulador.adaptador_backend import (
    EstadoSimulacao,
    TrajetoriaPainel,
    estado_do_backend,
    normalizar_estado,
    trajetoria_do_backend,
)
from simulador.parametros import (
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
from simulador.requisitos import (
    FAIXA_ACOMODACAO_PCT,
    REQ_TEMPO_RECUPERACAO_MAX_S,
    ResultadoRequisitos,
    StatusRequisito,
    avaliar_requisitos,
)

# ---------------------------------------------------------------------------
# Paleta oficial da especificação (Seção 5.1 — compartilhada com o preview)
# ---------------------------------------------------------------------------
COR_FUNDO_FIGURA = "#F8FAFC"
COR_FUNDO_EIXO = "#FFFFFF"
COR_BORDA = "#CBD5E1"
COR_GRADE = "#CBD5E1"
COR_TEXTO_PRIMARIO = "#0F172A"
COR_TEXTO_SECUNDARIO = "#475569"

COR_THETA = "#2563EB"          # Curva θ(t) — azul royal
COR_REFERENCIA = "#111827"     # Referência 10° — grafite escuro
COR_FAIXA_2PCT = "#22C55E"     # Faixa de acomodação ±2% — verde suave
COR_SOBRESSINAL = "#D97706"    # Limite sobressinal 11° — âmbar
COR_MARCAS_TR = "#64748B"      # Marcas 10% e 90% — cinza-ardósia

COR_PERTURBACAO = "#EA580C"    # Linha/degrau perturbação — laranja queimado
COR_ZONA_PERT = "#FB923C"      # Região sombreada 4–10 s — laranja claro

COR_TC_APLICADO = "#0F766E"    # Tc aplicado — azul-petróleo (teal)
COR_TC_SOLICITADO = "#7C3AED"  # Tc solicitado — roxo pontilhado
COR_SATURACAO = "#DC2626"      # Linhas/trechos de saturação — vermelho
COR_ZONA_SAT = "#EF4444"       # Regiões além da saturação — vermelho suave

COR_PASS_BG = "#DCFCE7"
COR_PASS_FG = "#15803D"
COR_PASS_BD = "#16A34A"

COR_FAIL_BG = "#FEE2E2"
COR_FAIL_FG = "#B91C1C"
COR_FAIL_BD = "#DC2626"

COR_WAIT_BG = "#F1F5F9"
COR_WAIT_FG = "#475569"
COR_WAIT_BD = "#94A3B8"

ESTILO_STATUS: dict[StatusRequisito, tuple[str, str, str, str]] = {
    StatusRequisito.PASS: ("✔ PASS", COR_PASS_BG, COR_PASS_FG, COR_PASS_BD),
    StatusRequisito.FAIL: ("✘ FAIL", COR_FAIL_BG, COR_FAIL_FG, COR_FAIL_BD),
    StatusRequisito.AGUARDANDO: ("… AGUARD.", COR_WAIT_BG, COR_WAIT_FG, COR_WAIT_BD),
}


def fmt_br(valor: float, casas: int = 2) -> str:
    """Formata número decimal com vírgula no padrão pt-BR."""
    return f"{valor:.{casas}f}".replace(".", ",")


def desenhar_badge(
    ax: Axes,
    x: float,
    y: float,
    largura: float,
    altura: float,
    texto: str,
    bg: str,
    fg: str,
    bd: str,
    fontsize: float = 9.4,
    zorder: int = 4,
) -> tuple[FancyBboxPatch, Text]:
    """Desenha uma pílula de status (PASS / FAIL / AGUARD.) e retorna `(patch, text)`."""
    caixa = FancyBboxPatch(
        (x, y),
        largura,
        altura,
        boxstyle="round,pad=0.008,rounding_size=0.018",
        facecolor=bg,
        edgecolor=bd,
        linewidth=1.4,
        zorder=zorder,
    )
    ax.add_patch(caixa)
    rotulo = ax.text(
        x + largura / 2.0,
        y + altura / 2.0,
        texto,
        color=fg,
        fontsize=fontsize,
        fontweight="bold",
        ha="center",
        va="center",
        zorder=zorder + 1,
    )
    return caixa, rotulo


def _extrair_estado(estado: EstadoSimulacao | Mapping[str, Any] | Any) -> EstadoSimulacao:
    """Normaliza `EstadoSimulacao` (contrato 6.2) ou `EstadoDrone` (`simulador/modelo.py`)."""
    return normalizar_estado(estado)


class PainelGraficos:
    """Painel animado dos Gráficos 1 e 2 + Retângulo de Requisitos (PASS / FAIL).

    Pode receber três eixos matplotlib já posicionados no layout externo (`ax_theta`,
    `ax_torque`, `ax_requisitos`) ou criar sua própria figura no modo standalone.
    """

    def __init__(
        self,
        ax_theta: Axes | None = None,
        ax_torque: Axes | None = None,
        ax_requisitos: Axes | None = None,
        *,
        titulo: str | None = None,
        subtitulo: str | None = None,
        theta_ref_deg: float = THETA_REF_DEG,
        ylim_theta: tuple[float, float] = (-2.0, 14.0),
        ylim_torque: tuple[float, float] = (-3.5, 3.5),
        zoom_saturacao_s: float | None = None,
        ylim_zoom_torque: tuple[float, float] = (-2.0, 7.8),
        margem_fase_deg: float | None = None,
        nota_rodape: str | None = None,
        figsize: tuple[float, float] = (12.0, 7.5),
        dpi: int = 120,
    ) -> None:
        eixos_passados = (ax_theta is not None, ax_torque is not None, ax_requisitos is not None)
        if any(eixos_passados) and not all(eixos_passados):
            raise ValueError(
                "Passe os três eixos (ax_theta, ax_torque, ax_requisitos) ou nenhum (modo standalone)."
            )

        self.theta_ref_deg = float(theta_ref_deg)
        self.ylim_theta = (float(ylim_theta[0]), float(ylim_theta[1]))
        self.ylim_torque = (float(ylim_torque[0]), float(ylim_torque[1]))
        self._zoom_saturacao_s = float(zoom_saturacao_s) if zoom_saturacao_s is not None else None
        self._ylim_zoom_torque = (float(ylim_zoom_torque[0]), float(ylim_zoom_torque[1]))
        self._margem_fase_deg = margem_fase_deg
        self._nota_rodape = nota_rodape
        self._modo_standalone = not any(eixos_passados)

        plt.rcParams.update(
            {
                "font.family": "DejaVu Sans",
                "axes.edgecolor": COR_BORDA,
                "axes.linewidth": 1.1,
                "xtick.color": COR_TEXTO_PRIMARIO,
                "ytick.color": COR_TEXTO_PRIMARIO,
            }
        )

        if self._modo_standalone:
            self.fig: Figure = plt.figure(figsize=figsize, dpi=dpi, facecolor=COR_FUNDO_FIGURA)
            top_grid = 0.855 if (titulo or subtitulo) else 0.945
            if titulo:
                self.fig.text(
                    0.045,
                    0.968,
                    titulo,
                    fontsize=13.2,
                    fontweight="bold",
                    color=COR_TEXTO_PRIMARIO,
                    ha="left",
                    va="top",
                )
            if subtitulo:
                self.fig.text(
                    0.045,
                    0.930,
                    subtitulo,
                    fontsize=9.1,
                    color=COR_TEXTO_SECUNDARIO,
                    ha="left",
                    va="top",
                )
            gs = GridSpec(
                2,
                2,
                figure=self.fig,
                width_ratios=[1.78, 1.04],
                height_ratios=[1.04, 1.0],
                left=0.068,
                right=0.980,
                top=top_grid,
                bottom=0.082,
                hspace=0.24,
                wspace=0.065,
            )
            self.ax_theta: Axes = self.fig.add_subplot(gs[0, 0])
            self.ax_torque: Axes = self.fig.add_subplot(gs[1, 0], sharex=self.ax_theta)
            self.ax_requisitos: Axes = self.fig.add_subplot(gs[:, 1])
        else:
            assert ax_theta is not None and ax_torque is not None and ax_requisitos is not None
            self.ax_theta = ax_theta
            self.ax_torque = ax_torque
            self.ax_requisitos = ax_requisitos
            self.fig = ax_theta.figure

        # Buffers de histórico (usados em streaming passo-a-passo)
        self._buf_t: list[float] = []
        self._buf_theta: list[float] = []
        self._buf_theta_ref: list[float] = []
        self._buf_tc_sol: list[float] = []
        self._buf_tc_apl: list[float] = []
        self._buf_sat: list[bool] = []
        self._buf_t_pert: list[float] = []

        self._ultimo_resultado: ResultadoRequisitos | None = None
        self._cache_status: list[StatusRequisito | None] = [None] * 5
        self._cache_banner: tuple[StatusRequisito | None, int, int] = (None, -1, -1)
        self._cache_sat_alerta: str | None = None

        # Artistas estáticos e dinâmicos criados uma única vez
        self.ax_zoom_torque: Axes | None = None
        self._zoom_tc_apl = None
        self._zoom_tc_sol = None
        self._zoom_tc_sat = None
        self._zoom_ponto_tc = None

        self._configurar_grafico_theta()
        self._configurar_grafico_torque()
        self._configurar_retangulo_requisitos()

        self._artistas_dinamicos: list[Artist] = [
            self._linha_theta,
            self._pontos_tr,
            self._ponto_theta,
            self._linha_tpert,
            self._linha_tc_apl,
            self._linha_tc_sol,
            self._linha_tc_sat,
            self._pontos_tc_sat,
            self._ponto_tc,
            self._badge_sat_caixa,
            self._badge_sat_texto,
            *self._textos_medido,
            *self._badges_caixa,
            *self._badges_texto,
            self._banner_caixa,
            self._banner_texto,
            self._texto_rodape,
        ]
        if self.ax_zoom_torque is not None:
            assert self._zoom_tc_apl is not None
            assert self._zoom_tc_sol is not None
            assert self._zoom_tc_sat is not None
            assert self._zoom_ponto_tc is not None
            self._artistas_dinamicos.extend(
                [self._zoom_tc_apl, self._zoom_tc_sol, self._zoom_tc_sat, self._zoom_ponto_tc]
            )
        self.limpar()

    # ------------------------------------------------------------------
    # Configuração estática + criação única dos artistas dinâmicos
    # ------------------------------------------------------------------
    def _configurar_grafico_theta(self) -> None:
        ax = self.ax_theta
        ax.set_facecolor(COR_FUNDO_EIXO)
        ax.set_title(
            "Gráfico 1 — Variável Controlada: Ângulo de Pitch θ(t)",
            fontsize=11.8,
            fontweight="bold",
            color=COR_TEXTO_PRIMARIO,
            loc="left",
            pad=8,
        )

        tol_2 = FAIXA_ACOMODACAO_PCT * abs(self.theta_ref_deg)
        lim_mp = self.theta_ref_deg * (1.0 + REQ_SOBRESSINAL_MAX_PCT / 100.0)

        # Estáticos
        ax.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color=COR_ZONA_PERT, alpha=0.09, zorder=0)
        ax.axhspan(
            self.theta_ref_deg - tol_2,
            self.theta_ref_deg + tol_2,
            color=COR_FAIXA_2PCT,
            alpha=0.18,
            zorder=1,
            label=(
                f"Faixa de acomodação ±2% "
                f"({fmt_br(self.theta_ref_deg - tol_2, 1)}° a {fmt_br(self.theta_ref_deg + tol_2, 1)}°)"
            ),
        )
        ax.axhline(
            self.theta_ref_deg,
            color=COR_REFERENCIA,
            linestyle="--",
            linewidth=1.4,
            zorder=2,
            label=f"Referência θ_ref = {fmt_br(self.theta_ref_deg, 1)}°",
        )
        ax.axhline(
            lim_mp,
            color=COR_SOBRESSINAL,
            linestyle=":",
            linewidth=1.5,
            zorder=2,
            label=f"Limite de sobressinal (+{fmt_br(REQ_SOBRESSINAL_MAX_PCT, 0)}% = {fmt_br(lim_mp, 1)}°)",
        )
        ax.axvline(
            TEMPO_PERTURBACAO_S,
            color=COR_PERTURBACAO,
            linestyle="-.",
            linewidth=1.5,
            zorder=2,
        )

        # Marcas discretas de 10% e 90% para leitura visual de t_r
        for nivel_pct, nivel_deg in [
            (10, 0.10 * self.theta_ref_deg),
            (90, 0.90 * self.theta_ref_deg),
        ]:
            ax.plot(
                [0.0, 0.85],
                [nivel_deg, nivel_deg],
                color=COR_MARCAS_TR,
                linestyle=":",
                linewidth=1.0,
                alpha=0.75,
                zorder=2,
            )
            ax.text(
                0.90,
                nivel_deg,
                f"{nivel_pct}% ({fmt_br(nivel_deg, 0)}°)",
                fontsize=8.4,
                color=COR_MARCAS_TR,
                va="center",
                ha="left",
                zorder=3,
            )

        # Rótulo fixo da perturbação (coordenadas relativas ao eixo para funcionar em qualquer ylim)
        ax.text(
            0.70,
            0.925,
            f"Perturbação: +{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m (t ≥ {fmt_br(TEMPO_PERTURBACAO_S, 0)} s)",
            transform=ax.transAxes,
            fontsize=9.2,
            fontweight="bold",
            color="#C2410C",
            ha="center",
            va="center",
            bbox=dict(
                boxstyle="round,pad=0.28",
                facecolor="#FFF7ED",
                edgecolor="#FDBA74",
                linewidth=1.0,
            ),
            zorder=3,
        )

        # Dinâmicos
        (self._linha_theta,) = ax.plot(
            [],
            [],
            color=COR_THETA,
            linewidth=2.4,
            zorder=4,
            label="Ângulo de pitch θ(t)",
        )
        (self._pontos_tr,) = ax.plot(
            [],
            [],
            linestyle="None",
            marker="o",
            markersize=5.6,
            markerfacecolor="#FFFFFF",
            markeredgecolor=COR_THETA,
            markeredgewidth=1.5,
            zorder=5,
        )
        (self._ponto_theta,) = ax.plot(
            [],
            [],
            linestyle="None",
            marker="o",
            markersize=7.6,
            markerfacecolor=COR_THETA,
            markeredgecolor="#FFFFFF",
            markeredgewidth=1.5,
            zorder=6,
        )

        ax.set_xlim(0.0, TEMPO_TOTAL_S)
        ax.set_ylim(*self.ylim_theta)
        y_min, y_max = self.ylim_theta
        passo_y = 2.0 if (y_max - y_min) <= 18.0 else 4.0
        ticks_y = np.arange(math.ceil(y_min / passo_y) * passo_y, y_max + 0.01, passo_y)
        ax.set_yticks(ticks_y)
        ax.set_ylabel("Ângulo de Pitch θ [°]", fontsize=11.5, fontweight="bold", color=COR_TEXTO_PRIMARIO)
        ax.tick_params(axis="both", labelsize=10.2)
        plt.setp(ax.get_xticklabels(), visible=False)
        ax.grid(True, linestyle=":", color=COR_GRADE, linewidth=0.9, alpha=0.8)
        ax.legend(
            loc="lower right",
            fontsize=8.6,
            frameon=True,
            facecolor="#FFFFFF",
            edgecolor=COR_BORDA,
            framealpha=0.95,
            borderpad=0.45,
        )

    def _configurar_grafico_torque(self) -> None:
        ax = self.ax_torque
        ax.set_facecolor(COR_FUNDO_EIXO)
        ax.set_title(
            "Gráfico 2 — Variável Manipulada: Torque de Controle Tc(t)",
            fontsize=11.8,
            fontweight="bold",
            color=COR_TEXTO_PRIMARIO,
            loc="left",
            pad=8,
        )

        y_min, y_max = self.ylim_torque

        # Estáticos
        ax.axhspan(TORQUE_MAX_HOVER_NM, y_max, color=COR_ZONA_SAT, alpha=0.14, zorder=1)
        ax.axhspan(y_min, TORQUE_MIN_HOVER_NM, color=COR_ZONA_SAT, alpha=0.14, zorder=1)
        ax.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color=COR_ZONA_PERT, alpha=0.09, zorder=0)
        ax.axhline(0.0, color="#94A3B8", linewidth=0.9, alpha=0.8, zorder=1)

        ax.axhline(
            TORQUE_MAX_HOVER_NM,
            color=COR_SATURACAO,
            linestyle="--",
            linewidth=1.6,
            zorder=2,
            label=f"Saturação (±{fmt_br(TORQUE_MAX_HOVER_NM, 3)} N·m)",
        )
        ax.axhline(
            TORQUE_MIN_HOVER_NM,
            color=COR_SATURACAO,
            linestyle="--",
            linewidth=1.6,
            zorder=2,
        )
        ax.axvline(
            TEMPO_PERTURBACAO_S,
            color=COR_PERTURBACAO,
            linestyle="-.",
            linewidth=1.5,
            zorder=2,
        )

        ax.text(
            9.85,
            min(y_max - 0.25, TORQUE_MAX_HOVER_NM + 0.27),
            f"Saturação superior (+{fmt_br(TORQUE_MAX_HOVER_NM, 3)} N·m)",
            fontsize=8.6,
            fontweight="bold",
            color="#B91C1C",
            ha="right",
            va="center",
            zorder=3,
        )
        ax.text(
            9.85,
            max(y_min + 0.25, TORQUE_MIN_HOVER_NM - 0.28),
            f"Saturação inferior (−{fmt_br(TORQUE_MAX_HOVER_NM, 3)} N·m)",
            fontsize=8.6,
            fontweight="bold",
            color="#B91C1C",
            ha="right",
            va="center",
            zorder=3,
        )

        # Dinâmicos
        (self._linha_tpert,) = ax.plot(
            [],
            [],
            color=COR_PERTURBACAO,
            linestyle="--",
            linewidth=1.3,
            alpha=0.85,
            zorder=3,
            label=f"Perturbação T_pert (+{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m)",
        )
        (self._linha_tc_apl,) = ax.plot(
            [],
            [],
            color=COR_TC_APLICADO,
            linewidth=2.3,
            zorder=4,
            label="Tc aplicado (após saturação)",
        )
        (self._linha_tc_sol,) = ax.plot(
            [],
            [],
            color=COR_TC_SOLICITADO,
            linestyle=":",
            linewidth=1.9,
            alpha=0.90,
            zorder=5,
            label="Tc solicitado (controlador)",
        )
        (self._linha_tc_sat,) = ax.plot(
            [],
            [],
            color=COR_SATURACAO,
            linewidth=3.4,
            solid_capstyle="round",
            zorder=6,
            label="Trecho saturado",
        )
        # Marcador auxiliar apenas para saturações pontuais de 1 amostra (ex.: kick em t=0)
        (self._pontos_tc_sat,) = ax.plot(
            [],
            [],
            linestyle="None",
            marker="o",
            markersize=5.6,
            markerfacecolor=COR_SATURACAO,
            markeredgecolor="#FFFFFF",
            markeredgewidth=1.0,
            zorder=6,
        )
        (self._ponto_tc,) = ax.plot(
            [],
            [],
            linestyle="None",
            marker="o",
            markersize=7.6,
            markerfacecolor=COR_TC_APLICADO,
            markeredgecolor="#FFFFFF",
            markeredgewidth=1.5,
            zorder=7,
        )

        # Badge dinâmico de alerta de saturação (Seção 3.2) em coordenadas do eixo
        # Posicionado no quadrante inferior direito (livre da legenda e do zoom opcional)
        badge_x, badge_y = (0.642, 0.195) if self._zoom_saturacao_s is not None else (0.455, 0.725)
        badge_w, badge_h = (0.335, 0.095) if self._zoom_saturacao_s is not None else (0.33, 0.088)
        self._badge_sat_caixa = FancyBboxPatch(
            (badge_x, badge_y),
            badge_w,
            badge_h,
            transform=ax.transAxes,
            boxstyle="round,pad=0.010,rounding_size=0.022",
            facecolor=COR_FAIL_BG,
            edgecolor=COR_FAIL_BD,
            linewidth=1.4,
            zorder=8,
            visible=False,
        )
        ax.add_patch(self._badge_sat_caixa)
        self._badge_sat_texto = ax.text(
            badge_x + badge_w / 2.0,
            badge_y + badge_h / 2.0,
            "⚠ SATURAÇÃO ATIVA",
            transform=ax.transAxes,
            color=COR_FAIL_FG,
            fontsize=8.3 if self._zoom_saturacao_s is not None else 8.6,
            fontweight="bold",
            ha="center",
            va="center",
            zorder=9,
            visible=False,
        )

        # Inset opcional de zoom nos primeiros ms para evidenciar o grampeamento Tc_sol vs Tc_apl
        if self._zoom_saturacao_s is not None:
            t_zoom_ms = self._zoom_saturacao_s * 1000.0
            zy_min, zy_max = self._ylim_zoom_torque
            axz = ax.inset_axes([0.48, 0.625, 0.485, 0.225])
            axz.set_facecolor("#FFFFFF")
            axz.set_title(
                f"Zoom saturação inicial (0–{fmt_br(t_zoom_ms, 0)} ms): Tc_sol vs Tc_apl",
                fontsize=7.8,
                fontweight="bold",
                color=COR_TEXTO_PRIMARIO,
                pad=2.5,
            )
            axz.axhspan(TORQUE_MAX_HOVER_NM, zy_max, color=COR_ZONA_SAT, alpha=0.14, zorder=1)
            if zy_min < TORQUE_MIN_HOVER_NM:
                axz.axhspan(zy_min, TORQUE_MIN_HOVER_NM, color=COR_ZONA_SAT, alpha=0.14, zorder=1)
                axz.axhline(TORQUE_MIN_HOVER_NM, color=COR_SATURACAO, linestyle="--", linewidth=1.2, zorder=2)
            axz.axhline(0.0, color="#94A3B8", linewidth=0.8, alpha=0.8, zorder=1)
            axz.axhline(TORQUE_MAX_HOVER_NM, color=COR_SATURACAO, linestyle="--", linewidth=1.2, zorder=2)

            (self._zoom_tc_apl,) = axz.plot([], [], color=COR_TC_APLICADO, linewidth=2.0, zorder=4)
            (self._zoom_tc_sol,) = axz.plot(
                [], [], color=COR_TC_SOLICITADO, linestyle=":", linewidth=1.8, alpha=0.95, zorder=5
            )
            (self._zoom_tc_sat,) = axz.plot(
                [], [], color=COR_SATURACAO, linewidth=3.2, solid_capstyle="round", zorder=6
            )
            (self._zoom_ponto_tc,) = axz.plot(
                [],
                [],
                linestyle="None",
                marker="o",
                markersize=5.2,
                markerfacecolor=COR_TC_APLICADO,
                markeredgecolor="#FFFFFF",
                markeredgewidth=1.0,
                zorder=7,
            )

            axz.set_xlim(0.0, t_zoom_ms)
            axz.set_ylim(zy_min, zy_max)
            axz.set_xlabel("t [ms]", fontsize=7.6, color=COR_TEXTO_SECUNDARIO, labelpad=1)
            axz.set_ylabel("Tc [N·m]", fontsize=7.6, color=COR_TEXTO_SECUNDARIO, labelpad=2)
            axz.tick_params(axis="both", labelsize=7.4, pad=2)
            axz.grid(True, linestyle=":", color=COR_GRADE, linewidth=0.7, alpha=0.8)
            for spine in axz.spines.values():
                spine.set_edgecolor("#94A3B8")
                spine.set_linewidth(1.0)
            self.ax_zoom_torque = axz

        ax.set_xlim(0.0, TEMPO_TOTAL_S)
        ax.set_xticks(np.arange(0, int(TEMPO_TOTAL_S) + 1, 1))
        ax.set_ylim(*self.ylim_torque)
        ax.set_yticks([-3, -2, -1, 0, 1, 2, 3])
        ax.set_xlabel("Tempo t [s]", fontsize=11.5, fontweight="bold", color=COR_TEXTO_PRIMARIO)
        ax.set_ylabel("Torque de Controle Tc [N·m]", fontsize=11.5, fontweight="bold", color=COR_TEXTO_PRIMARIO)
        ax.tick_params(axis="both", labelsize=10.2)
        ax.grid(True, linestyle=":", color=COR_GRADE, linewidth=0.9, alpha=0.8)
        ax.legend(
            loc="lower left",
            bbox_to_anchor=(0.012, 0.125),
            ncol=2,
            fontsize=8.1,
            frameon=True,
            facecolor="#FFFFFF",
            edgecolor=COR_BORDA,
            framealpha=0.96,
            columnspacing=0.9,
            handlelength=1.7,
            borderpad=0.4,
        )

    def _configurar_retangulo_requisitos(self) -> None:
        ax = self.ax_requisitos
        ax.set_xlim(0.0, 1.0)
        ax.set_ylim(0.0, 1.0)
        ax.axis("off")

        # Cartão externo e cabeçalho escuro (estáticos)
        ax.add_patch(
            FancyBboxPatch(
                (0.015, 0.01),
                0.97,
                0.98,
                boxstyle="round,pad=0.01,rounding_size=0.025",
                facecolor="#FFFFFF",
                edgecolor="#94A3B8",
                linewidth=1.5,
                zorder=1,
            )
        )
        ax.add_patch(
            FancyBboxPatch(
                (0.015, 0.885),
                0.97,
                0.105,
                boxstyle="round,pad=0.01,rounding_size=0.025",
                facecolor="#0F172A",
                edgecolor="#0F172A",
                linewidth=1.0,
                zorder=2,
            )
        )
        ax.text(
            0.50,
            0.952,
            "REQUISITOS DE DESEMPENHO",
            fontsize=11.4,
            fontweight="bold",
            color="#FFFFFF",
            ha="center",
            va="center",
            zorder=3,
        )
        ax.text(
            0.50,
            0.910,
            "Avaliação Automática (PASS / FAIL)",
            fontsize=9.1,
            color="#CBD5E1",
            ha="center",
            va="center",
            zorder=3,
        )

        # Definição fixa das 5 linhas (Seção 4.1)
        definicoes = [
            ("1. Tempo de subida (10–90%)", f"Limite: ≤ {fmt_br(REQ_TEMPO_SUBIDA_MAX_S, 2)} s"),
            ("2. Tempo de acomodação (±2%)", f"Limite: ≤ {fmt_br(REQ_TEMPO_ACOMODACAO_MAX_S, 2)} s"),
            ("3. Máximo sobressinal", f"Limite: ≤ {fmt_br(REQ_SOBRESSINAL_MAX_PCT, 1)} %"),
            ("4. Erro em regime permanente", f"Limite: ≤ {fmt_br(REQ_ERRO_REGIME_MAX_DEG, 2)} °"),
            (
                "5. Recuperação (pert. t ≥ 4 s)",
                f"Limite: ≤ {fmt_br(REQ_TEMPO_RECUPERACAO_MAX_S, 2)} s (e_f ≤ {fmt_br(REQ_ERRO_REGIME_MAX_DEG, 2)}°)",
            ),
        ]

        y_topo = 0.752
        passo_y = 0.123
        altura_linha = 0.104

        self._textos_medido: list[Text] = []
        self._badges_caixa: list[FancyBboxPatch] = []
        self._badges_texto: list[Text] = []

        for idx, (titulo, limite) in enumerate(definicoes):
            y0 = y_topo - idx * passo_y
            ax.add_patch(
                FancyBboxPatch(
                    (0.048, y0),
                    0.904,
                    altura_linha,
                    boxstyle="round,pad=0.008,rounding_size=0.018",
                    facecolor="#F8FAFC",
                    edgecolor="#E2E8F0",
                    linewidth=1.1,
                    zorder=2,
                )
            )
            ax.text(
                0.072,
                y0 + 0.081,
                titulo,
                fontsize=9.9,
                fontweight="bold",
                color=COR_TEXTO_PRIMARIO,
                ha="left",
                va="center",
                zorder=3,
            )
            ax.text(
                0.072,
                y0 + 0.045,
                limite,
                fontsize=8.5,
                color=COR_TEXTO_SECUNDARIO,
                ha="left",
                va="center",
                zorder=3,
            )
            txt_med = ax.text(
                0.072,
                y0 + 0.016,
                "Medido: —",
                fontsize=9.0,
                fontweight="bold",
                color="#1E293B",
                ha="left",
                va="center",
                zorder=3,
            )
            self._textos_medido.append(txt_med)

            lbl_w, bg_w, fg_w, bd_w = ESTILO_STATUS[StatusRequisito.AGUARDANDO]
            caixa_b, txt_b = desenhar_badge(
                ax,
                x=0.700,
                y=y0 + 0.013,
                largura=0.230,
                altura=0.044,
                texto=lbl_w,
                bg=bg_w,
                fg=fg_w,
                bd=bd_w,
                fontsize=8.8,
            )
            self._badges_caixa.append(caixa_b)
            self._badges_texto.append(txt_b)

        # Banner de veredito geral (dinâmico)
        self._banner_caixa, self._banner_texto = desenhar_badge(
            ax,
            x=0.048,
            y=0.180,
            largura=0.904,
            altura=0.052,
            texto="… AVALIANDO SIMULAÇÃO (0/5)",
            bg=COR_WAIT_BG,
            fg=COR_WAIT_FG,
            bd=COR_WAIT_BD,
            fontsize=9.2,
        )

        # Legenda estática dos 3 estados visuais
        ax.text(
            0.50,
            0.145,
            "Estados visuais durante a simulação:",
            fontsize=8.4,
            fontweight="bold",
            color=COR_TEXTO_SECUNDARIO,
            ha="center",
            va="center",
            zorder=3,
        )
        desenhar_badge(ax, 0.055, 0.090, 0.255, 0.036, "✔ PASS", COR_PASS_BG, COR_PASS_FG, COR_PASS_BD, 8.4)
        desenhar_badge(ax, 0.352, 0.090, 0.255, 0.036, "✘ FAIL", COR_FAIL_BG, COR_FAIL_FG, COR_FAIL_BD, 8.4)
        desenhar_badge(ax, 0.650, 0.090, 0.295, 0.036, "… AGUARD.", COR_WAIT_BG, COR_WAIT_FG, COR_WAIT_BD, 8.4)

        # Rodapé técnico dinâmico (tempo atual, margem de fase e pico |Tc|)
        self._texto_rodape = ax.text(
            0.50,
            0.044,
            "",
            fontsize=8.0,
            color=COR_TEXTO_SECUNDARIO,
            ha="center",
            va="center",
            linespacing=1.35,
            zorder=3,
        )

    # ------------------------------------------------------------------
    # API pública de atualização e integração com FuncAnimation
    # ------------------------------------------------------------------
    @property
    def ultimo_resultado(self) -> ResultadoRequisitos | None:
        """Último `ResultadoRequisitos` calculado."""
        return self._ultimo_resultado

    def artistas_dinamicos(self) -> list[Artist]:
        """Lista de artistas dinâmicos (útil para `FuncAnimation(..., blit=True)`)."""
        return list(self._artistas_dinamicos)

    def definir_metadados_controlador(
        self,
        *,
        margem_fase_deg: float | None = None,
        nota_rodape: str | None = None,
    ) -> None:
        """Atualiza metadados estáticos exibidos no rodapé técnico do retângulo."""
        if margem_fase_deg is not None:
            self._margem_fase_deg = float(margem_fase_deg)
        if nota_rodape is not None:
            self._nota_rodape = nota_rodape

    def limpar(self) -> list[Artist]:
        """Reinicia buffers e artistas dinâmicos ao estado inicial (use como `init_func`)."""
        self._buf_t.clear()
        self._buf_theta.clear()
        self._buf_theta_ref.clear()
        self._buf_tc_sol.clear()
        self._buf_tc_apl.clear()
        self._buf_sat.clear()
        self._buf_t_pert.clear()
        self._ultimo_resultado = None
        self._cache_status = [None] * 5
        self._cache_banner = (None, -1, -1)
        self._cache_sat_alerta = None

        self._linha_theta.set_data([], [])
        self._pontos_tr.set_data([], [])
        self._ponto_theta.set_data([], [])

        self._linha_tpert.set_data([], [])
        self._linha_tc_apl.set_data([], [])
        self._linha_tc_sol.set_data([], [])
        self._linha_tc_sat.set_data([], [])
        self._pontos_tc_sat.set_data([], [])
        self._ponto_tc.set_data([], [])
        self._ponto_tc.set_markerfacecolor(COR_TC_APLICADO)

        if self.ax_zoom_torque is not None:
            assert self._zoom_tc_apl is not None
            assert self._zoom_tc_sol is not None
            assert self._zoom_tc_sat is not None
            assert self._zoom_ponto_tc is not None
            self._zoom_tc_apl.set_data([], [])
            self._zoom_tc_sol.set_data([], [])
            self._zoom_tc_sat.set_data([], [])
            self._zoom_ponto_tc.set_data([], [])
            self._zoom_ponto_tc.set_markerfacecolor(COR_TC_APLICADO)

        self._badge_sat_caixa.set_visible(False)
        self._badge_sat_texto.set_visible(False)

        for idx in range(5):
            self._textos_medido[idx].set_text("Medido: —")
            self._aplicar_estilo_badge(idx, StatusRequisito.AGUARDANDO)

        self._atualizar_banner(StatusRequisito.AGUARDANDO, 0, 0)
        self._atualizar_rodape(t_atual=0.0, pico_tc_sol=0.0, houve_sat=False, duracao_sat_ms=0.0)
        return self._artistas_dinamicos

    def registrar_passo(self, estado: EstadoSimulacao | Mapping[str, Any] | Any) -> None:
        """Acumula um passo (`EstadoDrone` de `modelo.py` ou contrato 6.2) sem redesenhar."""
        amostra = _extrair_estado(estado)
        self._buf_t.append(amostra.t)
        self._buf_theta.append(amostra.theta)
        self._buf_theta_ref.append(amostra.theta_ref)
        self._buf_tc_sol.append(amostra.tc_solicitado)
        self._buf_tc_apl.append(amostra.tc_aplicado)
        self._buf_sat.append(amostra.saturado)
        self._buf_t_pert.append(amostra.t_pert)

    def atualizar(self, estado: EstadoSimulacao | Mapping[str, Any] | Any) -> list[Artist]:
        """Recebe um estado do instante atual (`EstadoDrone` ou contrato 6.2), atualiza tudo e retorna artistas."""
        self.registrar_passo(estado)
        return self.renderizar()

    def atualizar_lote(
        self,
        estados: Sequence[EstadoSimulacao | Mapping[str, Any] | Any],
    ) -> list[Artist]:
        """Acumula vários subpassos (`EstadoDrone` ou contrato 6.2) e renderiza uma única vez."""
        for estado in estados:
            self.registrar_passo(estado)
        return self.renderizar()

    def definir_historico_backend(
        self,
        estados: Sequence[Any],
    ) -> list[Artist]:
        """Atualiza o painel diretamente a partir de uma sequência de `EstadoDrone` (`sim.historico`)."""
        return self.definir_trajetoria(trajetoria_do_backend(estados))

    def definir_trajetoria(
        self,
        traj: TrajetoriaPainel,
        indice_fim: int | None = None,
    ) -> list[Artist]:
        """Atualiza o painel a partir de uma `TrajetoriaPainel` pré-convertida (ideal p/ `FuncAnimation`)."""
        return self.definir_historico(**traj.fatia(indice_fim))

    def renderizar(self) -> list[Artist]:
        """Atualiza todos os artistas dinâmicos a partir do buffer interno acumulado."""
        if not self._buf_t:
            return self._artistas_dinamicos
        return self.definir_historico(
            t=np.asarray(self._buf_t, dtype=float),
            theta=np.asarray(self._buf_theta, dtype=float),
            theta_ref=np.asarray(self._buf_theta_ref, dtype=float),
            tc_solicitado=np.asarray(self._buf_tc_sol, dtype=float),
            tc_aplicado=np.asarray(self._buf_tc_apl, dtype=float),
            saturado=np.asarray(self._buf_sat, dtype=bool),
            t_pert=np.asarray(self._buf_t_pert, dtype=float),
        )

    def definir_historico(
        self,
        t: np.ndarray,
        theta: np.ndarray,
        theta_ref: np.ndarray,
        tc_solicitado: np.ndarray,
        tc_aplicado: np.ndarray,
        saturado: np.ndarray,
        t_pert: np.ndarray,
    ) -> list[Artist]:
        """Atualiza todos os artistas diretamente a partir de arrays (modo pré-simulado rápido)."""
        t_arr = np.asarray(t, dtype=float)
        if len(t_arr) == 0:
            return self.limpar()

        th_arr = np.asarray(theta, dtype=float)
        ref_arr = np.asarray(theta_ref, dtype=float)
        tc_sol_arr = np.asarray(tc_solicitado, dtype=float)
        tc_apl_arr = np.asarray(tc_aplicado, dtype=float)
        sat_arr = np.asarray(saturado, dtype=bool)
        pert_arr = np.asarray(t_pert, dtype=float)

        ref_atual = float(ref_arr[-1]) if len(ref_arr) > 0 else self.theta_ref_deg

        # 1) Avaliar requisitos no histórico parcial atual
        res = avaliar_requisitos(t_arr, th_arr, theta_ref_deg=ref_atual)
        self._ultimo_resultado = res

        # 2) Atualizar Gráfico 1 (θ)
        self._linha_theta.set_data(t_arr, th_arr)
        self._ponto_theta.set_data([t_arr[-1]], [th_arr[-1]])

        xs_tr: list[float] = []
        ys_tr: list[float] = []
        if res.t_10 is not None:
            xs_tr.append(res.t_10)
            ys_tr.append(0.10 * ref_atual)
        if res.t_90 is not None:
            xs_tr.append(res.t_90)
            ys_tr.append(0.90 * ref_atual)
        self._pontos_tr.set_data(xs_tr, ys_tr)

        # 3) Atualizar Gráfico 2 (Tc + saturação + T_pert)
        self._linha_tpert.set_data(t_arr, pert_arr)
        self._linha_tc_apl.set_data(t_arr, tc_apl_arr)
        self._linha_tc_sol.set_data(t_arr, tc_sol_arr)

        houve_sat = bool(np.any(sat_arr))
        sat_ativa = bool(sat_arr[-1])
        if houve_sat:
            tc_sat = np.where(sat_arr, tc_apl_arr, np.nan)
            self._linha_tc_sat.set_data(t_arr, tc_sat)
            # Saturações isoladas (1 única amostra sem vizinho saturado) não formam segmento de linha
            n_pts = len(sat_arr)
            if n_pts == 1:
                isolados = sat_arr
            else:
                viz_esq = np.concatenate(([False], sat_arr[:-1]))
                viz_dir = np.concatenate((sat_arr[1:], [False]))
                isolados = sat_arr & (~viz_esq) & (~viz_dir)
            if np.any(isolados):
                self._pontos_tc_sat.set_data(t_arr[isolados], tc_apl_arr[isolados])
            else:
                self._pontos_tc_sat.set_data([], [])
            if len(t_arr) >= 2:
                dts = np.diff(t_arr)
                duracao_sat_ms = float(np.sum(dts[sat_arr[:-1]])) * 1000.0
            else:
                duracao_sat_ms = 0.0
        else:
            self._linha_tc_sat.set_data([], [])
            self._pontos_tc_sat.set_data([], [])
            duracao_sat_ms = 0.0

        self._ponto_tc.set_data([t_arr[-1]], [tc_apl_arr[-1]])
        self._ponto_tc.set_markerfacecolor(COR_SATURACAO if sat_ativa else COR_TC_APLICADO)
        self._atualizar_alerta_saturacao(sat_ativa=sat_ativa, houve_sat=houve_sat)

        # 3b) Atualizar inset opcional de zoom de saturação
        if self.ax_zoom_torque is not None and self._zoom_saturacao_s is not None:
            assert self._zoom_tc_apl is not None
            assert self._zoom_tc_sol is not None
            assert self._zoom_tc_sat is not None
            assert self._zoom_ponto_tc is not None
            mask_z = t_arr <= self._zoom_saturacao_s + 1e-9
            t_z_ms = t_arr[mask_z] * 1000.0
            apl_z = tc_apl_arr[mask_z]
            sol_z = tc_sol_arr[mask_z]
            sat_z = sat_arr[mask_z]
            self._zoom_tc_apl.set_data(t_z_ms, apl_z)
            self._zoom_tc_sol.set_data(t_z_ms, sol_z)
            if np.any(sat_z):
                self._zoom_tc_sat.set_data(t_z_ms, np.where(sat_z, apl_z, np.nan))
            else:
                self._zoom_tc_sat.set_data([], [])
            if len(t_z_ms) > 0 and t_arr[-1] <= self._zoom_saturacao_s + 1e-9:
                self._zoom_ponto_tc.set_data([t_z_ms[-1]], [apl_z[-1]])
                self._zoom_ponto_tc.set_markerfacecolor(COR_SATURACAO if sat_ativa else COR_TC_APLICADO)
            else:
                self._zoom_ponto_tc.set_data([], [])

        # 4) Atualizar Retângulo de Requisitos
        self._atualizar_retangulo(res, float(np.max(np.abs(tc_sol_arr))), houve_sat, duracao_sat_ms)

        return self._artistas_dinamicos

    # ------------------------------------------------------------------
    # Atualizadores internos (com cache para evitar redesenhos supérfluos)
    # ------------------------------------------------------------------
    def _atualizar_alerta_saturacao(self, *, sat_ativa: bool, houve_sat: bool) -> None:
        estado_alerta = "ativa" if sat_ativa else ("detectada" if houve_sat else "oculto")
        if estado_alerta == self._cache_sat_alerta:
            return
        self._cache_sat_alerta = estado_alerta

        if estado_alerta == "oculto":
            self._badge_sat_caixa.set_visible(False)
            self._badge_sat_texto.set_visible(False)
        elif estado_alerta == "ativa":
            self._badge_sat_caixa.set_facecolor(COR_FAIL_BG)
            self._badge_sat_caixa.set_edgecolor(COR_FAIL_BD)
            self._badge_sat_caixa.set_visible(True)
            self._badge_sat_texto.set_text("⚠ SATURAÇÃO ATIVA")
            self._badge_sat_texto.set_color(COR_FAIL_FG)
            self._badge_sat_texto.set_visible(True)
        else:
            self._badge_sat_caixa.set_facecolor("#FFF7ED")
            self._badge_sat_caixa.set_edgecolor("#EA580C")
            self._badge_sat_caixa.set_visible(True)
            self._badge_sat_texto.set_text("⚠ SATURAÇÃO REGISTRADA")
            self._badge_sat_texto.set_color("#C2410C")
            self._badge_sat_texto.set_visible(True)

    def _aplicar_estilo_badge(self, idx: int, status: StatusRequisito) -> None:
        if self._cache_status[idx] is status:
            return
        self._cache_status[idx] = status
        texto, bg, fg, bd = ESTILO_STATUS[status]
        self._badges_caixa[idx].set_facecolor(bg)
        self._badges_caixa[idx].set_edgecolor(bd)
        self._badges_texto[idx].set_text(texto)
        self._badges_texto[idx].set_color(fg)

    def _atualizar_banner(
        self,
        status_geral: StatusRequisito,
        aprovados: int,
        aguardando: int,
    ) -> None:
        chave = (status_geral, aprovados, aguardando)
        if chave == self._cache_banner:
            return
        self._cache_banner = chave

        if status_geral is StatusRequisito.PASS:
            txt = f"✔ TODOS OS REQUISITOS ATENDIDOS ({aprovados}/5)"
            bg, fg, bd = COR_PASS_BG, COR_PASS_FG, COR_PASS_BD
        elif status_geral is StatusRequisito.FAIL:
            if aguardando > 0:
                txt = f"✘ REQUISITO VIOLADO ({aprovados}/5 PASS)"
            else:
                txt = f"✘ REQUISITOS PENDENTES ({aprovados}/5)"
            bg, fg, bd = COR_FAIL_BG, COR_FAIL_FG, COR_FAIL_BD
        else:
            txt = f"… AVALIANDO SIMULAÇÃO ({aprovados}/5)"
            bg, fg, bd = COR_WAIT_BG, COR_WAIT_FG, COR_WAIT_BD

        self._banner_caixa.set_facecolor(bg)
        self._banner_caixa.set_edgecolor(bd)
        self._banner_texto.set_text(txt)
        self._banner_texto.set_color(fg)

    def _atualizar_rodape(
        self,
        *,
        t_atual: float,
        pico_tc_sol: float,
        houve_sat: bool,
        duracao_sat_ms: float = 0.0,
    ) -> None:
        partes_l1: list[str] = []
        if self._margem_fase_deg is not None:
            partes_l1.append(
                f"MF: {fmt_br(self._margem_fase_deg, 1)}° (≥ {fmt_br(REQ_MARGEM_FASE_MIN_DEG, 0)}°)"
            )
        if houve_sat and duracao_sat_ms > 0.0:
            sat_tag = f" [SAT {fmt_br(duracao_sat_ms, 1)} ms]"
        elif houve_sat:
            sat_tag = " [SAT]"
        else:
            sat_tag = ""
        partes_l1.append(f"Pico |Tc_sol|: {fmt_br(pico_tc_sol, 2)} N·m{sat_tag}")
        linha1 = "  |  ".join(partes_l1)

        if self._nota_rodape:
            linha2 = f"t = {fmt_br(t_atual, 2)} s / {fmt_br(TEMPO_TOTAL_S, 0)} s  |  {self._nota_rodape}"
        else:
            linha2 = f"Instante atual: t = {fmt_br(t_atual, 2)} s / {fmt_br(TEMPO_TOTAL_S, 0)} s"

        self._texto_rodape.set_text(f"{linha1}\n{linha2}")

    def _atualizar_retangulo(
        self,
        res: ResultadoRequisitos,
        pico_tc_sol: float,
        houve_sat: bool,
        duracao_sat_ms: float = 0.0,
    ) -> None:
        # 1. Tempo de subida
        if res.t_r is not None:
            txt_tr = f"Medido: {fmt_br(res.t_r, 2)} s"
        elif res.status_tr is StatusRequisito.FAIL:
            txt_tr = "Medido: N/A"
        else:
            txt_tr = "Medido: —"

        # 2. Tempo de acomodação
        if res.t_s is not None:
            txt_ts = f"Medido: {fmt_br(res.t_s, 2)} s"
        elif res.status_ts is StatusRequisito.FAIL:
            txt_ts = "Medido: N/A (fora ±2%)"
        else:
            txt_ts = "Medido: —"

        # 3. Máximo sobressinal
        if res.m_p_pct is not None:
            txt_mp = f"Medido: {fmt_br(res.m_p_pct, 1)} %"
        else:
            txt_mp = "Medido: —"

        # 4. Erro em regime permanente
        if res.e_ss_deg is not None:
            txt_ess = f"Medido: {fmt_br(res.e_ss_deg, 2)} °"
        elif res.status_ess is StatusRequisito.FAIL:
            txt_ess = "Medido: N/A"
        else:
            txt_ess = "Medido: —"

        # 5. Recuperação da perturbação
        if res.t_rec is not None and res.e_fim_deg is not None:
            txt_rec = f"Medido: {fmt_br(res.t_rec, 2)} s (e_f = {fmt_br(res.e_fim_deg, 2)}°)"
        elif res.e_fim_deg is not None and res.status_rec is StatusRequisito.FAIL:
            txt_rec = f"Medido: N/A (e_f = {fmt_br(res.e_fim_deg, 2)}°)"
        else:
            txt_rec = "Medido: —"

        textos = (txt_tr, txt_ts, txt_mp, txt_ess, txt_rec)
        for idx, (texto, status) in enumerate(zip(textos, res.statuses)):
            self._textos_medido[idx].set_text(texto)
            self._aplicar_estilo_badge(idx, status)

        self._atualizar_banner(res.status_geral, res.total_aprovados, res.total_aguardando)
        self._atualizar_rodape(
            t_atual=res.t_atual,
            pico_tc_sol=pico_tc_sol,
            houve_sat=houve_sat,
            duracao_sat_ms=duracao_sat_ms,
        )
