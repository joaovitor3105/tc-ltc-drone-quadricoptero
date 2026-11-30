"""Animação do quadricóptero e da perturbação de vento (Issue #11).

O palco acompanha o estado do backend (`EstadoDrone` de `simulador/modelo.py`)
ou o contrato da Seção 6.2 (`EstadoSimulacao`). Pode receber um eixo já criado
em `simulador/main.py` ou abrir a própria figura.

Cada chamada de `atualizar` só mexe nos artistas dinâmicos e devolve a lista,
no mesmo esquema de `PainelGraficos`, para o `FuncAnimation` do layout principal.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.artist import Artist
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import Circle, Ellipse, FancyArrowPatch, FancyBboxPatch, Polygon, Rectangle
from matplotlib.text import Text

from simulador.parametros import (
    BRACO_MOTOR_M,
    EMPUXO_MOTOR_HOVER_N,
    EMPUXO_MOTOR_MAX_N,
    TEMPO_PERTURBACAO_S,
    THETA_REF_DEG,
    TORQUE_PERTURBACAO_NM,
)

COR_FUNDO = "#F3F4F6"
COR_FUNDO_FIGURA = "#F8FAFC"
COR_TEXTO = "#0F172A"
COR_FD = "#166534"
COR_FT = "#0F766E"
COR_SAT = "#DC2626"
COR_VENTO = "#0E7490"
COR_FOLHA = "#84CC16"
COR_FOLHA_BORDA = "#3F6212"

# 10° de pitch real viram 18° na tela: é a inclinação em que o nariz fica
# legível no layout congelado. O número mostrado no instrumento continua o θ real.
GANHO_VISUAL_PITCH = 1.8
CENTRO_DRONE = (186.0, 54.0)
CENTRO_PISTA = (176.0, 30.0)


def fmt_br(valor: float, casas: int = 2) -> str:
    return f"{valor:.{casas}f}".replace(".", ",")


@dataclass(frozen=True)
class LeituraPalco:
    """Grandezas que o desenho precisa, já tiradas do estado do simulador."""

    t: float
    theta_deg: float
    theta_ref_deg: float
    fd_n: float
    ft_n: float
    saturado: bool
    vento_ativo: bool
    t_pert: float


def _ler(estado: Any, *nomes: str) -> Any:
    for nome in nomes:
        if isinstance(estado, Mapping) and nome in estado:
            return estado[nome]
        if hasattr(estado, nome):
            return getattr(estado, nome)
    return None


def leitura_do_estado(estado: Any) -> LeituraPalco:
    """Aceita `EstadoDrone` ou o contrato dos gráficos (`EstadoSimulacao`)."""
    t = float(_ler(estado, "t"))
    theta = float(_ler(estado, "theta_deg", "theta"))
    theta_ref = _ler(estado, "theta_ref_deg", "theta_ref")
    theta_ref_deg = THETA_REF_DEG if theta_ref is None else float(theta_ref)

    fd = _ler(estado, "empuxo_motor_diant_n")
    ft = _ler(estado, "empuxo_motor_tras_n")
    if fd is None or ft is None:
        tc = _ler(estado, "tc_efetivo_nm", "tc_aplicado")
        tc_val = 0.0 if tc is None else float(tc)
        fator = 1.0 / (4.0 * BRACO_MOTOR_M)
        fd = EMPUXO_MOTOR_HOVER_N + fator * tc_val
        ft = EMPUXO_MOTOR_HOVER_N - fator * tc_val

    t_pert = _ler(estado, "torque_perturbacao_nm", "t_pert")
    t_pert_val = 0.0 if t_pert is None else float(t_pert)
    vento = _ler(estado, "vento_ativo")
    if vento is None:
        vento = t >= TEMPO_PERTURBACAO_S - 1e-9 or abs(t_pert_val) > 1e-9

    saturado = bool(_ler(estado, "saturado"))
    return LeituraPalco(
        t=t,
        theta_deg=theta,
        theta_ref_deg=theta_ref_deg,
        fd_n=float(fd),
        ft_n=float(ft),
        saturado=saturado,
        vento_ativo=bool(vento),
        t_pert=t_pert_val,
    )


def _projetar(
    x: float,
    y: float,
    z: float,
    pitch_deg: float,
    ox: float,
    oy: float,
) -> tuple[float, float, float]:
    """Câmera em 3/4. O pitch inclina o drone; a pista continua no chão."""
    pitch = math.radians(pitch_deg)
    y1 = y * math.cos(pitch) - z * math.sin(pitch)
    z1 = y * math.sin(pitch) + z * math.cos(pitch)
    guinada = math.radians(-48.0)
    x2 = x * math.cos(guinada) - y1 * math.sin(guinada)
    y2 = x * math.sin(guinada) + y1 * math.cos(guinada)
    sx = ox + 2.35 * x2 + 0.22 * y2
    sy = oy + 2.05 * z1 + 0.38 * y2
    return sx, sy, y2


@dataclass
class _Peca:
    pontos: list[tuple[float, float, float]]
    estilo: dict[str, Any]
    tipo: str
    mais_perto: float = 0.0


def _montar_pecas(giro: float) -> list[_Peca]:
    """Geometria do quadricóptero no corpo do drone. `giro` gira as hélices."""
    pecas: list[_Peca] = []
    hx, hy = 4.6, 6.6
    zb, zt = 3.4, 8.8
    cantos = {"ne": (hx, hy), "no": (-hx, hy), "so": (-hx, -hy), "se": (hx, -hy)}

    def poligono(pontos: list[tuple[float, float, float]], mais_perto: float = 0.0, **estilo: Any) -> None:
        pecas.append(_Peca(pontos, estilo, "poly", mais_perto))

    def linha(pontos: list[tuple[float, float, float]]) -> None:
        pecas.append(_Peca(pontos, {"color": "#111827", "linewidth": 5.4}, "linha"))

    poligono(
        [(cantos["no"][0], cantos["no"][1], zt), (cantos["ne"][0], cantos["ne"][1], zt), (cantos["se"][0], cantos["se"][1], zt), (cantos["so"][0], cantos["so"][1], zt)],
        facecolor="#111827",
        edgecolor="#020617",
        linewidth=0.6,
    )
    poligono(
        [(cantos["no"][0], cantos["no"][1], zb), (cantos["ne"][0], cantos["ne"][1], zb), (cantos["ne"][0], cantos["ne"][1], zt), (cantos["no"][0], cantos["no"][1], zt)],
        facecolor="#334155",
        edgecolor="#020617",
        linewidth=0.5,
    )
    poligono(
        [(cantos["ne"][0], cantos["ne"][1], zb), (cantos["se"][0], cantos["se"][1], zb), (cantos["se"][0], cantos["se"][1], zt), (cantos["ne"][0], cantos["ne"][1], zt)],
        facecolor="#1E293B",
        edgecolor="#020617",
        linewidth=0.5,
    )
    poligono(
        [(cantos["so"][0], cantos["so"][1], zb), (cantos["no"][0], cantos["no"][1], zb), (cantos["no"][0], cantos["no"][1], zt), (cantos["so"][0], cantos["so"][1], zt)],
        facecolor="#0F172A",
        edgecolor="#020617",
        linewidth=0.5,
    )
    poligono(
        [(-2.4, -1.6, zt + 0.08), (2.4, -1.6, zt + 0.08), (2.4, 2.4, zt + 0.08), (-2.4, 2.4, zt + 0.08)],
        mais_perto=0.4,
        facecolor="#22C55E",
        edgecolor="none",
    )
    poligono(
        [(0.0, hy + 2.8, zt + 0.35), (-2.3, hy - 0.4, zt + 0.12), (2.3, hy - 0.4, zt + 0.12)],
        mais_perto=0.6,
        facecolor="#4ADE80",
        edgecolor="#166534",
        linewidth=0.4,
    )

    motores = ((12.0, 12.0, 20.0), (-12.0, 12.0, 70.0), (12.0, -12.0, 120.0), (-12.0, -12.0, 200.0))
    for mx, my, fase in motores:
        linha([(0.15, 0.0, 4.0), (mx, my, 4.2)])
        for angulo in np.linspace(0, 2 * math.pi, 12, endpoint=False):
            raio = 2.15
            x0 = mx + raio * math.cos(angulo)
            y0 = my + raio * math.sin(angulo)
            x1 = mx + raio * math.cos(angulo + 0.5)
            y1 = my + raio * math.sin(angulo + 0.5)
            poligono(
                [(x0, y0, 4.3), (x1, y1, 4.3), (x1, y1, 6.5), (x0, y0, 6.5)],
                facecolor="#166534",
                edgecolor="#14532D",
                linewidth=0.3,
            )
        tampa = [
            (mx + 2.3 * math.cos(a), my + 2.3 * math.sin(a), 6.55)
            for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)
        ]
        poligono(tampa, mais_perto=0.2, facecolor="#15803D", edgecolor="#BBF7D0", linewidth=1.0)
        for passo in range(3):
            base = math.radians(fase) + giro + passo * (2.0 * math.pi / 3.0)
            ponta = base + math.radians(16.0)
            poligono(
                [
                    (mx + 0.7 * math.cos(base), my + 0.7 * math.sin(base), 7.15),
                    (mx + 6.4 * math.cos(base), my + 6.4 * math.sin(base), 7.15),
                    (mx + 6.0 * math.cos(ponta), my + 6.0 * math.sin(ponta), 7.15),
                    (mx + 0.5 * math.cos(ponta), my + 0.5 * math.sin(ponta), 7.15),
                ],
                mais_perto=1.2,
                facecolor="#334155",
                edgecolor="#0F172A",
                linewidth=0.35,
                alpha=0.95,
            )
    return pecas


def _bezier(p0: tuple[float, float], p1: tuple[float, float], p2: tuple[float, float], n: int = 16) -> tuple[np.ndarray, np.ndarray]:
    t = np.linspace(0.0, 1.0, n)
    omt = 1.0 - t
    x = omt**2 * p0[0] + 2.0 * omt * t * p1[0] + t**2 * p2[0]
    y = omt**2 * p0[1] + 2.0 * omt * t * p1[1] + t**2 * p2[1]
    return x, y


class PalcoDrone:
    """Palco animado do drone, das setas de empuxo, do instrumento de pitch e do vento.

    Passe `ax` para encaixar no layout da issue #12. Sem eixo, a classe abre uma
    figura só com o palco, útil para o demo e para a apresentação.
    """

    def __init__(self, ax: Axes | None = None, *, figsize: tuple[float, float] = (10.2, 3.7), dpi: int = 120) -> None:
        if ax is None:
            self.fig: Figure = plt.figure(figsize=figsize, dpi=dpi, facecolor=COR_FUNDO_FIGURA)
            self.ax: Axes = self.fig.add_axes((0.01, 0.04, 0.98, 0.90))
            self._standalone = True
        else:
            self.ax = ax
            self.fig = ax.figure
            self._standalone = False

        self.ax.set_xlim(0, 322)
        self.ax.set_ylim(0, 108)
        self.ax.set_aspect("equal", adjustable="box")
        self.ax.axis("off")
        self.ax.add_patch(Rectangle((0, 0), 322, 108, facecolor=COR_FUNDO, edgecolor="none", zorder=0))
        self._desenhar_pista()
        self._pecas = _montar_pecas(0.0)
        self._artistas_drone: list[Artist] = []
        ox, oy = CENTRO_DRONE
        for peca in self._pecas:
            tela = [_projetar(x, y, z, 0.0, ox, oy) for x, y, z in peca.pontos]
            if peca.tipo == "linha":
                linha = self.ax.plot(
                    [tela[0][0], tela[1][0]],
                    [tela[0][1], tela[1][1]],
                    color=peca.estilo["color"],
                    lw=peca.estilo["linewidth"],
                    solid_capstyle="round",
                    zorder=4,
                )[0]
                self._artistas_drone.append(linha)
            else:
                poligono = Polygon([(p[0], p[1]) for p in tela], closed=True, zorder=5, **peca.estilo)
                self.ax.add_patch(poligono)
                self._artistas_drone.append(poligono)

        self._seta_fd = FancyArrowPatch((0, 0), (0, 1), arrowstyle="-|>", mutation_scale=14, lw=2.4, color=COR_FD, zorder=20)
        self._seta_ft = FancyArrowPatch((0, 0), (0, 1), arrowstyle="-|>", mutation_scale=14, lw=2.4, color=COR_FT, zorder=20)
        self.ax.add_patch(self._seta_fd)
        self.ax.add_patch(self._seta_ft)
        self._rotulo_fd = self.ax.text(0, 0, "Fd", fontsize=10, color=COR_FD, fontweight="bold", ha="left", va="center", zorder=21)
        self._rotulo_ft = self.ax.text(0, 0, "Ft", fontsize=10, color=COR_FT, fontweight="bold", ha="left", va="center", zorder=21)
        self._badge_sat = self.ax.text(
            186, 92, "", fontsize=9, color="#FFFFFF", fontweight="bold", ha="center", va="center", zorder=22,
            bbox={"boxstyle": "round,pad=0.25", "facecolor": COR_SAT, "edgecolor": "none"},
        )
        self._badge_sat.set_visible(False)

        self._tracados_vento: list[Any] = []
        self._curvas_vento = (
            ((116, 28), (136, 34), (154, 31)),
            ((112, 38), (138, 44), (156, 40)),
            ((118, 48), (140, 52), (158, 47)),
            ((120, 22), (142, 24), (160, 26)),
        )
        for inicio, _controle, fim in self._curvas_vento:
            linha = self.ax.plot([inicio[0], fim[0]], [inicio[1], fim[1]], color=COR_VENTO, lw=1.7, alpha=0.0, solid_capstyle="round", zorder=3)[0]
            self._tracados_vento.append(linha)

        self._folhas: list[tuple[Ellipse, Ellipse, float, float, float]] = []
        for fase, y, escala in ((0.0, 33.5, 0.62), (1.7, 43.0, 0.50), (3.1, 24.5, 0.48), (4.4, 37.0, 0.42)):
            folha = Ellipse((120, y), 7.2 * escala, 2.6 * escala, angle=0, facecolor=COR_FOLHA, edgecolor=COR_FOLHA_BORDA, lw=0.7, zorder=4)
            nervura = Ellipse((120, y), 4.2 * escala, 0.45 * escala, angle=0, facecolor=COR_FOLHA_BORDA, edgecolor="none", zorder=5)
            self.ax.add_patch(folha)
            self.ax.add_patch(nervura)
            self._folhas.append((folha, nervura, fase, y, escala))

        self._texto_vento = self.ax.text(112, 58.5, "", fontsize=8.5, color="#9A3412", fontweight="bold", ha="left", va="center", zorder=8)
        self._texto_torque_vento = self.ax.text(112, 54.0, "", fontsize=8.5, color="#C2410C", ha="left", va="center", zorder=8)

        self._desenhar_instrumento()
        self._dinamicos: list[Artist] = [
            *self._artistas_drone,
            self._seta_fd,
            self._seta_ft,
            self._rotulo_fd,
            self._rotulo_ft,
            self._badge_sat,
            *self._tracados_vento,
            self._texto_vento,
            self._texto_torque_vento,
            self._linha_theta,
            self._marca_theta,
            self._texto_theta,
        ]
        for folha, nervura, *_resto in self._folhas:
            self._dinamicos.extend((folha, nervura))

        self.ultima: LeituraPalco | None = None
        self.atualizar(_estado_repouso())

    def _desenhar_pista(self) -> None:
        cx, cy = CENTRO_PISTA
        # Pista de pouso limpa e suave (sem poluição de múltiplos anéis)
        self.ax.add_patch(Ellipse((cx, cy), 80, 28, facecolor="#E2E8F0", edgecolor="#CBD5E1", lw=1.0, alpha=0.8, zorder=1))
        self.ax.add_patch(Ellipse((cx, cy), 48, 17, facecolor="#F1F5F9", edgecolor="#94A3B8", lw=0.8, linestyle=(0, (2, 2)), zorder=2))
        self.ax.plot([cx - 16, cx - 8], [cy, cy], color="#94A3B8", lw=1.8, solid_capstyle="round", zorder=2)
        self.ax.plot([cx + 8, cx + 16], [cy, cy], color="#94A3B8", lw=1.8, solid_capstyle="round", zorder=2)
        self.ax.plot([cx, cx], [cy - 5.5, cy - 2.5], color="#94A3B8", lw=1.8, solid_capstyle="round", zorder=2)
        self.ax.plot([cx, cx], [cy + 2.5, cy + 5.5], color="#94A3B8", lw=1.8, solid_capstyle="round", zorder=2)
        self.ax.add_patch(Ellipse((178, 28), 26, 8, facecolor="#0F172A", edgecolor="none", alpha=0.12, zorder=2))

    def _desenhar_instrumento(self) -> None:
        x0, y0, largura, altura = 248, 14, 68, 80
        # Moldura moderna arredondada
        self.ax.add_patch(
            FancyBboxPatch(
                (x0, y0),
                largura,
                altura,
                boxstyle="round,pad=0.3,rounding_size=3.6",
                facecolor="#0B132B",
                edgecolor="#1E293B",
                lw=1.0,
                zorder=8,
            )
        )
        self.ax.text(
            x0 + largura / 2, y0 + altura - 6.5,
            "INCLINAÇÃO (PITCH)", fontsize=8.8, color="#38BDF8", fontweight="bold",
            ha="center", va="center", zorder=9
        )

        # Geometria do dial transferidor angular
        cx = x0 + largura / 2 - 2.0
        cy = y0 + 40.0
        R = 23.0
        self._cx_pitch = cx
        self._cy_pitch = cy
        self._r_pitch = R

        # Fundo do mostrador circular
        self.ax.add_patch(Circle((cx, cy), R + 1.5, facecolor="#111C38", edgecolor="#475569", lw=0.9, zorder=8))

        # Arco guia de -10° a +25°
        angulos_rad = np.linspace(math.radians(-10), math.radians(25), 36)
        self.ax.plot(cx + R * np.cos(angulos_rad), cy + R * np.sin(angulos_rad), color="#64748B", lw=1.2, zorder=9)

        # Linha e marcação de 0° (horizontal) em branco nítido
        self.ax.plot([cx, cx + R], [cy, cy], color="#FFFFFF", linestyle=(0, (1.5, 1.5)), lw=1.3, alpha=0.85, zorder=9)
        self.ax.text(cx + R + 1.6, cy - 0.6, "0°", fontsize=8.8, color="#FFFFFF", fontweight="bold", ha="left", va="center", zorder=9)

        # Linha e marcação de referência 10° em ciano brilhante
        rad_ref = math.radians(THETA_REF_DEG)
        xref = cx + R * math.cos(rad_ref)
        yref = cy + R * math.sin(rad_ref)
        self.ax.plot([cx, xref], [cy, yref], color="#38BDF8", linestyle=(0, (1.5, 1.5)), lw=1.4, zorder=9)
        self.ax.text(xref + 1.4, yref + 1.2, "10°", fontsize=9.2, color="#38BDF8", fontweight="bold", ha="left", va="bottom", zorder=9)

        # Ticks secundários (-5°, +5°, +15°, +20°)
        for deg in (-5, 5, 15, 20):
            r_rad = math.radians(deg)
            x_in = cx + (R - 2.8) * math.cos(r_rad)
            y_in = cy + (R - 2.8) * math.sin(r_rad)
            x_out = cx + R * math.cos(r_rad)
            y_out = cy + R * math.sin(r_rad)
            self.ax.plot([x_in, x_out], [y_in, y_out], color="#94A3B8", lw=0.9, zorder=9)

        # Pivô central
        self.ax.add_patch(Circle((cx, cy), 2.3, facecolor="#4ADE80", edgecolor="#14532D", lw=0.6, zorder=11))

        # Agulha dinâmica indicando o ângulo do pitch
        self._linha_theta = self.ax.plot([cx, cx + R], [cy, cy], color="#4ADE80", lw=2.5, solid_capstyle="round", zorder=10)[0]
        # Ponteiro triangular na extremidade da agulha
        self._marca_theta = Polygon(
            [(cx + R, cy), (cx + R - 3.5, cy - 1.6), (cx + R - 3.5, cy + 1.6)],
            closed=True,
            facecolor="#4ADE80",
            edgecolor="none",
            zorder=10,
        )
        self.ax.add_patch(self._marca_theta)

        # Caixa de leitura digital do ângulo
        self.ax.add_patch(
            FancyBboxPatch(
                (x0 + largura / 2 - 26, y0 + 2.5), 52, 13,
                boxstyle="round,pad=0.2,rounding_size=2.0",
                facecolor="#030712",
                edgecolor="#334155",
                lw=0.8,
                zorder=9,
            )
        )
        self._texto_theta = self.ax.text(
            x0 + largura / 2, y0 + 9.0, "θ = 0,00°", fontsize=10.4, color="#4ADE80",
            fontweight="bold", family="DejaVu Sans Mono", ha="center", va="center", zorder=10
        )

    def artistas_dinamicos(self) -> list[Artist]:
        """Artistas que mudam de quadro. Sirva esta lista ao `FuncAnimation` com blit."""
        return list(self._dinamicos)

    def atualizar(self, estado: Any) -> list[Artist]:
        """Redesenha o quadro a partir de um estado e devolve os artistas dinâmicos."""
        leitura = leitura_do_estado(estado)
        self.ultima = leitura
        self._atualizar_drone(leitura)
        self._atualizar_empuxo(leitura)
        self._atualizar_pitch(leitura)
        self._atualizar_vento(leitura)
        return self.artistas_dinamicos()

    def _atualizar_drone(self, leitura: LeituraPalco) -> None:
        ox, oy = CENTRO_DRONE
        pitch = leitura.theta_deg * GANHO_VISUAL_PITCH
        giro = leitura.t * 16.0
        pecas = _montar_pecas(giro)
        self._pecas = pecas
        profundidade: list[float] = []
        telas: list[list[tuple[float, float]]] = []
        for peca in pecas:
            projetados = [_projetar(x, y, z, pitch, ox, oy) for x, y, z in peca.pontos]
            telas.append([(p[0], p[1]) for p in projetados])
            profundidade.append(float(np.mean([p[2] for p in projetados])) - peca.mais_perto)
        ordem = sorted(range(len(pecas)), key=lambda i: profundidade[i], reverse=True)
        for rank, indice in enumerate(ordem):
            artista = self._artistas_drone[indice]
            pontos = telas[indice]
            if pecas[indice].tipo == "linha":
                artista.set_data([pontos[0][0], pontos[1][0]], [pontos[0][1], pontos[1][1]])
            else:
                artista.set_xy(pontos)
            artista.set_zorder(4 + rank * 0.04)
        self._frentes = [telas[self._indice_motor(i)][1] for i in (0, 1)]
        self._trases = [telas[self._indice_motor(i)][1] for i in (2, 3)]

    def _indice_motor(self, qual: int) -> int:
        """Os quatro braços são as peças do tipo linha, na ordem frente, frente, trás, trás."""
        vistos = 0
        for indice, peca in enumerate(self._pecas):
            if peca.tipo == "linha":
                if vistos == qual:
                    return indice
                vistos += 1
        raise RuntimeError("geometria do drone sem os quatro braços")

    def _eixo_empuxo(self, leitura: LeituraPalco) -> tuple[float, float]:
        """Direção do empuxo na tela: o +z do corpo, já com o pitch visual."""
        ox, oy = CENTRO_DRONE
        pitch = leitura.theta_deg * GANHO_VISUAL_PITCH
        base = _projetar(0.0, 0.0, 6.0, pitch, ox, oy)
        cima = _projetar(0.0, 0.0, 7.0, pitch, ox, oy)
        ux, uy = cima[0] - base[0], cima[1] - base[1]
        norma = math.hypot(ux, uy) or 1.0
        return ux / norma, uy / norma

    def _atualizar_empuxo(self, leitura: LeituraPalco) -> None:
        frente = self._frentes
        tras = self._trases
        xf = float(np.mean([p[0] for p in frente]))
        yf = float(np.mean([p[1] for p in frente]))
        xt = float(np.mean([p[0] for p in tras]))
        yt = float(np.mean([p[1] for p in tras]))
        ux, uy = self._eixo_empuxo(leitura)
        cor_fd = COR_SAT if leitura.saturado or leitura.fd_n >= EMPUXO_MOTOR_MAX_N - 0.05 or leitura.fd_n <= 0.05 else COR_FD
        cor_ft = COR_SAT if leitura.saturado or leitura.ft_n >= EMPUXO_MOTOR_MAX_N - 0.05 or leitura.ft_n <= 0.05 else COR_FT
        ponta_fd = self._posicionar_seta(self._seta_fd, xf, yf, leitura.fd_n, ux, uy, cor_fd)
        self._posicionar_seta(self._seta_ft, xt, yt, leitura.ft_n, ux, uy, cor_ft)
        self._rotulo_fd.set_position((ponta_fd[0] + 3.0, ponta_fd[1] + 2.5))
        self._rotulo_fd.set_text(f"Fd  {fmt_br(leitura.fd_n)} N")
        self._rotulo_fd.set_color(cor_fd)
        self._rotulo_ft.set_position((xt - 36.0, yt - 7.0))
        self._rotulo_ft.set_text(f"Ft  {fmt_br(leitura.ft_n)} N")
        self._rotulo_ft.set_color(cor_ft)
        self._badge_sat.set_visible(leitura.saturado)
        if leitura.saturado:
            self._badge_sat.set_text("SATURAÇÃO")
            self._badge_sat.set_ha("left")
            self._badge_sat.set_position((108.0, 72.0))

    def _comprimento(self, empuxo_n: float) -> float:
        frac = min(1.0, max(0.0, empuxo_n / EMPUXO_MOTOR_MAX_N))
        return 3.0 + 12.0 * frac

    def _posicionar_seta(
        self,
        seta: FancyArrowPatch,
        x: float,
        y: float,
        empuxo_n: float,
        ux: float,
        uy: float,
        cor: str,
    ) -> tuple[float, float]:
        comp = self._comprimento(empuxo_n)
        ponta = (x + ux * comp, y + uy * comp)
        seta.set_positions((x, y), ponta)
        seta.set_color(cor)
        return ponta

    def _atualizar_pitch(self, leitura: LeituraPalco) -> None:
        th_deg = leitura.theta_deg
        th_rad = math.radians(th_deg)
        cx, cy, R = self._cx_pitch, self._cy_pitch, self._r_pitch

        px = cx + (R - 0.8) * math.cos(th_rad)
        py = cy + (R - 0.8) * math.sin(th_rad)
        self._linha_theta.set_data([cx, px], [cy, py])

        urx, ury = math.cos(th_rad), math.sin(th_rad)
        upx, upy = -ury, urx
        p_ponta = (cx + R * urx, cy + R * ury)
        p_esq = (cx + (R - 3.5) * urx + 1.6 * upx, cy + (R - 3.5) * ury + 1.6 * upy)
        p_dir = (cx + (R - 3.5) * urx - 1.6 * upx, cy + (R - 3.5) * ury - 1.6 * upy)
        self._marca_theta.set_xy([p_ponta, p_esq, p_dir])

        self._texto_theta.set_text(f"θ = {fmt_br(th_deg)}°")

    def _atualizar_vento(self, leitura: LeituraPalco) -> None:
        ativo = leitura.vento_ativo
        for linha in self._tracados_vento:
            linha.set_visible(ativo)
        for folha, nervura, *_resto in self._folhas:
            folha.set_visible(ativo)
            nervura.set_visible(ativo)
        self._texto_vento.set_visible(ativo)
        self._texto_torque_vento.set_visible(ativo)
        if not ativo:
            return
        for indice, ((p0, p1, p2), linha) in enumerate(zip(self._curvas_vento, self._tracados_vento)):
            onda = 1.6 * math.sin(2.0 * math.pi * leitura.t * 1.3 + indice)
            x, y = _bezier(p0, (p1[0], p1[1] + onda), (p2[0] + 0.4 * onda, p2[1] - 0.5 * onda))
            linha.set_data(x, y)
            linha.set_alpha(0.55 + 0.3 * (0.5 + 0.5 * math.sin(leitura.t * 6.0 + indice)))
        for folha, nervura, fase, y_base, _escala in self._folhas:
            ciclo = (leitura.t * 18.0 + fase * 14.0) % 58.0
            x = 108.0 + ciclo
            y = y_base + 1.3 * math.sin(leitura.t * 3.0 + fase)
            angulo = 18.0 * math.sin(leitura.t * 2.2 + fase)
            folha.set_center((x, y))
            nervura.set_center((x, y))
            folha.angle = angulo
            nervura.angle = angulo
        self._texto_vento.set_text("VENTO")
        self._texto_torque_vento.set_text(f"+{fmt_br(leitura.t_pert if leitura.t_pert else TORQUE_PERTURBACAO_NM)} N·m")


def _estado_repouso() -> LeituraPalco:
    return LeituraPalco(
        t=0.0,
        theta_deg=0.0,
        theta_ref_deg=THETA_REF_DEG,
        fd_n=EMPUXO_MOTOR_HOVER_N,
        ft_n=EMPUXO_MOTOR_HOVER_N,
        saturado=False,
        vento_ativo=False,
        t_pert=0.0,
    )
