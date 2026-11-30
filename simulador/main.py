"""Simulador final de LTC — Drone Quadricóptero, eixo de pitch (Issue #12).

Janela principal no layout do Design Congelado (`design/layout_design_congelado.png`):

    ┌───────────────────────────── cabeçalho ─────────────────────────────┐
    │ [TELEMETRIA]  palco do drone + vento + PITCH  │  EQUAÇÃO DO          │
    │  (canto sup. esquerdo, atualizado a cada      │  CONTROLADOR         │
    │   quadro)                  — @hugnarok #11    │  (estática)          │
    ├───────────────────────────────────────────────┼──────────────────────┤
    │ Gráfico 1 — θ(t)                              │  RETÂNGULO DE        │
    │ Gráfico 2 — Tc(t) com saturação               │  REQUISITOS          │
    │                                — @JohnPss #10 │  (PASS / FAIL) #10   │
    └───────────────────────────────────────────────┴──────────────────────┘

A simulação roda ao vivo: cada quadro da animação chama `SimuladorDrone.step()`
(backend de @joaovitor3105, #9) quantas vezes for preciso para avançar o tempo da tela,
e o mesmo `EstadoDrone` alimenta o painel de variáveis, o palco e os gráficos. Assim
o desenho fica em sincronia com o código Python por trás (Seção 2.2).

Uso:
    python3 simulador/main.py                      # ganhos finais (PID-3), tempo real
    python3 simulador/main.py --modo saturacao     # demonstração da saturação
    python3 simulador/main.py --salvar simulador/demo/main_nominal.gif
    python3 simulador/main.py --quadros simulador/demo/quadros_main

Teclas na janela: espaço pausa/continua, R reinicia.
"""

from __future__ import annotations

import argparse
import itertools
from dataclasses import dataclass
from pathlib import Path
import sys
import time
from typing import Iterator

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.modelo import EstadoDrone, GanhosPID, SimuladorDrone  # noqa: E402
from simulador.parametros import (  # noqa: E402
    EMPUXO_MOTOR_MAX_N,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    TORQUE_MAX_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
from simulador.requisitos import calcular_margem_fase_pid  # noqa: E402

# Ganhos finais sintonizados na teoria: PID-3 de `teoria/resultados_PID.json`
# (alocação de polos em -22,91, -12,0 e -1,09; o único com "ganhos_finais_simulador": true).
GANHOS_FINAIS = GanhosPID(kp=7.825, ki=7.5, kd=0.9)

# Paleta do Design Congelado
COR_FUNDO = "#F8FAFC"
COR_CABECALHO = "#0F172A"
COR_CABECALHO_DESTAQUE = "#93C5FD"
COR_PAINEL = "#1E293B"
COR_PAINEL_BORDA = "#334155"
COR_PAINEL_TITULO = "#5EEAD4"
COR_PAINEL_ROTULO = "#CBD5E1"
COR_PAINEL_VALOR = "#FFFFFF"
COR_PAINEL_NOTA = "#5EEAD4"
COR_ALERTA = "#F87171"
COR_VENTO_ON = "#FDBA74"
COR_TEXTO = "#0F172A"
COR_TEXTO_2 = "#475569"
COR_LINK = "#1D4ED8"


def fmt_br(valor: float, casas: int = 2) -> str:
    # `+ 0.0` troca o -0,00 (resíduo numérico perto de zero) por 0,00
    return f"{round(valor, casas) + 0.0:.{casas}f}".replace(".", ",")


def fmt_ganho(valor: float) -> str:
    """Ganho sem zeros à direita: 7.825 -> '7,825', 7.5 -> '7,5', 40.0 -> '40'."""
    return f"{valor:.3f}".rstrip("0").rstrip(".").replace(".", ",")


@dataclass(frozen=True)
class ModoSimulador:
    """Cenário exibido na janela principal."""

    nome: str
    titulo: str
    ganhos: GanhosPID
    dt: float
    derivada_na_medida: bool
    descricao_ganhos: str
    # Câmera lenta no início: até `camera_lenta_ate_s`, cada quadro avança só
    # `fator_camera_lenta` do tempo real (deixa a saturação visível na tela).
    camera_lenta_ate_s: float = 0.0
    fator_camera_lenta: float = 1.0
    zoom_saturacao_s: float | None = None


MODOS: dict[str, ModoSimulador] = {
    "nominal": ModoSimulador(
        nome="nominal",
        titulo="Ganhos finais (PID-3)",
        ganhos=GANHOS_FINAIS,
        dt=0.001,
        derivada_na_medida=False,
        descricao_ganhos="PID-3 · polos em −22,91, −12,0 e −1,09",
    ),
    "saturacao": ModoSimulador(
        nome="saturacao",
        titulo="Demonstração de saturação",
        ganhos=GanhosPID(kp=40.0, ki=10.0, kd=1.6),
        dt=0.001,
        derivada_na_medida=True,
        descricao_ganhos="Sintonia agressiva (ωn = 40 rad/s) p/ saturar",
        camera_lenta_ate_s=0.12,
        fator_camera_lenta=0.05,
        zoom_saturacao_s=0.08,
    ),
}


class SimuladorPrincipal:
    """Monta a janela, roda o backend passo a passo e atualiza tudo em cada quadro."""

    def __init__(
        self,
        modo: ModoSimulador,
        *,
        fps: int = 25,
        dpi: int = 100,
        tempo_real: bool = False,
    ) -> None:
        import matplotlib.pyplot as plt

        from simulador.animacao_drone import PalcoDrone
        from simulador.graficos import PainelGraficos

        self.modo = modo
        self.fps = int(fps)
        # tempo_real=True (janela ao vivo): cada quadro avança o tempo de relógio decorrido,
        # então os 10 s simulados duram 10 s mesmo se o computador não segurar o fps pedido.
        # tempo_real=False (exportação/testes): cada quadro avança exatamente 1/fps.
        self.tempo_real = bool(tempo_real)
        self._relogio_anterior: float | None = None
        self.sim = SimuladorDrone(
            ganhos=modo.ganhos,
            dt=modo.dt,
            derivada_na_medida=modo.derivada_na_medida,
        )
        self.margem_fase_deg = calcular_margem_fase_pid(modo.ganhos.kp, modo.ganhos.ki, modo.ganhos.kd)
        self.pausado = False
        self.estado: EstadoDrone = self.sim.historico[-1]
        self._camera_lenta_ativa = False

        self.fig = plt.figure(figsize=(16.0, 9.0), dpi=dpi, facecolor=COR_FUNDO)
        if self.fig.canvas.manager is not None:
            self.fig.canvas.manager.set_window_title("Simulador LTC — Drone Quadricóptero")
        self._desenhar_cabecalho()

        # 1) Palco do drone (#11) — proporção 322 x 108 do PalcoDrone
        self.ax_palco = self.fig.add_axes((0.035, 0.575, 0.595, 0.352))
        self.palco = PalcoDrone(self.ax_palco)

        # 2) Painel de variáveis no canto superior esquerdo (sobre a área livre do palco)
        self.ax_painel = self.fig.add_axes((0.043, 0.700, 0.168, 0.212))
        self._criar_painel_variaveis()

        # 3) Equação estática do controlador
        self.ax_equacao = self.fig.add_axes((0.665, 0.590, 0.31, 0.330))
        self._desenhar_equacao()

        # 4) Gráficos θ(t), Tc(t) e retângulo de requisitos (#10)
        self.ax_theta = self.fig.add_axes((0.058, 0.352, 0.572, 0.188))
        self.ax_torque = self.fig.add_axes((0.058, 0.102, 0.572, 0.188), sharex=self.ax_theta)
        self.ax_requisitos = self.fig.add_axes((0.665, 0.030, 0.31, 0.525))
        self.painel = PainelGraficos(
            self.ax_theta,
            self.ax_torque,
            self.ax_requisitos,
            zoom_saturacao_s=modo.zoom_saturacao_s,
            margem_fase_deg=self.margem_fase_deg,
            nota_rodape=f"Modo {modo.nome} · dt = {fmt_br(modo.dt * 1000, 0)} ms",
        )

        self.fig.canvas.mpl_connect("key_press_event", self._ao_teclar)
        self.reiniciar()

    # ------------------------------------------------------------------
    # Elementos estáticos
    # ------------------------------------------------------------------
    def _desenhar_cabecalho(self) -> None:
        from matplotlib.patches import Rectangle

        self.fig.add_artist(
            Rectangle((0, 0.935), 1, 0.065, transform=self.fig.transFigure, facecolor=COR_CABECALHO, zorder=0)
        )
        self.fig.text(
            0.028, 0.967, "ENTREGA 2  ·  SIMULAÇÃO FINAL", color=COR_CABECALHO_DESTAQUE,
            fontsize=12, fontweight="bold", ha="left", va="center",
        )
        self.fig.text(
            0.5, 0.967, "Simulador LTC — Drone Quadricóptero (eixo de pitch)", color="#FFFFFF",
            fontsize=17, fontweight="bold", ha="center", va="center",
        )
        self.fig.text(
            0.972, 0.967, f"Modo: {self.modo.titulo}", color="#CBD5E1",
            fontsize=11, ha="right", va="center",
        )
        self.fig.text(
            0.5, 0.008,
            "Espaço: pausa/continua  ·  R: reinicia  ·  Planta I·θ'' = Tc + T_pert  ·  "
            f"Degrau 0° → 10°  ·  Vento +{fmt_br(TORQUE_PERTURBACAO_NM)} N·m a partir de "
            f"t = {fmt_br(TEMPO_PERTURBACAO_S, 0)} s",
            color=COR_TEXTO_2, fontsize=9, ha="center", va="bottom",
        )

    def _criar_painel_variaveis(self) -> None:
        from matplotlib.patches import FancyBboxPatch

        ax = self.ax_painel
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.axis("off")
        ax.add_patch(
            FancyBboxPatch(
                (0.01, 0.01), 0.98, 0.98, boxstyle="round,pad=0.0,rounding_size=0.04",
                facecolor=COR_PAINEL, edgecolor=COR_PAINEL_BORDA, lw=1.0, zorder=0,
            )
        )
        ax.text(0.07, 0.905, "VARIÁVEIS", color=COR_PAINEL_TITULO, fontsize=10.5, fontweight="bold", va="center")
        self._txt_tempo = ax.text(
            0.93, 0.905, "", color=COR_PAINEL_VALOR, fontsize=10.5, family="DejaVu Sans Mono",
            ha="right", va="center",
        )
        rotulos = [
            ("θ", "pitch"),
            ("θ_ref", "referência"),
            ("e", "θ_ref − θ"),
            ("ω", "vel. angular"),
            ("Tc", f"±{fmt_br(TORQUE_MAX_HOVER_NM)}"),
            ("Fd", f"0–{fmt_br(EMPUXO_MOTOR_MAX_N, 0)} N"),
            ("Ft", f"0–{fmt_br(EMPUXO_MOTOR_MAX_N, 0)} N"),
            ("vento", ""),
        ]
        self._chaves = [r[0] for r in rotulos]
        self._txt_valor: dict[str, object] = {}
        self._txt_nota: dict[str, object] = {}
        y0, passo = 0.80, 0.093
        for i, (rotulo, nota) in enumerate(rotulos):
            y = y0 - i * passo
            ax.text(0.07, y, rotulo, color=COR_PAINEL_ROTULO, fontsize=9.6, family="DejaVu Sans Mono", va="center")
            self._txt_valor[rotulo] = ax.text(
                0.30, y, "", color=COR_PAINEL_VALOR, fontsize=9.8, fontweight="bold",
                family="DejaVu Sans Mono", va="center",
            )
            self._txt_nota[rotulo] = ax.text(
                0.93, y, nota, color=COR_PAINEL_NOTA, fontsize=8.4, ha="right", va="center",
            )
        self._txt_velocidade = ax.text(
            0.5, 0.025, "", color=COR_VENTO_ON, fontsize=8.2, fontweight="bold", ha="center", va="bottom",
        )

    def _desenhar_equacao(self) -> None:
        from matplotlib.patches import FancyBboxPatch

        ax = self.ax_equacao
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.axis("off")
        ax.add_patch(
            FancyBboxPatch(
                (0.015, 0.02), 0.97, 0.96, boxstyle="round,pad=0.0,rounding_size=0.03",
                facecolor="#FFFFFF", edgecolor="#94A3B8", lw=1.5, zorder=0,
            )
        )
        ax.add_patch(
            FancyBboxPatch(
                (0.015, 0.80), 0.97, 0.18, boxstyle="round,pad=0.0,rounding_size=0.03",
                facecolor=COR_CABECALHO, edgecolor=COR_CABECALHO, zorder=1,
            )
        )
        ax.text(0.5, 0.915, "EQUAÇÃO DO CONTROLADOR", color="#FFFFFF", fontsize=13, fontweight="bold",
                ha="center", va="center", zorder=2)
        ax.text(0.5, 0.845, "Estática  ·  formato da Seção 1.1", color="#CBD5E1", fontsize=9,
                ha="center", va="center", zorder=2)

        g = self.modo.ganhos
        ax.text(0.5, 0.685, r"$C(s) = K_P + \dfrac{K_I}{s} + K_D\,s$", color=COR_TEXTO_2, fontsize=15,
                ha="center", va="center")
        kp, ki, kd = (fmt_ganho(v).replace(",", "{,}") for v in (g.kp, g.ki, g.kd))
        self.texto_equacao = rf"$C(s) = {kp} + \dfrac{{{ki}}}{{s}} + {kd}\,s$"
        ax.text(0.5, 0.475, self.texto_equacao, color=COR_TEXTO, fontsize=23, ha="center", va="center")
        ax.plot([0.12, 0.88], [0.335, 0.335], color="#E2E8F0", lw=1.2)
        ax.text(
            0.5, 0.25,
            rf"$K_P = {kp}$   $K_I = {ki}$   $K_D = {kd}$   ·   planta $G(s) = 40/s^2$",
            color=COR_TEXTO, fontsize=10.5, ha="center", va="center",
        )
        ax.text(
            0.5, 0.135,
            f"{self.modo.descricao_ganhos}  ·  MF = {fmt_br(self.margem_fase_deg, 1)}°",
            color=COR_LINK, fontsize=9.6, fontweight="bold", ha="center", va="center",
        )
        derivada = "derivada sobre a medida" if self.modo.derivada_na_medida else "derivada sobre a medida (chute só em t = 0)"
        ax.text(0.5, 0.06, f"Anti-windup por clamping  ·  {derivada}", color=COR_TEXTO_2,
                fontsize=8.6, ha="center", va="center")

    # ------------------------------------------------------------------
    # Atualização por quadro
    # ------------------------------------------------------------------
    def _atualizar_painel_variaveis(self, e: EstadoDrone) -> list:
        self._txt_tempo.set_text(f"t = {fmt_br(e.t)} s")
        valores = {
            "θ": f"{fmt_br(e.theta_deg):>7} °",
            "θ_ref": f"{fmt_br(e.theta_ref_deg):>7} °",
            "e": f"{fmt_br(e.erro_deg):>7} °",
            "ω": f"{fmt_br(e.omega_deg_s):>7} °/s",
            "Tc": f"{fmt_br(e.tc_efetivo_nm):>7} N·m",
            "Fd": f"{fmt_br(e.empuxo_motor_diant_n):>7} N",
            "Ft": f"{fmt_br(e.empuxo_motor_tras_n):>7} N",
            "vento": f"{fmt_br(e.torque_perturbacao_nm):>7} N·m",
        }
        for chave, texto in valores.items():
            self._txt_valor[chave].set_text(texto)

        cor_tc = COR_ALERTA if e.saturado else COR_PAINEL_VALOR
        self._txt_valor["Tc"].set_color(cor_tc)
        self._txt_nota["Tc"].set_text("SAT!" if e.saturado else f"±{fmt_br(e.torque_max_nm)}")
        self._txt_nota["Tc"].set_color(COR_ALERTA if e.saturado else COR_PAINEL_NOTA)
        for chave, empuxo in (("Fd", e.empuxo_motor_diant_n), ("Ft", e.empuxo_motor_tras_n)):
            no_limite = empuxo <= 1e-6 or empuxo >= EMPUXO_MOTOR_MAX_N - 1e-6
            self._txt_valor[chave].set_color(COR_ALERTA if no_limite else COR_PAINEL_VALOR)
        self._txt_nota["vento"].set_text("ON" if e.vento_ativo else "OFF")
        self._txt_nota["vento"].set_color(COR_VENTO_ON if e.vento_ativo else "#64748B")
        self._txt_velocidade.set_text(
            f"câmera lenta ×{fmt_br(self.modo.fator_camera_lenta)}" if self._camera_lenta_ativa else ""
        )
        # Só as notas de Tc e vento mudam; as demais ficam no fundo estático do blit.
        return [
            self._txt_tempo,
            *self._txt_valor.values(),
            self._txt_nota["Tc"],
            self._txt_nota["vento"],
            self._txt_velocidade,
        ]

    def _passos_do_quadro(self) -> int:
        """Quantos `step()` do backend cabem em um quadro de 1/fps segundos de tela."""
        avanco_s = self._avanco_de_tela_s()
        self._camera_lenta_ativa = self.sim.t < self.modo.camera_lenta_ate_s - 1e-12
        if self._camera_lenta_ativa:
            avanco_s *= self.modo.fator_camera_lenta
        return max(1, int(round(avanco_s / self.modo.dt)))

    def _avanco_de_tela_s(self) -> float:
        if not self.tempo_real:
            return 1.0 / self.fps
        agora = time.perf_counter()
        anterior, self._relogio_anterior = self._relogio_anterior, agora
        if anterior is None:
            return 1.0 / self.fps
        # Limita saltos (janela arrastada, máquina travada) a 0,2 s por quadro
        return min(agora - anterior, 0.2)

    @property
    def terminou(self) -> bool:
        return self.sim.t >= TEMPO_TOTAL_S - 1e-9

    def avancar(self) -> list:
        """Avança o backend um quadro e devolve todos os artistas que mudaram."""
        if self.pausado:
            self._relogio_anterior = None  # ao retomar, não pula o tempo parado
        elif not self.terminou:
            restantes = int(round((TEMPO_TOTAL_S - self.sim.t) / self.modo.dt))
            for _ in range(min(self._passos_do_quadro(), restantes)):
                self.estado = self.sim.step()
                self.painel.registrar_passo(self.estado)
        return self._desenhar_estado()

    def _desenhar_estado(self) -> list:
        artistas = list(self.painel.renderizar())
        artistas += self.palco.atualizar(self.estado)
        artistas += self._atualizar_painel_variaveis(self.estado)
        return artistas

    def reiniciar(self) -> list:
        self.estado = self.sim.reset()
        self._relogio_anterior = None
        self.painel.limpar()
        self.painel.registrar_passo(self.estado)
        return self._desenhar_estado()

    def quadros(self) -> Iterator[int]:
        """Quadros para exportação: roda até t = 10 s e segura o quadro final por 2 s."""
        i = 0
        while not self.terminou:
            yield i
            i += 1
        for _ in range(2 * self.fps):
            yield i
            i += 1

    def _ao_teclar(self, evento) -> None:
        if evento.key == " ":
            self.pausado = not self.pausado
        elif evento.key in ("r", "R"):
            self.pausado = False
            self.reiniciar()
            self.fig.canvas.draw_idle()

    def avancar_ate(self, t_alvo: float) -> None:
        """Roda o backend até `t_alvo` (usado para exportar quadros fixos)."""
        while self.sim.t < t_alvo - 1e-9 and not self.terminou:
            self.estado = self.sim.step()
            self.painel.registrar_passo(self.estado)
        self._camera_lenta_ativa = False
        self._desenhar_estado()


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Simulador final de LTC — Drone Quadricóptero (#12).")
    parser.add_argument("--modo", choices=tuple(MODOS), default="nominal",
                        help="'nominal' (ganhos finais PID-3) ou 'saturacao' (demonstração do atuador).")
    parser.add_argument("--fps", type=int, default=25, help="Quadros por segundo (padrão 25).")
    parser.add_argument("--dpi", type=int, default=100, help="DPI da janela (padrão 100 → 1600×900).")
    parser.add_argument("--salvar", type=Path, default=None, help="Exporta a animação em .gif ou .mp4.")
    parser.add_argument("--quadros", type=Path, default=None,
                        help="Pasta para salvar PNGs em t = 0,05; 1; 4,5 e 10 s (sem abrir janela).")
    parser.add_argument("--sem-blit", action="store_true", help="Desativa o blit (depuração).")
    return parser


def main(argv: list[str] | None = None) -> None:
    args = _parser().parse_args(argv)
    headless = args.salvar is not None or args.quadros is not None
    import matplotlib

    if headless:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

    modo = MODOS[args.modo]
    app = SimuladorPrincipal(modo, fps=args.fps, dpi=args.dpi, tempo_real=not headless)
    g = modo.ganhos
    print(
        f"Simulador LTC — modo {modo.nome}: Kp={g.kp}, Ki={g.ki}, Kd={g.kd}, dt={modo.dt} s, "
        f"MF={app.margem_fase_deg:.1f}°"
    )

    if args.quadros is not None:
        args.quadros.mkdir(parents=True, exist_ok=True)
        for t in (0.05, 1.0, 4.5, TEMPO_TOTAL_S):
            app.avancar_ate(t)
            nome = f"main_{modo.nome}_t{fmt_br(app.sim.t).replace(',', '_')}.png"
            app.fig.savefig(args.quadros / nome, facecolor=COR_FUNDO)
            print(f"  quadro t = {app.sim.t:.2f} s -> {args.quadros / nome}")
        app.reiniciar()

    if args.salvar is not None:
        args.salvar.parent.mkdir(parents=True, exist_ok=True)
        anim = FuncAnimation(
            app.fig, lambda _i: app.avancar(), frames=app.quadros, init_func=app.reiniciar,
            interval=1000.0 / app.fps, blit=not args.sem_blit, repeat=False, cache_frame_data=False,
        )
        ext = args.salvar.suffix.lower()
        if ext == ".gif":
            writer = PillowWriter(fps=app.fps)
        elif ext == ".mp4":
            writer = FFMpegWriter(fps=app.fps, bitrate=3000)
        else:
            raise ValueError("Use .gif ou .mp4.")
        print(f"Exportando para {args.salvar} ...")
        anim.save(str(args.salvar), writer=writer, dpi=args.dpi)
        print(f"Animação salva: {args.salvar}")

    if headless:
        plt.close(app.fig)
        return

    anim_vivo = FuncAnimation(
        app.fig, lambda _i: app.avancar(), frames=itertools.count(), init_func=app.reiniciar,
        interval=1000.0 / app.fps, blit=not args.sem_blit, cache_frame_data=False,
    )
    plt.show()
    del anim_vivo


if __name__ == "__main__":
    main()
