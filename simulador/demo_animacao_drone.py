"""Demonstração da animação do drone e do vento (Issue #11).

Usa o backend real (`SimuladorDrone`) e desenha um quadro por instante de tela.
O mesmo `PalcoDrone.atualizar` é o que o `simulador/main.py` da issue #12 chama
a cada quadro.

Uso:
    python3 simulador/demo_animacao_drone.py
    python3 simulador/demo_animacao_drone.py --salvar simulador/demo/drone_nominal.gif
    python3 simulador/demo_animacao_drone.py --quadros /tmp/drone_quadros
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import numpy as np  # noqa: E402

from simulador.animacao_drone import COR_FUNDO_FIGURA, PalcoDrone  # noqa: E402
from simulador.modelo import simular_trajetoria_completa  # noqa: E402
from simulador.parametros import TEMPO_TOTAL_S  # noqa: E402


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Demo da animação do drone e do vento (#11).")
    parser.add_argument("--fps", type=int, default=20, help="Quadros por segundo da animação.")
    parser.add_argument("--dpi", type=int, default=110, help="Resolução da figura.")
    parser.add_argument("--salvar", type=Path, default=None, help="Exporta .gif ou .mp4.")
    parser.add_argument(
        "--quadros",
        type=Path,
        default=None,
        help="Pasta para PNG nos instantes 0 s, 1,5 s, 4,5 s e 8 s.",
    )
    parser.add_argument("--sem-blit", action="store_true", help="Desativa o blit do FuncAnimation.")
    return parser


def _historico() -> list:
    return simular_trajetoria_completa(tempo_total_s=TEMPO_TOTAL_S, dt=0.01)


def _indice_no_tempo(historico: list, t: float) -> int:
    tempos = np.array([estado.t for estado in historico])
    return int(np.argmin(np.abs(tempos - t)))


def main(argv: list[str] | None = None) -> None:
    args = _parser().parse_args(argv)
    headless = args.salvar is not None or args.quadros is not None
    if headless:
        import matplotlib

        matplotlib.use("Agg")

    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

    historico = _historico()
    palco = PalcoDrone(dpi=args.dpi)
    fps = args.fps
    n_quadros = int(round(TEMPO_TOTAL_S * fps)) + 1
    indices = np.round(np.linspace(0, len(historico) - 1, n_quadros)).astype(int)

    def _quadro(indice: int):
        return palco.atualizar(historico[int(indice)])

    print(f"Trajetória do backend: {len(historico)} amostras, dt = 0,01 s, {n_quadros} quadros a {fps} fps.")
    inicial = historico[0]
    print(
        f"t = 0: θ = {inicial.theta_deg:.2f}°, Fd = {inicial.empuxo_motor_diant_n:.2f} N, "
        f"Ft = {inicial.empuxo_motor_tras_n:.2f} N, saturado = {inicial.saturado}, vento = {inicial.vento_ativo}"
    )

    if args.quadros is not None:
        args.quadros.mkdir(parents=True, exist_ok=True)
        for t in (0.0, 1.5, 4.5, 8.0):
            estado = historico[_indice_no_tempo(historico, t)]
            palco.atualizar(estado)
            caminho = args.quadros / f"drone_t{t:.1f}.png".replace(".", "_", 1)
            palco.fig.savefig(caminho, dpi=140, facecolor=COR_FUNDO_FIGURA)
            print(
                f"Quadro t={estado.t:.2f}s θ={estado.theta_deg:.2f}° vento={estado.vento_ativo} "
                f"sat={estado.saturado} -> {caminho}"
            )

    if args.salvar is not None:
        args.salvar.parent.mkdir(parents=True, exist_ok=True)
        anim = FuncAnimation(
            palco.fig,
            _quadro,
            frames=indices,
            interval=1000.0 / fps,
            blit=not args.sem_blit,
            repeat=False,
        )
        ext = args.salvar.suffix.lower()
        writer = PillowWriter(fps=fps) if ext == ".gif" else FFMpegWriter(fps=fps, bitrate=1800)
        if ext not in {".gif", ".mp4"}:
            raise ValueError("Use .gif ou .mp4.")
        print(f"Exportando {len(indices)} quadros para {args.salvar} ...")
        anim.save(str(args.salvar), writer=writer, dpi=args.dpi)
        print(f"Animação salva: {args.salvar}")

    if headless:
        plt.close(palco.fig)
        return

    vivo = FuncAnimation(
        palco.fig,
        _quadro,
        frames=indices,
        interval=1000.0 / fps,
        blit=not args.sem_blit,
        repeat=False,
    )
    plt.show()
    del vivo


if __name__ == "__main__":
    main()
