"""Demonstração standalone dos gráficos animados e retângulo de requisitos (#9 / #10).

Integração com o backend oficial (`simulador/modelo.py` — Issue #9, @joaovitor3105):
- `--modo nominal`: executa diretamente `simular_trajetoria_completa()` de `simulador/modelo.py`
  com os ganhos padrão do backend (`Kp = 4,212`, `Ki = 4,320`, `Kd = 0,540`, `dt = 0,01 s`) e
  converte os estados via `simulador/adaptador_backend.py`.
- `--modo saturacao`: usa a sintonia didática amortecida (`Kp = 40,00`, `Ki = 10,00`,
  `Kd = 1,60`, anti-windup por clamping e **derivada sobre a medida** desde `t = 0`).
  Como `simulador/modelo.py` atualmente aplica o impulso derivativo `erro_rad / dt` em `t = 0`
  (gerando pico artificial dependente de `dt`, ex. `1403 N·m` em `dt = 0,2 ms`), este modo
  mantém um fallback provisório **apenas** para oferecer derivada na medida limpa em `t = 0`.
  Assim que `SimuladorDrone` aceitar `derivada_na_medida=True`, esse fallback poderá ser removido.

Uso:
    python3 simulador/demo_graficos.py --modo nominal
    python3 simulador/demo_graficos.py --modo saturacao
    python3 simulador/demo_graficos.py --modo nominal --salvar simulador/demo/graficos_nominal.gif
    python3 simulador/demo_graficos.py --modo saturacao --salvar simulador/demo/graficos_saturacao.gif
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import sys

# Garante importação do pacote `simulador` ao executar diretamente este script
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import numpy as np  # noqa: E402

from simulador.adaptador_backend import TrajetoriaPainel, trajetoria_do_backend  # noqa: E402
from simulador.modelo import (  # noqa: E402
    GanhosPID,
    MetricasDesempenho,
    calcular_metricas,
    simular_trajetoria_completa,
)
from simulador.parametros import (  # noqa: E402
    INERCIA_PITCH,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_INICIAL_DEG,
    THETA_REF_DEG,
    THETA_REF_RAD,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
from simulador.requisitos import (  # noqa: E402
    avaliar_requisitos,
    calcular_margem_fase_pid,
)

GANHOS_NOMINAIS_BACKEND = GanhosPID()  # Kp=4.212, Ki=4.320, Kd=0.540


@dataclass(frozen=True)
class ConfigModoDemo:
    """Configuração de fonte de dados, ganhos e escala fixa para os modos da demo."""

    nome: str
    usa_backend_real: bool
    ganhos: GanhosPID
    dt: float
    ylim_theta: tuple[float, float]
    zoom_saturacao_s: float | None
    ylim_zoom_torque: tuple[float, float]
    titulo: str
    etiqueta_controlador: str
    nota_rodape: str


# Modos de demonstração:
# - `nominal`: 100% alimentado por `simulador/modelo.py` com ganhos e passo padrão (dt = 0,01 s).
# - `saturacao`: alocação rápida e amortecida (ωn = 40 rad/s, ζ = 0,80 → Kp = 40,00, Kd = 1,60,
#   Ki = 10,00; MF = 69,8°), com clamping e derivada na medida desde t = 0. Mantém fallback
#   provisório exclusivamente pela ausência da opção `derivada_na_medida=True` em `modelo.py`.
MODOS_DEMO: dict[str, ConfigModoDemo] = {
    "nominal": ConfigModoDemo(
        nome="nominal",
        usa_backend_real=True,
        ganhos=GANHOS_NOMINAIS_BACKEND,
        dt=0.01,
        ylim_theta=(-2.0, 14.0),
        zoom_saturacao_s=None,
        ylim_zoom_torque=(-2.0, 7.8),
        titulo="Drone Quadricóptero (Tema 1) — Simulação Animada (Modo Nominal)",
        etiqueta_controlador="Backend modelo.py",
        nota_rodape="Backend: simulador/modelo.py (#9)",
    ),
    "saturacao": ConfigModoDemo(
        nome="saturacao",
        usa_backend_real=False,
        ganhos=GanhosPID(kp=40.00, ki=10.00, kd=1.60),
        dt=0.0002,
        ylim_theta=(-2.0, 14.0),
        zoom_saturacao_s=0.08,
        ylim_zoom_torque=(-2.0, 7.8),
        titulo="Drone Quadricóptero (Tema 1) — Demonstração de Saturação do Atuador",
        etiqueta_controlador="Provisório (deriv. na medida)",
        nota_rodape="Fallback: deriv. na medida (#9)",
    ),
}


def simular_derivada_na_medida_provisoria(
    ganhos: GanhosPID,
    dt: float = 0.0002,
) -> TrajetoriaPainel:
    """Fallback provisório usado APENAS no `--modo saturacao` enquanto `simulador/modelo.py`
    não oferece opção `derivada_na_medida=True` (sem o impulso `erro_rad / dt` em `t = 0`).

    Usa exatamente a mesma física (`I * theta'' = Tc_aplicado + T_pert`), mesma saturação
    (`±2,943 N·m`), mesmo anti-windup por clamping condicional e mesma integração cinemática
    de `simulador/modelo.py`, diferindo apenas em usar `derivada = -omega_rad_s` já em `t = 0`.
    """
    n_passos = int(round(TEMPO_TOTAL_S / dt)) + 1
    t = np.linspace(0.0, TEMPO_TOTAL_S, n_passos)

    theta_rad = np.zeros(n_passos)
    tc_sol = np.zeros(n_passos)
    tc_apl = np.zeros(n_passos)
    saturado = np.zeros(n_passos, dtype=bool)
    t_pert = np.where(t >= TEMPO_PERTURBACAO_S - 1e-9, TORQUE_PERTURBACAO_NM, 0.0)
    theta_ref = np.full(n_passos, THETA_REF_DEG)

    th = math.radians(THETA_INICIAL_DEG)
    om = 0.0
    integral_erro = 0.0

    for k in range(n_passos):
        erro = THETA_REF_RAD - th
        u_sol = ganhos.kp * erro + ganhos.ki * integral_erro - ganhos.kd * om
        u_apl = float(np.clip(u_sol, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM))
        sat = abs(u_sol - u_apl) > 1e-6

        theta_rad[k] = th
        tc_sol[k] = u_sol
        tc_apl[k] = u_apl
        saturado[k] = sat

        if k < n_passos - 1:
            mesmo_sinal = (u_sol > TORQUE_MAX_HOVER_NM and erro > 0.0) or (
                u_sol < TORQUE_MIN_HOVER_NM and erro < 0.0
            )
            if not mesmo_sinal:
                integral_erro += erro * dt

            acc = (u_apl + t_pert[k]) / INERCIA_PITCH
            th = th + om * dt + 0.5 * acc * (dt ** 2)
            om = om + acc * dt

    return TrajetoriaPainel(
        t=t,
        theta=np.degrees(theta_rad),
        theta_ref=theta_ref,
        tc_solicitado=tc_sol,
        tc_aplicado=tc_apl,
        saturado=saturado,
        t_pert=t_pert,
    )


def _executar_simulacao(cfg: ConfigModoDemo) -> tuple[TrajetoriaPainel, MetricasDesempenho | None]:
    """Executa o backend oficial (`modelo.py`) ou o fallback de derivada na medida."""
    if cfg.usa_backend_real:
        estados_backend = simular_trajetoria_completa(
            tempo_total_s=TEMPO_TOTAL_S,
            dt=cfg.dt,
            ganhos=cfg.ganhos,
        )
        return trajetoria_do_backend(estados_backend), calcular_metricas(estados_backend)

    traj = simular_derivada_na_medida_provisoria(cfg.ganhos, dt=cfg.dt)
    return traj, None


def _construir_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Demo standalone dos gráficos animados + retângulo de requisitos (#9/#10)."
    )
    parser.add_argument(
        "--modo",
        choices=tuple(MODOS_DEMO.keys()),
        default="nominal",
        help="Cenário de demonstração: 'nominal' (padrão, via modelo.py) ou 'saturacao'.",
    )
    parser.add_argument(
        "--salvar",
        type=Path,
        default=None,
        help="Exporta a animação (.gif via Pillow ou .mp4 via ffmpeg) sem abrir janela.",
    )
    parser.add_argument(
        "--salvar-final",
        type=Path,
        default=None,
        help="Opcional: também salva o quadro final (t = 10 s) em PNG.",
    )
    parser.add_argument(
        "--fps",
        type=int,
        default=None,
        help="Quadros por segundo (padrão: 15 ao exportar, 30 ao vivo).",
    )
    parser.add_argument(
        "--dpi",
        type=int,
        default=None,
        help="DPI da figura (padrão: 85 ao exportar GIF/MP4, 120 ao vivo).",
    )
    parser.add_argument(
        "--sem-blit",
        action="store_true",
        help="Desativa blitting no FuncAnimation (apenas depuração).",
    )
    return parser


def main(argv: list[str] | None = None) -> None:
    args = _construir_parser().parse_args(argv)
    cfg = MODOS_DEMO[args.modo]

    modo_headless = (args.salvar is not None) or (args.salvar_final is not None)
    if modo_headless:
        import matplotlib

        matplotlib.use("Agg")

    import matplotlib.pyplot as plt
    from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

    from simulador.graficos import COR_FUNDO_FIGURA, PainelGraficos, fmt_br

    fps = args.fps if args.fps is not None else (15 if args.salvar is not None else 30)
    dpi = args.dpi if args.dpi is not None else (85 if args.salvar is not None else 120)

    # 1) Simular trajetória (backend real no nominal; fallback sem kick derivativo no saturacao)
    traj, metricas_backend = _executar_simulacao(cfg)
    margem_fase = calcular_margem_fase_pid(cfg.ganhos.kp, cfg.ganhos.ki, cfg.ganhos.kd)
    res_final = avaliar_requisitos(traj.t, traj.theta)

    casas_g = 3 if cfg.usa_backend_real else 2
    subtitulo = (
        f"Planta G(s) = 40/s² (I·θ'' = Tc + T_pert)  |  Degrau 0° → 10°  |  "
        f"Vento +{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m (4–10 s)  |  "
        f"{cfg.etiqueta_controlador} "
        f"(Kp={fmt_br(cfg.ganhos.kp, casas_g)}, Ki={fmt_br(cfg.ganhos.ki, casas_g)}, Kd={fmt_br(cfg.ganhos.kd, casas_g)})"
    )

    painel = PainelGraficos(
        titulo=cfg.titulo,
        subtitulo=subtitulo,
        ylim_theta=cfg.ylim_theta,
        zoom_saturacao_s=cfg.zoom_saturacao_s,
        ylim_zoom_torque=cfg.ylim_zoom_torque,
        margem_fase_deg=margem_fase,
        nota_rodape=cfg.nota_rodape,
        dpi=dpi,
    )

    # Índices da trajetória correspondentes a cada quadro (tempo real: 10 s em 10 s)
    n_quadros_sim = int(round(TEMPO_TOTAL_S * fps)) + 1
    indices_sim = np.round(np.linspace(0, len(traj) - 1, n_quadros_sim)).astype(int)
    # Pausa curta no quadro final ao exportar GIF/MP4 para leitura confortável do veredito
    quadros_pausa = int(round(1.5 * fps)) if args.salvar is not None else 0
    indices_quadros = np.concatenate(
        [indices_sim, np.full(quadros_pausa, len(traj) - 1, dtype=int)]
    )

    def _atualizar_quadro(idx_fim: int):
        return painel.definir_trajetoria(traj, int(idx_fim))

    # Resumo numérico no terminal
    dts = np.diff(traj.t)
    sat_ms = float(np.sum(dts[traj.saturado[:-1]])) * 1000.0 if len(traj) >= 2 else 0.0
    origem_txt = "simulador/modelo.py (backend real #9)" if cfg.usa_backend_real else "fallback derivada na medida (pendente em modelo.py)"
    print("=" * 78)
    print(f"DEMO GRÁFICOS ANIMADOS (#9/#10) — MODO: {cfg.nome.upper()}")
    print("=" * 78)
    print(f"Origem: {origem_txt} | dt = {cfg.dt} s ({len(traj)} amostras)")
    print(
        f"Ganhos PID: Kp={cfg.ganhos.kp:.3f}, Ki={cfg.ganhos.ki:.3f}, Kd={cfg.ganhos.kd:.3f} | "
        f"MF={margem_fase:.1f}°"
    )
    print("Avaliação oficial do painel (simulador/requisitos.py):")
    print(f"  1. Tempo de subida (10–90%)    : {res_final.t_r:.4f} s -> {res_final.status_tr.value}")
    print(f"  2. Tempo de acomodação (±2%)   : {res_final.t_s:.4f} s -> {res_final.status_ts.value}")
    print(f"  3. Máximo sobressinal          : {res_final.m_p_pct:.2f} % -> {res_final.status_mp.value}")
    print(f"  4. Erro em regime [3,5; 4,0) s : {res_final.e_ss_deg:.4f} ° -> {res_final.status_ess.value}")
    print(
        f"  5. Recuperação (t >= 4 s)      : t_rec={res_final.t_rec:.4f} s, "
        f"e_fim={res_final.e_fim_deg:.4f} °, desvio={res_final.desvio_max_pert_deg:.2f} ° "
        f"-> {res_final.status_rec.value}"
    )
    print(
        f"  - Pico |Tc_sol|                : {float(np.max(np.abs(traj.tc_solicitado))):.3f} N·m "
        f"(tempo saturado: {sat_ms:.1f} ms)"
    )
    if metricas_backend is not None:
        print("Comparação com simulador/modelo.py (calcular_metricas):")
        print(
            f"  tr={metricas_backend.tempo_subida_s:.4f} s | "
            f"ts={metricas_backend.tempo_acomodacao_s:.4f} s | "
            f"Mp={metricas_backend.sobressinal_pct:.2f} % | "
            f"ess={metricas_backend.erro_regime_deg:.4f} ° | "
            f"trec={metricas_backend.tempo_recuperacao_pert_s:.4f} s "
            f"(desvio={metricas_backend.desvio_max_pert_deg:.2f} °)"
        )

    if args.salvar is not None:
        args.salvar.parent.mkdir(parents=True, exist_ok=True)
        anim = FuncAnimation(
            painel.fig,
            _atualizar_quadro,
            frames=indices_quadros,
            init_func=painel.limpar,
            interval=1000.0 / fps,
            blit=not args.sem_blit,
            repeat=False,
        )
        ext = args.salvar.suffix.lower()
        if ext == ".gif":
            writer = PillowWriter(fps=fps)
        elif ext == ".mp4":
            writer = FFMpegWriter(fps=fps, bitrate=2400)
        else:
            raise ValueError(f"Formato não suportado '{ext}'. Use .gif ou .mp4.")

        print(f"Exportando animação ({len(indices_quadros)} quadros, {fps} fps, {dpi} dpi) para {args.salvar} ...")
        anim.save(str(args.salvar), writer=writer, dpi=dpi)
        tam_mb = args.salvar.stat().st_size / (1024 * 1024)
        print(f"Animação salva: {args.salvar} ({tam_mb:.2f} MB)")

    if args.salvar_final is not None:
        args.salvar_final.parent.mkdir(parents=True, exist_ok=True)
        _atualizar_quadro(len(traj) - 1)
        painel.fig.savefig(str(args.salvar_final), dpi=150, facecolor=COR_FUNDO_FIGURA)
        print(f"Quadro final salvo: {args.salvar_final}")

    if modo_headless:
        plt.close(painel.fig)
    else:
        _anim_vivo = FuncAnimation(
            painel.fig,
            _atualizar_quadro,
            frames=indices_quadros,
            init_func=painel.limpar,
            interval=1000.0 / fps,
            blit=not args.sem_blit,
            repeat=False,
        )
        plt.show()
        del _anim_vivo


if __name__ == "__main__":
    main()
