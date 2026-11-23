"""Demonstração standalone dos gráficos animados e retângulo de requisitos (Issue #10).

AVISO DE INTEGRAÇÃO:
A função `simular_backend_provisorio` abaixo é um **backend provisório mínimo**
(planta G(s) = 40/s² com I·θ'' = Tc + T_pert, PID ilustrativo com derivada sobre a
medida, saturação simétrica ±2,943 N·m e perturbação de +0,05 N·m em 4–10 s) criado
apenas para validar e demonstrar `simulador/graficos.py` enquanto o backend oficial
(`simulador/modelo.py` — Issue #9, @joaovitor3105) e o layout principal
(`simulador/main.py` — Issue #12, @BernardoSilvaAndrade) ainda não foram integrados.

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


@dataclass(frozen=True)
class ConfigModoDemo:
    """Configuração de ganhos e escala fixa para os modos de demonstração."""

    nome: str
    kp: float
    ki: float
    kd: float
    ylim_theta: tuple[float, float]
    zoom_saturacao_s: float | None
    ylim_zoom_torque: tuple[float, float]
    titulo: str
    descricao_curta: str
    nota_rodape: str


# Modos de demonstração (substituídos pelo backend da Issue #9 na integração final)
# Nota sobre o modo `saturacao`:
# Alocação rápida e bem amortecida (ω_n = 40 rad/s, ζ = 0,80 → Kp = 40,00, Kd = 1,60,
# Ki = 10,00; MF = 69,8°), com derivada na medida e anti-windup por clamping condicional.
# Como I = 0,025 kg·m² implica aceleração máxima α_max = 40 * 2,943 = 117,7 rad/s² (6745 °/s²),
# qualquer resposta bem amortecida para 0° → 10° satura fisicamente por dezenas de ms no
# arranque (aqui Tc_sol = +6,98 N·m grampeado em +2,943 N·m por 17,6 ms); por isso o modo
# ativa o zoom de 0–80 ms no Gráfico 2, evidenciando Tc_solicitado vs Tc_aplicado mantendo
# θ(t) suave e a escala padrão [-2°, 14°].
MODOS_DEMO: dict[str, ConfigModoDemo] = {
    "nominal": ConfigModoDemo(
        nome="nominal",
        kp=8.00,
        ki=8.00,
        kd=0.90,
        ylim_theta=(-2.0, 14.0),
        zoom_saturacao_s=None,
        ylim_zoom_torque=(-2.0, 7.8),
        titulo="Drone Quadricóptero (Tema 1) — Simulação Animada (Modo Nominal)",
        descricao_curta="PID ilustrativo nominal — todos os requisitos atendidos sem saturação",
        nota_rodape="Backend provisório (#10)",
    ),
    "saturacao": ConfigModoDemo(
        nome="saturacao",
        kp=40.00,
        ki=10.00,
        kd=1.60,
        ylim_theta=(-2.0, 14.0),
        zoom_saturacao_s=0.08,
        ylim_zoom_torque=(-2.0, 7.8),
        titulo="Drone Quadricóptero (Tema 1) — Demonstração de Saturação do Atuador",
        descricao_curta="PID rápido e amortecido (ωn=40 rad/s, ζ=0,80) c/ anti-windup — saturação limpa em +2,943 N·m",
        nota_rodape="Anti-windup (clamping)",
    ),
}


@dataclass(frozen=True)
class TrajetoriaProvisoria:
    """Séries temporais completas do backend provisório (contrato da Seção 6.2)."""

    t: "np.ndarray"
    theta: "np.ndarray"
    theta_ref: "np.ndarray"
    tc_solicitado: "np.ndarray"
    tc_aplicado: "np.ndarray"
    saturado: "np.ndarray"
    t_pert: "np.ndarray"


def simular_backend_provisorio(
    kp: float,
    ki: float,
    kd: float,
    dt: float = 0.0005,
) -> TrajetoriaProvisoria:
    """Backend provisório (substituir por `simulador/modelo.py` da Issue #9).

    Dinâmica oficial do relatório:
        I * d²theta/dt² = Tc_aplicado(t) + T_pert(t),  I = 0,025 kg·m²  (G(s) = 40/s²)
    com T_pert(t) = +0,05 N·m para t ∈ [4, 10] s, PID com derivada sobre a medida
    (-kd * omega), saturação simétrica em ±2,943 N·m e anti-windup por clamping.
    """
    import numpy as np

    n_passos = int(round(TEMPO_TOTAL_S / dt)) + 1
    t = np.linspace(0.0, TEMPO_TOTAL_S, n_passos)

    theta_rad = np.zeros(n_passos)
    tc_sol = np.zeros(n_passos)
    tc_apl = np.zeros(n_passos)
    saturado = np.zeros(n_passos, dtype=bool)
    t_pert = np.where(t >= TEMPO_PERTURBACAO_S, TORQUE_PERTURBACAO_NM, 0.0)
    theta_ref = np.full(n_passos, THETA_REF_DEG)

    th = math.radians(THETA_INICIAL_DEG)
    om = 0.0
    integral_erro = 0.0

    for k in range(n_passos):
        erro = THETA_REF_RAD - th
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

            # Integração exata sob aceleração angular constante no passo dt
            acc = (u_apl + t_pert[k]) / INERCIA_PITCH
            th = th + om * dt + 0.5 * acc * (dt ** 2)
            om = om + acc * dt

    return TrajetoriaProvisoria(
        t=t,
        theta=np.degrees(theta_rad),
        theta_ref=theta_ref,
        tc_solicitado=tc_sol,
        tc_aplicado=tc_apl,
        saturado=saturado,
        t_pert=t_pert,
    )


def _construir_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Demo standalone dos gráficos animados + retângulo de requisitos (Issue #10)."
    )
    parser.add_argument(
        "--modo",
        choices=tuple(MODOS_DEMO.keys()),
        default="nominal",
        help="Cenário de demonstração: 'nominal' (padrão) ou 'saturacao'.",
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
    import numpy as np

    from simulador.graficos import COR_FUNDO_FIGURA, PainelGraficos, fmt_br

    fps = args.fps if args.fps is not None else (15 if args.salvar is not None else 30)
    dpi = args.dpi if args.dpi is not None else (85 if args.salvar is not None else 120)

    # 1) Simular trajetória com o backend provisório (passo fino p/ nitidez no zoom de saturação)
    dt_sim = 0.0002 if cfg.zoom_saturacao_s is not None else 0.0005
    traj = simular_backend_provisorio(cfg.kp, cfg.ki, cfg.kd, dt=dt_sim)
    margem_fase = calcular_margem_fase_pid(cfg.kp, cfg.ki, cfg.kd)
    res_final = avaliar_requisitos(traj.t, traj.theta)

    subtitulo = (
        f"Planta G(s) = 40/s² (I·θ'' = Tc + T_pert)  |  Degrau 0° → 10°  |  "
        f"Vento +{fmt_br(TORQUE_PERTURBACAO_NM, 2)} N·m (4–10 s)  |  "
        f"PID provisório (Kp={fmt_br(cfg.kp)}, Ki={fmt_br(cfg.ki)}, Kd={fmt_br(cfg.kd)})"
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
    indices_sim = np.round(np.linspace(0, len(traj.t) - 1, n_quadros_sim)).astype(int)
    # Pausa curta no quadro final ao exportar GIF/MP4 para leitura confortável do veredito
    quadros_pausa = int(round(1.5 * fps)) if args.salvar is not None else 0
    indices_quadros = np.concatenate(
        [indices_sim, np.full(quadros_pausa, len(traj.t) - 1, dtype=int)]
    )

    def _atualizar_quadro(idx_fim: int):
        sl = slice(0, int(idx_fim) + 1)
        return painel.definir_historico(
            t=traj.t[sl],
            theta=traj.theta[sl],
            theta_ref=traj.theta_ref[sl],
            tc_solicitado=traj.tc_solicitado[sl],
            tc_aplicado=traj.tc_aplicado[sl],
            saturado=traj.saturado[sl],
            t_pert=traj.t_pert[sl],
        )

    # Resumo numérico no terminal
    sat_ms = float(np.sum(traj.saturado)) * float(traj.t[1] - traj.t[0]) * 1000.0
    print("=" * 74)
    print(f"DEMO GRÁFICOS ANIMADOS (#10) — MODO: {cfg.nome.upper()}")
    print("=" * 74)
    print(f"Ganhos PID provisórios: Kp={cfg.kp:.2f}, Ki={cfg.ki:.2f}, Kd={cfg.kd:.2f} | MF={margem_fase:.1f}°")
    print(f"  1. Tempo de subida (10–90%)    : {res_final.t_r} s -> {res_final.status_tr.value}")
    print(f"  2. Tempo de acomodação (±2%)   : {res_final.t_s} s -> {res_final.status_ts.value}")
    print(f"  3. Máximo sobressinal          : {res_final.m_p_pct:.2f} % -> {res_final.status_mp.value}")
    print(f"  4. Erro em regime [3,5; 4,0) s : {res_final.e_ss_deg:.4f} ° -> {res_final.status_ess.value}")
    print(
        f"  5. Recuperação (t >= 4 s)      : t_rec={res_final.t_rec} s, "
        f"e_fim={res_final.e_fim_deg:.4f} °, desvio={res_final.desvio_max_pert_deg:.2f} ° "
        f"-> {res_final.status_rec.value}"
    )
    print(
        f"  - Pico |Tc_sol|                : {float(np.max(np.abs(traj.tc_solicitado))):.3f} N·m "
        f"(tempo saturado: {sat_ms:.1f} ms)"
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
        _atualizar_quadro(len(traj.t) - 1)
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
