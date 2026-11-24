"""Itens 16 a 24 aplicados ao controlador PID — Teoria de Controle (Tema 1: Drone Quadricóptero).

Planta (Seção 1): G(s) = 40/s^2, com I*theta'' = Tc_aplicado + T_pert.
Controlador ideal: C(s) = K_P + K_I/s + K_D s.

A equação característica de 3ª ordem é comparada com
    (s^2 + 2 ζ ω_n s + ω_n^2)(s + p) = 0
e os ganhos saem por igualdade de coeficientes (alocação de polos).

A simulação realizável usa derivada sobre a medida (-K_D * omega), saturação
|Tc| <= 2,943 N·m e anti-windup por clamping, como em simulador/modelo.py.
O impulso derivativo do degrau (derivada sobre o erro) é tratado à parte.

Gera fig17 a fig21 em relatorio/figuras/ e teoria/resultados_PID.json.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (  # noqa: E402
    EMPUXO_MOTOR_MAX_N,
    EMPUXO_MOTOR_MIN_N,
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
from teoria.itens_11_a_24_controladores_P_e_PI import (  # noqa: E402
    calcular_metricas_especificacao,
    empuxos_motores,
    formatar_polos,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = Path(__file__).resolve().parent / "resultados_PID.json"

K_PLANTA: float = 1.0 / INERCIA_PITCH  # 40

# (zeta, wn, p, rótulo). PID-3 é o projeto final para o simulador.
PROJETOS: list[tuple[float, float, float, str]] = [
    (0.7, 4.0, 1.0, "PID-1"),
    (2.4, 5.0, 8.0, "PID-2"),
    (2.4, 5.0, 12.0, "PID-3"),
]
CORES = ["#0EA5E9", "#D97706", "#059669"]


def ganhos_de_polos(zeta: float, wn: float, polo: float) -> tuple[float, float, float]:
    """Iguala s^3 + 40 Kd s^2 + 40 Kp s + 40 Ki a (s^2 + 2 ζ ωn s + ωn^2)(s + p)."""
    kd = (2.0 * zeta * wn + polo) / K_PLANTA
    kp = (wn**2 + 2.0 * zeta * wn * polo) / K_PLANTA
    ki = (wn**2 * polo) / K_PLANTA
    return kp, ki, kd


GANHOS_PID: list[tuple[float, float, float, str]] = [
    (*ganhos_de_polos(z, wn, p), rot) for z, wn, p, rot in PROJETOS
]


def analise_analitica(kp: float, ki: float, kd: float) -> dict[str, Any]:
    polos = np.roots([1.0, K_PLANTA * kd, K_PLANTA * kp, K_PLANTA * ki])
    zeros_erro = np.roots([kd, kp, ki])  # derivada sobre o erro
    zero_medida = -ki / kp  # derivada sobre a medida: numerador Kp s + Ki
    wpc = math.sqrt(ki / kd)
    l_pc = K_PLANTA * kp * kd / ki
    # Reduzir o ganho de malha abaixo deste fator torna o sistema instável (Routh).
    k_crit = ki / (K_PLANTA * kd * kp)
    mg_reducao_db = -20.0 * math.log10(k_crit)

    coef = [
        1.0,
        -(K_PLANTA * kd) ** 2,
        2.0 * (K_PLANTA**2) * kd * ki - (K_PLANTA * kp) ** 2,
        -(K_PLANTA * ki) ** 2,
    ]
    raizes = np.roots(coef)
    cruzamentos = []
    for raiz in raizes:
        if abs(raiz.imag) < 1e-6 and raiz.real > 0:
            w = math.sqrt(float(raiz.real))
            real = -K_PLANTA * kp / w**2
            imag = K_PLANTA * (ki - kd * w**2) / w**3
            fase = math.degrees(math.atan2(imag, real))
            if fase > 0:
                fase -= 360.0
            cruzamentos.append((w, 180.0 + fase))
    w_cg, mf = max(cruzamentos, key=lambda item: item[0])
    return {
        "polos": polos,
        "zeros_erro": zeros_erro,
        "zero_medida": zero_medida,
        "w_pc": wpc,
        "l_pc": l_pc,
        "mg_reducao_db": mg_reducao_db,
        "w_cg": w_cg,
        "mf": mf,
        "impulso_derivativo_Nms": kd * THETA_REF_RAD,
        "tc_inicial_medida_Nm": kp * THETA_REF_RAD,
    }


def simular(
    kp: float,
    ki: float,
    kd: float,
    saturar: bool,
    com_perturbacao: bool = True,
    chute_no_degrau: bool = False,
    dt: float = 1e-4,
) -> dict[str, np.ndarray]:
    """Integra a malha. O modo realizável replica simulador/modelo.py: chute só em t = 0."""
    n = int(round(TEMPO_TOTAL_S / dt)) + 1
    t = np.arange(n) * dt
    theta_hist = np.zeros(n)
    tc_sol = np.zeros(n)
    tc_apl = np.zeros(n)
    theta = omega = integ = 0.0
    for k in range(n):
        erro = THETA_REF_RAD - theta
        derivada = erro / dt if (chute_no_degrau and t[k] < 1e-9) else -omega
        u = kp * erro + ki * integ + kd * derivada
        if saturar:
            ua = float(np.clip(u, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM))
            empurra = (u > TORQUE_MAX_HOVER_NM and erro > 0.0) or (u < TORQUE_MIN_HOVER_NM and erro < 0.0)
            if not empurra:
                integ += erro * dt
        else:
            ua = u
            integ += erro * dt
        tp = TORQUE_PERTURBACAO_NM if (com_perturbacao and t[k] >= TEMPO_PERTURBACAO_S) else 0.0
        theta_hist[k] = theta
        tc_sol[k] = u
        tc_apl[k] = ua
        omega += (ua + tp) / INERCIA_PITCH * dt
        theta += omega * dt
    fd, ft = empuxos_motores(tc_apl)
    return {
        "t": t,
        "theta_deg": np.degrees(theta_hist),
        "tc_sol": tc_sol,
        "tc_apl": tc_apl,
        "saturado": np.abs(tc_sol - tc_apl) > 1e-9,
        "fd": fd,
        "ft": ft,
    }


def atende(m: dict[str, Any], mf: float) -> bool:
    return (
        m["t_r_s"] is not None
        and m["t_r_s"] <= REQ_TEMPO_SUBIDA_MAX_S
        and m["t_s_s"] is not None
        and m["t_s_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
        and m["M_p_pct"] <= REQ_SOBRESSINAL_MAX_PCT
        and m["e_ss_deg"] <= REQ_ERRO_REGIME_MAX_DEG
        and m["t_rec_s"] is not None
        and m["t_rec_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
        and m["e_fim_deg"] <= REQ_ERRO_REGIME_MAX_DEG
        and mf >= REQ_MARGEM_FASE_MIN_DEG
    )


def _salvar(fig: plt.Figure, nome: str) -> Path:
    caminho = FIG_DIR / nome
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def fig17_lgr() -> Path:
    fig, ax = plt.subplots(figsize=(9.2, 5.8), dpi=180)
    ks = np.geomspace(0.03, 4.0, 240)
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        ramos_re: list[list[float]] = [[] for _ in range(3)]
        ramos_im: list[list[float]] = [[] for _ in range(3)]
        anteriores: np.ndarray | None = None
        for k in ks:
            polos = np.roots([1.0, k * K_PLANTA * kd, k * K_PLANTA * kp, k * K_PLANTA * ki])
            if anteriores is None:
                polos = polos[np.argsort(polos.real)]
            else:
                ordem = []
                restantes = list(polos)
                for anterior in anteriores:
                    indice = min(range(len(restantes)), key=lambda j: abs(restantes[j] - anterior))
                    ordem.append(restantes.pop(indice))
                polos = np.array(ordem)
            anteriores = polos
            for i, polo in enumerate(polos):
                ramos_re[i].append(float(polo.real))
                ramos_im[i].append(float(polo.imag))
        for i in range(3):
            ax.plot(
                ramos_re[i],
                ramos_im[i],
                linestyle="none",
                marker=".",
                color=cor,
                ms=2.4,
                label=rot if i == 0 else None,
            )
        fechados = analise_analitica(kp, ki, kd)["polos"]
        ax.plot(fechados.real, fechados.imag, "x", color=cor, ms=10, mew=2.4)
        zeros = np.roots([kd, kp, ki])
        ax.plot(zeros.real, zeros.imag, "o", mfc="white", mec=cor, ms=7, mew=1.6)
    ax.plot(0, 0, "x", color="black", ms=12, mew=2.4, label="Polo triplo de MA (s = 0)")
    ax.axhline(0, color="#334155", lw=0.8)
    ax.axvline(0, color="#334155", lw=0.8)
    ax.set_xlim(-40, 3)
    ax.set_ylim(-8, 8)
    ax.set_xlabel(r"Re$(s)$ [s$^{-1}$]")
    ax.set_ylabel(r"Im$(s)$ [rad/s]")
    ax.set_title(r"Fig. 17 — LGR do PID: $L(s)=40(K_D s^2+K_P s+K_I)/s^3$, ganho variando")
    ax.grid(True)
    ax.legend(loc="lower left", fontsize=8.5)
    return _salvar(fig, "fig17_lgr_controlador_PID.png")


def fig18_degrau(sims_id: dict, sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.6), dpi=180)
    ax.axhspan(THETA_REF_DEG * 0.98, THETA_REF_DEG * 1.02, color="#22C55E", alpha=0.15, label="Faixa de ±2%")
    ax.axhline(THETA_REF_DEG * 1.10, color="#DC2626", ls="--", lw=1, label=r"Limite $M_p = 10\%$")
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2, label=r"Referência $10^\circ$")
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        m = sims_id[rot]["t"] < TEMPO_PERTURBACAO_S
        ax.plot(sims_id[rot]["t"][m], sims_id[rot]["theta_deg"][m], color=cor, lw=1.3, ls="--", label=f"{rot} linear")
        m = sims_re[rot]["t"] < TEMPO_PERTURBACAO_S
        ax.plot(sims_re[rot]["t"][m], sims_re[rot]["theta_deg"][m], color=cor, lw=2.2, label=f"{rot} realizável")
    ax.set_xlim(0, 4)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 18 — Resposta ao degrau de $10^\circ$ com PID (antes da perturbação)")
    ax.grid(True)
    ax.legend(fontsize=8, loc="lower right", ncol=2)
    return _salvar(fig, "fig18_resposta_degrau_PID.png")


def fig19_bode() -> Path:
    w = np.logspace(-1, 2.5, 2000)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.2, 7.0), dpi=180, sharex=True)
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        real = -K_PLANTA * kp / w**2
        imag = K_PLANTA * (ki - kd * w**2) / w**3
        fase = np.degrees(np.arctan2(imag, real))
        fase = np.where(fase > 0, fase - 360.0, fase)
        an = analise_analitica(kp, ki, kd)
        a1.semilogx(w, 20 * np.log10(np.hypot(real, imag)), color=cor, lw=2, label=rot)
        a2.semilogx(w, fase, color=cor, lw=2, label=f"{rot}: MF = {an['mf']:.1f}°")
        a1.axvline(an["w_cg"], color=cor, ls=":", lw=1)
        a2.axvline(an["w_cg"], color=cor, ls=":", lw=1)
    a1.axhline(0, color="black", lw=0.9)
    a2.axhline(-180, color="black", lw=0.9)
    a2.axhline(-180 + REQ_MARGEM_FASE_MIN_DEG, color="#DC2626", ls="--", lw=1, label="MF mínima (45°)")
    a1.set_ylabel("|L(jω)| [dB]")
    a2.set_ylabel("∠L(jω) [°]")
    a2.set_xlabel("ω [rad/s]")
    a1.set_title("Fig. 19 — Bode de malha aberta compensada com PID")
    for eixo in (a1, a2):
        eixo.grid(True, which="both")
    a1.legend(fontsize=9)
    a2.legend(fontsize=8.5, loc="lower right")
    return _salvar(fig, "fig19_bode_PID.png")


def fig20_torque(sims_re: dict) -> Path:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.6, 7.2), dpi=180, sharex=True)
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        s = sims_re[rot]
        a1.plot(s["t"], s["tc_apl"], color=cor, lw=2, label=rot)
        a2.plot(s["t"], s["fd"], color=cor, lw=1.8, label=f"{rot} $F_d$")
        a2.plot(s["t"], s["ft"], color=cor, lw=1.8, ls="-.", label=f"{rot} $F_t$")
    for lim in (TORQUE_MAX_HOVER_NM, TORQUE_MIN_HOVER_NM):
        a1.axhline(lim, color="#DC2626", ls="--", lw=1)
    for lim in (EMPUXO_MOTOR_MIN_N, EMPUXO_MOTOR_MAX_N):
        a2.axhline(lim, color="#DC2626", ls="--", lw=1)
    a1.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a2.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a1.set_xlim(0, 6)
    a1.set_ylabel(r"$T_c$ aplicado [N·m]")
    a2.set_ylabel("Empuxo por motor [N]")
    a2.set_xlabel("Tempo [s]")
    a1.set_title("Fig. 20 — Torque de controle e empuxo dos motores com PID")
    a1.grid(True)
    a2.grid(True)
    a1.legend(fontsize=8.5, loc="upper right")
    a2.legend(fontsize=8, ncol=3, loc="upper right")
    return _salvar(fig, "fig20_torque_empuxo_PID.png")


def fig21_perturbacao(sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.4), dpi=180)
    ax.axhspan(
        THETA_REF_DEG - REQ_ERRO_REGIME_MAX_DEG,
        THETA_REF_DEG + REQ_ERRO_REGIME_MAX_DEG,
        color="#22C55E",
        alpha=0.14,
        label=r"Tolerância $|e|\leq 0{,}5^\circ$",
    )
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2)
    ax.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls="--", lw=1, label="Perturbação +0,05 N·m")
    for (_kp, _ki, _kd, rot), cor in zip(GANHOS_PID, CORES):
        s = sims_re[rot]
        m = calcular_metricas_especificacao(s)
        rec = "não recupera" if m["t_rec_s"] is None else f"recupera em {m['t_rec_s']:.2f} s"
        ax.plot(s["t"], s["theta_deg"], color=cor, lw=2, label=f"{rot}: {rec}")
    ax.set_xlim(3.5, 10)
    ax.set_ylim(8.5, 14)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 21 — Rejeição da perturbação com PID: erro final nulo")
    ax.grid(True)
    ax.legend(fontsize=9)
    return _salvar(fig, "fig21_perturbacao_PID.png")


def _r(x: Any, n: int = 4) -> Any:
    return None if x is None else round(float(x), n)


def main() -> None:
    print("=" * 78)
    print("TEORIA DE CONTROLE — TEMA 1 — ITENS 16 A 24 APLICADOS AO CONTROLADOR PID")
    print("=" * 78)
    sims_id: dict[str, dict[str, np.ndarray]] = {}
    sims_re: dict[str, dict[str, np.ndarray]] = {}
    res: dict[str, Any] = {
        "metadados": {
            "planta": "G(s) = 40/s^2",
            "controlador": "C(s) = K_P + K_I/s + K_D s",
            "malha_fechada": "den = s^3 + 40 K_D s^2 + 40 K_P s + 40 K_I",
            "alocacao": "(s^2 + 2 zeta wn s + wn^2)(s + p)",
            "simulacao_linear": "derivada na medida, sem saturação, dt = 1e-4 s",
            "simulacao_realizavel": "chute derivativo só em t = 0, anti-windup, |Tc| <= 2,943 N·m, dt = 1e-4 s",
            "projeto_final": "PID-3",
        },
        "configuracoes": [],
    }
    for zeta, wn, polo, rot in PROJETOS:
        kp, ki, kd = ganhos_de_polos(zeta, wn, polo)
        an = analise_analitica(kp, ki, kd)
        sims_id[rot] = simular(kp, ki, kd, saturar=False, chute_no_degrau=False)
        sims_re[rot] = simular(kp, ki, kd, saturar=True, chute_no_degrau=True)
        m_id = calcular_metricas_especificacao(sims_id[rot])
        m_re = calcular_metricas_especificacao(sims_re[rot])
        s = sims_re[rot]
        ok = atende(m_re, an["mf"])
        print(f"\n--- {rot}: zeta={zeta}, wn={wn}, p={polo} ---")
        print(f"  K_P = {kp:.4f} | K_I = {ki:.4f} | K_D = {kd:.4f}")
        print(f"  Polos MF: {formatar_polos(an['polos'])}")
        print(f"  Zeros (derivada no erro): {formatar_polos(an['zeros_erro'])} | zero na medida: {an['zero_medida']:.4f}")
        print(f"  Bode: w_cg = {an['w_cg']:.3f} rad/s | MF = {an['mf']:.2f}° | redução de ganho até instabilidade = {an['mg_reducao_db']:.2f} dB")
        for nome, m in (("linear", m_id), ("realizável", m_re)):
            print(
                f"  [{nome:10s}] t_r = {m['t_r_s']} | t_s = {m['t_s_s']} | M_p = {m['M_p_pct']:.2f}% | "
                f"e_ss = {m['e_ss_deg']:.4f}° | t_rec = {m['t_rec_s']} | e_fim = {m['e_fim_deg']:.4f}°"
            )
        depois = s["t"] > 1e-9
        print(f"  Tc inicial (medida) = {an['tc_inicial_medida_Nm']:.3f} N·m | impulso se derivada no erro = {an['impulso_derivativo_Nms']:.4f} N·m·s")
        print(
            f"  |Tc_sol|_max = {float(np.max(np.abs(s['tc_sol']))):.3f} N·m | "
            f"|Tc_apl|_max = {float(np.max(np.abs(s['tc_apl']))):.3f} N·m | "
            f"|Tc_apl|_max t>0 = {float(np.max(np.abs(s['tc_apl'][depois]))):.3f} N·m | "
            f"satura = {bool(np.any(s['saturado']))}"
        )
        print(f"  Empuxo [N]: Fd [{s['fd'].min():.3f}; {s['fd'].max():.3f}] Ft [{s['ft'].min():.3f}; {s['ft'].max():.3f}]")
        print(f"  Atende requisitos (realizável)? {ok}")
        res["configuracoes"].append({
            "id": f"PID_Kp{kp:.4g}_Ki{ki:.4g}_Kd{kd:.4g}",
            "controlador": "PID",
            "rotulo": rot,
            "projeto_polos": {"zeta": zeta, "wn_rad_s": wn, "polo_real": polo},
            "ganhos": {"K_P": round(kp, 4), "K_I": round(ki, 4), "K_D": round(kd, 4)},
            "ganhos_finais_simulador": rot == "PID-3",
            "estabilidade": "estável",
            "polos_malha_fechada": formatar_polos(an["polos"]),
            "zeros_derivada_no_erro": formatar_polos(an["zeros_erro"]),
            "zero_derivada_na_medida": _r(an["zero_medida"]),
            "linear": {k: _r(v) for k, v in m_id.items()},
            "realizavel": {k: _r(v) for k, v in m_re.items()},
            "t_r_s": _r(m_re["t_r_s"]),
            "t_s_s": _r(m_re["t_s_s"]),
            "M_p_pct": _r(m_re["M_p_pct"]),
            "e_ss_deg": _r(m_re["e_ss_deg"]),
            "t_rec_s": _r(m_re["t_rec_s"]),
            "e_fim_deg": _r(m_re["e_fim_deg"]),
            "margem_fase_deg": _r(an["mf"], 2),
            "omega_cg_rad_s": _r(an["w_cg"]),
            "margem_reducao_ganho_dB": _r(an["mg_reducao_db"], 2),
            "margem_aumento_ganho": "infinita",
            "impulso_derivativo_no_erro_Nms": _r(an["impulso_derivativo_Nms"]),
            "torque_inicial_derivada_na_medida_Nm": _r(an["tc_inicial_medida_Nm"]),
            "torque_max_solicitado_Nm": _r(np.max(np.abs(s["tc_sol"]))),
            "torque_max_aplicado_Nm": _r(np.max(np.abs(s["tc_apl"]))),
            "torque_max_aplicado_apos_degrau_Nm": _r(np.max(np.abs(s["tc_apl"][s["t"] > 1e-9]))),
            "saturacao_ocorre": bool(np.any(s["saturado"])),
            "empuxo_motor_min_N": _r(min(float(s["fd"].min()), float(s["ft"].min()))),
            "empuxo_motor_max_N": _r(max(float(s["fd"].max()), float(s["ft"].max()))),
            "atende_requisitos": ok,
        })

    figs = [
        fig17_lgr(),
        fig18_degrau(sims_id, sims_re),
        fig19_bode(),
        fig20_torque(sims_re),
        fig21_perturbacao(sims_re),
    ]
    for caminho in figs:
        print(f"Figura salva: {caminho.relative_to(ROOT_DIR)}")
    with JSON_OUT.open("w", encoding="utf-8") as arquivo:
        json.dump(res, arquivo, ensure_ascii=False, indent=2)
    print(f"JSON salvo em: {JSON_OUT.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
