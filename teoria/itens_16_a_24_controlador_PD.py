"""Itens 16 a 24 aplicados ao controlador PD — Teoria de Controle (Tema 1: Drone Quadricóptero).

Planta (Seção 1): G(s) = 1/(I s^2) = 40/s^2, com I*theta'' = Tc_aplicado + T_pert.
Controlador ideal: C(s) = K_P + K_D s (forma exigida pela disciplina, sem filtro derivativo).

Duas simulações são feitas para cada configuração:
  * "ideal" (linear, contínua): malha fechada exata
        Theta(s) = 40 (K_D s + K_P) / (s^2 + 40 K_D s + 40 K_P) * R(s)
                 + 40 / (s^2 + 40 K_D s + 40 K_P) * T_pert(s)
    O termo K_D * de/dt aplica um impulso K_D*theta_ref*delta(t) em t = 0 (zero em -K_P/K_D).
  * "realizável" (não linear, passo fixo dt = 0,1 ms): derivada discreta do erro
    (e[k]-e[k-1])/dt — o "chute derivativo" em t = 0 é limitado pela saturação
    |Tc| <= 2,943 N·m, exatamente como em `simulador/modelo.py`.

Gera fig12 a fig16 em `relatorio/figuras/` e `teoria/resultados_PD.json` (Itens 25-26).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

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

# Reaproveita estilo, distribuição de empuxo e métricas da seção P/PI (mesma especificação §4.3)
from teoria.itens_11_a_24_controladores_P_e_PI import (  # noqa: E402
    calcular_metricas_especificacao,
    empuxos_motores,
    formatar_polos,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = Path(__file__).resolve().parent / "resultados_PD.json"

K_PLANTA: float = 1.0 / INERCIA_PITCH  # 40

# (K_P, K_D, rótulo). PD-3 é o projeto final (ver Item 18 no relatório).
GANHOS_PD: list[tuple[float, float, str]] = [
    (0.4, 0.14, "PD-1"),
    (2.0, 0.40, "PD-2"),
    (6.0, 1.20, "PD-3"),
]
CORES_PD = ["#0EA5E9", "#D97706", "#059669"]

ZETA_REQ = abs(math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) / math.sqrt(
    math.pi**2 + math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0) ** 2
)
SIGMA_REQ = -4.0 / REQ_TEMPO_ACOMODACAO_MAX_S
KP_MIN_PERT = TORQUE_PERTURBACAO_NM / math.radians(REQ_ERRO_REGIME_MAX_DEG)  # 5,73 N·m/rad


# ============================================================================
# Análise analítica
# ============================================================================


def analise_analitica(kp: float, kd: float) -> dict[str, Any]:
    a1, a0 = K_PLANTA * kd, K_PLANTA * kp
    polos = np.roots([1.0, a1, a0])
    wn = math.sqrt(a0)
    zeta = a1 / (2.0 * wn)
    # |L(jw)| = 1  ->  w^4 - (40 Kd)^2 w^2 - (40 Kp)^2 = 0
    w2 = (a1**2 + math.sqrt(a1**4 + 4.0 * a0**2)) / 2.0
    w_cg = math.sqrt(w2)
    mf = math.degrees(math.atan2(kd * w_cg, kp))  # fase = -180° + atan(Kd w / Kp)
    e_pert_rad = TORQUE_PERTURBACAO_NM / kp
    return {
        "polos": polos,
        "wn": wn,
        "zeta": zeta,
        "zero": -kp / kd,
        "w_cg": w_cg,
        "mf": mf,
        "e_pert_deg": math.degrees(e_pert_rad),
        "tc_0plus_ideal": kp * THETA_REF_RAD - kd * a1 * THETA_REF_RAD,
    }


# ============================================================================
# Simulações
# ============================================================================


def simular_ideal(kp: float, kd: float, t_final: float = TEMPO_TOTAL_S, dt: float = 1e-4) -> dict[str, np.ndarray]:
    """Resposta linear exata (sem saturação), incluindo o zero do PD."""
    t = np.arange(0.0, t_final + dt / 2, dt)
    den = [1.0, K_PLANTA * kd, K_PLANTA * kp]
    ref = np.full_like(t, THETA_REF_RAD)
    pert = np.where(t >= TEMPO_PERTURBACAO_S, TORQUE_PERTURBACAO_NM, 0.0)
    _, th_r, _ = signal.lsim(([K_PLANTA * kd, K_PLANTA * kp], den), ref, t)
    _, th_p, _ = signal.lsim(([K_PLANTA], den), pert, t)
    th = th_r + th_p
    omega = np.gradient(th, t)
    e = THETA_REF_RAD - th
    tc = kp * e - kd * omega  # para t > 0 (o impulso em t = 0 é tratado à parte)
    fd, ft = empuxos_motores(tc)
    return {"t": t, "theta_rad": th, "theta_deg": np.degrees(th), "tc_sol": tc, "tc_apl": tc, "fd": fd, "ft": ft}


def simular_realizavel(
    kp: float, kd: float, com_perturbacao: bool = True, t_final: float = TEMPO_TOTAL_S, dt: float = 1e-4
) -> dict[str, np.ndarray]:
    """Passo fixo (Euler semi-implícito) com derivada discreta do erro e saturação."""
    n = int(round(t_final / dt)) + 1
    t = np.arange(n) * dt
    th = np.zeros(n)
    tc_sol = np.zeros(n)
    tc_apl = np.zeros(n)
    theta, omega, e_ant = 0.0, 0.0, 0.0  # erro anterior = 0 (theta_ref = 0 antes de t = 0)
    for k in range(n):
        e = THETA_REF_RAD - theta
        de = (e - e_ant) / dt
        e_ant = e
        u = kp * e + kd * de
        ua = min(max(u, TORQUE_MIN_HOVER_NM), TORQUE_MAX_HOVER_NM)
        tp = TORQUE_PERTURBACAO_NM if (com_perturbacao and t[k] >= TEMPO_PERTURBACAO_S) else 0.0
        th[k], tc_sol[k], tc_apl[k] = theta, u, ua
        omega += (ua + tp) / INERCIA_PITCH * dt
        theta += omega * dt
    fd, ft = empuxos_motores(tc_apl)
    return {
        "t": t,
        "theta_rad": th,
        "theta_deg": np.degrees(th),
        "tc_sol": tc_sol,
        "tc_apl": tc_apl,
        "saturado": np.abs(tc_sol) > TORQUE_MAX_HOVER_NM + 1e-12,
        "fd": fd,
        "ft": ft,
    }


def atende(m: dict[str, Any], mf: float, e_pert: float) -> bool:
    return (
        m["t_r_s"] is not None
        and m["t_r_s"] <= REQ_TEMPO_SUBIDA_MAX_S
        and m["t_s_s"] is not None
        and m["t_s_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
        and m["M_p_pct"] <= REQ_SOBRESSINAL_MAX_PCT
        and m["e_ss_deg"] <= REQ_ERRO_REGIME_MAX_DEG
        and mf >= REQ_MARGEM_FASE_MIN_DEG
        and e_pert <= REQ_ERRO_REGIME_MAX_DEG
        # Item 16(f): recuperação à faixa de ±2% em até 2 s após a perturbação
        and m["t_rec_s"] is not None
        and m["t_rec_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
    )


# ============================================================================
# Figuras
# ============================================================================


def _salvar(fig: plt.Figure, nome: str) -> Path:
    caminho = FIG_DIR / nome
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def fig12_lgr_pd() -> Path:
    fig, ax = plt.subplots(figsize=(9.2, 5.8), dpi=180)
    tan_req = math.sqrt(1 - ZETA_REQ**2) / ZETA_REQ
    sg = np.linspace(-80, SIGMA_REQ, 400)
    ax.fill_between(sg, sg * tan_req, -sg * tan_req, color="#22C55E", alpha=0.14,
                    label=rf"Região desejada ($\sigma\leq{SIGMA_REQ:.1f}$, $\zeta\geq{ZETA_REQ:.3f}$)")
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        z = kp / kd
        # LGR de L(s) = 40 K_D (s + z)/s^2 variando K_D (z fixo): círculo centro -z, raio z + eixo real s < -2z
        ang = np.linspace(0, 2 * np.pi, 400)
        ax.plot(-z + z * np.cos(ang), z * np.sin(ang), color=cor, lw=1.5, label=f"LGR {rot} (zero em $s=-{z:.2f}$)")
        ax.plot([-2 * z, -80], [0, 0], color=cor, lw=1.5)
        ax.plot(-z, 0, "o", mfc="white", mec=cor, ms=8, mew=2)
        p = analise_analitica(kp, kd)["polos"]
        ax.plot(p.real, p.imag, "x", color=cor, ms=11, mew=2.6,
                label=f"Polos MF {rot}: " + ", ".join(formatar_polos(p)))
    ax.plot(0, 0, "x", color="black", ms=12, mew=2.5, label="Polo duplo de MA ($s=0$)")
    ax.axhline(0, color="#334155", lw=0.8)
    ax.axvline(0, color="#334155", lw=0.8)
    ax.set_xlim(-60, 4)
    ax.set_ylim(-14, 14)
    ax.set_xlabel(r"Re$(s)$ [s$^{-1}$]")
    ax.set_ylabel(r"Im$(s)$ [rad/s]")
    ax.set_title("Fig. 12 — LGR do sistema compensado com PD: $L(s)=40(K_Ds+K_P)/s^2$")
    ax.grid(True)
    ax.legend(loc="lower left", fontsize=8.2)
    return _salvar(fig, "fig12_lgr_controlador_PD.png")


def fig13_degrau(sims_id: dict, sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.6), dpi=180)
    ax.add_patch(plt.Rectangle((0, THETA_REF_DEG * 0.98), TEMPO_PERTURBACAO_S, THETA_REF_DEG * 0.04,
                               color="#22C55E", alpha=0.15, label="Faixa de ±2%"))
    ax.axhline(THETA_REF_DEG * (1 + REQ_SOBRESSINAL_MAX_PCT / 100), color="#DC2626", ls="--", lw=1,
               label=r"Limite $M_p = 10\%$")
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2, label=r"Referência $10^\circ$")
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        s1, s2 = sims_id[rot], sims_re[rot]
        m = s1["t"] < TEMPO_PERTURBACAO_S
        ax.plot(s1["t"][m], s1["theta_deg"][m], color=cor, lw=1.4, ls="--", label=f"{rot} ideal ({kp}; {kd})")
        m = s2["t"] < TEMPO_PERTURBACAO_S
        ax.plot(s2["t"][m], s2["theta_deg"][m], color=cor, lw=2.2, label=f"{rot} realizável (saturação)")
    ax.set_xlim(0, 2.5)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 13 — Resposta ao degrau de $10^\circ$ com PD (ideal × realizável)")
    ax.grid(True)
    ax.legend(fontsize=8.5, loc="lower right", ncol=2)
    return _salvar(fig, "fig13_resposta_degrau_PD.png")


def fig14_bode() -> Path:
    w = np.logspace(-1, 3, 2000)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.2, 7.0), dpi=180, sharex=True)
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        L = K_PLANTA * (kp + 1j * kd * w) / (1j * w) ** 2
        an = analise_analitica(kp, kd)
        a1.semilogx(w, 20 * np.log10(np.abs(L)), color=cor, lw=2, label=rot)
        a2.semilogx(w, -180 + np.degrees(np.arctan2(kd * w, kp)),
                    color=cor, lw=2, label=f"{rot}: MF = {an['mf']:.1f}° em $\\omega_{{cg}}$ = {an['w_cg']:.2f} rad/s")
        a1.axvline(an["w_cg"], color=cor, ls=":", lw=1)
        a2.axvline(an["w_cg"], color=cor, ls=":", lw=1)
    a1.axhline(0, color="black", lw=0.9)
    a2.axhline(-180, color="black", lw=0.9)
    a2.axhline(-180 + REQ_MARGEM_FASE_MIN_DEG, color="#DC2626", ls="--", lw=1, label="MF mínima (45°)")
    a1.set_ylabel("|L(jω)| [dB]")
    a2.set_ylabel("∠L(jω) [°]")
    a2.set_xlabel("ω [rad/s]")
    a1.set_title("Fig. 14 — Bode de malha aberta compensada com PD (MG = ∞)")
    for a in (a1, a2):
        a.grid(True, which="both")
    a1.legend(fontsize=9)
    a2.legend(fontsize=8.5, loc="lower right")
    return _salvar(fig, "fig14_bode_PD.png")


def fig15_torque(sims_id: dict, sims_re: dict) -> Path:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.6, 7.4), dpi=180, sharex=True)
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        s1, s2 = sims_id[rot], sims_re[rot]
        a1.plot(s1["t"], s1["tc_sol"], color=cor, ls="--", lw=1.2, label=f"{rot} ideal (t>0⁺)")
        a1.plot(s2["t"], s2["tc_apl"], color=cor, lw=2, label=f"{rot} aplicado (saturado)")
        a2.plot(s2["t"], s2["fd"], color=cor, lw=1.8, label=f"{rot} $F_d$")
        a2.plot(s2["t"], s2["ft"], color=cor, lw=1.8, ls="-.", label=f"{rot} $F_t$")
    for lim in (TORQUE_MAX_HOVER_NM, TORQUE_MIN_HOVER_NM):
        a1.axhline(lim, color="#DC2626", ls="--", lw=1)
    for lim in (EMPUXO_MOTOR_MIN_N, EMPUXO_MOTOR_MAX_N):
        a2.axhline(lim, color="#DC2626", ls="--", lw=1)
    a1.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a2.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a1.set_ylim(-11, 4)
    a1.set_ylabel(r"$T_c$ [N·m]")
    a2.set_ylabel("Empuxo por motor [N]")
    a2.set_xlabel("Tempo [s]")
    a1.set_xlim(0, 1.2)
    a1.set_title("Fig. 15 — Torque de controle e empuxo dos motores com PD (zoom 0–1,2 s)")
    a1.grid(True)
    a2.grid(True)
    a1.legend(fontsize=8, ncol=2, loc="lower right")
    a2.legend(fontsize=8, ncol=3, loc="upper right")
    return _salvar(fig, "fig15_torque_empuxo_PD.png")


def fig16_perturbacao(sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.4), dpi=180)
    ax.axhspan(THETA_REF_DEG - REQ_ERRO_REGIME_MAX_DEG, THETA_REF_DEG + REQ_ERRO_REGIME_MAX_DEG,
               color="#22C55E", alpha=0.14, label=r"Tolerância $|e|\leq0{,}5^\circ$")
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2)
    ax.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls="--", lw=1, label="Perturbação +0,05 N·m")
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        s = sims_re[rot]
        e = analise_analitica(kp, kd)["e_pert_deg"]
        ax.plot(s["t"], s["theta_deg"], color=cor, lw=2, label=f"{rot}: desvio final = {e:.3f}°")
    ax.set_xlim(3.5, 10)
    ax.set_ylim(9, 18.5)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 16 — Rejeição de perturbação com PD: erro $T_{pert}/K_P \neq 0$")
    ax.grid(True)
    ax.legend(fontsize=9)
    return _salvar(fig, "fig16_perturbacao_PD.png")


# ============================================================================
# Execução por item
# ============================================================================


def _r(x: Any, n: int = 4) -> Any:
    return None if x is None else round(float(x), n)


def main() -> None:
    print("=" * 78)
    print("TEORIA DE CONTROLE — TEMA 1 — ITENS 16 A 24 APLICADOS AO CONTROLADOR PD")
    print("=" * 78)
    print(f"Planta G(s) = {K_PLANTA:.0f}/s² | C(s) = K_P + K_D s")
    print("Malha fechada: T(s) = 40(K_D s + K_P) / (s² + 40 K_D s + 40 K_P)")
    print(f"Requisito de perturbação: e_pert = T_pert/K_P <= 0,5°  =>  K_P >= {KP_MIN_PERT:.3f} N·m/rad")
    print(f"Requisito de M_p <= 10% => zeta >= {ZETA_REQ:.4f}; t_s <= 2 s => sigma <= {SIGMA_REQ:.1f}")

    sims_id, sims_re, sims_re_sp = {}, {}, {}
    res: dict[str, Any] = {
        "metadados": {
            "planta": "G(s) = 40/s^2",
            "controlador": "C(s) = K_P + K_D s (ideal)",
            "malha_fechada": "T(s) = 40(K_D s + K_P)/(s^2 + 40 K_D s + 40 K_P)",
            "simulacao_realizavel": "derivada discreta do erro, dt = 1e-4 s, saturação |Tc| <= 2,943 N·m",
            "K_P_min_para_perturbacao": round(KP_MIN_PERT, 4),
        },
        "configuracoes": [],
    }
    for kp, kd, rot in GANHOS_PD:
        an = analise_analitica(kp, kd)
        sims_id[rot] = simular_ideal(kp, kd)
        sims_re[rot] = simular_realizavel(kp, kd)
        sims_re_sp[rot] = simular_realizavel(kp, kd, com_perturbacao=False)
        m_id = calcular_metricas_especificacao(sims_id[rot])
        m_re = calcular_metricas_especificacao(sims_re[rot])
        s = sims_re[rot]
        tsol_pos = float(np.max(np.abs(s["tc_sol"][1:])))
        ok_id = atende(m_id, an["mf"], an["e_pert_deg"])
        ok_re = atende(m_re, an["mf"], an["e_pert_deg"])
        print(f"\n--- {rot}: K_P = {kp}, K_D = {kd} ---")
        print(f"  Polos MF: {formatar_polos(an['polos'])} | wn = {an['wn']:.3f} rad/s | zeta = {an['zeta']:.3f} | zero = {an['zero']:.3f}")
        print(f"  Bode: w_cg = {an['w_cg']:.3f} rad/s | MF = {an['mf']:.2f}° | MG = inf")
        for nome, m in (("ideal", m_id), ("realizável", m_re)):
            print(f"  [{nome:10s}] t_r = {m['t_r_s']:.3f} s | t_s = {m['t_s_s']:.3f} s | M_p = {m['M_p_pct']:.2f}% | "
                  f"e_ss = {m['e_ss_deg']:.4f}° | e_fim(pert) = {m['e_fim_deg']:.4f}° | t_rec = {m['t_rec_s']}")
        print(f"  Impulso derivativo ideal em t=0: {kd * THETA_REF_RAD:.4f} N·m·s | Tc(0+) ideal = {an['tc_0plus_ideal']:.3f} N·m")
        print(f"  Realizável: |Tc_sol| em t=0 = {abs(s['tc_sol'][0]):.1f} N·m (chute) | max |Tc_sol| t>0 = {tsol_pos:.3f} N·m")
        print(f"  Empuxo por motor: [{s['fd'].min():.3f}; {s['fd'].max():.3f}] / [{s['ft'].min():.3f}; {s['ft'].max():.3f}] N")
        print(f"  Atende requisitos? ideal: {ok_id} | realizável: {ok_re}")

        res["configuracoes"].append({
            "id": f"PD_Kp{kp}_Kd{kd}",
            "controlador": "PD",
            "rotulo": f"{rot} (K_P = {kp}, K_D = {kd})",
            "ganhos": {"K_P": kp, "K_I": 0.0, "K_D": kd},
            "estabilidade": "estável",
            "polos_malha_fechada": formatar_polos(an["polos"]),
            "zero_malha_fechada": _r(an["zero"]),
            "wn_rad_s": _r(an["wn"]),
            "zeta": _r(an["zeta"]),
            "ideal": {k: _r(v) for k, v in m_id.items()},
            "realizavel": {k: _r(v) for k, v in m_re.items()},
            "t_r_s": _r(m_re["t_r_s"]),
            "t_s_s": _r(m_re["t_s_s"]),
            "M_p_pct": _r(m_re["M_p_pct"]),
            "e_ss_deg": _r(m_re["e_ss_deg"]),
            "e_pert_teorico_deg": _r(an["e_pert_deg"]),
            "margem_ganho_dB": "infinita",
            "margem_fase_deg": _r(an["mf"], 2),
            "omega_cg_rad_s": _r(an["w_cg"]),
            "impulso_derivativo_ideal_Nms": _r(kd * THETA_REF_RAD),
            "torque_ideal_0plus_Nm": _r(an["tc_0plus_ideal"]),
            "torque_max_solicitado_t_pos_Nm": _r(tsol_pos),
            "torque_max_aplicado_Nm": _r(np.max(np.abs(s["tc_apl"]))),
            "saturacao_ocorre": bool(np.any(s["saturado"])),
            "empuxo_motor_min_N": _r(min(s["fd"].min(), s["ft"].min())),
            "empuxo_motor_max_N": _r(max(s["fd"].max(), s["ft"].max())),
            "atende_requisitos_ideal": ok_id,
            "atende_requisitos": ok_re,
        })

    figs = [fig12_lgr_pd(), fig13_degrau(sims_id, sims_re_sp), fig14_bode(),
            fig15_torque(sims_id, sims_re), fig16_perturbacao(sims_re)]
    for f in figs:
        print(f"Figura salva: {f.relative_to(ROOT_DIR)}")
    with JSON_OUT.open("w", encoding="utf-8") as fp:
        json.dump(res, fp, ensure_ascii=False, indent=2)
    print(f"JSON salvo em: {JSON_OUT.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
