"""Itens 25 a 28 — Comparação final dos controladores P, PI, PD e PID (Tema 1: Drone Quadricóptero).

Lê os resultados já exportados pelas seções anteriores:
    teoria/resultados_P_PI.json  (Itens 11-24, P e PI)
    teoria/resultados_PD.json    (Itens 16-24, PD)
    teoria/resultados_PID.json   (Itens 16-24, PID)

e simula novamente um representante de cada controlador **com o mesmo modelo
realizável** (o de `teoria/itens_16_a_24_controlador_PID.py`, que replica
`simulador/modelo.py`): derivada do erro com chute só em t = 0, saturação
|Tc| <= 2,943 N·m, anti-windup por clamping e perturbação de +0,05 N·m em t >= 4 s.

Saídas:
    relatorio/figuras/fig22_comparacao_respostas.png  (Item 26 — gráfico único)
    relatorio/figuras/fig23_comparacao_perturbacao.png (Item 27)
    teoria/resultados_comparacao.json                 (Item 25 — tabela)
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (  # noqa: E402
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
from teoria.itens_11_a_24_controladores_P_e_PI import calcular_metricas_especificacao  # noqa: E402
from teoria.itens_16_a_24_controlador_PID import simular  # noqa: E402

TEORIA_DIR = Path(__file__).resolve().parent
FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = TEORIA_DIR / "resultados_comparacao.json"

# Representante de cada família: o melhor ajuste de cada seção.
# P e PI nunca atendem; escolhem-se os de maior ganho testado (mais "rápidos").
REPRESENTANTES: list[dict[str, Any]] = [
    {"rotulo": "P", "id": "P_K1.0", "arquivo": "resultados_P_PI.json", "cor": "#DC2626", "ls": ":"},
    {"rotulo": "PI", "id": "PI_Kp0.4_Ki0.2", "arquivo": "resultados_P_PI.json", "cor": "#7C3AED", "ls": "-."},
    {"rotulo": "PD", "id": "PD_Kp6.0_Kd1.2", "arquivo": "resultados_PD.json", "cor": "#D97706", "ls": "--"},
    {"rotulo": "PID", "id": "PID_Kp7.825_Ki7.5_Kd0.9", "arquivo": "resultados_PID.json", "cor": "#059669", "ls": "-"},
]

NA = "não se aplica"


def carregar_configuracoes() -> dict[str, dict[str, Any]]:
    todas: dict[str, dict[str, Any]] = {}
    for nome in ("resultados_P_PI.json", "resultados_PD.json", "resultados_PID.json"):
        with (TEORIA_DIR / nome).open(encoding="utf-8") as fp:
            for cfg in json.load(fp)["configuracoes"]:
                todas[cfg["id"]] = cfg
    return todas


def _num(x: Any) -> float | None:
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) else None


def linha_tabela(cfg: dict[str, Any]) -> dict[str, Any]:
    """Normaliza os campos dos três JSONs (cada seção usou nomes ligeiramente diferentes)."""
    g = cfg["ganhos"]
    torque = cfg.get("torque_max_aplicado_apos_degrau_Nm",
                     cfg.get("torque_max_solicitado_t_pos_Nm", cfg.get("torque_max_solicitado_total_Nm")))
    desvio = cfg.get("e_fim_deg", cfg.get("e_pert_teorico_deg"))
    mg = cfg.get("margem_aumento_ganho", cfg.get("margem_ganho_dB"))
    return {
        "id": cfg["id"],
        "controlador": cfg["controlador"],
        "rotulo": cfg["rotulo"],
        "K_P": g["K_P"],
        "K_I": g["K_I"],
        "K_D": g["K_D"],
        "estabilidade": cfg["estabilidade"],
        "t_r_s": cfg["t_r_s"],
        "t_s_s": cfg["t_s_s"],
        "M_p_pct": cfg["M_p_pct"],
        "e_ss_deg": cfg["e_ss_deg"],
        "desvio_pert_deg": desvio,
        "t_rec_s": cfg.get("t_rec_s"),
        "margem_ganho": mg,
        "margem_fase_deg": cfg["margem_fase_deg"],
        "torque_max_Nm": torque,
        "atende": bool(cfg["atende_requisitos"]),
    }


def simular_representante(cfg: dict[str, Any]) -> dict[str, np.ndarray]:
    g = cfg["ganhos"]
    return simular(g["K_P"], g["K_I"], g["K_D"], saturar=True, com_perturbacao=True, chute_no_degrau=True)


def fig22_comparacao(sims: dict[str, dict[str, np.ndarray]]) -> Path:
    fig, ax = plt.subplots(figsize=(10.4, 5.8), dpi=180)
    ax.axhspan(THETA_REF_DEG * 0.98, THETA_REF_DEG * 1.02, color="#22C55E", alpha=0.18, label="Faixa de ±2%")
    ax.axhline(THETA_REF_DEG, color="black", lw=1.3, label=r"Referência $\theta_{ref}=10^\circ$")
    ax.axhline(THETA_REF_DEG * (1 + REQ_SOBRESSINAL_MAX_PCT / 100), color="#64748B", ls="--", lw=1,
               label=r"Limite $M_p=10\%$ (11°)")
    ax.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.1, label="Perturbação +0,05 N·m (t = 4 s)")
    for rep in REPRESENTANTES:
        s = sims[rep["rotulo"]]
        fraco = rep["rotulo"] in ("P", "PI")
        ax.plot(s["t"], s["theta_deg"], color=rep["cor"], ls=rep["ls"], lw=1.3 if fraco else 2.6,
                alpha=0.55 if fraco else 1.0, label=rep["legenda"] + (" — instável" if rep["rotulo"] == "PI" else ""),
                zorder=2 if fraco else 4)
    ax.set_xlim(0, TEMPO_TOTAL_S)
    ax.set_ylim(-2, 24)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"Ângulo de pitch $\theta(t)$ [°]")
    ax.set_title(r"Fig. 22 — Comparação das respostas temporais: P × PI × PD × PID (degrau de $10^\circ$)",
                 fontweight="bold")
    ax.grid(True, ls=":", color="#CBD5E1")
    ax.legend(fontsize=8.6, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, framealpha=1)
    caminho = FIG_DIR / "fig22_comparacao_respostas.png"
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def fig23_perturbacao(sims: dict[str, dict[str, np.ndarray]]) -> Path:
    """Item 27: só PD e PID (P oscila ±10° e PI diverge; ver Fig. 22)."""
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10.4, 7.6), dpi=180, sharex=True)
    a1.axhspan(-REQ_ERRO_REGIME_MAX_DEG, REQ_ERRO_REGIME_MAX_DEG, color="#FDE68A", alpha=0.35,
               label=r"Desvio final permitido $|e|\leq0{,}5^\circ$")
    a1.axhspan(-0.02 * THETA_REF_DEG, 0.02 * THETA_REF_DEG, color="#22C55E", alpha=0.25,
               label=r"Faixa de recuperação $\pm2\%$ ($\pm0{,}2^\circ$)")
    a1.axhline(0, color="black", lw=1.1)
    a2.axhline(-TORQUE_PERTURBACAO_NM, color="black", ls=":", lw=1.2,
               label=r"$-T_{pert}=-0{,}05$ N·m (torque necessário em regime)")
    for a in (a1, a2):
        a.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.1)
        a.grid(True, ls=":", color="#CBD5E1")
    for rep in REPRESENTANTES:
        if rep["rotulo"] not in ("PD", "PID"):
            continue
        s = sims[rep["rotulo"]]
        a1.plot(s["t"], s["theta_deg"] - THETA_REF_DEG, color=rep["cor"], ls=rep["ls"], lw=2.4, label=rep["legenda"])
        a2.plot(s["t"], s["tc_apl"], color=rep["cor"], ls=rep["ls"], lw=2.2, label=rep["rotulo"])
    a1.set_xlim(3.5, TEMPO_TOTAL_S)
    a1.set_ylim(-0.3, 0.75)
    a2.set_ylim(-0.08, 0.03)
    a1.set_ylabel(r"Desvio $\theta(t)-\theta_{ref}$ [°]")
    a2.set_ylabel(r"$T_c$ aplicado [N·m]")
    a2.set_xlabel("Tempo [s]")
    a1.set_title("Fig. 23 — Rejeição da perturbação de +0,05 N·m em t = 4 s: PD × PID", fontweight="bold")
    a1.legend(fontsize=8.6, loc="upper right")
    a2.legend(fontsize=9, loc="upper right")
    caminho = FIG_DIR / "fig23_comparacao_perturbacao.png"
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def main() -> None:
    configs = carregar_configuracoes()
    tabela = [linha_tabela(c) for c in configs.values()]

    print("=" * 78)
    print("ITEM 25 — TABELA COMPARATIVA (todas as configurações das Seções 2 a 4)")
    print("=" * 78)
    for lin in tabela:
        print(f"{lin['rotulo']:<28} t_r={lin['t_r_s']!s:<8} t_s={lin['t_s_s']!s:<8} Mp={lin['M_p_pct']!s:<8} "
              f"ess={lin['e_ss_deg']!s:<8} pert={lin['desvio_pert_deg']!s:<8} MF={lin['margem_fase_deg']!s:<7} "
              f"Tc={lin['torque_max_Nm']!s:<8} atende={lin['atende']}")

    print("\n" + "=" * 78)
    print("ITENS 26-27 — Simulação dos representantes no mesmo modelo realizável")
    print("=" * 78)
    sims: dict[str, dict[str, np.ndarray]] = {}
    resumo: list[dict[str, Any]] = []
    for rep in REPRESENTANTES:
        cfg = configs[rep["id"]]
        g = cfg["ganhos"]
        rep["legenda"] = f"{rep['rotulo']} ($K_P$={g['K_P']:g}, $K_I$={g['K_I']:g}, $K_D$={g['K_D']:g})"
        s = simular_representante(cfg)
        sims[rep["rotulo"]] = s
        m = calcular_metricas_especificacao(s)
        t, th = s["t"], s["theta_deg"]
        janela = t >= 9.0
        pos = t >= TEMPO_PERTURBACAO_S
        info = {
            "rotulo": rep["rotulo"],
            "id": rep["id"],
            "metricas_resimuladas": {k: (None if v is None else round(float(v), 4)) for k, v in m.items()},
            "theta_max_deg": round(float(np.max(np.abs(th))), 3),
            "pico_desvio_pos_pert_deg": round(float(np.max(np.abs(th[pos] - THETA_REF_DEG))), 4),
            "desvio_medio_9_10s_deg": round(float(np.mean(th[janela] - THETA_REF_DEG)), 4),
            "tc_medio_9_10s_Nm": round(float(np.mean(s["tc_apl"][janela])), 4),
            "satura_apos_t0": bool(np.any(s["saturado"][1:])),
        }
        resumo.append(info)
        print(f"{rep['rotulo']:>4}: |theta|max = {info['theta_max_deg']:8.3f}° | pico desvio pós-pert = "
              f"{info['pico_desvio_pos_pert_deg']:8.4f}° | desvio médio 9-10 s = {info['desvio_medio_9_10s_deg']:8.4f}° | "
              f"Tc médio 9-10 s = {info['tc_medio_9_10s_Nm']:+.4f} N·m | satura após t=0: {info['satura_apos_t0']}")
        print(f"      métricas: {info['metricas_resimuladas']}")

    for f in (fig22_comparacao(sims), fig23_perturbacao(sims)):
        print(f"Figura salva: {f.relative_to(ROOT_DIR)}")

    saida = {
        "metadados": {
            "fontes": ["teoria/resultados_P_PI.json", "teoria/resultados_PD.json", "teoria/resultados_PID.json"],
            "modelo_resimulacao": "teoria/itens_16_a_24_controlador_PID.simular (chute em t=0, saturação ±2,943 N·m, "
                                  "anti-windup por clamping, perturbação +0,05 N·m em t>=4 s)",
            "limites_torque_Nm": [TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM],
        },
        "tabela_item_25": tabela,
        "representantes_itens_26_27": resumo,
        "controlador_recomendado": "PID_Kp7.825_Ki7.5_Kd0.9",
    }
    with JSON_OUT.open("w", encoding="utf-8") as fp:
        json.dump(saida, fp, ensure_ascii=False, indent=2)
    print(f"JSON salvo em: {JSON_OUT.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
