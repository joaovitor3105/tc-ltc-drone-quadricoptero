"""Testes unitários das métricas e estados de requisitos (`simulador/requisitos.py`).

Execução direta (sem dependência de pytest):
    python3 simulador/teste_requisitos.py
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.requisitos import (  # noqa: E402
    StatusRequisito,
    avaliar_requisitos,
    primeiro_cruzamento_linear,
)


def _resposta_segunda_ordem(t: np.ndarray, wn: float, zeta: float, degrau_deg: float = 10.0) -> np.ndarray:
    """Resposta analítica exata ao degrau de sistema subamortecido de 2ª ordem padrão."""
    assert 0.0 < zeta < 1.0
    wd = wn * math.sqrt(1.0 - zeta ** 2)
    phi = math.atan2(math.sqrt(1.0 - zeta ** 2), zeta)
    return degrau_deg * (
        1.0 - (np.exp(-zeta * wn * t) / math.sqrt(1.0 - zeta ** 2)) * np.sin(wd * t + phi)
    )


def teste_segunda_ordem_analitica() -> None:
    """Compara t_r, M_p, t_s e e_ss contra solução analítica conhecida (todos PASS)."""
    wn = 4.5
    zeta = 0.65
    t = np.linspace(0.0, 10.0, 20001)  # dt = 0,0005 s
    theta = _resposta_segunda_ordem(t, wn=wn, zeta=zeta, degrau_deg=10.0)

    # Referências analíticas
    mp_analitico = 100.0 * math.exp(-math.pi * zeta / math.sqrt(1.0 - zeta ** 2))  # ~6,810%
    t_pico_analitico = math.pi / (wn * math.sqrt(1.0 - zeta ** 2))

    # Referência de alta precisão p/ t_r (10% -> 90%) e t_s (±2%) usando a mesma fórmula exata
    t_fino = np.linspace(0.0, 4.0, 400001)
    th_fino = _resposta_segunda_ordem(t_fino, wn=wn, zeta=zeta, degrau_deg=10.0)
    t_10_ref = primeiro_cruzamento_linear(t_fino, th_fino, 1.0)
    t_90_ref = primeiro_cruzamento_linear(t_fino, th_fino, 9.0)
    assert t_10_ref is not None and t_90_ref is not None
    tr_ref = t_90_ref - t_10_ref
    fora_ref = np.where(np.abs(th_fino - 10.0) > 0.20)[0]
    ts_ref = float(t_fino[fora_ref[-1] + 1])

    res = avaliar_requisitos(t, theta)

    assert res.t_r is not None and abs(res.t_r - tr_ref) < 1e-3, f"t_r={res.t_r}, ref={tr_ref}"
    assert res.m_p_pct is not None and abs(res.m_p_pct - mp_analitico) < 0.05, (
        f"Mp={res.m_p_pct}, analitico={mp_analitico}"
    )
    assert res.theta_pico_deg is not None and abs(res.theta_pico_deg - 10.0 * (1.0 + mp_analitico / 100.0)) < 0.01
    assert res.t_s is not None and abs(res.t_s - ts_ref) < 2e-3, f"t_s={res.t_s}, ref={ts_ref}"
    assert res.e_ss_deg is not None and res.e_ss_deg < 0.01
    assert res.t_rec == 0.0 and res.e_fim_deg is not None and res.e_fim_deg < 1e-4

    # Verifica que t_pico analítico corresponde ao máximo encontrado
    idx_max = int(np.argmax(theta[t < 4.0]))
    assert abs(float(t[idx_max]) - t_pico_analitico) < 2e-3

    assert res.status_tr is StatusRequisito.PASS
    assert res.status_ts is StatusRequisito.PASS
    assert res.status_mp is StatusRequisito.PASS
    assert res.status_ess is StatusRequisito.PASS
    assert res.status_rec is StatusRequisito.PASS
    assert res.total_aprovados == 5
    assert res.status_geral is StatusRequisito.PASS


def teste_nunca_entra_na_faixa_fail() -> None:
    """Casos que nunca acomodam na faixa ±2%: oscilatório puro (P) e sub-ganho estático."""
    t = np.linspace(0.0, 10.0, 10001)

    # Caso A: oscilação não amortecida 10 * (1 - cos(4t)) — nunca acomoda, Mp = 100%
    th_osc = 10.0 * (1.0 - np.cos(4.0 * t))
    res_osc = avaliar_requisitos(t, th_osc)
    assert res_osc.t_s is None
    assert res_osc.status_ts is StatusRequisito.FAIL
    assert res_osc.m_p_pct is not None and abs(res_osc.m_p_pct - 100.0) < 0.1
    assert res_osc.status_mp is StatusRequisito.FAIL
    assert res_osc.status_ess is StatusRequisito.FAIL
    assert res_osc.status_rec is StatusRequisito.FAIL
    assert res_osc.status_geral is StatusRequisito.FAIL

    # Caso B: resposta exponencial que satura em 8,0° (nunca cruza 9,0° nem entra em [9,8°; 10,2°])
    th_baixo = 8.0 * (1.0 - np.exp(-3.0 * t))
    res_baixo = avaliar_requisitos(t, th_baixo)
    assert res_baixo.t_10 is not None
    assert res_baixo.t_90 is None
    assert res_baixo.t_r is None
    assert res_baixo.status_tr is StatusRequisito.FAIL
    assert res_baixo.t_s is None
    assert res_baixo.status_ts is StatusRequisito.FAIL
    assert res_baixo.status_mp is StatusRequisito.PASS  # Mp = 0% <= 10%
    assert res_baixo.e_ss_deg is not None and abs(res_baixo.e_ss_deg - 2.0) < 0.02
    assert res_baixo.status_ess is StatusRequisito.FAIL
    assert res_baixo.t_rec is None
    assert res_baixo.status_rec is StatusRequisito.FAIL


def teste_estados_aguardando_e_falhas_antecipadas() -> None:
    """Verifica todas as regras de transição da Seção 4.4 ao longo da animação."""
    # Vetor vazio e instante inicial t = 0
    res_vazio = avaliar_requisitos([], [])
    assert all(st is StatusRequisito.AGUARDANDO for st in res_vazio.statuses)
    assert res_vazio.status_geral is StatusRequisito.AGUARDANDO

    res_t0 = avaliar_requisitos([0.0], [0.0])
    assert all(st is StatusRequisito.AGUARDANDO for st in res_t0.statuses)

    # Resposta nominal bem comportada avaliada em vários instantes parciais
    t_full = np.linspace(0.0, 10.0, 10001)
    th_full = _resposta_segunda_ordem(t_full, wn=4.5, zeta=0.65)

    # 1) Em t = 0,10 s (ainda não cruzou 9,0°): todos AGUARDANDO
    m1 = t_full <= 0.10
    r1 = avaliar_requisitos(t_full[m1], th_full[m1])
    assert all(st is StatusRequisito.AGUARDANDO for st in r1.statuses)

    # 2) Em t = 1,80 s (já cruzou 9,0° rápido, mas t < 4,0 s): só t_r consolida PASS!
    m2 = t_full <= 1.80
    r2 = avaliar_requisitos(t_full[m2], th_full[m2])
    assert r2.status_tr is StatusRequisito.PASS
    assert r2.status_ts is StatusRequisito.AGUARDANDO
    assert r2.status_mp is StatusRequisito.AGUARDANDO
    assert r2.status_ess is StatusRequisito.AGUARDANDO
    assert r2.status_rec is StatusRequisito.AGUARDANDO
    assert r2.status_geral is StatusRequisito.AGUARDANDO

    # 3) Em t = 3,80 s: e_ss já mostra média parcial, mas segue AGUARDANDO até t = 4,0 s
    m3 = t_full <= 3.80
    r3 = avaliar_requisitos(t_full[m3], th_full[m3])
    assert r3.e_ss_deg is not None
    assert r3.status_ess is StatusRequisito.AGUARDANDO
    assert r3.status_ts is StatusRequisito.AGUARDANDO
    assert r3.status_mp is StatusRequisito.AGUARDANDO

    # 4) Em t = 4,00 s: critérios 1..4 consolidam PASS, mas recuperação segue AGUARDANDO até 10 s
    m4 = t_full <= 4.00
    r4 = avaliar_requisitos(t_full[m4], th_full[m4])
    assert r4.status_tr is StatusRequisito.PASS
    assert r4.status_ts is StatusRequisito.PASS
    assert r4.status_mp is StatusRequisito.PASS
    assert r4.status_ess is StatusRequisito.PASS
    assert r4.status_rec is StatusRequisito.AGUARDANDO
    assert r4.total_aprovados == 4
    assert r4.status_geral is StatusRequisito.AGUARDANDO

    # 5) Em t = 9,50 s: recuperação ainda AGUARDANDO (só consolida PASS em t = 10,0 s)
    m5 = t_full <= 9.50
    r5 = avaliar_requisitos(t_full[m5], th_full[m5])
    assert r5.status_rec is StatusRequisito.AGUARDANDO

    # 6) Falha antecipada de t_r: cruza 10% em t = 0,10 s e em t = 1,00 s ainda está abaixo de 9°
    t_lento = np.linspace(0.0, 1.0, 1001)
    th_lento = 10.0 * (1.0 - np.exp(-1.1 * t_lento))  # em t=1 s, theta ≈ 6,67°
    r_tr_fail = avaliar_requisitos(t_lento, th_lento)
    assert r_tr_fail.t_10 is not None and r_tr_fail.t_90 is None
    assert r_tr_fail.status_tr is StatusRequisito.FAIL

    # 7) Falha antecipada de M_p: ultrapassa 11,0° em t < 4,0 s
    t_mp = np.linspace(0.0, 1.0, 1001)
    th_mp = _resposta_segunda_ordem(t_mp, wn=5.0, zeta=0.35)  # Mp ≈ 30,9% > 10%
    r_mp_fail = avaliar_requisitos(t_mp, th_mp)
    assert r_mp_fail.status_mp is StatusRequisito.FAIL
    assert r_mp_fail.status_geral is StatusRequisito.FAIL

    # 8) Falha antecipada de t_s: sai de ±2% em t = 2,20 s (ainda antes de t = 4,0 s)
    t_ts = np.linspace(0.0, 2.3, 2301)
    th_ts = np.where(t_ts < 0.5, 20.0 * t_ts, 10.0)
    th_ts = np.where((t_ts >= 2.15) & (t_ts <= 2.25), 10.35, th_ts)
    r_ts_fail = avaliar_requisitos(t_ts, th_ts)
    assert r_ts_fail.status_ts is StatusRequisito.FAIL

    # 9) Definição conservadora de t_s: fora de ±2% exatamente em t = 2,00 s (só entra em 2,01 s) -> FAIL
    t_borda = np.round(np.arange(0.0, 4.01, 0.01), 4)
    th_borda = np.where(t_borda <= 2.00 + 1e-9, 10.25, 10.0)
    r_borda = avaliar_requisitos(t_borda, th_borda)
    assert r_borda.t_s is not None and abs(r_borda.t_s - 2.01) < 1e-6
    assert r_borda.status_ts is StatusRequisito.FAIL


def teste_recuperacao_perturbacao_pass_e_fail() -> None:
    """Testa recuperação da perturbação em t >= 4 s: PASS, FAIL lento e FAIL com erro estacionário."""
    t = np.linspace(0.0, 10.0, 10001)
    base = _resposta_segunda_ordem(t, wn=5.0, zeta=0.70)

    # Caso 1 — PASS: pulso positivo em t = 4 s que decai rapidamente (retorna à faixa ±2% antes de t = 6 s)
    tau = np.maximum(0.0, t - 4.0)
    pulso_rapido = np.where(t >= 4.0, 2.0 * tau * np.exp(-3.5 * tau) * 3.0, 0.0)
    th_pass = base + pulso_rapido
    res_pass = avaliar_requisitos(t, th_pass)
    assert res_pass.desvio_max_pert_deg is not None and res_pass.desvio_max_pert_deg > 0.4
    assert res_pass.t_rec is not None and 0.2 < res_pass.t_rec < 2.0
    assert res_pass.e_fim_deg is not None and res_pass.e_fim_deg < 0.01
    assert res_pass.status_rec is StatusRequisito.PASS
    assert res_pass.status_geral is StatusRequisito.PASS

    # Caso 2 — FAIL (recuperação lenta > 2,0 s): sai de ±2% até t ≈ 7,2 s (t_rec ≈ 3,2 s)
    pulso_lento = np.where(t >= 4.0, 1.8 * tau * np.exp(-0.85 * tau), 0.0)
    th_lento = base + pulso_lento
    # Deve antecipar FAIL já em t = 6,5 s (pois ainda está fora da faixa após t = 6,0 s)
    m_65 = t <= 6.5
    res_lento_65 = avaliar_requisitos(t[m_65], th_lento[m_65])
    assert res_lento_65.status_rec is StatusRequisito.FAIL
    # E confirmar FAIL ao fim dos 10 s
    res_lento_10 = avaliar_requisitos(t, th_lento)
    assert res_lento_10.t_rec is not None and res_lento_10.t_rec > 2.0
    assert res_lento_10.status_rec is StatusRequisito.FAIL

    # Caso 3 — FAIL (erro estacionário residual sob vento, típico de controlador PD sem ação integral)
    desvio_pd = np.where(t >= 4.0, 0.70 * (1.0 - np.exp(-4.0 * tau)), 0.0)
    th_pd = base + desvio_pd
    res_pd = avaliar_requisitos(t, th_pd)
    assert res_pd.t_rec is None
    assert res_pd.e_fim_deg is not None and abs(res_pd.e_fim_deg - 0.70) < 0.02
    assert res_pd.status_rec is StatusRequisito.FAIL


def teste_integracao_backend_e_painel() -> None:
    """Integração completa: `simulador/modelo.py` -> `adaptador_backend.py` -> `PainelGraficos` (Agg)."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from simulador.adaptador_backend import (
        EstadoSimulacao,
        estado_do_backend,
        normalizar_estado,
        trajetoria_do_backend,
    )
    from simulador.graficos import PainelGraficos
    from simulador.modelo import (
        SimuladorDrone,
        calcular_metricas,
        simular_trajetoria_completa,
    )

    # 1) Roda o backend real com ganhos padrão (Kp=4.212, Ki=4.320, Kd=0.540) por 10 s (dt=0.01 s)
    traj_backend = simular_trajetoria_completa(tempo_total_s=10.0, dt=0.01)
    assert len(traj_backend) == 1001
    metricas_backend = calcular_metricas(traj_backend)

    # 2) Valida o adaptador (EstadoDrone -> EstadoSimulacao e compatibilidade com contrato 6.2)
    amostra_conv = estado_do_backend(traj_backend[0])
    assert isinstance(amostra_conv, EstadoSimulacao)
    assert amostra_conv.t == traj_backend[0].t
    assert amostra_conv.theta == traj_backend[0].theta_deg
    assert amostra_conv.theta_ref == traj_backend[0].theta_ref_deg
    assert amostra_conv.tc_solicitado == traj_backend[0].tc_solicitado_nm
    assert amostra_conv.tc_aplicado == traj_backend[0].tc_efetivo_nm
    assert amostra_conv.saturado == traj_backend[0].saturado
    assert amostra_conv.t_pert == traj_backend[0].torque_perturbacao_nm
    assert normalizar_estado(traj_backend[0]) == amostra_conv
    assert normalizar_estado(amostra_conv) == amostra_conv
    assert normalizar_estado(
        {
            "t": 0.0,
            "theta": 0.0,
            "theta_ref": 10.0,
            "tc_solicitado": 1.0,
            "tc_aplicado": 1.0,
            "saturado": False,
            "t_pert": 0.0,
        }
    ) == EstadoSimulacao(0.0, 0.0, 10.0, 1.0, 1.0, False, 0.0)

    # 3) Alimenta PainelGraficos em lote a partir do backend real (Agg, sem janela)
    painel = PainelGraficos(nota_rodape="Teste integração modelo.py", dpi=80)
    artistas_lote = painel.definir_historico_backend(traj_backend)
    assert len(artistas_lote) > 0
    res = painel.ultimo_resultado
    assert res is not None

    # 4) Confere métricas alinhadas com simulador/modelo.py (tabela de comparação #9/#10)
    assert res.t_r is not None and abs(res.t_r - metricas_backend.tempo_subida_s) < 1e-6
    assert res.t_s is not None and abs(res.t_s - metricas_backend.tempo_acomodacao_s) < 1e-6
    assert res.m_p_pct is not None and abs(res.m_p_pct - metricas_backend.sobressinal_pct) < 1e-6
    assert res.t_rec is not None and abs(res.t_rec - metricas_backend.tempo_recuperacao_pert_s) < 1e-6
    assert (
        res.desvio_max_pert_deg is not None
        and abs(res.desvio_max_pert_deg - metricas_backend.desvio_max_pert_deg) < 1e-6
    )
    # e_ss diverge intencionalmente (média na janela [3,5; 4,0) s vs max de 2 pontos em modelo.py)
    assert res.e_ss_deg is not None and abs(res.e_ss_deg - 0.015756) < 1e-3
    assert abs(metricas_backend.erro_regime_deg - 0.011594) < 1e-3
    assert res.e_fim_deg is not None and res.e_fim_deg < 0.01

    assert res.status_tr is StatusRequisito.PASS and metricas_backend.pass_tempo_subida
    assert res.status_ts is StatusRequisito.PASS and metricas_backend.pass_tempo_acomodacao
    assert res.status_mp is StatusRequisito.PASS and metricas_backend.pass_sobressinal
    assert res.status_ess is StatusRequisito.PASS and metricas_backend.pass_erro_regime
    assert res.status_rec is StatusRequisito.PASS and metricas_backend.pass_recuperacao_pert
    assert res.status_geral is StatusRequisito.PASS and metricas_backend.todos_aprovados

    # 5) Também valida o fluxo passo a passo (`SimuladorDrone.step()` -> `PainelGraficos.atualizar` / `atualizar_lote`)
    painel.limpar()
    sim = SimuladorDrone(dt=0.01)
    painel.atualizar(sim.historico[0])
    for _ in range(10):
        lote = [sim.step() for _ in range(100)]
        painel.atualizar_lote(lote)
    res_stream = painel.ultimo_resultado
    assert res_stream is not None
    assert res_stream == res

    # Garante que a conversão direta de trajetória produz vetores consistentes
    traj_painel = trajetoria_do_backend(traj_backend)
    assert len(traj_painel) == 1001
    assert bool(np.any(traj_painel.saturado)) is metricas_backend.houve_saturacao

    plt.close(painel.fig)


def main() -> None:
    testes = [
        teste_segunda_ordem_analitica,
        teste_nunca_entra_na_faixa_fail,
        teste_estados_aguardando_e_falhas_antecipadas,
        teste_recuperacao_perturbacao_pass_e_fail,
        teste_integracao_backend_e_painel,
    ]
    for fn in testes:
        fn()
        print(f"[OK] {fn.__name__}")
    print(f"\nTodos os {len(testes)} conjuntos de testes em simulador/teste_requisitos.py passaram!")


if __name__ == "__main__":
    main()
