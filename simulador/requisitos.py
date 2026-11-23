"""Cálculo puro das métricas de desempenho e estados PASS / FAIL / AGUARDANDO.

Implementa integralmente as definições computacionais da Seção 4.3 e a máquina
de estados da Seção 4.4 de `design/especificacao_graficos_e_requisitos.md`.

Este módulo NÃO depende de `matplotlib` — pode ser importado tanto pela
interface gráfica (`simulador/graficos.py`) quanto por testes unitários e
scripts de análise teórica.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Sequence

import numpy as np

from simulador.parametros import (
    INERCIA_PITCH,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
)

# Parâmetros complementares definidos na Seção 4 da especificação
REQ_TEMPO_RECUPERACAO_MAX_S: float = REQ_TEMPO_ACOMODACAO_MAX_S  # 2,00 s após t = 4 s
FAIXA_ACOMODACAO_PCT: float = 0.02                                # ±2% da referência (±0,20° p/ 10°)
JANELA_ERRO_REGIME_INICIO_S: float = 3.5                          # [3,5; 4,0) s

_EPS_T: float = 1e-9
_EPS_V: float = 1e-9


class StatusRequisito(str, Enum):
    """Estados possíveis de cada critério de desempenho durante a simulação."""

    AGUARDANDO = "AGUARDANDO"
    PASS = "PASS"
    FAIL = "FAIL"


@dataclass(frozen=True)
class ResultadoRequisitos:
    """Resumo completo das 5 métricas e seus estados em um instante `t_atual`."""

    t_atual: float

    # 1. Tempo de subida (10% -> 90%)
    t_10: float | None
    t_90: float | None
    t_r: float | None
    status_tr: StatusRequisito

    # 2. Tempo de acomodação (±2%)
    t_s: float | None
    status_ts: StatusRequisito

    # 3. Máximo sobressinal
    theta_pico_deg: float | None
    m_p_pct: float | None
    status_mp: StatusRequisito

    # 4. Erro em regime permanente ([3,5; 4,0) s)
    e_ss_deg: float | None
    status_ess: StatusRequisito

    # 5. Recuperação da perturbação ([4,0; 10,0] s)
    t_rec: float | None
    e_fim_deg: float | None
    desvio_max_pert_deg: float | None
    status_rec: StatusRequisito

    @property
    def statuses(self) -> tuple[StatusRequisito, ...]:
        """Tupla ordenada com os 5 estados individuais."""
        return (
            self.status_tr,
            self.status_ts,
            self.status_mp,
            self.status_ess,
            self.status_rec,
        )

    @property
    def total_aprovados(self) -> int:
        return sum(1 for st in self.statuses if st is StatusRequisito.PASS)

    @property
    def total_reprovados(self) -> int:
        return sum(1 for st in self.statuses if st is StatusRequisito.FAIL)

    @property
    def total_aguardando(self) -> int:
        return sum(1 for st in self.statuses if st is StatusRequisito.AGUARDANDO)

    @property
    def status_geral(self) -> StatusRequisito:
        """Veredito consolidado do painel: PASS se 5/5, FAIL se houver falha, senão AGUARDANDO."""
        if self.total_aprovados == 5:
            return StatusRequisito.PASS
        if self.total_reprovados > 0:
            return StatusRequisito.FAIL
        return StatusRequisito.AGUARDANDO


def _converter_vetores(
    t: Sequence[float] | np.ndarray,
    theta_deg: Sequence[float] | np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    """Converte entradas para vetores 1D float64 e valida comprimento."""
    t_arr = np.asarray(t, dtype=float)
    th_arr = np.asarray(theta_deg, dtype=float)
    if t_arr.ndim != 1 or th_arr.ndim != 1:
        raise ValueError("Os vetores `t` e `theta_deg` devem ser unidimensionais.")
    if len(t_arr) != len(th_arr):
        raise ValueError(
            f"Comprimentos incompatíveis: len(t)={len(t_arr)} != len(theta_deg)={len(th_arr)}."
        )
    return t_arr, th_arr


def primeiro_cruzamento_linear(
    t: np.ndarray,
    y: np.ndarray,
    nivel: float,
) -> float | None:
    """Retorna o primeiro instante em que `y` cruza `nivel` para cima (interpolação linear)."""
    if len(t) == 0:
        return None
    indices = np.where(y >= nivel)[0]
    if len(indices) == 0:
        return None
    i = int(indices[0])
    if i == 0:
        return float(t[0])
    y0, y1 = float(y[i - 1]), float(y[i])
    t0, t1 = float(t[i - 1]), float(t[i])
    if y1 == y0:
        return t1
    frac = (nivel - y0) / (y1 - y0)
    return t0 + frac * (t1 - t0)


def calcular_tempo_subida(
    t: np.ndarray,
    theta_deg: np.ndarray,
    *,
    theta_ref_deg: float = THETA_REF_DEG,
    t_pert_inicio: float = TEMPO_PERTURBACAO_S,
    req_tr_max_s: float = REQ_TEMPO_SUBIDA_MAX_S,
) -> tuple[float | None, float | None, float | None, StatusRequisito]:
    """Calcula `(t_10, t_90, t_r, status)` na janela `[0, t_pert_inicio)` (Seções 4.3 e 4.4)."""
    if len(t) == 0:
        return None, None, None, StatusRequisito.AGUARDANDO

    t_atual = float(t[-1])
    janela_encerrada = t_atual >= t_pert_inicio - _EPS_T
    mask_deg = t < t_pert_inicio - _EPS_T
    t_deg = t[mask_deg]
    th_deg = theta_deg[mask_deg]

    if len(t_deg) == 0:
        status = StatusRequisito.FAIL if janela_encerrada else StatusRequisito.AGUARDANDO
        return None, None, None, status

    t_10 = primeiro_cruzamento_linear(t_deg, th_deg, 0.10 * theta_ref_deg)
    t_90 = primeiro_cruzamento_linear(t_deg, th_deg, 0.90 * theta_ref_deg)

    if t_10 is not None and t_90 is not None:
        t_r = max(0.0, t_90 - t_10)
        status = StatusRequisito.PASS if t_r <= req_tr_max_s + _EPS_T else StatusRequisito.FAIL
        return t_10, t_90, t_r, status

    # Ainda não cruzou 90%: verifica encerramento da janela ou falha antecipada
    if janela_encerrada:
        return t_10, t_90, None, StatusRequisito.FAIL

    if t_10 is not None and (t_atual - t_10) > req_tr_max_s + _EPS_T:
        return t_10, None, None, StatusRequisito.FAIL

    return t_10, None, None, StatusRequisito.AGUARDANDO


def calcular_tempo_acomodacao(
    t: np.ndarray,
    theta_deg: np.ndarray,
    *,
    theta_ref_deg: float = THETA_REF_DEG,
    t_pert_inicio: float = TEMPO_PERTURBACAO_S,
    req_ts_max_s: float = REQ_TEMPO_ACOMODACAO_MAX_S,
    faixa_pct: float = FAIXA_ACOMODACAO_PCT,
) -> tuple[float | None, StatusRequisito]:
    """Calcula `(t_s, status)` na faixa ±2% em `[0, t_pert_inicio)` (Seções 4.3 e 4.4)."""
    if len(t) == 0:
        return None, StatusRequisito.AGUARDANDO

    t_atual = float(t[-1])
    janela_encerrada = t_atual >= t_pert_inicio - _EPS_T
    mask_deg = t < t_pert_inicio - _EPS_T
    t_deg = t[mask_deg]
    th_deg = theta_deg[mask_deg]

    if len(t_deg) == 0:
        status = StatusRequisito.FAIL if janela_encerrada else StatusRequisito.AGUARDANDO
        return None, status

    tol = faixa_pct * abs(theta_ref_deg)
    fora_mask = np.abs(th_deg - theta_ref_deg) > tol + _EPS_V
    fora_idx = np.where(fora_mask)[0]

    # Valor de t_s (primeiro instante garantidamente dentro da faixa ±2% após a última saída,
    # alinhado à definição conservadora discreta de simulador/modelo.py; provisório enquanto t < 4 s)
    if bool(fora_mask[-1]):
        t_s: float | None = None
    elif len(fora_idx) == 0:
        t_s = 0.0
    else:
        t_s = float(t_deg[fora_idx[-1] + 1])

    # Regra de transição da Seção 4.4 (se ainda está fora em t >= req_ts_max_s, só pode entrar depois)
    if janela_encerrada:
        aprovado = (t_s is not None) and (t_s <= req_ts_max_s + _EPS_T)
        return t_s, (StatusRequisito.PASS if aprovado else StatusRequisito.FAIL)

    violacao_pos_limite = bool(np.any(fora_mask & (t_deg >= req_ts_max_s - _EPS_T)))
    if violacao_pos_limite:
        return t_s, StatusRequisito.FAIL

    return t_s, StatusRequisito.AGUARDANDO


def calcular_sobressinal(
    t: np.ndarray,
    theta_deg: np.ndarray,
    *,
    theta_ref_deg: float = THETA_REF_DEG,
    t_pert_inicio: float = TEMPO_PERTURBACAO_S,
    req_mp_max_pct: float = REQ_SOBRESSINAL_MAX_PCT,
) -> tuple[float | None, float | None, StatusRequisito]:
    """Calcula `(theta_pico_deg, m_p_pct, status)` em `[0, t_pert_inicio)` (Seções 4.3 e 4.4)."""
    if len(t) == 0:
        return None, None, StatusRequisito.AGUARDANDO

    t_atual = float(t[-1])
    janela_encerrada = t_atual >= t_pert_inicio - _EPS_T
    mask_deg = t < t_pert_inicio - _EPS_T
    th_deg = theta_deg[mask_deg]

    if len(th_deg) == 0:
        return None, None, StatusRequisito.AGUARDANDO

    theta_pico = float(np.max(th_deg))
    m_p_pct = max(0.0, (theta_pico - theta_ref_deg) / abs(theta_ref_deg) * 100.0)

    # Antecipa FAIL no instante exato em que ultrapassa 10% (11,0°)
    if m_p_pct > req_mp_max_pct + _EPS_V:
        return theta_pico, m_p_pct, StatusRequisito.FAIL

    if janela_encerrada:
        return theta_pico, m_p_pct, StatusRequisito.PASS

    return theta_pico, m_p_pct, StatusRequisito.AGUARDANDO


def calcular_erro_regime(
    t: np.ndarray,
    theta_deg: np.ndarray,
    *,
    theta_ref_deg: float = THETA_REF_DEG,
    janela_inicio_s: float = JANELA_ERRO_REGIME_INICIO_S,
    t_pert_inicio: float = TEMPO_PERTURBACAO_S,
    req_ess_max_deg: float = REQ_ERRO_REGIME_MAX_DEG,
) -> tuple[float | None, StatusRequisito]:
    """Calcula `(e_ss_deg, status)` na janela `[3,5; 4,0) s` (Seções 4.3 e 4.4)."""
    if len(t) == 0:
        return None, StatusRequisito.AGUARDANDO

    t_atual = float(t[-1])
    janela_encerrada = t_atual >= t_pert_inicio - _EPS_T
    mask_ss = (t >= janela_inicio_s - _EPS_T) & (t < t_pert_inicio - _EPS_T)

    if np.any(mask_ss):
        e_ss: float | None = float(np.mean(np.abs(theta_ref_deg - theta_deg[mask_ss])))
    else:
        e_ss = None

    # Permanece em AGUARDANDO enquanto t < 4,0 s (sem falha antecipada)
    if not janela_encerrada:
        return e_ss, StatusRequisito.AGUARDANDO

    if e_ss is not None and e_ss <= req_ess_max_deg + _EPS_V:
        return e_ss, StatusRequisito.PASS
    return e_ss, StatusRequisito.FAIL


def calcular_recuperacao_perturbacao(
    t: np.ndarray,
    theta_deg: np.ndarray,
    *,
    theta_ref_deg: float = THETA_REF_DEG,
    t_pert_inicio: float = TEMPO_PERTURBACAO_S,
    t_total: float = TEMPO_TOTAL_S,
    req_trec_max_s: float = REQ_TEMPO_RECUPERACAO_MAX_S,
    req_efim_max_deg: float = REQ_ERRO_REGIME_MAX_DEG,
    faixa_pct: float = FAIXA_ACOMODACAO_PCT,
) -> tuple[float | None, float | None, float | None, StatusRequisito]:
    """Calcula `(t_rec, e_fim_deg, desvio_max_pert_deg, status)` em `[4,0; 10,0] s`."""
    if len(t) == 0:
        return None, None, None, StatusRequisito.AGUARDANDO

    t_atual = float(t[-1])
    simulacao_encerrada = t_atual >= t_total - _EPS_T
    mask_pert = (t >= t_pert_inicio - _EPS_T) & (t <= t_total + _EPS_T)

    if not np.any(mask_pert):
        status = StatusRequisito.FAIL if simulacao_encerrada else StatusRequisito.AGUARDANDO
        return None, None, None, status

    t_p = t[mask_pert]
    th_p = theta_deg[mask_pert]

    desvio_max = float(np.max(np.abs(th_p - theta_ref_deg)))
    e_fim = float(abs(theta_ref_deg - th_p[-1]))

    tol = faixa_pct * abs(theta_ref_deg)
    fora_mask = np.abs(th_p - theta_ref_deg) > tol + _EPS_V
    fora_idx = np.where(fora_mask)[0]

    if bool(fora_mask[-1]):
        t_rec: float | None = None
    elif len(fora_idx) == 0:
        t_rec = 0.0
    else:
        t_rec = max(0.0, float(t_p[fora_idx[-1] + 1] - t_pert_inicio))

    if simulacao_encerrada:
        aprovado = (
            (t_rec is not None)
            and (t_rec <= req_trec_max_s + _EPS_T)
            and (e_fim <= req_efim_max_deg + _EPS_V)
        )
        return t_rec, e_fim, desvio_max, (StatusRequisito.PASS if aprovado else StatusRequisito.FAIL)

    # Falha antecipada se ainda estiver fora da faixa ±2% em t >= t_pert_inicio + req_trec_max_s (6,0 s)
    t_limite_rec = t_pert_inicio + req_trec_max_s
    violacao_pos_limite = bool(np.any(fora_mask & (t_p >= t_limite_rec - _EPS_T)))
    if violacao_pos_limite:
        return t_rec, e_fim, desvio_max, StatusRequisito.FAIL

    return t_rec, e_fim, desvio_max, StatusRequisito.AGUARDANDO


def avaliar_requisitos(
    t: Sequence[float] | np.ndarray,
    theta_deg: Sequence[float] | np.ndarray,
    *,
    theta_ref_deg: float = THETA_REF_DEG,
    t_pert_inicio: float = TEMPO_PERTURBACAO_S,
    t_total: float = TEMPO_TOTAL_S,
    req_tr_max_s: float = REQ_TEMPO_SUBIDA_MAX_S,
    req_ts_max_s: float = REQ_TEMPO_ACOMODACAO_MAX_S,
    req_mp_max_pct: float = REQ_SOBRESSINAL_MAX_PCT,
    req_ess_max_deg: float = REQ_ERRO_REGIME_MAX_DEG,
    req_trec_max_s: float = REQ_TEMPO_RECUPERACAO_MAX_S,
    faixa_pct: float = FAIXA_ACOMODACAO_PCT,
    janela_ss_inicio_s: float = JANELA_ERRO_REGIME_INICIO_S,
) -> ResultadoRequisitos:
    """Avalia simultaneamente os 5 requisitos a partir do histórico parcial ou total `(t, theta_deg)`."""
    t_arr, th_arr = _converter_vetores(t, theta_deg)
    t_atual = float(t_arr[-1]) if len(t_arr) > 0 else 0.0

    t_10, t_90, t_r, status_tr = calcular_tempo_subida(
        t_arr,
        th_arr,
        theta_ref_deg=theta_ref_deg,
        t_pert_inicio=t_pert_inicio,
        req_tr_max_s=req_tr_max_s,
    )
    t_s, status_ts = calcular_tempo_acomodacao(
        t_arr,
        th_arr,
        theta_ref_deg=theta_ref_deg,
        t_pert_inicio=t_pert_inicio,
        req_ts_max_s=req_ts_max_s,
        faixa_pct=faixa_pct,
    )
    theta_pico, m_p_pct, status_mp = calcular_sobressinal(
        t_arr,
        th_arr,
        theta_ref_deg=theta_ref_deg,
        t_pert_inicio=t_pert_inicio,
        req_mp_max_pct=req_mp_max_pct,
    )
    e_ss, status_ess = calcular_erro_regime(
        t_arr,
        th_arr,
        theta_ref_deg=theta_ref_deg,
        janela_inicio_s=janela_ss_inicio_s,
        t_pert_inicio=t_pert_inicio,
        req_ess_max_deg=req_ess_max_deg,
    )
    t_rec, e_fim, desvio_max, status_rec = calcular_recuperacao_perturbacao(
        t_arr,
        th_arr,
        theta_ref_deg=theta_ref_deg,
        t_pert_inicio=t_pert_inicio,
        t_total=t_total,
        req_trec_max_s=req_trec_max_s,
        req_efim_max_deg=req_ess_max_deg,
        faixa_pct=faixa_pct,
    )

    return ResultadoRequisitos(
        t_atual=t_atual,
        t_10=t_10,
        t_90=t_90,
        t_r=t_r,
        status_tr=status_tr,
        t_s=t_s,
        status_ts=status_ts,
        theta_pico_deg=theta_pico,
        m_p_pct=m_p_pct,
        status_mp=status_mp,
        e_ss_deg=e_ss,
        status_ess=status_ess,
        t_rec=t_rec,
        e_fim_deg=e_fim,
        desvio_max_pert_deg=desvio_max,
        status_rec=status_rec,
    )


def calcular_margem_fase_pid(
    kp: float,
    ki: float,
    kd: float,
    inercia: float = INERCIA_PITCH,
) -> float:
    """Calcula numericamente a margem de fase [°] de L(s) = (Kp + Ki/s + Kd*s) * (1 / (I*s²))."""
    w = np.logspace(-2, 3, 25000)
    s = 1j * w
    l_jw = (kp + ki / s + kd * s) * ((1.0 / inercia) / (s ** 2))
    idx_gc = int(np.argmin(np.abs(np.abs(l_jw) - 1.0)))
    return float(180.0 + np.degrees(np.angle(l_jw[idx_gc])))
