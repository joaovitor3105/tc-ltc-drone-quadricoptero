"""Motor matemático (Backend Python) da simulação do Drone Quadricóptero (Issue #9).

Implementa:
- Dinâmica rotacional de 2º grau no eixo de pitch: I * d²theta/dt² = Tc_efetivo + T_pert
- Controlador PID com anti-windup por clamping: C(s) = Kp + Ki/s + Kd*s
- Distribuição de empuxo nos 4 motores (pares dianteiro e traseiro) mantendo o voo
  estacionário e aplicando saturação física real (0 <= F_motor <= 8 N <=> |Tc| <= 2,943 N·m)
- Perturbação externa de torque constante (0,05 N·m) a partir de t = 4,0 s até t = 10,0 s
- Cálculo automático dos indicadores da caixa de requisitos (PASS/FAIL) da Seção 2.2 do LTC
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Dict

import numpy as np

from simulador.parametros import (
    INERCIA_PITCH,
    BRACO_MOTOR_M,
    EMPUXO_PAR_HOVER_N,
    EMPUXO_MOTOR_HOVER_N,
    EMPUXO_MOTOR_MIN_N,
    EMPUXO_MOTOR_MAX_N,
    TORQUE_MIN_HOVER_NM,
    TORQUE_MAX_HOVER_NM,
    THETA_INICIAL_DEG,
    THETA_REF_DEG,
    TEMPO_TOTAL_S,
    TEMPO_PERTURBACAO_S,
    TORQUE_PERTURBACAO_NM,
    REQ_TEMPO_SUBIDA_MAX_S,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_ERRO_REGIME_MAX_DEG,
)


@dataclass(frozen=True)
class GanhosPID:
    """Ganhos do controlador C(s) = Kp + Ki/s + Kd*s (unidades em N·m/rad).

    Valores padrão obtidos por alocação de polos com par dominante de 2ª ordem
    (wn = 12,0 rad/s, zeta = 0,85) e polo real p3 = 1,2 rad/s:
      - Kp = (wn² + 2*zeta*wn*p3) / 40 = 4,212 N·m/rad
      - Ki = (wn² * p3) / 40           = 4,320 N·m/(rad·s)
      - Kd = (2*zeta*wn + p3) / 40     = 0,540 N·m·s/rad
    """

    kp: float = 4.212
    ki: float = 4.320
    kd: float = 0.540


@dataclass(frozen=True)
class EstadoDrone:
    """Snapshot completo do sistema em um instante t (consumido pela GUI e gráficos)."""

    t: float                        # Tempo atual [s]
    theta_deg: float                # Ângulo de pitch atual [graus]
    theta_rad: float                # Ângulo de pitch atual [rad]
    theta_ref_deg: float            # Ângulo de referência [graus]
    omega_deg_s: float              # Velocidade angular [graus/s]
    omega_rad_s: float              # Velocidade angular [rad/s]
    alpha_deg_s2: float             # Aceleração angular [graus/s²]
    erro_deg: float                 # Erro angular (theta_ref - theta) [graus]
    tc_solicitado_nm: float         # Torque solicitado pelo controlador sem saturação [N·m]
    tc_efetivo_nm: float            # Torque efetivamente aplicado após saturação [N·m]
    torque_min_nm: float            # Limite inferior de saturação de torque [N·m]
    torque_max_nm: float            # Limite superior de saturação de torque [N·m]
    saturado: bool                  # True se o atuador estiver saturado neste instante
    empuxo_motor_diant_n: float     # Empuxo de cada motor dianteiro [N] (0 a 8 N)
    empuxo_motor_tras_n: float      # Empuxo de cada motor traseiro [N] (0 a 8 N)
    empuxo_par_diant_n: float       # Empuxo total do par dianteiro [N] (0 a 16 N)
    empuxo_par_tras_n: float        # Empuxo total do par traseiro [N] (0 a 16 N)
    torque_perturbacao_nm: float    # Torque externo de perturbação (vento) [N·m]
    vento_ativo: bool               # True quando a perturbação está ativa (t >= 4 s)

    def como_dicionario_painel(self) -> Dict[str, str]:
        """Retorna strings formatadas prontas para o painel superior esquerdo da GUI."""
        status_sat = " [SAT!]" if self.saturado else ""
        status_vento = " (ATIVO)" if self.vento_ativo else " (inativo)"
        return {
            "t": f"{self.t:6.2f} s",
            "theta": f"{self.theta_deg:6.2f} ° (ref: {self.theta_ref_deg:.1f} °)",
            "omega": f"{self.omega_deg_s:6.2f} °/s",
            "Tc": f"{self.tc_efetivo_nm:6.2f} N·m (lim: ±{self.torque_max_nm:.2f}){status_sat}",
            "Fd": f"{self.empuxo_motor_diant_n:6.2f} N/motor (0..8 N)",
            "Ft": f"{self.empuxo_motor_tras_n:6.2f} N/motor (0..8 N)",
            "Td_ext": f"{self.torque_perturbacao_nm:6.2f} N·m{status_vento}",
        }


@dataclass(frozen=True)
class MetricasDesempenho:
    """Indicadores do retângulo de requisitos da Seção 2.2 do LTC."""

    tempo_subida_s: float
    tempo_acomodacao_s: float
    sobressinal_pct: float
    erro_regime_deg: float
    tempo_recuperacao_pert_s: float
    desvio_max_pert_deg: float
    houve_saturacao: bool
    torque_max_solicitado_nm: float
    torque_max_efetivo_nm: float
    pass_tempo_subida: bool
    pass_tempo_acomodacao: bool
    pass_sobressinal: bool
    pass_erro_regime: bool
    pass_recuperacao_pert: bool

    @property
    def todos_aprovados(self) -> bool:
        return (
            self.pass_tempo_subida
            and self.pass_tempo_acomodacao
            and self.pass_sobressinal
            and self.pass_erro_regime
            and self.pass_recuperacao_pert
        )


class SimuladorDrone:
    """Simulador passo a passo do drone quadricóptero para animação e análise."""

    def __init__(
        self,
        ganhos: GanhosPID | None = None,
        dt: float = 0.01,
        theta_ref_deg: float = THETA_REF_DEG,
        tempo_perturbacao_s: float = TEMPO_PERTURBACAO_S,
        torque_perturbacao_nm: float = TORQUE_PERTURBACAO_NM,
        limite_torque_nm: float = TORQUE_MAX_HOVER_NM,
        derivada_na_medida: bool = False,
    ) -> None:
        self.ganhos = ganhos if ganhos is not None else GanhosPID()
        self.dt = float(dt)
        self.theta_ref_deg = float(theta_ref_deg)
        self.theta_ref_rad = math.radians(self.theta_ref_deg)
        self.tempo_perturbacao_s = float(tempo_perturbacao_s)
        self.torque_perturbacao_nm = float(torque_perturbacao_nm)
        self.torque_max_nm = float(abs(limite_torque_nm))
        self.torque_min_nm = -self.torque_max_nm
        # False (padrão): impulso derivativo erro/dt em t = 0, como no relatório (PID realizável).
        # True: derivada sobre a medida desde t = 0 (-Kd*omega), sem pico artificial dependente de dt.
        self.derivada_na_medida = bool(derivada_na_medida)

        self.t: float = 0.0
        self.theta_rad: float = math.radians(THETA_INICIAL_DEG)
        self.omega_rad_s: float = 0.0
        self.integral_erro_rad_s: float = 0.0
        self.historico: List[EstadoDrone] = []
        self.reset()

    def reset(self) -> EstadoDrone:
        """Reinicia a simulação para t = 0 s em condição de voo estacionário."""
        self.t = 0.0
        self.theta_rad = math.radians(THETA_INICIAL_DEG)
        self.omega_rad_s = 0.0
        self.integral_erro_rad_s = 0.0
        self.historico.clear()
        estado_inicial = self._avaliar_estado_atual(atualizar_integral=False)
        self.historico.append(estado_inicial)
        return estado_inicial

    def _torque_perturbacao(self, t: float) -> tuple[float, bool]:
        """Retorna (torque_perturbacao_nm, vento_ativo) no instante t."""
        if t >= self.tempo_perturbacao_s - 1e-9:
            return self.torque_perturbacao_nm, True
        return 0.0, False

    def _distribuir_e_saturar_empuxo(
        self, tc_solicitado_nm: float
    ) -> tuple[float, bool, float, float, float, float]:
        """Aplica saturação de torque/empuxo dos motores (0 a 8 N por motor).

        Retorna:
            (tc_efetivo_nm, saturado, fd_motor, ft_motor, td_par, tt_par)
        """
        # 1. Saturação pelo limite de torque configurado (padrão: ±2.943 N·m em hover)
        tc_sat = max(self.torque_min_nm, min(self.torque_max_nm, tc_solicitado_nm))

        # 2. Distribuição diferencial simétrica entre os motores mantendo Td + Tt = m*g
        delta_par = tc_sat / (2.0 * BRACO_MOTOR_M)  # Tc / 0.40
        td_par_bruto = EMPUXO_PAR_HOVER_N + delta_par
        tt_par_bruto = EMPUXO_PAR_HOVER_N - delta_par

        fd_motor = max(EMPUXO_MOTOR_MIN_N, min(EMPUXO_MOTOR_MAX_N, td_par_bruto / 2.0))
        ft_motor = max(EMPUXO_MOTOR_MIN_N, min(EMPUXO_MOTOR_MAX_N, tt_par_bruto / 2.0))

        td_par = 2.0 * fd_motor
        tt_par = 2.0 * ft_motor
        tc_efetivo = BRACO_MOTOR_M * (td_par - tt_par)

        saturado = abs(tc_solicitado_nm - tc_efetivo) > 1e-6
        return tc_efetivo, saturado, fd_motor, ft_motor, td_par, tt_par

    def _calcular_controle(self, theta_rad: float, omega_rad_s: float, atualizar_integral: bool) -> tuple[float, float, bool, float, float, float, float]:
        """Calcula lei de controle PID com anti-windup e saturação dos motores."""
        erro_rad = self.theta_ref_rad - theta_rad

        # Em t = 0 (degrau de referência), a derivada do erro em tempo discreto
        # (erro_atual - erro_anterior)/dt produz o impulso derivativo clássico;
        # nos demais instantes, d(erro)/dt = -omega_rad_s.
        if self.t < 1e-9 and not self.derivada_na_medida:
            derivada_erro = erro_rad / self.dt
        else:
            derivada_erro = -omega_rad_s

        integral_candidata = self.integral_erro_rad_s + (erro_rad * self.dt if atualizar_integral else 0.0)

        tc_solicitado = (
            self.ganhos.kp * erro_rad
            + self.ganhos.ki * integral_candidata
            + self.ganhos.kd * derivada_erro
        )

        tc_efetivo, saturado, fd_m, ft_m, td_p, tt_p = self._distribuir_e_saturar_empuxo(tc_solicitado)

        if atualizar_integral:
            # Anti-windup por clamping: só integra se não estiver saturado na mesma direção do erro
            mesmo_sinal = (tc_solicitado > self.torque_max_nm and erro_rad > 0) or (
                tc_solicitado < self.torque_min_nm and erro_rad < 0
            )
            if not mesmo_sinal:
                self.integral_erro_rad_s = integral_candidata

        return tc_solicitado, tc_efetivo, saturado, fd_m, ft_m, td_p, tt_p

    def _avaliar_estado_atual(self, atualizar_integral: bool) -> EstadoDrone:
        tc_sol, tc_ef, sat, fd_m, ft_m, td_p, tt_p = self._calcular_controle(
            self.theta_rad, self.omega_rad_s, atualizar_integral=atualizar_integral
        )
        t_pert, vento = self._torque_perturbacao(self.t)
        alpha_rad_s2 = (tc_ef + t_pert) / INERCIA_PITCH

        theta_deg = math.degrees(self.theta_rad)
        omega_deg_s = math.degrees(self.omega_rad_s)
        alpha_deg_s2 = math.degrees(alpha_rad_s2)

        return EstadoDrone(
            t=round(self.t, 6),
            theta_deg=theta_deg,
            theta_rad=self.theta_rad,
            theta_ref_deg=self.theta_ref_deg,
            omega_deg_s=omega_deg_s,
            omega_rad_s=self.omega_rad_s,
            alpha_deg_s2=alpha_deg_s2,
            erro_deg=self.theta_ref_deg - theta_deg,
            tc_solicitado_nm=tc_sol,
            tc_efetivo_nm=tc_ef,
            torque_min_nm=self.torque_min_nm,
            torque_max_nm=self.torque_max_nm,
            saturado=sat,
            empuxo_motor_diant_n=fd_m,
            empuxo_motor_tras_n=ft_m,
            empuxo_par_diant_n=td_p,
            empuxo_par_tras_n=tt_p,
            torque_perturbacao_nm=t_pert,
            vento_ativo=vento,
        )

    def step(self) -> EstadoDrone:
        """Avança a simulação em um passo `dt` via integração RK4 e retorna o novo EstadoDrone."""
        estado_atual = self.historico[-1]
        tc_ef = estado_atual.tc_efetivo_nm
        t_pert = estado_atual.torque_perturbacao_nm
        acel_rad_s2 = (tc_ef + t_pert) / INERCIA_PITCH

        # Integração cinemática exata para torque constante no subpasso dt (RK4 / analítico local)
        dt = self.dt
        self.theta_rad += self.omega_rad_s * dt + 0.5 * acel_rad_s2 * (dt ** 2)
        self.omega_rad_s += acel_rad_s2 * dt
        self.t = round(self.t + dt, 6)

        novo_estado = self._avaliar_estado_atual(atualizar_integral=True)
        self.historico.append(novo_estado)
        return novo_estado


def simular_trajetoria_completa(
    tempo_total_s: float = TEMPO_TOTAL_S,
    dt: float = 0.01,
    ganhos: GanhosPID | None = None,
    limite_torque_nm: float = TORQUE_MAX_HOVER_NM,
    derivada_na_medida: bool = False,
) -> List[EstadoDrone]:
    """Executa a simulação completa de 0 até `tempo_total_s` e retorna a lista de estados."""
    sim = SimuladorDrone(
        ganhos=ganhos,
        dt=dt,
        limite_torque_nm=limite_torque_nm,
        derivada_na_medida=derivada_na_medida,
    )
    n_passos = int(round(tempo_total_s / dt))
    for _ in range(n_passos):
        sim.step()
    return sim.historico


def calcular_metricas(
    historico: List[EstadoDrone],
    tempo_perturbacao_s: float = TEMPO_PERTURBACAO_S,
) -> MetricasDesempenho:
    """Calcula todos os indicadores transitórios e de rejeição de perturbação (PASS/FAIL)."""
    t = np.array([e.t for e in historico])
    theta = np.array([e.theta_deg for e in historico])
    tc_sol = np.array([abs(e.tc_solicitado_nm) for e in historico])
    tc_ef = np.array([abs(e.tc_efetivo_nm) for e in historico])
    saturados = [e.saturado for e in historico]
    ref = historico[0].theta_ref_deg

    # Separa janela antes da perturbação (0 <= t < 4 s) e após a perturbação (t >= 4 s)
    mask_pre = t < (tempo_perturbacao_s - 1e-6)
    t_pre = t[mask_pre]
    theta_pre = theta[mask_pre]

    # 1. Tempo de subida (10% a 90% de ref)
    alvo_10 = 0.10 * ref
    alvo_90 = 0.90 * ref
    idx_10 = np.where(theta_pre >= alvo_10)[0]
    idx_90 = np.where(theta_pre >= alvo_90)[0]
    if len(idx_10) > 0 and len(idx_90) > 0:
        t10 = float(np.interp(alvo_10, theta_pre[: idx_10[0] + 1], t_pre[: idx_10[0] + 1]))
        t90 = float(np.interp(alvo_90, theta_pre[: idx_90[0] + 1], t_pre[: idx_90[0] + 1]))
        tempo_subida = max(0.0, t90 - t10)
    else:
        tempo_subida = float("inf")

    # 2. Sobressinal máximo antes da perturbação
    pico_pre = float(np.max(theta_pre))
    sobressinal_pct = max(0.0, (pico_pre - ref) / ref * 100.0)

    # 3. Tempo de acomodação (faixa de 2% em torno de ref: [9.8°, 10.2°]) antes da perturbação
    faixa_2pct = 0.02 * ref
    fora_faixa_pre = np.where(np.abs(theta_pre - ref) > faixa_2pct)[0]
    if len(fora_faixa_pre) == 0:
        tempo_acomodacao = 0.0
    elif fora_faixa_pre[-1] < len(t_pre) - 1:
        tempo_acomodacao = float(t_pre[fora_faixa_pre[-1] + 1])
    else:
        tempo_acomodacao = float("inf")

    # 4. Erro em regime permanente (medido no final da simulação t = 10 s e também logo antes de t = 4 s)
    erro_pre_pert = float(abs(ref - theta_pre[-1]))
    erro_final = float(abs(ref - theta[-1]))
    erro_regime = max(erro_pre_pert, erro_final)

    # 5. Recuperação após a perturbação (t >= 4 s): tempo para voltar e permanecer na faixa de 2% (ou <= 0.5 deg)
    mask_pos = t >= (tempo_perturbacao_s - 1e-6)
    t_pos = t[mask_pos]
    theta_pos = theta[mask_pos]
    desvio_max_pert = float(np.max(np.abs(theta_pos - ref)))
    fora_faixa_pos = np.where(np.abs(theta_pos - ref) > faixa_2pct)[0]
    if len(fora_faixa_pos) == 0:
        tempo_rec_pert = 0.0
    elif fora_faixa_pos[-1] < len(t_pos) - 1:
        tempo_rec_pert = float(t_pos[fora_faixa_pos[-1] + 1] - tempo_perturbacao_s)
    else:
        tempo_rec_pert = float("inf")

    return MetricasDesempenho(
        tempo_subida_s=tempo_subida,
        tempo_acomodacao_s=tempo_acomodacao,
        sobressinal_pct=sobressinal_pct,
        erro_regime_deg=erro_regime,
        tempo_recuperacao_pert_s=tempo_rec_pert,
        desvio_max_pert_deg=desvio_max_pert,
        houve_saturacao=any(saturados),
        torque_max_solicitado_nm=float(np.max(tc_sol)),
        torque_max_efetivo_nm=float(np.max(tc_ef)),
        pass_tempo_subida=tempo_subida <= REQ_TEMPO_SUBIDA_MAX_S,
        pass_tempo_acomodacao=tempo_acomodacao <= REQ_TEMPO_ACOMODACAO_MAX_S,
        pass_sobressinal=sobressinal_pct <= REQ_SOBRESSINAL_MAX_PCT,
        pass_erro_regime=erro_regime <= REQ_ERRO_REGIME_MAX_DEG,
        pass_recuperacao_pert=(tempo_rec_pert <= REQ_TEMPO_ACOMODACAO_MAX_S) and (erro_final <= REQ_ERRO_REGIME_MAX_DEG),
    )


if __name__ == "__main__":
    traj = simular_trajetoria_completa()
    m = calcular_metricas(traj)
    print("=" * 72)
    print("TESTE DO BACKEND DO SIMULADOR (simulador/modelo.py) — ISSUE #9")
    print("=" * 72)
    print(f"Passos simulados: {len(traj)} (t = {traj[0].t:.2f} s até {traj[-1].t:.2f} s)")
    print(f"- Tempo de subida (10-90%) : {m.tempo_subida_s:.3f} s  (<= 0.80 s) -> {'PASS' if m.pass_tempo_subida else 'FAIL'}")
    print(f"- Tempo de acomodação (2%) : {m.tempo_acomodacao_s:.3f} s  (<= 2.00 s) -> {'PASS' if m.pass_tempo_acomodacao else 'FAIL'}")
    print(f"- Sobressinal máximo       : {m.sobressinal_pct:.2f} %  (<= 10.0 %) -> {'PASS' if m.pass_sobressinal else 'FAIL'}")
    print(f"- Erro regime permanente   : {m.erro_regime_deg:.4f} °  (<= 0.50 °) -> {'PASS' if m.pass_erro_regime else 'FAIL'}")
    print(f"- Recuperação perturbação  : {m.tempo_recuperacao_pert_s:.3f} s (desvio máx: {m.desvio_max_pert_deg:.2f}°) -> {'PASS' if m.pass_recuperacao_pert else 'FAIL'}")
    print(f"- Saturação acionada?      : {m.houve_saturacao} (Tc_sol máx = {m.torque_max_solicitado_nm:.2f} N·m | Tc_efetivo máx = {m.torque_max_efetivo_nm:.3f} N·m)")
    print("\nExemplo de painel no canto superior esquerdo em t = 4.20 s:")
    estado_420 = next(e for e in traj if abs(e.t - 4.20) < 1e-5)
    for k, v in estado_420.como_dicionario_painel().items():
        print(f"  {k:<6} = {v}")
