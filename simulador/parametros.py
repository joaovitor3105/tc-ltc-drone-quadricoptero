"""Parâmetros físicos, limites de saturação e requisitos do Tema 1 (Drone Quadricóptero).

Arquivo compartilhado entre os scripts de Teoria de Controle (`teoria/`)
e o simulador gráfico de Laboratório de Teoria de Controle (`simulador/`).
"""

import math

# 1. Parâmetros físicos da planta (Tema 1)
MASSA_KG: float = 1.50              # Massa total m [kg]
INERCIA_PITCH: float = 0.025        # Momento de inércia I [kg·m²]
GRAVIDADE: float = 9.81             # Aceleração gravitacional g [m/s²]
BRACO_MOTOR_M: float = 0.20         # Braço de alavanca longitudinal L [m]
NUM_MOTORES: int = 4                # 2 pares (dianteiro e traseiro)

# 2. Equilíbrio em voo estacionário (hover)
EMPUXO_TOTAL_HOVER_N: float = MASSA_KG * GRAVIDADE           # 14.715 N
EMPUXO_PAR_HOVER_N: float = EMPUXO_TOTAL_HOVER_N / 2.0       # 7.3575 N por par
EMPUXO_MOTOR_HOVER_N: float = EMPUXO_TOTAL_HOVER_N / 4.0     # 3.67875 N por motor

# 3. Limites de saturação dos motores e do torque de controle
EMPUXO_MOTOR_MIN_N: float = 0.0
EMPUXO_MOTOR_MAX_N: float = 8.0
EMPUXO_PAR_MIN_N: float = 0.0
EMPUXO_PAR_MAX_N: float = 16.0

# Limite simétrico de torque mantendo sustentação (Td + Tt = m*g = 14.715 N):
# O par que reduz empuxo atinge 0 N quando |Tc| = 2 * L * EMPUXO_PAR_HOVER_N = 2.943 N·m
TORQUE_MAX_HOVER_NM: float = 2.0 * BRACO_MOTOR_M * EMPUXO_PAR_HOVER_N  # +2.943 N·m
TORQUE_MIN_HOVER_NM: float = -TORQUE_MAX_HOVER_NM                      # -2.943 N·m

# Limite físico absoluto (um par em 16 N e outro em 0 N): ±3.20 N·m
TORQUE_MAX_ABS_NM: float = BRACO_MOTOR_M * EMPUXO_PAR_MAX_N            # +3.20 N·m
TORQUE_MIN_ABS_NM: float = -TORQUE_MAX_ABS_NM                          # -3.20 N·m

# 4. Cenário de simulação e perturbação
THETA_INICIAL_DEG: float = 0.0
THETA_REF_DEG: float = 10.0
THETA_REF_RAD: float = math.radians(THETA_REF_DEG)

TEMPO_TOTAL_S: float = 10.0
TEMPO_PERTURBACAO_S: float = 4.0
TORQUE_PERTURBACAO_NM: float = 0.05

# 5. Requisitos de desempenho (Item 16)
REQ_TEMPO_SUBIDA_MAX_S: float = 0.8
REQ_TEMPO_ACOMODACAO_MAX_S: float = 2.0
REQ_SOBRESSINAL_MAX_PCT: float = 10.0
REQ_ERRO_REGIME_MAX_DEG: float = 0.5
REQ_MARGEM_FASE_MIN_DEG: float = 45.0
