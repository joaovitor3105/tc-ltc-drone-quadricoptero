"""Adaptador explícito entre o backend real (`simulador/modelo.py`, #9) e o painel (#10).

Centraliza em um único ponto a conversão entre:
- `EstadoDrone` (produzido por `SimuladorDrone.step()` e `simular_trajetoria_completa()`)
- `EstadoSimulacao` / `TrajetoriaPainel` (contrato da Seção 6.2 de
  `design/especificacao_graficos_e_requisitos.md`, consumido por `PainelGraficos`).

Este módulo não depende de `matplotlib`, podendo ser importado em testes e scripts
headless sem custo gráfico.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Sequence

import numpy as np

from simulador.modelo import EstadoDrone

# Mapeamento explícito de referência: campo do backend -> campo do contrato 6.2
MAPA_CAMPOS_BACKEND: dict[str, str] = {
    "t": "t",
    "theta_deg": "theta",
    "theta_ref_deg": "theta_ref",
    "tc_solicitado_nm": "tc_solicitado",
    "tc_efetivo_nm": "tc_aplicado",
    "saturado": "saturado",
    "torque_perturbacao_nm": "t_pert",
}

_CAMPOS_BACKEND_OBRIGATORIOS: frozenset[str] = frozenset(MAPA_CAMPOS_BACKEND.keys())
_CAMPOS_CONTRATO_OBRIGATORIOS: frozenset[str] = frozenset(MAPA_CAMPOS_BACKEND.values())


@dataclass(frozen=True)
class EstadoSimulacao:
    """Contrato de dados por instante de amostragem (Seção 6.2 da especificação)."""

    t: float
    theta: float
    theta_ref: float
    tc_solicitado: float
    tc_aplicado: float
    saturado: bool
    t_pert: float


@dataclass(frozen=True)
class TrajetoriaPainel:
    """Séries temporais em vetores NumPy no formato do contrato da Seção 6.2."""

    t: np.ndarray
    theta: np.ndarray
    theta_ref: np.ndarray
    tc_solicitado: np.ndarray
    tc_aplicado: np.ndarray
    saturado: np.ndarray
    t_pert: np.ndarray

    def __len__(self) -> int:
        return int(len(self.t))

    def fatia(self, fim_inclusivo: int | None = None) -> dict[str, np.ndarray]:
        """Retorna os 7 vetores fatiados até `fim_inclusivo` (inclusive) prontos para `definir_historico`."""
        sl = slice(None) if fim_inclusivo is None else slice(0, int(fim_inclusivo) + 1)
        return {
            "t": self.t[sl],
            "theta": self.theta[sl],
            "theta_ref": self.theta_ref[sl],
            "tc_solicitado": self.tc_solicitado[sl],
            "tc_aplicado": self.tc_aplicado[sl],
            "saturado": self.saturado[sl],
            "t_pert": self.t_pert[sl],
        }


def eh_estado_backend(estado: Any) -> bool:
    """Retorna `True` se `estado` segue o esquema de `EstadoDrone` (`simulador/modelo.py`)."""
    if isinstance(estado, EstadoDrone):
        return True
    if isinstance(estado, Mapping):
        return _CAMPOS_BACKEND_OBRIGATORIOS.issubset(estado.keys())
    return all(hasattr(estado, campo) for campo in _CAMPOS_BACKEND_OBRIGATORIOS)


def estado_do_backend(estado: EstadoDrone | Mapping[str, Any]) -> EstadoSimulacao:
    """Converte explicitamente um `EstadoDrone` (ou `dict` com campos do backend) para o contrato 6.2."""
    if isinstance(estado, EstadoDrone):
        return EstadoSimulacao(
            t=float(estado.t),
            theta=float(estado.theta_deg),
            theta_ref=float(estado.theta_ref_deg),
            tc_solicitado=float(estado.tc_solicitado_nm),
            tc_aplicado=float(estado.tc_efetivo_nm),
            saturado=bool(estado.saturado),
            t_pert=float(estado.torque_perturbacao_nm),
        )
    if isinstance(estado, Mapping):
        return EstadoSimulacao(
            t=float(estado["t"]),
            theta=float(estado["theta_deg"]),
            theta_ref=float(estado["theta_ref_deg"]),
            tc_solicitado=float(estado["tc_solicitado_nm"]),
            tc_aplicado=float(estado["tc_efetivo_nm"]),
            saturado=bool(estado["saturado"]),
            t_pert=float(estado["torque_perturbacao_nm"]),
        )
    return EstadoSimulacao(
        t=float(estado.t),
        theta=float(estado.theta_deg),
        theta_ref=float(estado.theta_ref_deg),
        tc_solicitado=float(estado.tc_solicitado_nm),
        tc_aplicado=float(estado.tc_efetivo_nm),
        saturado=bool(estado.saturado),
        t_pert=float(estado.torque_perturbacao_nm),
    )


def normalizar_estado(estado: EstadoSimulacao | EstadoDrone | Mapping[str, Any] | Any) -> EstadoSimulacao:
    """Aceita tanto o contrato da Seção 6.2 quanto `EstadoDrone` do backend `modelo.py`.

    Prioridade explícita:
    1. `EstadoSimulacao` (retornado sem cópia);
    2. `EstadoDrone` ou estrutura com campos do backend (`estado_do_backend`);
    3. `Mapping` ou objeto com os 7 campos do contrato 6.2.
    """
    if isinstance(estado, EstadoSimulacao):
        return estado
    if eh_estado_backend(estado):
        return estado_do_backend(estado)
    if isinstance(estado, Mapping):
        faltando = _CAMPOS_CONTRATO_OBRIGATORIOS - set(estado.keys())
        if faltando:
            raise KeyError(
                "Dicionário de estado não corresponde ao contrato 6.2 nem a EstadoDrone; "
                f"campos ausentes: {sorted(faltando)}"
            )
        return EstadoSimulacao(
            t=float(estado["t"]),
            theta=float(estado["theta"]),
            theta_ref=float(estado["theta_ref"]),
            tc_solicitado=float(estado["tc_solicitado"]),
            tc_aplicado=float(estado["tc_aplicado"]),
            saturado=bool(estado["saturado"]),
            t_pert=float(estado["t_pert"]),
        )
    if all(hasattr(estado, campo) for campo in _CAMPOS_CONTRATO_OBRIGATORIOS):
        return EstadoSimulacao(
            t=float(estado.t),
            theta=float(estado.theta),
            theta_ref=float(estado.theta_ref),
            tc_solicitado=float(estado.tc_solicitado),
            tc_aplicado=float(estado.tc_aplicado),
            saturado=bool(estado.saturado),
            t_pert=float(estado.t_pert),
        )
    raise TypeError(
        f"Tipo de estado não suportado: {type(estado).__name__}. "
        "Esperado EstadoDrone (simulador.modelo), EstadoSimulacao ou Mapping compatível."
    )


def trajetoria_do_backend(
    estados: Sequence[EstadoDrone | EstadoSimulacao | Mapping[str, Any]],
) -> TrajetoriaPainel:
    """Converte uma sequência de estados do backend (`sim.historico` ou `simular_trajetoria_completa()`)
    em vetores NumPy no contrato 6.2, prontos para `PainelGraficos.definir_historico`.
    """
    if not estados:
        vazio_f = np.empty(0, dtype=float)
        vazio_b = np.empty(0, dtype=bool)
        return TrajetoriaPainel(
            t=vazio_f,
            theta=vazio_f,
            theta_ref=vazio_f,
            tc_solicitado=vazio_f,
            tc_aplicado=vazio_f,
            saturado=vazio_b,
            t_pert=vazio_f,
        )

    # Caminho rápido para sequência homogênea de EstadoDrone (caso padrão de modelo.py)
    if isinstance(estados[0], EstadoDrone):
        return TrajetoriaPainel(
            t=np.fromiter((e.t for e in estados), dtype=float, count=len(estados)),
            theta=np.fromiter((e.theta_deg for e in estados), dtype=float, count=len(estados)),
            theta_ref=np.fromiter((e.theta_ref_deg for e in estados), dtype=float, count=len(estados)),
            tc_solicitado=np.fromiter((e.tc_solicitado_nm for e in estados), dtype=float, count=len(estados)),
            tc_aplicado=np.fromiter((e.tc_efetivo_nm for e in estados), dtype=float, count=len(estados)),
            saturado=np.fromiter((e.saturado for e in estados), dtype=bool, count=len(estados)),
            t_pert=np.fromiter((e.torque_perturbacao_nm for e in estados), dtype=float, count=len(estados)),
        )

    normalizados = [normalizar_estado(e) for e in estados]
    n = len(normalizados)
    return TrajetoriaPainel(
        t=np.fromiter((e.t for e in normalizados), dtype=float, count=n),
        theta=np.fromiter((e.theta for e in normalizados), dtype=float, count=n),
        theta_ref=np.fromiter((e.theta_ref for e in normalizados), dtype=float, count=n),
        tc_solicitado=np.fromiter((e.tc_solicitado for e in normalizados), dtype=float, count=n),
        tc_aplicado=np.fromiter((e.tc_aplicado for e in normalizados), dtype=float, count=n),
        saturado=np.fromiter((e.saturado for e in normalizados), dtype=bool, count=n),
        t_pert=np.fromiter((e.t_pert for e in normalizados), dtype=float, count=n),
    )
