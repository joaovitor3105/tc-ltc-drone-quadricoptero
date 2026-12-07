"""Bateria de testes da Seção 2.2 do `LTC_Trabalho_Grafico.pdf` sobre `simulador/main.py` (#12).

Cada teste cobre um item da lista que a professora confere na apresentação. Roda sem
janela (backend Agg) e sem pytest:

    python3 simulador/teste_secao_2_2.py
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
import time

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

import matplotlib  # noqa: E402

matplotlib.use("Agg")

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from simulador.main import GANHOS_FINAIS, MODOS, SimuladorPrincipal  # noqa: E402
from simulador.parametros import (  # noqa: E402
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    TORQUE_MAX_HOVER_NM,
)
from simulador.requisitos import StatusRequisito  # noqa: E402


def _app(modo: str = "nominal") -> SimuladorPrincipal:
    return SimuladorPrincipal(MODOS[modo], fps=25, dpi=60)


def _rodar_ate_o_fim(app: SimuladorPrincipal) -> int:
    quadros = 0
    while not app.terminou:
        app.avancar()
        quadros += 1
    return quadros


def teste_1_variaveis_atualizadas_continuamente() -> None:
    app = _app()
    textos = []
    for _ in range(6):
        app.avancar()
        textos.append((app._txt_tempo.get_text(), app._txt_valor["θ"].get_text(), app._txt_valor["Tc"].get_text()))
    assert len({t[0] for t in textos}) == 6, f"tempo do painel não avançou: {textos}"
    assert len({t[1] for t in textos}) > 1, "θ do painel ficou parado"
    assert abs(float(app._txt_valor["θ"].get_text().split()[0].replace(",", ".")) - app.estado.theta_deg) < 0.01
    # Painel fica no canto superior esquerdo da figura
    x0, y0, _, h = app.ax_painel.get_position().bounds
    assert x0 < 0.1 and y0 + h > 0.9, f"painel fora do canto superior esquerdo: {app.ax_painel.get_position()}"
    plt.close(app.fig)


def teste_2_animacao_em_sincronismo_com_backend() -> None:
    app = _app()
    for _ in range(40):
        app.avancar()
        leitura = app.palco.ultima
        assert leitura is not None
        assert abs(leitura.t - app.sim.t) < 1e-9, "palco e backend em instantes diferentes"
        assert abs(leitura.theta_deg - app.sim.historico[-1].theta_deg) < 1e-12
        assert app.painel.ultimo_resultado is not None
        assert abs(app.painel.ultimo_resultado.t_atual - app.sim.t) < 1e-9, "gráficos atrasados em relação ao backend"
    # Tempo real: 1 s de simulação em 25 quadros a 25 fps
    assert abs(app.sim.t - 40 / 25) < 1e-6, f"t = {app.sim.t}"
    plt.close(app.fig)


def teste_3_perturbacao_animada() -> None:
    app = _app()
    app.avancar_ate(TEMPO_PERTURBACAO_S - 0.1)
    assert not app.palco._texto_vento.get_visible(), "vento aparece antes de t = 4 s"
    assert app._txt_nota["vento"].get_text() == "OFF"
    app.avancar_ate(TEMPO_PERTURBACAO_S + 0.2)
    assert app.palco._texto_vento.get_visible(), "vento não aparece após t = 4 s"
    assert app._txt_nota["vento"].get_text() == "ON"
    centro_1 = app.palco._folhas[0][0].center
    app.avancar()
    centro_2 = app.palco._folhas[0][0].center
    assert centro_1 != centro_2, "folhas do vento não se movem"
    plt.close(app.fig)


def teste_4_equacao_do_controlador() -> None:
    app = _app()
    assert app.texto_equacao == r"$C(s) = 7{,}825 + \dfrac{7{,}5}{s} + 0{,}9\,s$", app.texto_equacao
    app.fig.canvas.draw()  # mathtext precisa renderizar sem erro
    dados = json.loads((ROOT_DIR / "teoria" / "resultados_PID.json").read_text(encoding="utf-8"))
    finais = [c for c in dados["configuracoes"] if c.get("ganhos_finais_simulador")]
    assert len(finais) == 1
    g = finais[0]["ganhos"]
    assert (g["K_P"], g["K_I"], g["K_D"]) == (GANHOS_FINAIS.kp, GANHOS_FINAIS.ki, GANHOS_FINAIS.kd), (
        "ganhos do simulador divergem do PID final da teoria"
    )
    plt.close(app.fig)


def teste_5_graficos_controlada_e_manipulada() -> None:
    app = _app()
    _rodar_ate_o_fim(app)
    x_theta, y_theta = app.painel._linha_theta.get_data()
    x_tc, y_tc = app.painel._linha_tc_apl.get_data()
    n = len(app.sim.historico)
    assert len(x_theta) == n and len(x_tc) == n, "gráficos não receberam todo o histórico"
    assert abs(x_theta[-1] - TEMPO_TOTAL_S) < 1e-9
    assert abs(y_theta[-1] - 10.0) < 0.5
    assert "θ" in app.ax_theta.get_title(loc="left") and "[°]" in app.ax_theta.get_ylabel()
    assert "Tc" in app.ax_torque.get_title(loc="left") and "N·m" in app.ax_torque.get_ylabel()
    plt.close(app.fig)


def teste_6_saturacao_implementada_e_demonstrada() -> None:
    app = _app("saturacao")
    _rodar_ate_o_fim(app)
    tc_ef = np.array([e.tc_efetivo_nm for e in app.sim.historico])
    tc_sol = np.array([e.tc_solicitado_nm for e in app.sim.historico])
    sat = np.array([e.saturado for e in app.sim.historico])
    assert np.max(np.abs(tc_ef)) <= TORQUE_MAX_HOVER_NM + 1e-9, "Tc aplicado passou do limite"
    assert np.max(np.abs(tc_sol)) > 2 * TORQUE_MAX_HOVER_NM, "controlador nem chegou a pedir acima do limite"
    duracao_ms = sat.sum() * MODOS["saturacao"].dt * 1000
    assert duracao_ms >= 10, f"saturação curta demais para ver: {duracao_ms} ms"
    assert app.painel._badge_sat_texto.get_visible(), "badge de saturação não aparece"
    for e in app.sim.historico:
        if e.saturado:
            assert min(e.empuxo_motor_diant_n, e.empuxo_motor_tras_n) <= 1e-9, "par traseiro/dianteiro não chegou a 0 N"
    # Câmera lenta: os primeiros 0,12 s ocupam bem mais que 3 quadros
    app.reiniciar()
    quadros = 0
    while app.sim.t < 0.12 - 1e-9:
        app.avancar()
        quadros += 1
    assert quadros >= 20, f"câmera lenta não ativou ({quadros} quadros)"
    plt.close(app.fig)


def teste_7_retangulo_de_requisitos() -> None:
    app = _app()
    app.avancar()
    res = app.painel.ultimo_resultado
    assert res is not None and res.status_geral is StatusRequisito.AGUARDANDO
    _rodar_ate_o_fim(app)
    res = app.painel.ultimo_resultado
    assert res is not None
    assert res.statuses == (StatusRequisito.PASS,) * 5, f"requisitos com ganhos finais: {res}"
    assert "TODOS OS REQUISITOS ATENDIDOS (5/5)" in app.painel._banner_texto.get_text()
    print(
        f"    tr = {res.t_r:.3f} s | ts = {res.t_s:.3f} s | Mp = {res.m_p_pct:.2f} % | "
        f"ess = {res.e_ss_deg:.4f}° | trec = {res.t_rec:.3f} s (e_f = {res.e_fim_deg:.4f}°)"
    )
    plt.close(app.fig)


def teste_8_tempo_real() -> None:
    """Na janela ao vivo, 1 s de relógio vira 1 s de simulação, mesmo se o desenho for lento."""
    app = SimuladorPrincipal(MODOS["nominal"], fps=25, dpi=100, tempo_real=True)
    app.fig.canvas.draw()
    app.avancar()
    t_sim_0, inicio = app.sim.t, time.perf_counter()
    quadros = 0
    while time.perf_counter() - inicio < 1.5:
        for a in app.avancar():
            if a.axes is not None:
                a.axes.draw_artist(a)
        quadros += 1
    decorrido = time.perf_counter() - inicio
    avancou = app.sim.t - t_sim_0
    print(f"    {quadros / decorrido:.1f} quadros/s · {decorrido:.2f} s de relógio → {avancou:.2f} s simulados")
    assert abs(avancou - decorrido) / decorrido < 0.1, "simulação fora do tempo real"
    assert quadros / decorrido >= 10, "animação travando (< 10 quadros/s)"
    plt.close(app.fig)


TESTES = [
    ("Variáveis atualizadas continuamente (canto sup. esquerdo)", teste_1_variaveis_atualizadas_continuamente),
    ("Animação em sincronismo com o backend Python", teste_2_animacao_em_sincronismo_com_backend),
    ("Perturbação (vento) animada", teste_3_perturbacao_animada),
    ("Equação do controlador exibida com os ganhos finais", teste_4_equacao_do_controlador),
    ("Gráficos da variável controlada e da manipulada", teste_5_graficos_controlada_e_manipulada),
    ("Saturação implementada e demonstrada", teste_6_saturacao_implementada_e_demonstrada),
    ("Retângulo de requisitos (5 critérios, PASS no final)", teste_7_retangulo_de_requisitos),
    ("Janela ao vivo roda em tempo real", teste_8_tempo_real),
]


def main() -> int:
    falhas = 0
    print("Bateria da Seção 2.2 — simulador/main.py")
    for i, (nome, fn) in enumerate(TESTES, 1):
        try:
            fn()
            print(f"[PASS] {i}. {nome}")
        except AssertionError as erro:
            falhas += 1
            print(f"[FAIL] {i}. {nome}: {erro}")
    print(f"{len(TESTES) - falhas}/{len(TESTES)} testes aprovados")
    return 1 if falhas else 0


if __name__ == "__main__":
    raise SystemExit(main())
