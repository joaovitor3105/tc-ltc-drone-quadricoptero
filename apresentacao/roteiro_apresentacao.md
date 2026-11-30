# Roteiro da Apresentação — Entrega 2 de LTC (01/12/2026, 10 minutos)

**Tema 1 — Drone Quadricóptero (eixo de pitch)** · Issue #12 · Coordenação: `@BernardoSilvaAndrade`

Quatro blocos de **2 min 30 s**, um por integrante, cada um com 1 ou 2 slides e um trecho do simulador ao vivo. O simulador fica aberto o tempo todo em outra janela; quem fala também opera.

| Bloco | Tempo | Integrante | Assunto | Simulador |
| :-: | :-: | :--- | :--- | :--- |
| 1 | 0:00–2:30 | `@joaovitor3105` | Modelagem do drone, arquitetura do backend, saturação | `--modo saturacao` |
| 2 | 2:30–5:00 | `@JohnPss` | Análise P/PI, gráficos e retângulo de requisitos | `--modo nominal` (1ª metade) |
| 3 | 5:00–7:30 | `@hugnarok` | Projeto PID, animação do drone e do vento | `--modo nominal` (após t = 4 s) |
| 4 | 7:30–10:00 | `@BernardoSilvaAndrade` | Análise PD, comparação final e conclusão | tela final (5/5 PASS) |

## Preparação (antes de entrar na sala)

```bash
cd tc-ltc-drone-quadricoptero
source .venv/bin/activate
python3 simulador/teste_secao_2_2.py        # tem que dar 8/8
python3 simulador/main.py --modo saturacao  # abre, confere, fecha
```

- Tela em 1920×1080 ou 1600×900; a janela abre em 16:9.
- **Plano B:** se a janela não abrir no computador da sala, tocar os vídeos `simulador/demo/main_saturacao.mp4` e `simulador/demo/main_nominal.mp4`, gravados pelo próprio `main.py`.
- Teclas: **espaço** pausa/continua, **R** reinicia.

---

## Bloco 1 — `@joaovitor3105`: modelagem e backend (2:30)

**Slide 1 — Modelo.** Corpo livre no pitch: $I\ddot\theta = T_c + T_{\text{pert}}$ com $I = 0{,}025\text{ kg·m}^2$, então $G(s) = \Theta(s)/T_c(s) = 40/s^2$ (duplo integrador). $T_c = L\,(T_d - T_t)$, $L = 0{,}20\text{ m}$.

**Slide 2 — Backend e saturação.** `SimuladorDrone.step()` integra a planta a cada 1 ms, calcula o PID com anti-windup e distribui o torque entre os pares de motores. Cada motor fica em 0–8 N; mantendo o empuxo total $mg = 14{,}715\text{ N}$, o torque máximo é $\pm 2{,}943\text{ N·m}$.

**Ao vivo — `python3 simulador/main.py --modo saturacao`** (≈ 40 s):
- Ganhos agressivos ($K_P = 40$) só para forçar o atuador.
- O início roda em **câmera lenta ×0,05**: o controlador pede 6,98 N·m, o aplicado fica preso em 2,943 N·m por 18 ms. Mostrar:
  - `Tc` vermelho com **SAT!** no painel de variáveis;
  - seta do motor traseiro em 0 N no drone;
  - zoom no Gráfico 2 com o trecho vermelho saturado.

> Frase de transição: "Com o backend pronto, o próximo passo foi escolher o controlador. O João Siqueira mostra por que P e PI não servem."

## Bloco 2 — `@JohnPss`: P/PI, gráficos e requisitos (2:30)

**Slide 3 — P e PI.** P: $s^2 + 40K_P = 0$ → polos no eixo imaginário, $\zeta = 0$, oscila para sempre (Fig. 5). PI: $s^3 + 40K_P s + 40K_I$ sem termo em $s^2$ → Routh falha, sempre instável (Fig. 10).

**Ao vivo — `python3 simulador/main.py`** (ganhos finais, até t ≈ 4 s, depois **espaço** para pausar):
- Gráfico 1: θ(t) com referência 10°, faixa de ±2 %, limite de sobressinal 11°, marcas de 10 %/90 %.
- Gráfico 2: Tc aplicado × solicitado, faixas de saturação ±2,943 N·m.
- Retângulo de requisitos: os critérios passam de **AGUARD.** para **PASS** conforme ficam decididos (tr, Mp, ts, ess).

> Transição: "Os requisitos de degrau fecham, mas falta a perturbação. O Hugo mostra o PID e o vento."

## Bloco 3 — `@hugnarok`: PID e animação (2:30)

**Slide 4 — Projeto PID.** Malha fechada $s^3 + 40K_D s^2 + 40K_P s + 40K_I$; alocação $(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p)$. PID-3: $\zeta = 2{,}4$, $\omega_n = 5$, $p = 12$ → polos em −22,91, −12,0 e −1,09; $K_P = 7{,}825$, $K_I = 7{,}5$, $K_D = 0{,}9$; MF = 76,6°.

**Ao vivo** (retomar com **espaço**):
- Em t = 4 s entra o **vento** (+0,05 N·m): traços curvos e folhas animadas, nota `vento ON` no painel.
- O drone inclina um pouco (pico ≈ 0,34°), as setas Fd/Ft ajustam (≈ 3,62 / 3,74 N) e o integrador traz θ de volta a 10°.
- Requisito 5 (recuperação) vira **PASS**: volta à faixa de ±2 % em ≈ 0,84 s.

> Transição: "Fica a pergunta: por que não um PD, que é mais simples? O Bernardo fecha com a comparação."

## Bloco 4 — `@BernardoSilvaAndrade`: PD, comparação e conclusão (2:30)

**Slide 5 — PD.** $s^2 + 40K_D s + 40K_P$: estável e rápido (PD-3: $t_s = 0{,}72\text{ s}$, $M_p = 0\%$), mas sem integrador o vento deixa erro fixo $T_{\text{pert}}/K_P = 0{,}477^\circ$, fora da faixa de ±0,2° (Fig. 16).

**Slide 6 — Comparação (Fig. 22/23 + tabela do Item 25).**

| | $t_r$ | $t_s$ | $M_p$ | Recupera do vento? | Atende? |
| :--- | :-: | :-: | :-: | :-: | :-: |
| P | — | — | 100 % | não (oscila) | Não |
| PI | — | — | — | instável | Não |
| PD-3 | 0,39 s | 0,72 s | 0 % | não (0,48° fixo) | Não |
| **PID-3** | **0,16 s** | **1,90 s** | **8,7 %** | **sim, 0,84 s** | **Sim** |

**Ao vivo:** voltar à tela final do simulador → **TODOS OS REQUISITOS ATENDIDOS (5/5)**, equação estática $C(s) = 7{,}825 + \frac{7{,}5}{s} + 0{,}9\,s$ no canto superior direito.

**Conclusão (30 s):** só o PID-3 atende tudo. O integrador zera o erro do vento, a derivada estabiliza o duplo integrador e a saturação corta o chute derivativo em t = 0. Trabalho futuro: filtro derivativo e dinâmica dos motores.

---

## Checklist da Seção 2.2 durante a fala

| Item do enunciado | Onde aparece | Bloco |
| :--- | :--- | :-: |
| Variáveis atualizadas continuamente | Painel VARIÁVEIS (canto superior esquerdo) | 1–3 |
| Representação animada em sincronia com o Python | Drone, setas Fd/Ft, instrumento PITCH | 1, 3 |
| Perturbação animada | Vento com traços e folhas a partir de t = 4 s | 3 |
| Equação do controlador | Quadro EQUAÇÃO DO CONTROLADOR | 4 |
| Gráficos controlada e manipulada | Gráficos 1 (θ) e 2 (Tc) | 2 |
| Saturação implementada e demonstrada | Modo saturação, câmera lenta + zoom | 1 |
| Retângulo de requisitos (5 critérios) | Quadro REQUISITOS DE DESEMPENHO | 2–4 |
