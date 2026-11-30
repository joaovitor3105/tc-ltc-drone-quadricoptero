# Modelagem, Controle e Simulador Gráfico de um Drone Quadricóptero (Tema 1)

Repositório conjunto das disciplinas **Teoria de Controle** e **Laboratório de Teoria de Controle (LTC)** — Engenharia de Computação — CEFET-MG (Campus Divinópolis, 2026/2).

## Integrantes

| Papel | Nome | GitHub |
| :--- | :--- | :--- |
| **Pessoa 1** | João Vitor | [@joaovitor3105](https://github.com/joaovitor3105) |
| **Pessoa 2** | João Siqueira | [@JohnPss](https://github.com/JohnPss) |
| **Pessoa 3** | Hugo Henrique Marques | [@hugnarok](https://github.com/hugnarok) |
| **Pessoa 4** | Bernardo Silva Andrade | [@BernardoSilvaAndrade](https://github.com/BernardoSilvaAndrade) |

---

## Resumo do Tema 1 — Drone Quadricóptero (Eixo de Pitch)

- **Massa total:** $m = 1{,}5\text{ kg}$
- **Momento de inércia (pitch):** $I = 0{,}025\text{ kg}\cdot\text{m}^2$
- **Gravidade:** $g = 9{,}81\text{ m/s}^2$
- **Braço de alavanca longitudinal por motor:** $L = 0{,}20\text{ m}$ (4 motores em 2 pares: dianteiro e traseiro)
- **Limite de empuxo por motor:** $0\text{ N} \le T_i \le 8\text{ N}$
- **Condição inicial:** Voo estacionário ($\theta(0) = 0^\circ$, $\dot{\theta}(0) = 0$, empuxo total $= mg = 14{,}715\text{ N}$)
- **Manobra (referência):** Degrau angular de $0^\circ \to 10^\circ$
- **Perturbação externa:** Torque constante de $0{,}05\text{ N}\cdot\text{m}$ aplicado a partir de $t = 4\text{ s}$ até $t = 10\text{ s}$

### Requisitos de Desempenho
- **Tempo de subida (10% a 90%):** $\le 0{,}8\text{ s}$
- **Tempo de acomodação (faixa de 2%):** $\le 2\text{ s}$
- **Sobressinal máximo:** $\le 10\%$
- **Erro em regime permanente:** $\le 0{,}5^\circ$
- **Margem de fase:** preferencialmente $\ge 45^\circ$

---

## Divisão Equilibrada do Trabalho

Cada integrante possui **3 issues** (1 para o Design Congelado, 1 para Teoria de Controle e 1 para o Simulador Final de LTC):

| Integrante | Teoria de Controle | Laboratório de TC (Simulador) |
| :--- | :--- | :--- |
| **@joaovitor3105** | Itens 1–10 (Modelagem, $G(s)$, Malha Fechada P, Routh-Hurwitz) | Variáveis/limites (Design) + **Backend Python** (planta, saturação dos motores, perturbação) |
| **@JohnPss** | Itens 11–15 (LGR P) + Itens 16–24 (**P e PI**) | Especificação dos gráficos (Design) + **Gráficos animados e Retângulo de Requisitos (PASS/FAIL)** |
| **@hugnarok** | Itens 16–24 (**PID** — alocação 3ª ordem, Bode, saturação, perturbação) | **Arte do Design Congelado** + **Animação visual do drone e da perturbação (vento)** |
| **@BernardoSilvaAndrade** | Itens 16–24 (**PD**) + Itens 25–28 (Tabela, Gráfico Comparativo, Conclusão, Relatório) | Checklist Design + **Layout principal GUI, painel de variáveis, equação estática, integração e apresentação (10 min)** |

---

## Prazos (Milestones)

- **24/11/2026:** Entrega 1 de LTC — **Design Congelado** (10 pontos)
- **01/12/2026:** Entrega 2 de LTC — **Simulação Final + Apresentação de 10 min** (20 pontos)
- **01/12/2026:** Entrega de **Teoria de Controle** — Relatório Técnico + Códigos Python

---

## Estrutura de Pastas

```text
.
├── LTC_Trabalho_Grafico.pdf   # Enunciado de Laboratório de TC
├── TEMAS_PROJETO.pdf          # Enunciado de Teoria de Controle
├── design/                    # Design Congelado (imagem estática + fontes)
├── teoria/                    # Scripts Python de análise (LGR, Bode, degrau, P/PI/PD/PID)
├── simulador/                 # Código da interface gráfica animada (LTC) — entrada: simulador/main.py
├── apresentacao/              # Roteiro da apresentação de 10 min (Entrega 2)
├── relatorio/                 # Relatório técnico (LaTeX/Word/PDF e figuras)
└── requirements.txt           # Dependências Python recomendadas
```

## Ambiente Python

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Executar o Simulador (Entrega 2)

```bash
python3 simulador/main.py                      # ganhos finais do PID-3, em tempo real
python3 simulador/main.py --modo saturacao     # demonstração da saturação (câmera lenta no início)
python3 simulador/teste_secao_2_2.py           # bateria de testes da Seção 2.2 (8 testes)
```

Na janela: **espaço** pausa/continua, **R** reinicia. Para gravar sem abrir janela: `--salvar simulador/demo/main_nominal.mp4` (precisa de `ffmpeg`) ou `--quadros <pasta>`.

A janela precisa de um backend gráfico do matplotlib. No Linux, se aparecer só o backend `agg`, instale o Tk: `sudo apt install python3-tk`.

Roteiro da apresentação de 10 minutos: [`apresentacao/roteiro_apresentacao.md`](apresentacao/roteiro_apresentacao.md).
