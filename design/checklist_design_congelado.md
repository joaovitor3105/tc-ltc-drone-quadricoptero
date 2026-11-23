# Checklist da Entrega 1 — Design Congelado (Seção 2.1, 10 pontos)

**Responsável:** Bernardo Silva Andrade (`@BernardoSilvaAndrade` — Pessoa 4) — Issue #4  
**Artefato revisado:** [`layout_design_congelado.png`](layout_design_congelado.png) (1920×1080) e [`layout_design_congelado.pdf`](layout_design_congelado.pdf), gerados por [`gerar_layout_design_congelado.py`](gerar_layout_design_congelado.py) (Issue #3, `@hugnarok`)  
**Data da revisão:** 23/11/2026 — **Prazo de envio:** 24/11/2026

## Critérios da Seção 2.1 do `LTC_Trabalho_Grafico.pdf`

| # | Critério | Situação | Onde aparece na imagem |
| :-: | :--- | :-: | :--- |
| 1 | Imagem fixa, clara e legível, sem animação e sem backend | ✅ | PNG estático 16:9; rodapé declara "Sem animação e sem backend". O script regera a mesma imagem (conferido em 23/11). |
| 2 | Variáveis de interesse no canto superior esquerdo | ✅ | Painel **TELEMETRIA**: $t$, $\theta$ (com ref. 10°), $\omega$, $T_c$ (±2,94 N·m), $F_d$, $F_t$ (0–8 N) e vento (0,05 N·m, ON). |
| 3 | Posição dos gráficos (variável controlada e manipulada com saturação) | ✅ | **Gráfico 1**: $\theta(t)$ [°] com referência de 10°, faixa de ±2 %, linha de sobressinal de 11° e marcas de 10 %/90 %. **Gráfico 2**: $T_c(t)$ [N·m] com $T_c$ solicitado × aplicado e faixas vermelhas de saturação em ±2,94 N·m. Os dois mostram a perturbação em $t = 4$ s. |
| 4 | Posição da equação do controlador no formato $C(s) = K_P + \frac{K_I}{s} + K_D s$ | ✅ | Quadro **EQUAÇÃO DO CONTROLADOR** (canto superior direito), com a planta $G(s) = 40/s^2$ e ganhos ilustrativos. |
| 5 | Esboço do sistema e da perturbação (vento) | ✅ | Drone com motores $F_d$/$F_t$, painel **PITCH** com marcação pontilhada da referência e do 0°, e vento com traços curvos e folhas ("+0,05 N·m"). |
| 6 | Espaço do retângulo de requisitos | ✅ | **RETÂNGULO DE REQUISITOS**: tempo de subida, tempo de acomodação, sobressinal, erro em regime e recuperação da perturbação, cada um com PASS/FAIL. |
| 7 | Aprovar com o grupo e confirmar envio em 24/11/2026 | ⏳ | Pendente de confirmação do grupo. |

**Resultado:** os 6 critérios técnicos da Seção 2.1 foram atendidos. A imagem está pronta para envio.

## Observações para a Entrega 2 (não bloqueiam esta entrega)

1. **Ganhos ilustrativos.** A imagem usa $K_P = 8$, $K_I = 8$, $K_D = 0{,}9$ (preview). Na simulação final, a equação e o retângulo de requisitos devem usar os ganhos finais do PID (Issue #7).
2. **Forma da derivada.** O design simula a derivada **sobre a medida** ($-K_D\dot\theta$). Já o backend [`simulador/modelo.py`](../simulador/modelo.py) usa a derivada **do erro**, com chute discreto em $t = 0$. O grupo precisa escolher uma das duas antes da integração (Issue #12), para os números da GUI baterem com o relatório. O efeito do chute está documentado na [Seção 3 do relatório (PD)](../relatorio/secao_16_a_24_controlador_PD.md#item-22--torque-de-controle-empuxo-dos-motores-e-efeito-da-ação-derivativa).
3. **Demonstração de saturação.** No quadro estático, $|T_c|_{\max} = 1{,}40$ N·m não atinge o limite: a saturação aparece só como faixa. A Seção 2.2 exige que a saturação seja **demonstrada**, então o modo de saturação do simulador (Issue #10) deve entrar na apresentação.
4. **Posição da telemetria.** O painel fica no canto superior esquerdo da área do sistema, logo abaixo do cabeçalho. É a posição planejada para a janela principal da GUI (Issue #12).
