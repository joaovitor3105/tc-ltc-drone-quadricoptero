# Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)
## Seção 5: Comparação dos Controladores e Conclusão (Itens 25 a 28)

**Autor desta seção:** Bernardo Silva Andrade (`@BernardoSilvaAndrade` — Pessoa 4)  
**Código:** [`teoria/itens_25_a_28_comparacao_final.py`](../teoria/itens_25_a_28_comparacao_final.py)  
**Resultados consolidados:** [`teoria/resultados_comparacao.json`](../teoria/resultados_comparacao.json), gerado a partir de [`resultados_P_PI.json`](../teoria/resultados_P_PI.json), [`resultados_PD.json`](../teoria/resultados_PD.json) e [`resultados_PID.json`](../teoria/resultados_PID.json)

> Todos os valores vêm das Seções 2 (P e PI), 3 (PD) e 4 (PID). Para o gráfico único (Item 26) e a análise da perturbação (Item 27), um representante de cada controlador foi simulado de novo **no mesmo modelo realizável**, o mesmo do simulador ([`simulador/modelo.py`](../simulador/modelo.py)): derivada do erro com chute só em $t = 0$, saturação em $|T_c| \le 2{,}943\text{ N}\cdot\text{m}$, *anti-windup* por *clamping* e $T_{\text{pert}} = +0{,}05\text{ N}\cdot\text{m}$ a partir de $t = 4\text{ s}$.

---

### Item 25 — Tabela Comparativa

Requisitos (Item 16): $t_r \le 0{,}8\text{ s}$; $t_s \le 2\text{ s}$; $M_p \le 10\%$; $e_{ss} \le 0{,}5^\circ$; $\text{MF} \ge 45^\circ$; após a perturbação, volta à faixa de $\pm 2\%$ ($\pm 0{,}2^\circ$) em até $2\text{ s}$ e desvio final $\le 0{,}5^\circ$. "n.a." indica métrica que não existe porque a resposta não converge.

| Controlador | $(K_P;\,K_I;\,K_D)$ | Estabilidade | $t_r$ [s] | $t_s$ [s] | $M_p$ [%] | $e_{ss}$ [°] | Desvio final pert. [°] | $t_{\text{rec}}$ [s] | MG | MF [°] | $|T_c|_{\max}$ [N·m]* | Atende? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| P | $(0{,}1;\,0;\,0)$ | Marginal | 0,510† | n.a. | 100 | n.a. | n.a. | n.a. | n.a. | 0,00 | 0,101 | Não |
| P | $(0{,}4;\,0;\,0)$ | Marginal | 0,255† | n.a. | 100 | n.a. | n.a. | n.a. | n.a. | 0,00 | 0,076 | Não |
| P | $(1{,}0;\,0;\,0)$ | Marginal | 0,161† | n.a. | 100 | n.a. | n.a. | n.a. | n.a. | 0,00 | 0,274 | Não |
| PI | $(0{,}4;\,0{,}2;\,0)$ | **Instável** | n.a. | n.a. | n.a. | n.a. | n.a. | n.a. | n.a. | $-7{,}10$ | 0,562 | Não |
| PI | $(1{,}0;\,1{,}0;\,0)$ | **Instável** | n.a. | n.a. | n.a. | n.a. | n.a. | n.a. | n.a. | $-8{,}93$ | 37,65 (sat.) | Não |
| PD-1 | $(0{,}4;\,0;\,0{,}14)$ | Estável | 0,532 | 1,490 | 4,60 | 0,000 | 7,162 | n.a. | $\infty$ | 65,16 | 0,068 | Não |
| PD-2 | $(2{,}0;\,0;\,0{,}40)$ | Estável | 0,320 | 0,518 | 0,18 | 0,000 | 1,432 | n.a. | $\infty$ | 73,33 | 0,344 | Não |
| PD-3 | $(6{,}0;\,0;\,1{,}20)$ | Estável | 0,394 | 0,715 | 0,00 | 0,000 | 0,477 | n.a. | $\infty$ | 84,08 | 1,033 | Não (recuperação) |
| PID-1 | $(0{,}540;\,0{,}400;\,0{,}165)$ | Estável | 0,375 | 3,196 | 24,55 | 0,116 | 0,025 | 3,926 | $\infty$ | 63,78 | 0,092 | Não |
| PID-2 | $(5{,}425;\,5{,}000;\,0{,}800)$ | Estável | 0,203 | 2,211 | 10,07 | 0,038 | 0,001 | 1,257 | $\infty$ | 78,15 | 0,937 | Não |
| **PID-3** | **$(7{,}825;\,7{,}500;\,0{,}900)$** | **Estável** | **0,161** | **1,904** | **8,71** | **0,027** | **0,001** | **0,843** | $\infty$ | **76,62** | **1,355** | **Sim** |

*\*Torque máximo solicitado/aplicado para $t > 0$, sem contar o chute derivativo de um único passo em $t = 0$ (cortado em $2{,}943\text{ N}\cdot\text{m}$ em todos os controladores com $K_D > 0$). No PI-2 o valor é o solicitado; o aplicado satura em $2{,}943\text{ N}\cdot\text{m}$.*  
*†No P, $t_r$ mede só a primeira subida de uma oscilação sem amortecimento ($\zeta = 0$).*  
*O PID tem margem de ganho infinita para aumento de ganho, mas é condicionalmente estável: reduzir o ganho em mais de $31{,}5\text{ dB}$ (PID-3) o desestabiliza (Seção 4, Item 21).*

**Leitura da tabela.** A coluna que separa os controladores é a estabilidade, e depois a recuperação da perturbação. O P nunca amortece e o PI nunca estabiliza. O PD é estável e rápido, mas sempre deixa erro diante da perturbação. Só o PID-3 passa em todas as colunas.

---

### Item 26 — Gráfico Único das Respostas Temporais

Representantes: o P de maior ganho ($K_P = 1$), o PI menos instável (PI-1) e os projetos finais de PD (PD-3) e de PID (PID-3).

![Fig. 22 — Comparação das respostas temporais](figuras/fig22_comparacao_respostas.png)

- **P (vermelho, pontilhado):** oscila entre $0^\circ$ e $20^\circ$ com período de $0{,}99\text{ s}$ ($\omega_n = 6{,}32\text{ rad/s}$, $\zeta = 0$). A perturbação só desloca o centro da oscilação.
- **PI (roxo, traço-ponto):** a amplitude cresce a cada ciclo (polos em $+0{,}246 \pm j4{,}02$) e chega a $|\theta| = 87{,}9^\circ$ em $10\text{ s}$. O drone capotaria.
- **PD (laranja, tracejado):** sobe sem sobressinal ($t_r = 0{,}39\text{ s}$, $t_s = 0{,}72\text{ s}$). Depois de $t = 4\text{ s}$ fica parado em $10{,}48^\circ$.
- **PID (verde, contínuo):** é o mais rápido ($t_r = 0{,}16\text{ s}$), tem $M_p = 8{,}7\%$ (abaixo do limite de $11^\circ$) e é o único que volta a $10^\circ$ depois da perturbação.

---

### Item 27 — Diferenças Diante da Perturbação Externa em $t = 4\text{ s}$

Em regime, $\ddot\theta = \dot\theta = 0$, logo $I\ddot\theta = T_c + T_{\text{pert}}$ exige $T_c = -T_{\text{pert}} = -0{,}05\text{ N}\cdot\text{m}$. **Todos os controladores estáveis entregam esse torque** (painel inferior da Fig. 23). A diferença está em *qual erro* cada um precisa manter para produzi-lo.

![Fig. 23 — Rejeição da perturbação: PD × PID](figuras/fig23_comparacao_perturbacao.png)

| Controlador | Como gera $T_c = -0{,}05\text{ N}\cdot\text{m}$ em regime | Desvio final | Pico do desvio | Volta a $\pm 0{,}2^\circ$? |
| :--- | :--- | :---: | :---: | :---: |
| P | Não chega a regime: o equilíbrio muda para $\theta_{\text{ref}} + T_{\text{pert}}/K_P = 12{,}86^\circ$ e a oscilação de $\pm 10^\circ$ continua em volta dele | — | $15{,}7^\circ$ | Não |
| PI | Não chega a regime (instável); a perturbação só soma à divergência | — | $77{,}9^\circ$ | Não |
| PD | Só pela parcela proporcional: $K_P e_\infty = -0{,}05 \Rightarrow e_\infty = -0{,}05/6 \text{ rad} = -0{,}477^\circ$ | $0{,}477^\circ$ | $0{,}477^\circ$ | **Não** |
| PID | Pela parcela integral: $K_I\int e\,dt \to -0{,}05$ com $e \to 0$ | $0{,}001^\circ$ | $0{,}337^\circ$ | **Sim, em $0{,}84\text{ s}$** |

- No **PD**, a parcela derivativa amortece o transitório: o desvio sobe de forma suave, sem oscilar, em $\approx 0{,}5\text{ s}$. Mas, sem integrador, o erro que sobra é proporcional ao vento, $T_{\text{pert}}/K_P$. Ele cabe no limite de $0{,}5^\circ$, mas fica fora da faixa de recuperação de $\pm 0{,}2^\circ$.
- No **PID**, o pico inicial ($0{,}34^\circ$ em $t \approx 4{,}27\text{ s}$) é menor que o desvio final do PD, porque o $K_P$ é maior ($7{,}8$ contra $6{,}0$). Depois o integrador "aprende" o torque do vento e devolve $\theta$ a $10^\circ$. A queda é dominada pelo polo real lento de malha fechada, por isso a cauda de $\approx 2\text{ s}$ visível na figura.
- O torque extra é pequeno nos dois casos (pico de $0{,}054$ a $0{,}057\text{ N}\cdot\text{m}$). Os motores passam de $3{,}679\text{ N}$ para $\approx 3{,}62$ / $3{,}74\text{ N}$, longe da saturação. A perturbação deste tema **não é limitada pelo atuador**: é a estrutura do controlador que decide se o erro zera.

---

### Item 28 — Conclusão

**Quais controladores atendem aos requisitos:** só o **PID-3** ($K_P = 7{,}825$, $K_I = 7{,}5$, $K_D = 0{,}9$) atende todos. Ele é o conjunto adotado no simulador gráfico.

**Limitação de cada um, no duplo integrador $G(s) = 40/s^2$:**

- **P — não amortece.** A equação característica $s^2 + 40K_P = 0$ não tem termo em $s$. Os polos ficam em $\pm j\sqrt{40K_P}$ para qualquer $K_P$, com $\zeta = 0$ e $\text{MF} = 0^\circ$. Aumentar o ganho só acelera a oscilação.
- **PI — piora o P.** A equação característica é $s^3 + 0\cdot s^2 + 40K_P s + 40K_I = 0$. Falta o termo em $s^2$, então a condição necessária de Routh–Hurwitz (todos os coeficientes positivos) já falha na primeira linha, para quaisquer $K_P, K_I > 0$. Como a soma das raízes é $0$ e o produto é $-40K_I < 0$, há um polo real negativo e um par complexo no SPD. Na frequência, o integrador acrescenta $-90^\circ$ a uma malha que já está em $-180^\circ$.
- **PD — estável e rápido, mas não rejeita perturbação.** A malha fechada é o 2º grau exato $s^2 + 40K_D s + 40K_P = s^2 + 2\zeta\omega_n s + \omega_n^2$, então os ganhos saem em duas linhas: com $\zeta = 0{,}7$ e $\omega_n = 4\text{ rad/s}$, $K_P = \omega_n^2/40 = 0{,}40$ e $K_D = 2\zeta\omega_n/40 = 0{,}14$ (PD-1). No modelo realizável, esse projeto simples já atende ao degrau ($M_p = 4{,}6\%$, $t_s = 1{,}49\text{ s}$), mas deixa $7{,}16^\circ$ de desvio diante do vento. A ação derivativa traz o termo $40K_D s$ e dá $\text{MF}$ de $65^\circ$ a $84^\circ$. Os requisitos do degrau são atendidos com folga e o erro ao degrau é nulo (a planta é tipo 2). Porém o erro diante de um torque constante é $T_{\text{pert}}/K_P \neq 0$. Para entrar na faixa de $\pm 0{,}2^\circ$ seria preciso $K_P \ge 14{,}3$. Com isso o torque após o degrau sobe para $\approx 2{,}6\text{ N}\cdot\text{m}$ (88% do limite) e a folga cai para centésimos de grau (Seção 3, Item 24).
- **PID — atende tudo, com custos.** O integrador zera o erro de perturbação e o termo derivativo garante a estabilidade. Os custos são três. Os ganhos são altos ($K_P \approx 7{,}8$), porque os zeros do PID aumentam o sobressinal e exigem um 2º grau sobreamortecido. A malha é condicionalmente estável (há margem de redução de ganho). E o chute derivativo no degrau, de $1572\text{ N}\cdot\text{m}$ solicitados durante $0{,}1\text{ ms}$, só é tolerável porque a saturação o corta.

**Melhor compromisso:** o **PID-3**.

| Critério | Como o PID-3 se sai |
| :--- | :--- |
| Estabilidade | Todos os polos no SPE; $\text{MF} = 76{,}6^\circ$, bem acima de $45^\circ$ |
| Rapidez | $t_r = 0{,}16\text{ s}$, o mais rápido entre os estáveis; $t_s = 1{,}90\text{ s}$ |
| Precisão | $e_{ss} = 0{,}027^\circ$ ao degrau e $0{,}001^\circ$ após a perturbação |
| Rejeição de perturbação | Único que volta à faixa de $\pm 2\%$, em $0{,}84\text{ s}$ |
| Viabilidade física | Após $t = 0$, $|T_c| \le 1{,}36\text{ N}\cdot\text{m}$ (46% do limite); empuxo por motor dentro de $0$–$8\text{ N}$ |

O PD-3 é a alternativa mais simples, sem integrador e sem *windup*. Tem resposta ao degrau melhor que a do PID ($M_p = 0\%$, $t_s = 0{,}72\text{ s}$), e serve se o desvio fixo de $\approx 0{,}5^\circ$ for aceitável. Para o requisito do tema, que inclui recuperar a referência após o vento, a ação integral é indispensável.

**Pontos para trabalhos futuros:** usar derivada sobre a medida ($-K_D\dot\theta$) ou um filtro derivativo, para eliminar o chute em $t = 0$ (no PID-3 o torque inicial cairia para $1{,}37\text{ N}\cdot\text{m}$, sem saturar); e incluir a dinâmica dos motores, desprezada aqui, que reduziria a margem de fase real.
