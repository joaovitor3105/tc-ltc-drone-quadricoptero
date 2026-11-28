# Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)
## Seção 3: Projeto e Análise do Controlador PD (Itens 16 a 24)

**Autor desta seção:** Bernardo Silva Andrade (`@BernardoSilvaAndrade` — Pessoa 4)  
**Código de simulação e geração das figuras:** [`teoria/itens_16_a_24_controlador_PD.py`](../teoria/itens_16_a_24_controlador_PD.py)  
**Resultados estruturados (JSON para a tabela comparativa — Item 25):** [`teoria/resultados_PD.json`](../teoria/resultados_PD.json)

> Mantêm-se os parâmetros, a convenção de sinais e as definições de métricas das Seções 1 e 2: $G(s) = \frac{1}{Is^2} = \frac{40}{s^2}$, $I\ddot\theta = T_c + T_{\text{pert}}$, $\theta_{\text{ref}} = 10^\circ$, $T_{\text{pert}} = +0{,}05\text{ N}\cdot\text{m}$ para $t \ge 4\text{ s}$, $T_c \in [-2{,}943;\,+2{,}943]\text{ N}\cdot\text{m}$, $F_{d,t} = 3{,}67875 \pm 1{,}25\,T_c$. O controlador é usado na forma ideal $C(s) = K_P + K_D s$.

---

### Item 16 — Requisitos
Idênticos aos da Seção 2 (Item 16): $t_r \le 0{,}8\text{ s}$, $t_s \le 2\text{ s}$, $M_p \le 10\%$, $e_{ss} \le 0{,}5^\circ$, $\text{MF} \ge 45^\circ$ e, após a perturbação, (f) retorno à faixa de $\pm 2\%$ ($\pm 0{,}2^\circ$) em até $2\text{ s}$ com desvio final $\le 0{,}5^\circ$.

### Item 17 — Funções de Transferência
$$C_{PD}(s) = K_P + K_D s, \qquad L_{PD}(s) = C(s)G(s) = \frac{40(K_D s + K_P)}{s^2}$$
$$T_{PD}(s) = \frac{\Theta(s)}{\Theta_{\text{ref}}(s)} = \frac{40K_D s + 40K_P}{s^2 + 40K_D s + 40K_P}, \qquad \frac{\Theta(s)}{T_{\text{pert}}(s)} = \frac{40}{s^2 + 40K_D s + 40K_P}$$

Comparando com a forma canônica $s^2 + 2\zeta\omega_n s + \omega_n^2$:
$$\omega_n = \sqrt{40K_P}, \qquad \zeta = \frac{40K_D}{2\sqrt{40K_P}} = K_D\sqrt{\frac{10}{K_P}}$$
O termo derivativo introduz o coeficiente $40K_D s$ que faltava ao P e ao PI: pelo critério de Routh (2ª ordem), o sistema é **estável para todo $K_P > 0$ e $K_D > 0$**. A malha fechada também ganha um **zero em $s = -K_P/K_D$**, que acelera a resposta e aumenta o sobressinal em relação a um 2ª ordem puro.

### Item 18 — Sintonia dos Ganhos (relações de 2ª ordem)
1. **Sobressinal** $M_p \le 10\% \Rightarrow \zeta \ge \frac{-\ln 0{,}1}{\sqrt{\pi^2 + \ln^2 0{,}1}} = 0{,}591$.
2. **Acomodação** $t_s \approx \frac{4}{\zeta\omega_n} \le 2 \Rightarrow \zeta\omega_n = 20K_D \ge 2 \Rightarrow K_D \ge 0{,}1$.
3. **Perturbação** (Item 23): o desvio final é $e_{\text{pert}} = T_{\text{pert}}/K_P$, logo $K_P \ge \frac{0{,}05}{0{,}5\cdot\pi/180} = 5{,}73\text{ N}\cdot\text{m/rad}$.
4. **Zero da malha fechada:** como o zero $-K_P/K_D$ amplifica o pico, escolhe-se $\zeta$ acima do mínimo (sistema sobreamortecido) para manter $M_p \le 10\%$ mesmo no modelo ideal.

**Cálculo direto pela equação de 2º grau (PD-1).** Seguindo a orientação de usar o controlador ideal e o cálculo mais simples possível, a malha fechada já é um 2º grau exato, então basta igualar coeficientes:
$$s^2 + 40K_D\,s + 40K_P = s^2 + 2\zeta\omega_n\,s + \omega_n^2 \;\Rightarrow\; K_P = \frac{\omega_n^2}{40}, \qquad K_D = \frac{2\zeta\omega_n}{40}.$$
Escolhendo $\zeta = 0{,}7$ e $\omega_n = 4\text{ rad/s}$:
$$K_P = \frac{4^2}{40} = 0{,}40, \qquad K_D = \frac{2\cdot 0{,}7\cdot 4}{40} = 0{,}14.$$
As estimativas de 2ª ordem saem em uma linha cada:
- $M_p = e^{-\zeta\pi/\sqrt{1-\zeta^2}} = 4{,}6\% \le 10\%$;
- $t_s \approx \dfrac{4}{\zeta\omega_n} = \dfrac{4}{2{,}8} = 1{,}43\text{ s} \le 2\text{ s}$;
- $t_r \approx \dfrac{1 - 0{,}4167\zeta + 2{,}917\zeta^2}{\omega_n} = 0{,}53\text{ s} \le 0{,}8\text{ s}$.

A simulação realizável confirma esses valores: $M_p = 4{,}60\%$, $t_r = 0{,}531\text{ s}$ e $t_s = 1{,}490\text{ s}$ (Item 20). As estimativas valem para o 2º grau puro, que é o que o modelo realizável reproduz. No modelo linear ideal, o zero em $-K_P/K_D = -2{,}86$ eleva o pico para $21\%$. No modelo realizável, o PD-1 atende ao degrau só com essas contas. O que ele não atende é a perturbação, porque com $K_P = 0{,}40$ o desvio final é $0{,}05/0{,}40\text{ rad} = 7{,}16^\circ$ (Itens 23–24). Por isso as configurações seguintes usam as mesmas fórmulas e só aumentam $\omega_n$ e $\zeta$.

Foram avaliadas três configurações (a terceira é o projeto final):

| Config. | $K_P$ [N·m/rad] | $K_D$ [N·m·s/rad] | $\omega_n$ [rad/s] | $\zeta$ | Zero | Critério de escolha |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| PD-1 | 0,4 | 0,14 | 4,00 | 0,700 | $-2{,}86$ | $\zeta = 0{,}7$ clássico, ganho baixo |
| PD-2 | 2,0 | 0,40 | 8,94 | 0,894 | $-5{,}00$ | resposta rápida, $K_P$ intermediário |
| **PD-3** | **6,0** | **1,20** | **15,49** | **1,549** | $-5{,}00$ | $K_P \ge 5{,}73$ (perturbação) e $\zeta$ alto para compensar o zero |

### Item 19 — LGR do Sistema Compensado
Fixando a razão $z = K_P/K_D$ e variando o ganho, $L(s) = 40K_D\frac{s+z}{s^2}$ tem **polo duplo em 0 e um zero em $-z$**. O LGR é uma **circunferência de centro $-z$ e raio $z$**, que parte da origem, reencontra o eixo real em $s = -2z$ (ponto de chegada) e segue para $-\infty$ e para o zero. Todo o lugar (exceto $K=0$) está no SPE — ao contrário do LGR do P (eixo $j\omega$) e do PI (ramos no SPD).

![Fig. 12 — LGR com PD](figuras/fig12_lgr_controlador_PD.png)

Polos de malha fechada:

| Config. | Polos de MF | Na região desejada? |
| :--- | :--- | :---: |
| PD-1 | $-2{,}800 \pm j2{,}857$ | Sim |
| PD-2 | $-8{,}000 \pm j4{,}000$ | Sim |
| PD-3 | $-42{,}330$ e $-5{,}670$ (reais) | Sim |

### Item 20 — Resposta ao Degrau de $10^\circ$
Duas simulações são apresentadas:
- **Ideal (linear):** $T_{PD}(s)$ exata, incluindo o zero. A derivada do degrau gera um **impulso de torque** $K_D\theta_{\text{ref}}\delta(t)$ em $t = 0$.
- **Realizável:** derivada discreta do erro ($\Delta t = 0{,}1\text{ ms}$) com saturação $|T_c| \le 2{,}943\text{ N}\cdot\text{m}$, igual à do simulador ([`simulador/modelo.py`](../simulador/modelo.py)). O "chute derivativo" fica limitado à saturação durante um único passo, e a resposta se aproxima da de um 2ª ordem puro (sem o efeito do zero).

![Fig. 13 — Resposta ao degrau com PD](figuras/fig13_resposta_degrau_PD.png)

| Config. | Modelo | $t_r$ [s] | $t_s$ [s] | $M_p$ [%] | $e_{ss}$ [°] | Degrau atende? |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| PD-1 | ideal | 0,212 | 1,220 | **21,03** | 0,000 | Não |
| PD-1 | realizável | 0,531 | 1,490 | 4,60 | 0,000 | Sim |
| PD-2 | ideal | 0,086 | 0,584 | **15,65** | 0,000 | Não |
| PD-2 | realizável | 0,320 | 0,518 | 0,18 | 0,000 | Sim |
| **PD-3** | ideal | 0,037 | 0,361 | 7,19 | 0,000 | Sim |
| **PD-3** | realizável | 0,394 | 0,715 | 0,00 | 0,000 | Sim |

Como $G(s)$ é do tipo 2 (dois integradores), o erro estacionário ao degrau é **nulo** para qualquer PD estável: $e_{ss} = \lim_{s\to0}\frac{s^2}{s^2 + 40K_Ds + 40K_P}\cdot\frac{\theta_{\text{ref}}}{s}\cdot s = 0$.

### Item 21 — Diagrama de Bode e Margens
$$L_{PD}(j\omega) = -\frac{40(K_P + jK_D\omega)}{\omega^2}, \qquad \angle L = -180^\circ + \arctan\frac{K_D\omega}{K_P}$$
A fase nunca chega a $-180^\circ$ para $\omega > 0$, logo **MG $= \infty$**. A frequência de cruzamento de ganho sai de $|L(j\omega)| = 1$:
$$\omega_{cg}^4 - (40K_D)^2\omega_{cg}^2 - (40K_P)^2 = 0 \;\Rightarrow\; \omega_{cg}^2 = \frac{(40K_D)^2 + \sqrt{(40K_D)^4 + 4(40K_P)^2}}{2}$$

![Fig. 14 — Bode com PD](figuras/fig14_bode_PD.png)

| Config. | $\omega_{cg}$ [rad/s] | MF [°] | MG |
| :--- | :---: | :---: | :---: |
| PD-1 | 6,171 | 65,16 | $\infty$ |
| PD-2 | 16,702 | 73,33 | $\infty$ |
| **PD-3** | 48,257 | **84,08** | $\infty$ |

Todas superam $45^\circ$: o avanço de fase $\arctan(K_D\omega/K_P)$ é exatamente o que faltava ao P ($\text{MF} = 0^\circ$) e ao PI ($\text{MF} < 0^\circ$).

### Item 22 — Torque de Controle, Empuxo dos Motores e Efeito da Ação Derivativa
![Fig. 15 — Torque e empuxo com PD](figuras/fig15_torque_empuxo_PD.png)

- **Impulso derivativo (ideal):** em $t=0$ o termo $K_D\dot e$ vale $K_D\theta_{\text{ref}}\delta(t)$ ($0{,}209\text{ N}\cdot\text{m}\cdot\text{s}$ no PD-3), que impõe instantaneamente $\dot\theta(0^+) = 40K_D\theta_{\text{ref}}$. Logo após, o torque ideal é $T_c(0^+) = K_P\theta_{\text{ref}} - 40K_D^2\theta_{\text{ref}}$ ($-9{,}0\text{ N}\cdot\text{m}$ no PD-3), **fora** do limite de $\pm 2{,}943\text{ N}\cdot\text{m}$. Ou seja, o PD ideal **não é fisicamente realizável** em degrau com motores de $0$–$8\text{ N}$.
- **Realizável:** o chute discreto ($|T_{c,\text{sol}}| \approx 2095\text{ N}\cdot\text{m}$ por $0{,}1\text{ ms}$ no PD-3) é cortado em $2{,}943\text{ N}\cdot\text{m}$, levando o par traseiro a $0\text{ N}$ e o dianteiro a $7{,}36\text{ N}$ por um único passo. Depois disso o torque fica em $|T_c| \le 1{,}03\text{ N}\cdot\text{m}$ e os empuxos em $[3{,}59;\,5{,}0]\text{ N}$ — dentro dos limites.
- Na prática, usa-se derivada sobre a medida ($-K_D\dot\theta$) ou filtro derivativo para eliminar o chute; aqui foi mantida a forma ideal exigida pela disciplina e o efeito foi documentado.

| Config. | $|T_{c,\text{sol}}|_{\max}$, $t>0$ [N·m] | $|T_{c,\text{apl}}|_{\max}$ [N·m] | Satura? | Empuxo motor [N] |
| :--- | :---: | :---: | :---: | :---: |
| PD-1 | 0,068 | 2,943 | Só em $t=0$ | $[0{,}00;\,7{,}36]$ (só em $t=0$) |
| PD-2 | 0,344 | 2,943 | Só em $t=0$ | $[0{,}00;\,7{,}36]$ (só em $t=0$) |
| PD-3 | 1,033 | 2,943 | Só em $t=0$ | $[0{,}00;\,7{,}36]$ (só em $t=0$) |

### Item 23 — Rejeição à Perturbação ($+0{,}05\text{ N}\cdot\text{m}$ em $t = 4\text{ s}$)
Pelo Teorema do Valor Final aplicado à FT da perturbação:
$$\theta_{\text{pert}}(\infty) = \lim_{s\to0} s\cdot\frac{40}{s^2 + 40K_Ds + 40K_P}\cdot\frac{0{,}05}{s} = \frac{0{,}05}{K_P}\ \text{rad}$$

![Fig. 16 — Perturbação com PD](figuras/fig16_perturbacao_PD.png)

| Config. | Desvio final teórico | Simulado | $\le 0{,}5^\circ$? | Volta a $\pm 0{,}2^\circ$? |
| :--- | :---: | :---: | :---: | :---: |
| PD-1 | $7{,}162^\circ$ | $7{,}162^\circ$ | Não | Não |
| PD-2 | $1{,}432^\circ$ | $1{,}432^\circ$ | Não | Não |
| **PD-3** | $0{,}477^\circ$ | $0{,}477^\circ$ | Sim (por pouco) | **Não** |

### Item 24 — Demonstração Matemática da Limitação do PD
O erro devido à perturbação constante é
$$e_{\text{pert}}(\infty) = -\frac{T_{\text{pert}}}{K_P} \neq 0 \quad \text{para todo } K_P \text{ finito.}$$
**Prova:** em regime, $\ddot\theta = \dot\theta = 0$, então $0 = T_c + T_{\text{pert}}$. Como a parcela derivativa é nula em regime ($\dot e = 0$), o único torque disponível é $K_P e_\infty$, logo $K_P e_\infty = -T_{\text{pert}}$. **Não há integrador no controlador** que acumule o erro: o tipo do sistema em relação à perturbação (que entra *antes* dos integradores da planta) é 0. Os dois integradores de $G(s)$ anulam o erro à referência, mas não ao torque externo.

Consequências:
- O erro só diminui aumentando $K_P$. Para atender $0{,}5^\circ$ é preciso $K_P \ge 5{,}73$, o que exige $K_D$ alto (para segurar o sobressinal), piorando o impulso derivativo e a sensibilidade a ruído.
- O PD-3 atende todos os requisitos do degrau e a margem de fase, e o desvio final ($0{,}477^\circ$) fica dentro de $0{,}5^\circ$, com folga de só $0{,}023^\circ$. Mas ele **não volta para a faixa de $\pm 0{,}2^\circ$** do requisito (f) e, por isso, **não atende** a recuperação da perturbação.
- Para voltar à faixa seria preciso $0{,}05/K_P \le 0{,}2^\circ$, ou seja, $K_P \ge 14{,}3\text{ N}\cdot\text{m/rad}$. Testado no mesmo modelo realizável, $K_P = 15$ e $K_D = 1{,}6$ passam ($t_r = 0{,}20\text{ s}$, $t_s = 0{,}36\text{ s}$, desvio de $0{,}191^\circ$). Porém a folga até a borda da faixa é de $0{,}009^\circ$, e o torque após o degrau chega a $2{,}60\text{ N}\cdot\text{m}$ ($88\%$ do limite de $2{,}943\text{ N}\cdot\text{m}$). Um vento só $5\%$ mais forte já reprova. O PD só "passa" na borda; ele não rejeita a perturbação.
- A anulação completa do erro exige ação integral — **PID** (Seção do `@hugnarok`, Issue #7).

---

## Resultados para a Tabela Comparativa (Item 25)
Valores da simulação realizável (com saturação), exportados em [`teoria/resultados_PD.json`](../teoria/resultados_PD.json):

| Controlador | $(K_P;\,K_I;\,K_D)$ | Estabilidade | $t_r$ [s] | $t_s$ [s] | $M_p$ [%] | $e_{ss}$ [°] | Desvio pert. [°] | MG | MF [°] | $|T_c|_{\max}$ $t>0$ [N·m] | Atende? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| PD-1 | $(0{,}4;\,0;\,0{,}14)$ | Estável | 0,531 | 1,490 | 4,60 | 0,000 | 7,162 | $\infty$ | 65,16 | 0,068 | Não |
| PD-2 | $(2{,}0;\,0;\,0{,}40)$ | Estável | 0,320 | 0,518 | 0,18 | 0,000 | 1,432 | $\infty$ | 73,33 | 0,344 | Não |
| **PD-3** | $(6{,}0;\,0;\,1{,}20)$ | Estável | 0,394 | 0,715 | 0,00 | 0,000 | 0,477 | $\infty$ | 84,08 | 1,033 | Não (recuperação) |
