# Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)
## Seção 4: Projeto e Análise do Controlador PID (Itens 16 a 24)

**Autor desta seção:** Hugo Henrique Marques (`@hugnarok` — Pessoa 3)  
**Código de simulação e geração das figuras:** [`teoria/itens_16_a_24_controlador_PID.py`](../teoria/itens_16_a_24_controlador_PID.py)  
**Resultados estruturados (JSON para a tabela comparativa — Item 25):** [`teoria/resultados_PID.json`](../teoria/resultados_PID.json)

> Mantêm-se os parâmetros, a convenção de sinais e as definições de métricas das Seções 1 a 3: $G(s) = \frac{1}{Is^2} = \frac{40}{s^2}$, $I\ddot\theta = T_c + T_{\text{pert}}$, $\theta_{\text{ref}} = 10^\circ$, $T_{\text{pert}} = +0{,}05\text{ N}\cdot\text{m}$ para $t \ge 4\text{ s}$, $T_c \in [-2{,}943;\,+2{,}943]\text{ N}\cdot\text{m}$, $F_{d,t} = 3{,}67875 \pm 1{,}25\,T_c$. O controlador é a forma ideal pedida pela disciplina, $C(s) = K_P + K_I/s + K_D s$, sem filtro derivativo e sem dinâmica extra de motor.

**Ganhos finais para o simulador LTC (PID-3):** $K_P = 7{,}825\text{ N·m/rad}$, $K_I = 7{,}500\text{ N·m/(rad·s)}$, $K_D = 0{,}900\text{ N·m·s/rad}$.

---

### Item 16 — Requisitos
Idênticos aos das Seções 2 e 3: $t_r \le 0{,}8\text{ s}$ (10–90%), $t_s \le 2\text{ s}$ (faixa de 2%), $M_p \le 10\%$, $e_{ss} \le 0{,}5^\circ$, $\text{MF} \ge 45^\circ$. Para a perturbação, o grupo usa o mesmo critério do PD: retorno à faixa de $\pm 0{,}2^\circ$ em até $2\text{ s}$ depois de $t = 4\text{ s}$ e desvio final $\le 0{,}5^\circ$.

### Item 17 — Funções de Transferência
$$C(s) = K_P + \frac{K_I}{s} + K_D s = \frac{K_D s^2 + K_P s + K_I}{s}$$
$$L(s) = C(s)G(s) = \frac{40(K_D s^2 + K_P s + K_I)}{s^3}$$

Com a derivada calculada sobre o erro, a malha fechada fica
$$T(s) = \frac{\Theta(s)}{\Theta_{\text{ref}}(s)} = \frac{40(K_D s^2 + K_P s + K_I)}{s^3 + 40 K_D s^2 + 40 K_P s + 40 K_I}, \qquad \frac{\Theta(s)}{T_{\text{pert}}(s)} = \frac{40 s}{s^3 + 40 K_D s^2 + 40 K_P s + 40 K_I}.$$

O denominador é o mesmo se a derivada for feita sobre a medida ($-K_D\dot\theta$). Muda só o numerador da referência, que passa a $40(K_P s + K_I)$. A função da perturbação não muda. Em regime, uma perturbação constante produz erro nulo sempre que o sistema é estável e $K_I > 0$:
$$\theta_{\text{pert}}(\infty) = \lim_{s \to 0} \frac{40 s}{s^3 + 40 K_D s^2 + 40 K_P s + 40 K_I}\cdot 0{,}05 = 0.$$
É o que o PD não consegue: lá o desvio final vale $0{,}05/K_P$.

Pelo critério de Routh–Hurwitz, com $a = 40K_D$, $b = 40K_P$ e $c = 40K_I$, a estabilidade exige $K_P > 0$, $K_I > 0$, $K_D > 0$ e
$$K_I < 40\, K_P K_D.$$
Reduzir os três ganhos pelo mesmo fator $k$ deixa o sistema instável quando $k < K_I/(40 K_P K_D)$. Aumentar o ganho não encontra outro cruzamento de fase em $-180^\circ$, porque $\angle L(j\omega) \to -90^\circ$ quando $\omega \to \infty$.

### Item 18 — Sintonia por Alocação de Polos de 3ª Ordem
O polinômio desejado é o produto de um fator de 2ª ordem e um polo real,
$$(s^2 + 2\zeta\omega_n s + \omega_n^2)(s + p) = s^3 + (2\zeta\omega_n + p)s^2 + (\omega_n^2 + 2\zeta\omega_n p)s + \omega_n^2 p.$$
Igualando coeficiente a coeficiente com $s^3 + 40 K_D s^2 + 40 K_P s + 40 K_I$:
$$K_D = \frac{2\zeta\omega_n + p}{40}, \qquad K_P = \frac{\omega_n^2 + 2\zeta\omega_n\, p}{40}, \qquad K_I = \frac{\omega_n^2 p}{40}.$$

O ponto de partida é o par dominante sugerido para o PD ($\zeta = 0{,}7$, $\omega_n = 4\text{ rad/s}$, logo $K_P = 0{,}40$ e $K_D = 0{,}14$) com um polo real lento, só para anular o erro da perturbação. Três projetos foram fechados com as mesmas fórmulas. O PID-3 é o conjunto que entra no simulador.

| Config. | $\zeta$ | $\omega_n$ | $p$ | $K_P$ | $K_I$ | $K_D$ | Polinômio desejado |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| PID-1 | 0,70 | 4 | 1 | 0,540 | 0,400 | 0,165 | $(s^2 + 5{,}6s + 16)(s+1)$ |
| PID-2 | 2,40 | 5 | 8 | 5,425 | 5,000 | 0,800 | $(s^2 + 24s + 25)(s+8)$ |
| **PID-3** | **2,40** | **5** | **12** | **7,825** | **7,500** | **0,900** | $(s^2 + 24s + 25)(s+12)$ |

Conta do PID-3, que é a sintonia final:
$$K_D = \frac{24 + 12}{40} = 0{,}900, \quad K_P = \frac{25 + 24\cdot 12}{40} = \frac{313}{40} = 7{,}825, \quad K_I = \frac{25\cdot 12}{40} = 7{,}500.$$

O fator $s^2 + 24s + 25$ é sobreamortecido. As raízes são $-12 \pm \sqrt{119}$, isto é $-22{,}9087$ e $-1{,}0913$. Com $p = 12$ os polos de malha fechada do PID-3 são $-22{,}9087$, $-12$ e $-1{,}0913$. Os zeros do numerador (derivada no erro) saem de $0{,}9s^2 + 7{,}825s + 7{,}5 = 0$ e valem $-7{,}5976$ e $-1{,}0968$. O zero em $-1{,}0968$ fica praticamente em cima do polo lento em $-1{,}0913$, então esse modo quase não aparece no degrau. Foi isso que permitiu $M_p \le 10\%$ e $t_s \le 2\text{ s}$ ao mesmo tempo.

O PID-1 permanece na faixa $K_P \in [0{,}40;\,0{,}60]$ e $K_D \in [0{,}14;\,0{,}20]$. Ele é estável ($0{,}400 < 40\cdot 0{,}540\cdot 0{,}165 = 3{,}564$), mas o polo real em $-1$ é mais lento que o par $-2{,}8 \pm j2{,}86$ e domina a acomodação. O PID-2 é o caso vizinho, que ainda perde $M_p$ e $t_s$ por pouco.

### Item 19 — LGR do Sistema Compensado
Com os zeros fixos na razão do projeto e o ganho de malha variando, $L(s)$ tem polo triplo em $s = 0$ e dois zeros reais. As marcas $\times$ da figura são os polos de malha fechada de cada sintonia; os círculos são os zeros.

![Fig. 17 — LGR com PID](figuras/fig17_lgr_controlador_PID.png)

| Config. | Polos de MF | Zeros (derivada no erro) | No SPE? |
| :--- | :--- | :--- | :---: |
| PID-1 | $-2{,}800 \pm j2{,}857$ e $-1{,}000$ | $-2{,}140$ e $-1{,}133$ | Sim |
| PID-2 | $-22{,}909$, $-8{,}000$ e $-1{,}091$ | $-5{,}681$ e $-1{,}100$ | Sim |
| **PID-3** | $-22{,}909$, $-12{,}000$ e $-1{,}091$ | $-7{,}598$ e $-1{,}097$ | Sim |

Abaixo do ganho crítico o lugar entra no semiplano direito. Para o PID-3 esse limiar é $k_{\text{crit}} = 7{,}5/(40\cdot 0{,}9\cdot 7{,}825) = 0{,}0266$ (cerca de $-31{,}5\text{ dB}$ em relação ao projeto). No ganho nominal os três polos estão no SPE.

### Item 20 — Resposta ao Degrau de $10^\circ$
Duas simulações, com $\Delta t = 0{,}1\text{ ms}$:
- **Linear:** derivada sobre a medida, sem saturação. É a resposta do polinômio de 3ª ordem sem o impulso do degrau.
- **Realizável:** a mesma lei de [`simulador/modelo.py`](../simulador/modelo.py). Em $t = 0$ a derivada do erro vale $\theta_{\text{ref}}/\Delta t$; depois vale $-\dot\theta$. O torque é limitado a $\pm 2{,}943\text{ N·m}$ e o integrador só avança quando não está saturado no sentido do erro.

![Fig. 18 — Resposta ao degrau com PID](figuras/fig18_resposta_degrau_PID.png)

| Config. | Modelo | $t_r$ [s] | $t_s$ [s] | $M_p$ [%] | $e_{ss}$ [°] | Atende o degrau? |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| PID-1 | linear | 0,375 | 3,208 | 24,74 | 0,117 | Não |
| PID-1 | realizável | 0,375 | 3,196 | 24,55 | 0,116 | Não |
| PID-2 | linear | 0,203 | 2,213 | 10,09 | 0,038 | Não |
| PID-2 | realizável | 0,203 | 2,211 | 10,07 | 0,038 | Não |
| **PID-3** | linear | 0,161 | 1,906 | 8,72 | 0,027 | **Sim** |
| **PID-3** | realizável | 0,161 | 1,904 | 8,71 | 0,027 | **Sim** |

O chute cabe em um único passo de $0{,}1\text{ ms}$, então a curva realizável fica em cima da linear. O erro de regime ao degrau é pequeno já antes da ação integral terminar de agir: a planta é do tipo 2.

### Item 21 — Diagrama de Bode e Margens
$$L(j\omega) = 40\left(-\frac{K_P}{\omega^2} + j\frac{K_I - K_D\omega^2}{\omega^3}\right).$$
O cruzamento de fase ($\angle L = -180^\circ$) ocorre em $\omega_{pc} = \sqrt{K_I/K_D}$, com $|L(j\omega_{pc})| = 40 K_P K_D / K_I > 1$ nos três projetos. Nesse ponto a margem útil é para **reduzir** o ganho, até $|L| = 1$. Para aumentar o ganho a margem é infinita: a fase sobe em direção a $-90^\circ$ e não volta a $-180^\circ$. A margem de fase é lida no cruzamento de ganho superior, onde $|L| = 1$.

![Fig. 19 — Bode com PID](figuras/fig19_bode_PID.png)

| Config. | $\omega_{cg}$ [rad/s] | MF [°] | Margem para aumentar o ganho | Margem para reduzir o ganho |
| :--- | :---: | :---: | :---: | :---: |
| PID-1 | 6,99 | 63,8 | $\infty$ | 19,0 dB |
| PID-2 | 32,50 | 78,2 | $\infty$ | 30,8 dB |
| **PID-3** | **36,78** | **76,6** | $\infty$ | **31,5 dB** |

As três margens de fase passam de $45^\circ$. A restrição nova, que o PD não tinha, é a estabilidade condicional: o PID-3 não pode ter o ganho de malha reduzido em mais de $31{,}5\text{ dB}$.

### Item 22 — Torque, Empuxo e Efeito da Ação Derivativa
![Fig. 20 — Torque e empuxo com PID](figuras/fig20_torque_empuxo_PID.png)

Se a derivada atua sobre o erro, o degrau de referência pede um impulso de área $K_D\theta_{\text{ref}}$. No PID-3 isso vale $0{,}900\cdot 10\pi/180 = 0{,}157\text{ N·m·s}$. No tempo discreto do simulador o pedido em $t = 0$ é
$$T_c(0) = K_P\theta_{\text{ref}} + K_D\frac{\theta_{\text{ref}}}{\Delta t} = 1{,}366 + \frac{0{,}157}{10^{-4}} = 1572\text{ N·m},$$
cortado em $2{,}943\text{ N·m}$ durante esse único passo. O par traseiro vai a $0\text{ N}$ e o dianteiro a $7{,}36\text{ N}$, ainda dentro de $0$–$8\text{ N}$.

Se a derivada atua sobre a medida, não há impulso e o torque inicial é só $K_P\theta_{\text{ref}}$: $0{,}094$, $0{,}947$ e $1{,}366\text{ N·m}$. Nenhum desses valores satura. Depois do passo inicial, a lei do simulador coincide com a derivada na medida.

| Config. | $|T_{c,\text{sol}}|$ em $t=0$ [N·m] | $|T_c|$ para $t>0$ [N·m] | Satura? | Empuxo no chute [N] |
| :--- | :---: | :---: | :---: | :--- |
| PID-1 | 288 | 0,092 | Só em $t=0$ | $0$ e $7{,}36$ |
| PID-2 | 1397 | 0,937 | Só em $t=0$ | $0$ e $7{,}36$ |
| **PID-3** | 1572 | 1,355 | Só em $t=0$ | $0$ e $7{,}36$ |

Fora desse passo, o PID-3 mantém os motores entre $1{,}97\text{ N}$ e $5{,}39\text{ N}$. O anti-windup do simulador segura o integrador durante a saturação. Como ela dura uma amostra, o sobressinal realizável ($8{,}71\%$) é o mesmo do modelo linear ($8{,}72\%$).

### Item 23 — Rejeição à Perturbação ($+0{,}05\text{ N·m}$ em $t = 4\text{ s}$)
O valor final teórico é zero nos três projetos estáveis. O que muda é o tempo para voltar à faixa de $\pm 0{,}2^\circ$.

![Fig. 21 — Perturbação com PID](figuras/fig21_perturbacao_PID.png)

| Config. | Desvio final | Tempo de recuperação | $\le 2\text{ s}$ e $\le 0{,}5^\circ$? |
| :--- | :---: | :---: | :---: |
| PID-1 | $0{,}025^\circ$ | $3{,}93\text{ s}$ | Não (erro sim, tempo não) |
| PID-2 | $0{,}001^\circ$ | $1{,}26\text{ s}$ | Sim, neste item |
| **PID-3** | $0{,}0007^\circ$ | $0{,}84\text{ s}$ | **Sim** |

O PD-3 da seção anterior parava em $0{,}477^\circ$. Com $K_I > 0$ o mesmo degrau de torque é eliminado.

### Item 24 — Compromissos do PID
O integrador resolve a limitação demonstrada no PD: em regime $\ddot\theta = \dot\theta = 0$, então $T_c + T_{\text{pert}} = 0$. A parcela proporcional e a derivativa não bastam para uma perturbação constante sem deixar erro; a parcela $K_I\int e\,dt$ cresce até $T_c = -T_{\text{pert}}$ com $e = 0$.

O custo aparece nos outros requisitos.

- O PID-1 usa o par $\zeta = 0{,}7$, $\omega_n = 4$ e um $K_I$ pequeno ($p = 1$). Os ganhos ficam em $K_P = 0{,}540$ e $K_D = 0{,}165$, dentro da faixa de partida do PD. O polo real em $-1$ é o mais lento da malha, $t_s = 3{,}20\text{ s}$, $M_p = 24{,}6\%$ e a recuperação da perturbação leva $3{,}93\text{ s}$. Um $K_I$ pequeno anula o erro, mas não no tempo pedido.
- Subir só o polo real, mantendo $\zeta = 0{,}7$, aumenta $K_P$ e $K_D$ e continua com sobressinal alto por causa dos zeros de $T(s)$. Para colocar $M_p$ abaixo de $10\%$ o fator de 2ª ordem precisou ser sobreamortecido ($\zeta = 2{,}4$), de modo que um zero cancele o polo lento. O PID-2 ($p = 8$) chega a $M_p = 10{,}07\%$ e $t_s = 2{,}211\text{ s}$ e ainda reprova. O PID-3 ($p = 12$) passa nos dois: $M_p = 8{,}71\%$ e $t_s = 1{,}904\text{ s}$.
- Essa sintonia sai da faixa $K_P \approx 0{,}4$–$0{,}6$. O $K_P = 7{,}825$ é o preço de acomodar em menos de $2\text{ s}$ com os zeros do PID no numerador. O pico de torque depois do degrau, $1{,}36\text{ N·m}$, continua abaixo de $2{,}943\text{ N·m}$.
- A malha é condicionalmente estável. No PID-3, reduzir o ganho mais de $31{,}5\text{ dB}$ leva polos para o SPD. No ganho de projeto a margem de fase é $76{,}6^\circ$.
- O chute derivativo pede $1572\text{ N·m}$ em $t = 0$ e é cortado em $2{,}943\text{ N·m}$ por $0{,}1\text{ ms}$. Não foi acrescentado filtro: o controlador permanece $C(s) = K_P + K_I/s + K_D s$, como a planta $G(s) = 40/s^2$ usada no curso. Trocar a derivada do erro pela derivada da medida remove o impulso e o torque inicial cai para $1{,}366\text{ N·m}$, sem saturar.
- O windup não aparece nesta manobra porque a saturação dura uma amostra e o clamping do simulador já bloqueia o integrador nesse instante. Ele passa a importar se a referência for maior ou se o atuador ficar preso no limite com erro do mesmo sinal.

O conjunto enviado ao backend e à tabela do Item 25 é o **PID-3**.

---

## Resultados para a Tabela Comparativa (Item 25)
Valores da simulação realizável (chute em $t = 0$, saturação e anti-windup), exportados em [`teoria/resultados_PID.json`](../teoria/resultados_PID.json). A coluna de torque é o máximo aplicado para $t > 0$. A margem de ganho da tabela é a de aumento; a de redução está na seção do Bode.

| Controlador | $(K_P;\,K_I;\,K_D)$ | Estabilidade | $t_r$ [s] | $t_s$ [s] | $M_p$ [%] | $e_{ss}$ [°] | Desvio pert. [°] | MG | MF [°] | $|T_c|_{\max}$ $t>0$ [N·m] | Atende? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| PID-1 | $(0{,}540;\,0{,}400;\,0{,}165)$ | Estável | 0,375 | 3,196 | 24,55 | 0,116 | 0,025 | $\infty$ | 63,8 | 0,092 | Não |
| PID-2 | $(5{,}425;\,5{,}000;\,0{,}800)$ | Estável | 0,203 | 2,211 | 10,07 | 0,038 | 0,001 | $\infty$ | 78,2 | 0,937 | Não |
| **PID-3** | **$(7{,}825;\,7{,}500;\,0{,}900)$** | Estável | 0,161 | 1,904 | 8,71 | 0,027 | 0,001 | $\infty$ | 76,6 | 1,355 | **Sim** |
