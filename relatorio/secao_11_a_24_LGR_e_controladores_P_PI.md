# Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)
## Seção 2: Lugar Geométrico das Raízes (LGR) com Controlador Proporcional e Projeto/Análise dos Controladores P e PI (Itens 11 a 24)

**Autor desta seção:** João Siqueira (`@JohnPss` — Pessoa 2)  
**Código de simulação e geração das figuras:** [`teoria/itens_11_a_24_controladores_P_e_PI.py`](../teoria/itens_11_a_24_controladores_P_e_PI.py)  
**Resultados estruturados (JSON para tabela comparativa — Item 25):** [`teoria/resultados_P_PI.json`](../teoria/resultados_P_PI.json)

> **Continuidade de modelagem e convenção de sinais (Seção 1 — Itens 1 a 10):**  
> Mantêm-se integralmente os parâmetros físicos e a convenção de sinais estabelecidos na [Seção 1](secao_1_a_10_modelagem_e_malha_fechada_P.md): massa $m = 1{,}50\text{ kg}$, momento de inércia de *pitch* $I = 0{,}025\text{ kg}\cdot\text{m}^2$, gravidade $g = 9{,}81\text{ m/s}^2$, braço longitudinal $L = 0{,}20\text{ m}$, planta de 2º grau $G(s) = \frac{\Theta(s)}{T_c(s)} = \frac{1}{I s^2} = \frac{40}{s^2}$, referência em degrau $\theta_{\text{ref}} = 10^\circ = 0{,}174533\text{ rad}$, equação dinâmica com perturbação aditiva $I\ddot{\theta}(t) = T_c(t) + T_{\text{pert}}(t)$ com $T_{\text{pert}}(t) = +0{,}05\text{ N}\cdot\text{m}$ para $4\text{ s} \le t \le 10\text{ s}$, empuxo por motor $F_d(t) = 3{,}67875 + 1{,}25\,T_c(t)$ e $F_t(t) = 3{,}67875 - 1{,}25\,T_c(t)$, e limites de saturação em voo estacionário $T_c \in [-2{,}943;\; +2{,}943]\text{ N}\cdot\text{m}$ (correspondentes a $F_i \in [0;\; 8]\text{ N}$ mantendo $T_d + T_t = mg = 14{,}715\text{ N}$). Conforme orientação da disciplina, adotam-se controladores na forma ideal $C(s) = K_P + \frac{K_I}{s} + K_D s$, sem filtro derivativo nem dinâmica adicional de motor.

---

## Parte 1 — Lugar Geométrico das Raízes (LGR) com Controlador Proporcional (Itens 11 a 15)

### Item 11 — Traçado do Lugar Geométrico das Raízes (LGR) com Controlador Proporcional

Com realimentação unitária negativa ($H(s) = 1$) e controlador proporcional de ganho $K > 0$, a função de transferência de malha aberta é:
$$L(s) = K\,G(s) = \frac{40K}{s^2}$$
e a equação característica em malha fechada é:
$$1 + L(s) = 0 \implies 1 + \frac{40K}{s^2} = 0 \iff s^2 + 40K = 0$$

Aplicam-se sistematicamente as **regras de Evans** para construir o LGR para $0 \le K < \infty$:

1. **Polos e zeros de malha aberta:** $n = 2$ polos na origem ($p_1 = p_2 = 0$, polo duplo) e $m = 0$ zeros finitos.
2. **Número de ramos:** $n = 2$ ramos, que partem dos dois polos em $s = 0$ ($K = 0$) e tendem ao infinito ($K \to \infty$).
3. **Trechos sobre o eixo real:** Para qualquer ponto de teste $s = \sigma \in \mathbb{R} \setminus \{0\}$:
   - Se $\sigma > 0$, há $0$ polos/zeros reais à direita (número par) $\implies$ **não pertence** ao LGR.
   - Se $\sigma < 0$, há $2$ polos reais à direita (número par) $\implies$ **não pertence** ao LGR.  
   Logo, o eixo real não possui segmentos pertencentes ao LGR além do ponto isolado $s = 0$ (em $K = 0$).
4. **Assíntotas ($n - m = 2$):**
   - **Ângulos das assíntotas:**
     $$\phi_k = \frac{(2k + 1)\cdot 180^\circ}{n - m} = \frac{(2k + 1)\cdot 180^\circ}{2} \implies \phi_0 = +90^\circ, \quad \phi_1 = -90^\circ \;(270^\circ)$$
   - **Centroide:**
     $$\sigma_a = \frac{\sum_{i=1}^{n} p_i - \sum_{j=1}^{m} z_j}{n - m} = \frac{(0 + 0) - 0}{2} = 0$$
5. **Ponto de partida (*breakaway*) e ângulos de partida:**  
   Isolando $K(s) = -\frac{s^2}{40}$ e impondo $\frac{dK}{ds} = -\frac{s}{20} = 0$, obtém-se o ponto de partida em $s = 0$ (para $K = 0$). Pela condição de fase em torno do polo duplo na origem ($2\theta_d = 180^\circ + 360^\circ k$), os ângulos de partida são $\theta_d = \pm 90^\circ$.
6. **Solução fechada exata:**
   $$\boxed{s_{1,2}(K) = \pm j\sqrt{40K}, \qquad \forall\, K > 0}$$

Portanto, o LGR coincide **exatamente** com todo o eixo imaginário $j\omega$, como mostra a Figura 4.

![LGR do Controlador Proporcional](figuras/fig04_lgr_controlador_P.png)

> **Conclusão (Item 11):** O LGR da planta $G(s) = 40/s^2$ sob controle proporcional consiste exatamente nos dois semieixos imaginários ($+j\omega$ e $-j\omega$) partindo do polo duplo na origem a $\pm 90^\circ$, com centroide $\sigma_a = 0$.

---

### Item 12 — Polos de Malha Aberta, Ramos do LGR e Trajetória dos Polos em Função de $K$

A partir da construção do Item 11 e da Figura 4, identificam-se:
- **Polos de malha aberta:** dois polos coincidentes na origem ($p_1 = p_2 = 0$), caracterizando um duplo integrador (planta Tipo 2, instável em malha aberta). Não há zeros finitos.
- **Ramos do LGR:** existem exatamente **2 ramos simétricos** em relação ao eixo real:
  - **Ramo 1:** $s_1(K) = +j\sqrt{40K}$, percorrendo o semieixo imaginário positivo de $0$ até $+j\infty$;
  - **Ramo 2:** $s_2(K) = -j\sqrt{40K}$, percorrendo o semieixo imaginário negativo de $0$ até $-j\infty$.
- **Trajetória dos polos de malha fechada com o aumento de $K$:** quando $K = 0$, ambos os polos estão na origem ($s = 0$). Para qualquer $K > 0$, os polos se separam imediatamente ao longo do eixo imaginário a $\pm 90^\circ$, afastando-se verticalmente da origem com distância proporcional a $\sqrt{K}$. A parte real permanece **identicamente nula** ($\sigma = \text{Re}(s) = 0$) para todo $K > 0$: os ramos **jamais entram no semiplano esquerdo (SPE)**, mas também não invadem o semiplano direito (SPD).

> **Conclusão (Item 12):** Variar $K > 0$ desloca os dois polos de malha fechada estritamente na vertical sobre o eixo imaginário ($\sigma = 0$), nunca produzindo parte real negativa.

---

### Item 13 — Seleção de Três Valores Positivos de $K$ e Polos Correspondentes

Selecionam-se **três valores positivos de $K$** cobrindo uma década de ganho (mantendo plena continuidade com o Item 9 da Seção 1 e conectando $K = 0{,}4$ à frequência natural $\omega_n = 4{,}00\text{ rad/s}$ empregada no projeto PD):
- $K_1 = 0{,}1\text{ N}\cdot\text{m/rad}$ (ganho baixo);
- $K_2 = 0{,}4\text{ N}\cdot\text{m/rad}$ (ganho intermediário de referência);
- $K_3 = 1{,}0\text{ N}\cdot\text{m/rad}$ (ganho elevado).

Todos os três valores estão bem abaixo do limite de saturação no degrau de $10^\circ$ ($K_{\text{sat}} = \frac{T_{c,\max}}{\theta_{\text{ref}}} = \frac{2{,}943}{0{,}174533} \approx 16{,}86\text{ N}\cdot\text{m/rad}$). Substituindo em $s_{1,2} = \pm j\sqrt{40K}$, com período de oscilação $T = \frac{2\pi}{\omega_n}$ e tempo da primeira subida $10\%\text{–}90\%$ analítico de $\theta(t) = \theta_{\text{ref}}(1 - \cos(\omega_n t))$ dado por $t_r = \frac{\arccos(0{,}1) - \arccos(0{,}9)}{\omega_n} \approx \frac{1{,}0196}{\omega_n}$:

| Ganho $K$ [$\text{N}\cdot\text{m/rad}$] | Polos de MF ($s_{1,2}$) [rad/s] | $\omega_n = \sqrt{40K}$ [rad/s] | $\zeta$ | Período $T = 2\pi/\omega_n$ [s] | Frequência $f$ [Hz] | $t_r$ (1ª subida $10\text{–}90\%$) [s] |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| $0{,}1$ | $\pm j\,2{,}0000$ | $2{,}0000$ | $0$ | $3{,}1416$ | $0{,}3183$ | $0{,}5098$ |
| $0{,}4$ | $\pm j\,4{,}0000$ | $4{,}0000$ | $0$ | $1{,}5708$ | $0{,}6366$ | $0{,}2549$ |
| $1{,}0$ | $\pm j\,6{,}3246$ | $6{,}3246$ | $0$ | $0{,}9935$ | $1{,}0066$ | $0{,}1612$ |

Os três pares de polos estão marcados sobre o eixo imaginário na Figura 4.

> **Conclusão (Item 13):** Os ganhos $K \in \{0{,}1;\; 0{,}4;\; 1{,}0\}\text{ N}\cdot\text{m/rad}$ produzem polos puramente imaginários em $\pm j2{,}00$, $\pm j4{,}00$ e $\pm j6{,}32\text{ rad/s}$, reduzindo o período de oscilação de $3{,}14\text{ s}$ para $0{,}99\text{ s}$ sem introduzir amortecimento.

---

### Item 14 — Relação entre Posição dos Polos, Estabilidade, $\omega_n$, $\zeta$ e Velocidade de Resposta

Para um par de polos complexos conjugados $s_{1,2} = \sigma \pm j\omega_d$, as grandezas dinâmicas relacionam-se geometricamente no plano $s$ por:
- **Estabilidade ($\sigma = \text{Re}(s)$):** a envoltória temporal decai segundo $e^{\sigma t}$. Como os polos do sistema com controlador P satisfazem $\sigma = 0$ (polos simples sobre o eixo imaginário) para todo $K > 0$, a envoltória é constante ($e^{0} = 1$): o sistema é apenas **marginalmente estável**, jamais convergindo assintoticamente para a referência.
- **Frequência natural ($\omega_n = |s|$):** corresponde à distância radial do polo à origem. Aqui $\omega_n = \sqrt{40K}$, crescendo com $\sqrt{K}$: quadruplicar $K$ (de $0{,}1$ para $0{,}4$) dobra $\omega_n$ (de $2{,}00$ para $4{,}00\text{ rad/s}$).
- **Fator de amortecimento ($\zeta = -\sigma/\omega_n = \cos\beta$):** onde $\beta$ é o ângulo medido a partir do semieixo real negativo. Como os polos permanecem sempre em $\beta = 90^\circ$, tem-se $\zeta = \cos(90^\circ) = 0$ independentemente de $K$.
- **Velocidade de resposta:** aumentar $K$ acelera a subida inicial ($t_r = 1{,}0196/\sqrt{40K}$ cai de $0{,}510\text{ s}$ para $0{,}161\text{ s}$) e reduz o período de oscilação ($T = 2\pi/\sqrt{40K}$). Contudo, essa rapidez inicial não se traduz em acomodação: o sistema ultrapassa $10^\circ$ atingindo sempre $20^\circ$ ($M_p = 100\%$) e oscila indefinidamente ($t_s \to \infty$).

> **Conclusão (Item 14):** O ganho $K$ controla exclusivamente a frequência de oscilação ($\omega_n \propto \sqrt{K}$) e a inclinação da primeira subida, sendo completamente incapaz de deslocar os polos para o SPE ($\sigma = 0$, $\zeta = 0$).

---

### Item 15 — Capacidade do Ajuste Exclusivo de $K$ de Atender aos Requisitos

Traduzem-se os requisitos de desempenho do Item 16 em uma **região desejada no plano $s$** para sistemas de 2ª ordem dominantes:
1. **Sobressinal máximo $M_p \le 10\%$:**
   $$M_p = e^{-\frac{\pi\zeta}{\sqrt{1-\zeta^2}}} \le 0{,}10 \implies \zeta \ge \frac{|\ln(0{,}10)|}{\sqrt{\pi^2 + \ln^2(0{,}10)}} \approx 0{,}5912$$
   Geometricamente, os polos devem situar-se no interior do cone de ângulo $\beta \le \arccos(0{,}5912) \approx 53{,}76^\circ$ em torno do semieixo real negativo.
2. **Tempo de acomodação ($2\%$) $t_s \le 2{,}0\text{ s}$:**
   $$t_s \approx \frac{4}{|\sigma|} \le 2{,}0\text{ s} \implies \sigma = -\zeta\omega_n \le -2{,}00\text{ s}^{-1}$$
   Combinado com $\zeta \ge 0{,}5912$, impõe $\omega_n \ge \frac{2{,}00}{0{,}5912} \approx 3{,}38\text{ rad/s}$ (o que também satisfaz $t_r \le 0{,}8\text{ s}$).

Conforme ilustrado na **Figura 4**, a região desejada está inteiramente contida no semiplano esquerdo ($\sigma \le -2{,}00\text{ s}^{-1}$), enquanto todo o LGR do controlador proporcional permanece confinado à reta $\sigma = 0$. A **interseção entre o LGR e a região desejada é vazia**:
$$\text{LGR}(P) \cap \{\,s \in \mathbb{C} : \text{Re}(s) \le -2{,}00 \;\text{e}\; \zeta \ge 0{,}5912\,\} = \emptyset$$

> **Conclusão (Item 15):** O ajuste exclusivo do ganho proporcional $K$ **não permite** atender aos requisitos de estabilidade assintótica nem de desempenho transitório/estacionário da manobra angular. É indispensável modificar a estrutura do controlador para atrair os ramos do LGR para o semiplano esquerdo.

---

## Parte 2 — Projeto e Análise dos Controladores P e PI (Itens 16 a 24)

### Item 16 — Requisitos de Desempenho da Manobra Angular ($0^\circ \to 10^\circ$)

Para a manobra de inclinação longitudinal de $\theta(0) = 0^\circ$ para $\theta_{\text{ref}} = 10^\circ$ ($0{,}174533\text{ rad}$), com perturbação externa constante $T_{\text{pert}} = +0{,}05\text{ N}\cdot\text{m}$ aplicada em $t \in [4;\; 10]\text{ s}$ e limites de empuxo de $0$ a $8\text{ N}$ por motor ($T_c \in [-2{,}943;\; +2{,}943]\text{ N}\cdot\text{m}$ em voo estacionário), adotam-se os requisitos do Tema 1 e as definições computacionais de [`design/especificacao_graficos_e_requisitos.md`](../design/especificacao_graficos_e_requisitos.md):

| Requisito | Critério | Definição Computacional (Janela de Avaliação) |
| :--- | :---: | :--- |
| **a) Tempo de subida ($t_r$)** | $\le 0{,}80\text{ s}$ | $t_{90} - t_{10}$ (cruzamentos $1{,}0^\circ \to 9{,}0^\circ$ em $t \in [0;\; 4)\text{ s}$) |
| **b) Tempo de acomodação ($t_s$)** | $\le 2{,}00\text{ s}$ | Último instante em $[0;\; 4)\text{ s}$ fora da faixa $\pm 2\%$ ($[9{,}8^\circ;\; 10{,}2^\circ]$) |
| **c) Sobressinal máximo ($M_p$)** | $\le 10{,}0\%$ | $\max\!\big(0,\; (\theta_{\max} - 10^\circ)/10^\circ\big) \times 100\%$ em $[0;\; 4)\text{ s}$ |
| **d) Erro em regime permanente ($e_{ss}$)** | $\le 0{,}50^\circ$ | Média de $|10^\circ - \theta(t)|$ em $[3{,}5;\; 4{,}0)\text{ s}$ (se convergente) |
| **e) Margem de fase ($\text{MF}$)** | $\ge 45{,}0^\circ$ | $180^\circ + \angle L(j\omega_{cg})$ na frequência de cruzamento de ganho |
| **f) Rejeição à perturbação ($t \ge 4\text{ s}$)** | $t_{\text{rec}} \le 2{,}00\text{ s}$ e $e_{\text{fim}} \le 0{,}50^\circ$ | Retorno à faixa $\pm 2\%$ após $T_{\text{pert}} = +0{,}05\text{ N}\cdot\text{m}$ em $t = 4\text{ s}$ |

Nesta seção são projetados e avaliados os controladores **P** e **PI**; os controladores **PD** e **PID** são tratados nas seções subsequentes (Issues #8 e #7).

---

### Item 17 — Funções de Transferência dos Controladores e da Malha Fechada (P e PI)

A partir da equação da planta no domínio de Laplace $I s^2 \Theta(s) = T_c(s) + T_{\text{pert}}(s)$ com $T_c(s) = C(s)\big(\Theta_{\text{ref}}(s) - \Theta(s)\big)$ e $G(s) = \frac{40}{s^2}$, tem-se a expressão geral em malha fechada:
$$\Theta(s) = \underbrace{\frac{C(s)G(s)}{1 + C(s)G(s)}}_{T(s)}\Theta_{\text{ref}}(s) + \underbrace{\frac{G(s)}{1 + C(s)G(s)}}_{G_d(s)}T_{\text{pert}}(s)$$

#### a) Controlador Proporcional (P)
- **Controlador:**
  $$C_P(s) = K_P$$
- **Malha aberta compensada:**
  $$L_P(s) = C_P(s)G(s) = \frac{40 K_P}{s^2}$$
- **Malha fechada (referência e perturbação):**
  $$\boxed{T_P(s) = \frac{\Theta(s)}{\Theta_{\text{ref}}(s)} = \frac{40 K_P}{s^2 + 40 K_P}}, \qquad \boxed{G_{d,P}(s) = \frac{\Theta(s)}{T_{\text{pert}}(s)} = \frac{40}{s^2 + 40 K_P}}$$
- **Equação característica (2º grau):**
  $$\Delta_P(s) = s^2 + 0\cdot s + 40 K_P = 0$$

#### b) Controlador Proporcional-Integral (PI)
- **Controlador ideal:**
  $$C_{PI}(s) = K_P + \frac{K_I}{s} = \frac{K_P s + K_I}{s} = K_P\frac{s + z_0}{s}, \qquad z_0 = \frac{K_I}{K_P} > 0$$
- **Malha aberta compensada (sistema Tipo 3):**
  $$L_{PI}(s) = C_{PI}(s)G(s) = \frac{40(K_P s + K_I)}{s^3} = \frac{40 K_P (s + z_0)}{s^3}$$
- **Malha fechada (referência e perturbação):**
  $$\boxed{T_{PI}(s) = \frac{\Theta(s)}{\Theta_{\text{ref}}(s)} = \frac{40 K_P s + 40 K_I}{s^3 + 40 K_P s + 40 K_I}}, \qquad \boxed{G_{d,PI}(s) = \frac{\Theta(s)}{T_{\text{pert}}(s)} = \frac{40 s}{s^3 + 40 K_P s + 40 K_I}}$$
- **Equação característica (3º grau, com termo em $s^2$ ausente):**
  $$\Delta_{PI}(s) = s^3 + 0\cdot s^2 + 40 K_P s + 40 K_I = 0$$

---

### Item 18 — Escolha dos Ganhos e Justificativa Matemática (P e PI)

#### a) Ganhos testados para o Controlador P
Como demonstrado nos Itens 7 e 15, nenhum $K_P > 0$ estabiliza assintoticamente a planta. Os três ganhos escolhidos para caracterização quantitativa são:
- **$K_P = 0{,}4\text{ N}\cdot\text{m/rad}$ (ganho de referência):** critério baseado na frequência natural mínima exigida pelos requisitos de 2ª ordem ($\omega_n \ge \frac{4}{\zeta_{\min} t_{s,\max}} = \frac{4}{0{,}5912 \times 2{,}0} \approx 3{,}38\text{ rad/s}$). Adotando $\omega_n = 4{,}00\text{ rad/s}$ (mesmo alvo de referência do controlador PD), resulta $K_P = \frac{\omega_n^2}{40} = \frac{16}{40} = 0{,}40\text{ N}\cdot\text{m/rad}$.
- **$K_P = 0{,}1\text{ N}\cdot\text{m/rad}$ ($\omega_n = 2{,}00\text{ rad/s}$)** e **$K_P = 1{,}0\text{ N}\cdot\text{m/rad}$ ($\omega_n = 6{,}32\text{ rad/s}$):** variações uma década em torno de $K_P = 0{,}4$ (coerentes com os Itens 9 e 13) para comprovar que nem ganhos menores nem maiores produzem amortecimento, permanecendo todos muito abaixo do limiar de saturação no degrau ($K_{\text{sat}} = 16{,}86\text{ N}\cdot\text{m/rad}$).

#### b) Ganhos testados para o Controlador PI
Pelo critério de Routh-Hurwitz (demonstrado em detalhe no Item 24), a ausência do termo $s^2$ em $s^3 + 40K_P s + 40K_I = 0$ torna o sistema **instável para quaisquer $K_P > 0$ e $K_I > 0$**. Ainda assim, selecionam-se **dois pares representativos** para ilustrar a dinâmica no LGR, em Bode e no domínio do tempo (incluindo saturação e *integral windup*):
- **PI-1 ($K_P = 0{,}4\text{ N}\cdot\text{m/rad}$, $K_I = 0{,}2\text{ N}\cdot\text{m/(rad}\cdot\text{s)}$):** parte do mesmo ganho proporcional de referência ($K_P = 0{,}4$) e acrescenta uma ação integral suave com zero em $s = -z_0 = -K_I/K_P = -0{,}50\text{ rad/s}$ (constante integral $T_i = K_P/K_I = 2{,}0\text{ s}$), representando a tentativa intuitiva de rejeitar a perturbação em $t = 4\text{ s}$ sem introduzir ação derivativa.
- **PI-2 ($K_P = 1{,}0\text{ N}\cdot\text{m/rad}$, $K_I = 1{,}0\text{ N}\cdot\text{m/(rad}\cdot\text{s)}$):** parte do ganho proporcional mais alto ($K_P = 1{,}0$) com ação integral unitária ($z_0 = 1{,}00\text{ rad/s}$, $T_i = 1{,}0\text{ s}$), demonstrando que aumentar $K_P$ e/ou deslocar o zero mais à esquerda empurra o centroide das assíntotas ainda mais para o SPD ($\sigma_a = +0{,}50\text{ s}^{-1}$), acelerando a divergência e levando o atuador à saturação em $\pm 2{,}943\text{ N}\cdot\text{m}$ dentro da janela de $10\text{ s}$.

---

### Item 19 — LGR dos Sistemas Compensados e Polos em Malha Fechada (P e PI)

#### a) Controlador P
O LGR de $L_P(s) = \frac{40K_P}{s^2}$ já foi traçado na **Figura 4** (Parte 1): dois ramos percorrendo integralmente o eixo imaginário ($\sigma = 0$), com polos de malha fechada em $\pm j2{,}00$, $\pm j4{,}00$ e $\pm j6{,}3246\text{ rad/s}$ para $K_P = 0{,}1;\; 0{,}4;\; 1{,}0$, respectivamente.

#### b) Controlador PI
Escrevendo $L_{PI}(s) = K_P\frac{40(s + z_0)}{s^3}$ (com $z_0 = K_I/K_P > 0$ fixo e $K_P$ variando de $0$ a $\infty$), as regras de Evans fornecem:
1. **Polos e zeros de MA:** $n = 3$ polos na origem ($p_1 = p_2 = p_3 = 0$, polo triplo) e $m = 1$ zero real negativo ($z_1 = -z_0$).
2. **Número de ramos:** $3$ ramos.
3. **Trecho no eixo real:** o intervalo $[-z_0,\; 0]$ pertence ao LGR (à direita de qualquer ponto nesse intervalo há $3$ polos, número ímpar). Assim, um ramo parte da origem para a esquerda e termina no zero $-z_0$, originando uma raiz real negativa $s_1 \in (-z_0,\; 0)$.
4. **Assíntotas ($n - m = 2$):**
   - **Ângulos:** $\phi_0 = +90^\circ$, $\phi_1 = -90^\circ$.
   - **Centroide:**
     $$\sigma_a = \frac{(0 + 0 + 0) - (-z_0)}{3 - 1} = +\frac{z_0}{2} = +\frac{K_I}{2K_P} > 0$$
   O centroide situa-se **estritamente no semiplano direito** para quaisquer $K_P, K_I > 0$.
5. **Ângulos de partida do polo triplo na origem:** $3\theta_d = 180^\circ + 360^\circ k \implies \theta_d \in \{+60^\circ,\; 180^\circ,\; -60^\circ\}$. Dois ramos partem imediatamente para o semiplano direito a $\pm 60^\circ$ e aproximam-se assintoticamente da reta vertical $\sigma = +\frac{K_I}{2K_P} > 0$.

Os polos numéricos exatos de $s^3 + 40K_P s + 40K_I = 0$ para os dois pares escolhidos são apresentados abaixo e ilustrados na **Figura 9**:

| Configuração PI | $z_0 = K_I/K_P$ [rad/s] | Centroide $\sigma_a$ [$\text{s}^{-1}$] | Polo Real $s_1$ (SPE) | Par Complexo $s_{2,3}$ (SPD — Instável) |
| :--- | :---: | :---: | :---: | :---: |
| **PI-1** ($K_P=0{,}4$, $K_I=0{,}2$) | $0{,}50$ | $+0{,}25$ | $-0{,}4925$ | $+0{,}2463 \pm j\,4{,}0227$ |
| **PI-2** ($K_P=1{,}0$, $K_I=1{,}0$) | $1{,}00$ | $+0{,}50$ | $-0{,}9767$ | $+0{,}4884 \pm j\,6{,}3809$ |

*(Note a identidade exata $s_1 + s_2 + s_3 = 0$, ou seja, $\text{Re}(s_{2,3}) = -s_1/2 > 0$.)*

![LGR do Controlador PI](figuras/fig09_lgr_controlador_PI.png)

> **Conclusão (Item 19):** Enquanto o LGR do controlador P mantém os polos confinados ao eixo imaginário ($\sigma = 0$), a adição do polo integrador do PI cria um polo triplo na origem que expulsa dois ramos imediatamente para o semiplano direito ($\sigma > 0$), com centroide positivo $\sigma_a = +K_I/(2K_P)$.

---

### Item 20 — Resposta ao Degrau de Referência ($10^\circ$) e Indicadores de Desempenho (P e PI)

As respostas temporais foram integradas numericamente em $t \in [0;\; 10]\text{ s}$ (passo $\Delta t = 0{,}001\text{ s}$, integrador `RK45` de alta precisão), respeitando as métricas da Seção 4.3 de [`design/especificacao_graficos_e_requisitos.md`](../design/especificacao_graficos_e_requisitos.md) e indicando explicitamente **“não se aplica”** para métricas indefinidas em regimes marginalmente estáveis ou instáveis (conforme a Orientação do enunciado).

#### a) Controlador P
Sem perturbação ($0 \le t < 4\text{ s}$), a resposta exata ao degrau $\theta_{\text{ref}} = 10^\circ$ é:
$$\theta(t) = 10^\circ\big(1 - \cos(\omega_n t)\big), \qquad \omega_n = \sqrt{40 K_P}$$

Conforme a **Figura 5**, para os três valores de $K_P$, o ângulo oscila permanentemente entre $0^\circ$ e $20^\circ$ em torno da referência:
- **$t_r$ ($10\%\text{–}90\%$):** o primeiro cruzamento de $1^\circ$ a $9^\circ$ ocorre em $0{,}510\text{ s}$ ($K_P=0{,}1$), $0{,}255\text{ s}$ ($K_P=0{,}4$) e $0{,}161\text{ s}$ ($K_P=1{,}0$); ressalva-se que se trata apenas da primeira meia-onda de uma oscilação não amortecida.
- **$t_s$ ($\pm 2\%$):** **não se aplica** — a curva atravessa repetidamente a faixa $[9{,}8^\circ;\; 10{,}2^\circ]$ sem jamais permanecer dentro dela.
- **$M_p$:** $100{,}0\%$ em todos os casos (pico sustentado em $20{,}0^\circ$, dez vezes acima do limite de $10\%$).
- **$e_{ss}$:** **não se aplica** — não existe regime permanente convergente ($\lim_{t\to\infty}\theta(t)$ não existe; o erro oscila perpetuamente entre $-10^\circ$ e $+10^\circ$).

![Resposta ao Degrau com Controlador P](figuras/fig05_resposta_degrau_P.png)

#### b) Controlador PI
Conforme a **Figura 10** (painéis superiores), ambos os pares PI apresentam **oscilações exponencialmente divergentes** devido ao par de polos no semiplano direito ($\text{Re}(s_{2,3}) > 0$):
- **PI-1 ($K_P=0{,}4$, $K_I=0{,}2$):** a amplitude cresce segundo $e^{+0{,}246 t}$, atingindo $|\theta|_{\max} = 87{,}9^\circ$ ao final de $10\text{ s}$. Como o torque permanece abaixo de $2{,}943\text{ N}\cdot\text{m}$ até $t = 10\text{ s}$, as curvas com e sem saturação coincidem nessa janela (a saturação ocorreria em $t \approx 16{,}7\text{ s}$).
- **PI-2 ($K_P=1{,}0$, $K_I=1{,}0$):** a envoltória cresce duas vezes mais rápido ($e^{+0{,}488 t}$). Sem saturação, $|\theta|$ atinge $1235{,}6^\circ$ em $10\text{ s}$. **Com saturação em $\pm 2{,}943\text{ N}\cdot\text{m}$**, o atuador satura pela primeira vez em $t = 5{,}87\text{ s}$; longe de estabilizar o drone, a saturação acoplada ao acúmulo ilimitado do erro no integrador (*integral windup*) atrasa a inversão do torque e faz a oscilação divergir ainda mais agressivamente nos ciclos seguintes ($|\theta|_{\max} = 1639{,}0^\circ$ em $10\text{ s}$).
- **Métricas ($t_r$, $t_s$, $M_p$, $e_{ss}$):** **não se aplicam** — o sistema é instável em malha fechada.

![Resposta ao Degrau e Torque com Controlador PI](figuras/fig10_resposta_degrau_e_torque_PI.png)

---

### Item 21 — Diagramas de Bode de Malha Aberta Compensada e Margens de Estabilidade (P e PI)

#### a) Controlador P: $L_P(j\omega) = \frac{40 K_P}{(j\omega)^2} = -\frac{40 K_P}{\omega^2}$
- **Magnitude:** $|L_P(j\omega)|_{\text{dB}} = 20\log_{10}(40K_P) - 40\log_{10}(\omega)$ — reta com inclinação constante de **$-40\text{ dB/década}$**.
- **Frequência de cruzamento de ganho ($|L_P(j\omega_{cg})| = 1$):** $\omega_{cg} = \sqrt{40 K_P} = \omega_n$, resultando em $2{,}00$, $4{,}00$ e $6{,}32\text{ rad/s}$ para $K_P = 0{,}1;\; 0{,}4;\; 1{,}0$.
- **Fase:** $\angle L_P(j\omega) = -180^\circ$ **constante** para toda frequência $\omega > 0$.
- **Margem de Fase (MF):**
  $$\text{MF} = 180^\circ + \angle L_P(j\omega_{cg}) = 180^\circ - 180^\circ = 0^\circ \quad (\text{viola } \text{MF} \ge 45^\circ)$$
- **Margem de Ganho (MG):** **indefinida / não se aplica**. A fase não *cruza* $-180^\circ$ em uma frequência isolada $\omega_{cf}$: ela é identicamente $-180^\circ$ em todo o espectro. Multiplicar $K_P$ por qualquer fator positivo apenas desloca verticalmente a reta de magnitude (mudando $\omega_{cg}$), mantendo o sistema sempre no limite de estabilidade marginal sem nunca torná-lo estável nem instável.

![Diagrama de Bode — Controlador P](figuras/fig06_bode_P.png)

#### b) Controlador PI: $L_{PI}(j\omega) = \frac{40(K_I + j K_P \omega)}{-j\omega^3}$
- **Magnitude:** $|L_{PI}(j\omega)| = \frac{40\sqrt{K_I^2 + (K_P\omega)^2}}{\omega^3}$. Em baixas frequências ($\omega \ll z_0$), cai a **$-60\text{ dB/década}$** (polo triplo na origem); acima da frequência de corte do zero ($\omega \gg z_0 = K_I/K_P$), a inclinação passa para **$-40\text{ dB/década}$**.
- **Fase:**
  $$\angle L_{PI}(j\omega) = -270^\circ + \arctan\!\left(\frac{K_P\omega}{K_I}\right) \in (-270^\circ,\; -180^\circ) \quad \forall\,\omega \in (0,\; \infty)$$
  A fase permanece **estritamente abaixo de $-180^\circ$** em toda a faixa finita de frequências, aproximando-se de $-180^\circ$ apenas assintoticamente quando $\omega \to \infty$.
- **Margens calculadas (Figura 11):**
  - **PI-1 ($K_P=0{,}4$, $K_I=0{,}2$):** $\omega_{cg} = 4{,}0154\text{ rad/s}$, $\angle L_{PI}(j\omega_{cg}) = -187{,}10^\circ \implies \mathbf{MF = -7{,}10^\circ}$; **MG: não se aplica**.
  - **PI-2 ($K_P=1{,}0$, $K_I=1{,}0$):** $\omega_{cg} = 6{,}3632\text{ rad/s}$, $\angle L_{PI}(j\omega_{cg}) = -188{,}93^\circ \implies \mathbf{MF = -8{,}93^\circ}$; **MG: não se aplica**.
- **Interpretação das margens no PI:** como $\angle L_{PI}(j\omega) < -180^\circ$ para todo $\omega > 0$, a margem de fase é **sempre negativa** ($\text{MF} = -\arctan(z_0/\omega_{cg}) < 0^\circ$) e não existe frequência de cruzamento de fase $\omega_{cf}$ (MG indefinida). Pelo critério de Nyquist, o diagrama polar envolve o ponto crítico $(-1, j0)$ para qualquer ganho positivo — portanto, nenhuma margem garante estabilidade e nenhum ajuste de ganho pode recuperar margem de fase positiva sem adicionar avanço de fase (ação derivativa).

![Diagrama de Bode — Controlador PI](figuras/fig11_bode_PI.png)

---

### Item 22 — Avaliação do Torque de Controle e Limites de Empuxo dos Motores (P e PI)

A partir da Seção 1 (Item 3), mantendo o empuxo total de voo estacionário ($T_d + T_t = 14{,}715\text{ N}$), o empuxo individual de cada motor dianteiro ($F_d$) e traseiro ($F_t$) e o empuxo por par ($T_d = 2F_d$, $T_t = 2F_t$) relacionam-se ao torque de controle $T_c(t)$ por:
$$F_d(t) = 3{,}67875 + 1{,}25\,T_c(t), \qquad F_t(t) = 3{,}67875 - 1{,}25\,T_c(t)$$
O limite simétrico de saturação sem perder sustentação vertical ocorre quando o par que reduz empuxo atinge $0\text{ N}$ (enquanto o par oposto atinge $7{,}3575\text{ N}$ por motor, dentro da faixa $[0;\; 8]\text{ N}$):
$$|T_c(t)| \le T_{c,\max} = \frac{3{,}67875}{1{,}25} = 2{,}943\text{ N}\cdot\text{m}$$

#### a) Controlador P
Durante a resposta ao degrau sem perturbação ($0 \le t < 4\text{ s}$), $e(t) = \theta_{\text{ref}}\cos(\omega_n t)$, logo:
$$T_c(t) = K_P \theta_{\text{ref}}\cos(\omega_n t) \implies |T_c|_{\max,\text{degrau}} = K_P \cdot 0{,}174533\text{ N}\cdot\text{m}$$
Assim, a saturação no degrau só ocorreria para $K_P > \frac{2{,}943}{0{,}174533} \approx 16{,}86\text{ N}\cdot\text{m/rad}$. Incluindo a perturbação em $t \in [4;\; 10]\text{ s}$, todos os três ganhos operam com folga ampla (Figura 7):

| Controlador | $|T_{c,\text{sol}}|_{\max}$ ($0\text{–}4\text{ s}$) [$\text{N}\cdot\text{m}$] | $|T_{c,\text{sol}}|_{\max}$ ($0\text{–}10\text{ s}$) [$\text{N}\cdot\text{m}$] | $|T_{c,\text{apl}}|_{\max}$ [$\text{N}\cdot\text{m}$] | % do Limite ($2{,}943$) | Faixa $F_d, F_t$ [N] | Satura? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **P** ($K_P=0{,}1$) | $0{,}01745$ | $0{,}10050$ | $0{,}10050$ | $3{,}4\%$ | $[3{,}553;\; 3{,}804]$ | Não |
| **P** ($K_P=0{,}4$) | $0{,}06981$ | $0{,}07623$ | $0{,}07623$ | $2{,}6\%$ | $[3{,}583;\; 3{,}774]$ | Não |
| **P** ($K_P=1{,}0$) | $0{,}17453$ | $0{,}27400$ | $0{,}27400$ | $9{,}3\%$ | $[3{,}336;\; 4{,}021]$ | Não |
| **PI-1** ($0{,}4;\; 0{,}2$) | $0{,}18408$ | $0{,}56200$ | $0{,}56200$ | $19{,}1\%$ | $[2{,}976;\; 4{,}381]$ | Não em $t \le 10\text{ s}$* |
| **PI-2** ($1{,}0;\; 1{,}0$) | $1{,}21000$ | $37{,}6515$ *(lin.: $22{,}471$)* | $2{,}94300$ | $100{,}0\%$ | $[0{,}000;\; 7{,}358]$ | **Sim** ($t = 5{,}87\text{ s}$) |

*\*Como PI-1 é instável, o torque cresce indefinidamente e também satura os motores para $t \approx 16{,}7\text{ s}$.*

![Torque de Controle e Empuxo por Motor — Controlador P](figuras/fig07_torque_empuxo_P.png)

#### b) Controlador PI
Na **Figura 10** (painéis inferiores), observa-se a consequência física da instabilidade do PI sobre os atuadores:
- Em **PI-2**, o torque solicitado ultrapassa $+2{,}943\text{ N}\cdot\text{m}$ em $t = 5{,}867\text{ s}$ e passa a alternar em regime *bang-bang* entre $-2{,}943$ e $+2{,}943\text{ N}\cdot\text{m}$ — levando alternadamente o par dianteiro e o par traseiro ao corte completo ($F_i = 0{,}00\text{ N}$) enquanto o par oposto entrega $7{,}3575\text{ N}$ por motor ($14{,}715\text{ N}$ por par).
- Durante os intervalos saturados, o integrador continua acumulando o erro crescente (*integral windup*), fazendo $|T_{c,\text{sol}}|$ alcançar $37{,}65\text{ N}\cdot\text{m}$ ($12{,}8\times$ a capacidade física do drone) em $t = 10\text{ s}$ e ampliando a instabilidade em relação à simulação linear.

> **Conclusão (Item 22):** No controlador P (para os ganhos testados), o problema **não** é falta de torque — o atuador opera abaixo de $10\%$ da capacidade —, mas sim ausência de amortecimento. No controlador PI, a instabilidade leva inevitavelmente os motores à saturação severa e ao *integral windup*.

---

### Item 23 — Rejeição à Perturbação Externa Constante ($T_{\text{pert}} = +0{,}05\text{ N}\cdot\text{m}$ em $t \ge 4\text{ s}$)

#### a) Controlador P
Adotando a convenção da Seção 1 ($I\ddot{\theta} = T_c + T_{\text{pert}}$), a função de transferência da perturbação para o ângulo de *pitch* é:
$$G_{d,P}(s) = \frac{\Theta(s)}{T_{\text{pert}}(s)} = \frac{G(s)}{1 + K_P G(s)} = \frac{40}{s^2 + 40 K_P}$$

Para o degrau de perturbação $T_{\text{pert}}(t) = T_d\,u(t - 4)$ com $T_d = +0{,}05\text{ N}\cdot\text{m}$:
$$\Theta_{\text{pert}}(s) = G_{d,P}(s)\frac{T_d}{s}e^{-4s} = \frac{T_d}{K_P}\left(\frac{1}{s} - \frac{s}{s^2 + 40 K_P}\right)e^{-4s}$$
Aplicando a Transformada Inversa de Laplace e somando por superposição à resposta da referência ($\theta_{\text{ref}}(1 - \cos(\omega_n t))$), obtém-se a expressão exata para $t \ge 4\text{ s}$:
$$\boxed{\theta(t) = \underbrace{\left(\theta_{\text{ref}} + \frac{T_d}{K_P}\right)}_{\theta_{\text{eq}}\;\text{(novo centro)}} - \theta_{\text{ref}}\cos(\omega_n t) - \frac{T_d}{K_P}\cos\!\big(\omega_n(t - 4)\big)}$$

Consequências físicas (verificadas na **Figura 8**):
1. **Deslocamento do centro de oscilação ($\Delta\theta_{\text{eq}} = +T_d/K_P$):** o ponto de equilíbrio onde $T_c + T_d = 0$ desloca-se no sentido positivo da perturbação em:
   - $K_P = 0{,}1$: $\Delta\theta_{\text{eq}} = \frac{0{,}05}{0{,}1} = 0{,}500\text{ rad} = +28{,}65^\circ \implies \theta_{\text{eq}} = 38{,}65^\circ$ (amplitude pós-perturbação $A_{\text{pós}} = 28{,}94^\circ$);
   - $K_P = 0{,}4$: $\Delta\theta_{\text{eq}} = \frac{0{,}05}{0{,}4} = 0{,}125\text{ rad} = +7{,}16^\circ \implies \theta_{\text{eq}} = 17{,}16^\circ$ ($A_{\text{pós}} = 3{,}76^\circ$, reduzida fortuitamente por interferência destrutiva de fase em $t = 4\text{ s}$, pois $\cos(4\omega_n) = \cos(16) \approx -0{,}958$, mas oscilando permanentemente entre $13{,}40^\circ$ e $20{,}92^\circ$);
   - $K_P = 1{,}0$: $\Delta\theta_{\text{eq}} = \frac{0{,}05}{1{,}0} = 0{,}050\text{ rad} = +2{,}86^\circ \implies \theta_{\text{eq}} = 12{,}86^\circ$ ($A_{\text{pós}} = 12{,}83^\circ$).
   *(Nota: caso a perturbação atue em sentido contrário, $-T_{\text{pert}}$, o deslocamento é simetricamente $-\frac{T_d}{K_P}$ abaixo de $10^\circ$, com a mesma magnitude.)*
2. **Ausência de recuperação:** como $\zeta = 0$, a oscilação nunca amortece nem retorna à faixa $\pm 2\%$ ($[9{,}8^\circ;\; 10{,}2^\circ]$). Logo, $t_{\text{rec}}$ e $e_{\text{fim}}$ **não se aplicam** (critério reprovado). Mesmo ganhos $K_P$ maiores apenas diminuem $\Delta\theta_{\text{eq}}$, sem jamais zerá-lo ou amortecer a resposta.

![Efeito da Perturbação Externa — Controlador P](figuras/fig08_perturbacao_P.png)

#### b) Controlador PI
**Não faz sentido avaliar rejeição de perturbação em um sistema instável.** Antes mesmo de $t = 4\text{ s}$, o ângulo de *pitch* já diverge exponencialmente devido aos polos no semiplano direito (Figura 10). Convém destacar uma armadilha clássica: embora $G_{d,PI}(s) = \frac{40s}{s^3 + 40K_P s + 40K_I}$ possua um zero na origem — o que, por aplicação indevida do Teorema do Valor Final a $s\cdot G_{d,PI}(s)\frac{T_d}{s}$, sugeriria erro estacionário nulo —, **o Teorema do Valor Final não é aplicável** porque o denominador possui raízes no semiplano direito ($\text{Re}(s_{2,3}) > 0$). Logo, a ação integral isolada no duplo integrador não rejeita perturbações; ela destrói a estabilidade.

---

### Item 24 — Demonstração Matemática da Inviabilidade de P e PI e Evidências Computacionais

#### 1. Demonstração Matemática — Controlador P
Para qualquer ganho proporcional $K_P \in \mathbb{R}$, a equação característica em malha fechada é:
$$\Delta_P(s) = s^2 + 0\cdot s + 40 K_P = 0$$
Comparando com a forma canônica de 2ª ordem $s^2 + 2\zeta\omega_n s + \omega_n^2 = 0$:
- Se $K_P \le 0$: há raiz no SPD (ou polo duplo na origem) $\implies$ **instável**.
- Se $K_P > 0$: o termo linear em $s$ é identicamente nulo ($2\zeta\omega_n = 0$), implicando:
  $$\zeta = 0, \qquad s_{1,2} = \pm j\sqrt{40 K_P} \implies \text{Re}(s_{1,2}) = 0 \quad (\forall\, K_P > 0)$$
Consequentemente:
1. **LGR:** todo contido em $\sigma = 0$, com interseção vazia com a região desejada ($\sigma \le -2{,}00\text{ s}^{-1}$, $\zeta \ge 0{,}5912$).
2. **Bode:** $\angle L_P(j\omega) \equiv -180^\circ \implies \text{MF} = 0^\circ < 45^\circ$ para todo $K_P > 0$.
3. **Tempo e perturbação:** $\theta(t) = \theta_{\text{ref}}(1 - \cos(\omega_n t))$ produz $M_p = 100\% > 10\%$, nunca se acomoda ($t_s$ inexistente) e desloca o centro de oscilação em $+T_{\text{pert}}/K_P$ sob perturbação constante.

**Evidências computacionais:** Figuras 4 a 8 e registros `P_K0.1`, `P_K0.4`, `P_K1.0` em [`teoria/resultados_P_PI.json`](../teoria/resultados_P_PI.json) (todos com $\zeta = 0$, $M_p = 100\%$, $\text{MF} = 0^\circ$ e $t_s, e_{ss}, t_{\text{rec}}$ não aplicáveis).

#### 2. Demonstração Matemática — Controlador PI
Para quaisquer ganhos $K_P > 0$ e $K_I > 0$, a equação característica de 3º grau é:
$$\Delta_{PI}(s) = s^3 + 0\cdot s^2 + 40 K_P s + 40 K_I = 0$$

**Prova 1 (Critério de Routh-Hurwitz):** como o coeficiente de $s^2$ é nulo ($a_2 = 0$), viola-se imediatamente a condição necessária de estabilidade de Hurwitz (todos os coeficientes devem ser estritamente positivos). Substituindo o zero isolado na primeira coluna por $\varepsilon \to 0^+$:

| Linha | Coluna 1 | Coluna 2 | Sinal ($\varepsilon \to 0^+$) |
| :---: | :---: | :---: | :---: |
| $s^3$ | $1$ | $40 K_P$ | $+$ |
| $s^2$ | $0 \to \varepsilon$ | $40 K_I$ | $+$ |
| $s^1$ | $\dfrac{40K_P\varepsilon - 40K_I}{\varepsilon} = 40K_P - \dfrac{40K_I}{\varepsilon}$ | $0$ | $-$ |
| $s^0$ | $40 K_I$ | — | $+$ |

A primeira coluna apresenta sequência de sinais $+ \to + \to - \to +$, contabilizando **exatamente 2 trocas de sinal** para quaisquer $K_P > 0$ e $K_I > 0$. Logo, o sistema possui **sempre exatamente 2 polos no semiplano direito** ($\text{Re}(s) > 0$) e é **incondicionalmente instável**. (Para $K_P \le 0$ ou $K_I \le 0$, o polinômio tampouco possui todos os coeficientes positivos, permanecendo instável.)

**Prova 2 (Relações de Vieta / LGR / Bode):** sendo $r_1, r_2, r_3$ as três raízes de $\Delta_{PI}(s) = 0$:
$$r_1 + r_2 + r_3 = -a_2 = 0, \qquad r_1 r_2 r_3 = -40 K_I < 0$$
Como há uma raiz real negativa $r_1 = -\alpha < 0$ ($\alpha > 0$) e um par complexo conjugado $r_{2,3} = \sigma \pm j\omega_d$, segue diretamente:
$$-\alpha + 2\sigma = 0 \implies \sigma = +\frac{\alpha}{2} > 0$$
Essa mesma limitação manifesta-se no LGR (centroide $\sigma_a = +\frac{K_I}{2K_P} > 0$, com dois ramos partindo para o SPD a $\pm 60^\circ$) e no diagrama de Bode ($\angle L_{PI}(j\omega) \in (-270^\circ, -180^\circ) \implies \text{MF} < 0^\circ$ para todo $\omega > 0$).

**Evidências computacionais:** Figuras 9 a 11 e registros `PI_Kp0.4_Ki0.2` (polos $+0{,}2463 \pm j4{,}0227$, $\text{MF} = -7{,}10^\circ$, $|\theta|_{\max} = 87{,}9^\circ$) e `PI_Kp1.0_Ki1.0` (polos $+0{,}4884 \pm j6{,}3809$, $\text{MF} = -8{,}93^\circ$, saturação em $t = 5{,}87\text{ s}$, $|\theta|_{\max} = 1639{,}0^\circ$ com *windup*) em [`teoria/resultados_P_PI.json`](../teoria/resultados_P_PI.json).

#### 3. Transição para Ação Derivativa (PD e PID)
Tanto o controlador P quanto o controlador PI falham no duplo integrador $G(s) = 40/s^2$ pela mesma razão estrutural: **falta um termo de amortecimento proporcional à velocidade angular ($\dot{\theta}$)**, capaz de introduzir o coeficiente linear $40K_D s$ (ou quadrático $40K_D s^2$ no caso de 3ª ordem) na equação característica e fornecer avanço de fase positivo em Bode. Esse papel é desempenhado exclusivamente pela **ação derivativa ($K_D s$)**: no controlador **PD** (próxima seção — Issue #8, `@BernardoSilvaAndrade`), o termo $40K_D s$ completa a equação de 2º grau $s^2 + 40K_D s + 40K_P = 0$, permitindo alocar $\zeta > 0$ e $\omega_n$ dentro da região desejada do SPE; por sua vez, combinando a estabilização derivativa com a ação integral no controlador **PID** (Issue #7, `@hugnarok`), torna-se possível atender simultaneamente aos requisitos transitórios de desempenho e rejeitar com erro estacionário nulo a perturbação externa constante de $0{,}05\text{ N}\cdot\text{m}$ em $t = 4\text{ s}$.

---

## Resultados para a Tabela Comparativa (Item 25)

Resumo consolidado das configurações P e PI geradas por [`teoria/itens_11_a_24_controladores_P_e_PI.py`](../teoria/itens_11_a_24_controladores_P_e_PI.py) e exportadas para [`teoria/resultados_P_PI.json`](../teoria/resultados_P_PI.json) (prontas para integração na tabela comparativa do Item 25 e no gráfico unificado do Item 26):

| Controlador | Ganhos ($K_P, K_I, K_D$) | Estabilidade | Polos de MF [rad/s] | $t_r$ [s] | $t_s$ ($2\%$) [s] | $M_p$ [%] | $e_{ss}$ [$^\circ$] | MG [dB] | MF [$^\circ$] | $|T_{c,\text{sol}}|_{\max}$ [$\text{N}\cdot\text{m}$]* | $|T_{c,\text{apl}}|_{\max}$ [$\text{N}\cdot\text{m}$] | Atende? |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **P ($K_P=0{,}1$)** | $(0{,}1;\; 0;\; 0)$ | Marginalmente estável | $\pm j\,2{,}000$ | $0{,}510$† | Não se aplica | $100{,}0$ | Não se aplica | Não se aplica | $0{,}00$ | $0{,}101$ *(deg.: $0{,}017$)* | $0{,}101$ | **Não** |
| **P ($K_P=0{,}4$)** | $(0{,}4;\; 0;\; 0)$ | Marginalmente estável | $\pm j\,4{,}000$ | $0{,}255$† | Não se aplica | $100{,}0$ | Não se aplica | Não se aplica | $0{,}00$ | $0{,}076$ *(deg.: $0{,}070$)* | $0{,}076$ | **Não** |
| **P ($K_P=1{,}0$)** | $(1{,}0;\; 0;\; 0)$ | Marginalmente estável | $\pm j\,6{,}325$ | $0{,}161$† | Não se aplica | $100{,}0$ | Não se aplica | Não se aplica | $0{,}00$ | $0{,}274$ *(deg.: $0{,}175$)* | $0{,}274$ | **Não** |
| **PI-1 ($0{,}4;\; 0{,}2$)** | $(0{,}4;\; 0{,}2;\; 0)$ | **Instável** | $+0{,}246 \pm j\,4{,}023$;<br>$-0{,}493$ | Não se aplica | Não se aplica | Não se aplica | Não se aplica | Não se aplica | $-7{,}10$ | $0{,}562$ *(em $10\text{ s}$)* | $0{,}562$ | **Não** |
| **PI-2 ($1{,}0;\; 1{,}0$)** | $(1{,}0;\; 1{,}0;\; 0)$ | **Instável** | $+0{,}488 \pm j\,6{,}381$;<br>$-0{,}977$ | Não se aplica | Não se aplica | Não se aplica | Não se aplica | Não se aplica | $-8{,}93$ | $37{,}652$ *(lin.: $22{,}471$)* | $2{,}943$ *(sat.)* | **Não** |

*\*Valores de $|T_{c,\text{sol}}|_{\max}$ na janela completa $t \in [0;\; 10]\text{ s}$ com perturbação em $t = 4\text{ s}$; entre parênteses, o pico exclusivo do degrau ($0\text{–}4\text{ s}$) para o P e o pico da simulação linear sem saturação para o PI-2.*  
*†No controlador P, $t_r$ refere-se apenas ao primeiro cruzamento $10\%\text{–}90\%$ ($1^\circ \to 9^\circ$) de uma oscilação permanente não amortecida ($\zeta = 0$).*
