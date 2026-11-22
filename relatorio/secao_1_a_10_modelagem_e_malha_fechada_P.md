# Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)
## Seção 1: Modelagem Matemática e Análise em Malha Fechada com Controlador Proporcional (Itens 1 a 10)

**Autor desta seção:** João Vitor (`@joaovitor3105` — Pessoa 1)  
**Código de simulação e geração das figuras:** [`teoria/itens_01_a_10_modelagem_e_controlador_P.py`](../teoria/itens_01_a_10_modelagem_e_controlador_P.py)

---

### Item 1 — Diagrama de Corpo Livre (DCL)

Considere o drone quadricóptero simétrico de massa $m = 1{,}5\text{ kg}$, momento de inércia em relação ao eixo de *pitch* $I = 0{,}025\text{ kg}\cdot\text{m}^2$, aceleração gravitacional $g = 9{,}81\text{ m/s}^2$ e braço de alavanca longitudinal $L = 0{,}20\text{ m}$ para cada motor em relação ao centro de massa (CM).

Adota-se a seguinte **convenção de sinais** em todas as etapas:
- O ângulo de *pitch* $\theta(t)$ é positivo ($\theta > 0$) quando a parte dianteira do drone inclina-se para cima.
- O torque de controle $T_c(t)$ é positivo quando tende a aumentar $\theta(t)$ ($T_d > T_t$).

![Diagrama de Corpo Livre do Drone](figuras/fig01_diagrama_corpo_livre.png)

Forças e torques atuantes no plano longitudinal:
- **Força gravitacional (Peso):** $\vec{P} = m\vec{g}$, vertical para baixo, aplicada no Centro de Massa (CM), não gerando torque em torno do CM.
- **Empuxo do par dianteiro (2 motores):** $T_d(t) = 2 F_d(t)$, atuando a uma distância $+L = 0{,}20\text{ m}$ do CM, gerando torque $+L \cdot T_d(t)$.
- **Empuxo do par traseiro (2 motores):** $T_t(t) = 2 F_t(t)$, atuando a uma distância $-L = 0{,}20\text{ m}$ do CM, gerando torque $-L \cdot T_t(t)$.
- **Torque de perturbação externa:** $T_{\text{pert}}(t)$, aplicado a partir de $t = 4\text{ s}$ com amplitude constante de $0{,}05\text{ N}\cdot\text{m}$.

---

### Item 2 — Segunda Lei de Newton: Voo Estacionário e Equação Diferencial de Pitch

#### a) Empuxo necessário ao voo estacionário ($\theta(0) = 0^\circ$, $\dot{\theta}(0) = 0$)
Pela Segunda Lei de Newton para translação vertical em equilíbrio ($\sum F_y = 0$):
$$T_{\text{total}} - m g = 0 \implies T_{\text{total}} = T_d + T_t = 1{,}5 \times 9{,}81 = 14{,}715\text{ N}$$

Como o drone é simétrico e encontra-se inicialmente sem rotação ($\sum M_{\text{CM}} = 0 \implies T_{d,0} = T_{t,0}$):
- **Empuxo nominal de cada par (2 motores):**
  $$T_{d,0} = T_{t,0} = \frac{14{,}715}{2} = 7{,}3575\text{ N}$$
- **Empuxo nominal de cada motor individual:**
  $$F_{d,0} = F_{t,0} = \frac{14{,}715}{4} = 3{,}67875\text{ N} \quad (\text{dentro da faixa } 0 \le F_i \le 8\text{ N})$$

#### b) Equação diferencial da dinâmica rotacional (eixo de pitch)
Pela Segunda Lei de Newton para rotação em torno do eixo de *pitch* ($\sum M_{\text{CM}} = I \ddot{\theta}$), desprezando o atrito aerodinâmico e a dinâmica interna dos motores:
$$I \frac{d^2\theta(t)}{dt^2} = T_c(t) + T_{\text{pert}}(t)$$

Substituindo $I = 0{,}025\text{ kg}\cdot\text{m}^2$ e desprezando inicialmente a perturbação externa ($T_{\text{pert}}(t) = 0$):
$$\boxed{0{,}025\,\frac{d^2\theta(t)}{dt^2} = T_c(t) \quad \Longleftrightarrow \quad \frac{d^2\theta(t)}{dt^2} = 40\,T_c(t)}$$

---

### Item 3 — Relação entre Diferença de Empuxo dos Pares e Torque de Controle

O torque de controle $T_c(t)$ é produzido pela diferença de empuxo $\Delta T(t) = T_d(t) - T_t(t)$ entre o par dianteiro e o par traseiro, multiplicada pelo braço de alavanca $L = 0{,}20\text{ m}$:
$$\boxed{T_c(t) = L\cdot\big(T_d(t) - T_t(t)\big) = 0{,}20\,\Delta T(t) = 0{,}40\,\big(F_d(t) - F_t(t)\big)}$$

Mantendo o empuxo total igual ao peso ($T_d(t) + T_t(t) = 14{,}715\text{ N}$) durante pequenas manobras angulares:
$$T_d(t) = 7{,}3575 + \frac{T_c(t)}{2L} = 7{,}3575 + 2{,}5\,T_c(t), \qquad T_t(t) = 7{,}3575 - \frac{T_c(t)}{2L} = 7{,}3575 - 2{,}5\,T_c(t)$$

Em termos de cada motor individual ($0 \le F_i \le 8\text{ N}$):
$$F_d(t) = 3{,}67875 + 1{,}25\,T_c(t), \qquad F_t(t) = 3{,}67875 - 1{,}25\,T_c(t)$$
O limite de saturação mantendo o empuxo total de voo estacionário ocorre quando o motor que reduz empuxo atinge $0\text{ N}$:
$$|T_{c,\max}| = \frac{3{,}67875}{1{,}25} = 2{,}943\text{ N}\cdot\text{m}$$

---

### Item 4 — Função de Transferência da Planta $G(s) = \Theta(s)/T_c(s)$

Aplicando a Transformada de Laplace à equação diferencial $I \ddot{\theta}(t) = T_c(t)$ com condições iniciais nulas ($\theta(0) = 0$, $\dot{\theta}(0) = 0$):
$$I s^2 \Theta(s) = T_c(s)$$

Portanto, a função de transferência de **2º grau** da planta em malha aberta é:
$$\boxed{G(s) = \frac{\Theta(s)}{T_c(s)} = \frac{1}{I s^2} = \frac{1}{0{,}025\,s^2} = \frac{40}{s^2}}$$

---

### Item 5 — Polos, Zeros, Classificação Dinâmica e Resposta ao Degrau em Malha Aberta

- **Zeros de $G(s)$:** Não possui zeros finitos.
- **Polos de $G(s)$:** Equação característica de malha aberta $s^2 = 0 \implies$ **dois polos na origem** ($s_1 = 0$ e $s_2 = 0$, polo duplo).
- **Frequência natural ($\omega_n$) e fator de amortecimento ($\zeta$):** Em malha aberta, comparando $s^2 + 2\zeta\omega_n s + \omega_n^2$ com $s^2 = 0$, tem-se $\omega_n = 0$ e $\zeta$ indefinido (sistema puramente integrador de 2ª ordem, sem termo restaurador nem amortecimento).
- **Classificação dinâmica:** Sistema de **2ª ordem, Tipo 2 (duplo integrador)**, **instável em malha aberta** (no sentido BIBO), pois possui polo com multiplicidade $2$ sobre o eixo imaginário ($s = 0$).
- **Resposta ao degrau de torque ($T_c(t) = T_0 u(t) \implies T_c(s) = \frac{T_0}{s}$):**
  $$\Theta(s) = G(s)\,T_c(s) = \frac{40\,T_0}{s^3} \implies \theta(t) = 20\,T_0\,t^2 \quad (t \ge 0)$$
  Como ilustrado na Figura 2, um torque constante produz aceleração angular constante e o ângulo $\theta(t)$ cresce parabolicamente para o infinito ($\theta(t) \to \infty$), confirmando a necessidade obrigatória de controle em malha fechada.

![Polos e Resposta em Malha Aberta](figuras/fig02_resposta_malha_aberta.png)

---

### Item 6 — Função de Transferência em Malha Fechada e Equação Característica (Controlador Proporcional $K$)

Com realimentação unitária negativa ($H(s) = 1$) e controlador puramente proporcional $C(s) = K$:
$$T(s) = \frac{\Theta(s)}{\Theta_{\text{ref}}(s)} = \frac{C(s)G(s)}{1 + C(s)G(s)} = \frac{K \cdot \frac{40}{s^2}}{1 + K \cdot \frac{40}{s^2}}$$

Multiplicando numerador e denominador por $s^2$, obtém-se a função de transferência de **2º grau** em malha fechada:
$$\boxed{T(s) = \frac{40K}{s^2 + 40K}}$$

E a **equação característica de 2º grau** do sistema em malha fechada é:
$$\boxed{\Delta(s) = s^2 + 0\cdot s + 40K = 0}$$

---

### Item 7 — Análise de Estabilidade pelo Critério de Routh-Hurwitz

Para o polinômio característico de 2º grau $\Delta(s) = a_2 s^2 + a_1 s + a_0 = s^2 + 0\cdot s + 40K = 0$, montamos a Tabela de Routh-Hurwitz:

| Linha | Coluna 1 | Coluna 2 |
| :---: | :---: | :---: |
| $s^2$ | $1$ | $40K$ |
| $s^1$ | $0$ | $0$ |
| $s^0$ | $40K$ | — |

**Análise:**
1. **Para $K \le 0$:** Há troca de sinal (ou polo nulo para $K=0$, e uma raiz real positiva $s = +\sqrt{40|K|}$ no semiplano direito para $K < 0$), portanto o sistema é **instável**.
2. **Para $K > 0$:** A linha $s^1$ é **identicamente nula** ($a_1 = 0$), indicando a presença de raízes simétricas sobre o eixo imaginário:
   $$s^2 + 40K = 0 \implies s_{1,2} = \pm j\sqrt{40K}$$
   Como os polos possuem parte real nula ($\text{Re}(s) = 0$) e são simples, o sistema é apenas **marginalmente estável** (oscilador harmônico puro).

> **Conclusão explícita (Item 7):** **Não existe nenhum valor nem faixa de $K$** que garanta estabilidade assintótica em malha fechada apenas com controlador proporcional.

---

### Item 8 — Investigação de Resposta Não Oscilatória e Assintoticamente Estável

Para que um sistema de 2º grau apresente resposta **assintoticamente estável e não oscilatória** (sobreamortecida ou criticamente amortecida), suas duas raízes devem ser reais e estritamente negativas ($s_1, s_2 \in \mathbb{R}$, $s_1, s_2 < 0$), o que exige $\zeta \ge 1$.

Comparando a equação característica $s^2 + 0\cdot s + 40K = 0$ com a forma padrão de 2º grau $s^2 + 2\zeta\omega_n s + \omega_n^2 = 0$:
$$2\zeta\omega_n = 0 \implies \zeta = 0 \quad (\forall K > 0)$$

Logo, **não existe nenhum valor de $K$** que proporcione resposta não oscilatória e assintoticamente estável.

---

### Item 9 — Influência do Ganho Proporcional $K$ sobre Polos, $\omega_n$ e Amortecimento $\zeta$

A partir de $s^2 + 40K = 0$ (para $K > 0$) comparada com $s^2 + 2\zeta\omega_n s + \omega_n^2 = 0$:
- **Localização dos polos:** $s_{1,2} = \pm j\sqrt{40K}$ (deslocam-se verticalmente ao longo do eixo imaginário à medida que $K$ aumenta).
- **Frequência natural não amortecida ($\omega_n$):**
  $$\omega_n = \sqrt{40K}\text{ rad/s}$$
  Aumentar $K$ aumenta a frequência das oscilações ($\omega_n \propto \sqrt{K}$), tornando as oscilações mais rápidas.
- **Fator de amortecimento ($\zeta$):**
  $$\zeta = 0 \quad (\text{constante e independente de } K)$$
  O ganho proporcional $K$ **não altera o amortecimento** do sistema, que permanece nulo para qualquer $K > 0$.

| Ganho $K$ | Polos de Malha Fechada ($s_{1,2}$) | Frequência Natural ($\omega_n$) | Amortecimento ($\zeta$) | Comportamento para $\theta_{\text{ref}} = 10^\circ$ |
| :---: | :---: | :---: | :---: | :--- |
| $K = 0{,}1$ | $\pm j\,2{,}00\text{ rad/s}$ | $2{,}00\text{ rad/s}$ | $0$ | Oscila continuamente entre $0^\circ$ e $20^\circ$ ($T = 3{,}14\text{ s}$) |
| $K = 0{,}4$ | $\pm j\,4{,}00\text{ rad/s}$ | $4{,}00\text{ rad/s}$ | $0$ | Oscila continuamente entre $0^\circ$ e $20^\circ$ ($T = 1{,}57\text{ s}$) |
| $K = 1{,}0$ | $\pm j\,6{,}32\text{ rad/s}$ | $6{,}32\text{ rad/s}$ | $0$ | Oscila continuamente entre $0^\circ$ e $20^\circ$ ($T = 0{,}99\text{ s}$) |

![Resposta e Polos em Malha Fechada com Controlador P](figuras/fig03_malha_fechada_controlador_P.png)

---

### Item 10 — Limitações do Controlador Proporcional e Necessidade de Outras Ações de Controle

1. **Ausência de amortecimento ($\zeta = 0$):** Como a planta do drone no eixo de *pitch* é um duplo integrador ($G(s) = \frac{40}{s^2}$), o controlador proporcional $C(s) = K$ gera torque proporcional apenas ao erro de posição angular $e(t) = \theta_{\text{ref}} - \theta(t)$, funcionando como uma "mola torsional ideal" sem atrito. O resultado é uma oscilação perpétua de amplitude $2\theta_{\text{ref}}$ ($0^\circ$ a $20^\circ$, equivalente a $100\%$ de sobressinal contínuo), nunca acomodando na referência.
2. **Necessidade da ação Derivativa (D):** Para estabilizar assintoticamente o duplo integrador e introduzir amortecimento ($\zeta > 0$), é indispensável adicionar uma ação proporcional à velocidade angular (derivada do erro, $K_D s$). Na equação característica de 2º grau ($s^2 + 40 K_D s + 40 K_P = 0$), o termo $40 K_D s$ fornece o amortecimento $2\zeta\omega_n = 40 K_D > 0$, deslocando os polos para o semiplano esquerdo ($\text{Re}(s) < 0$).
3. **Necessidade da ação Integral (I) combinada à Derivativa (PID):** Embora o controlador **PD** estabilize o drone e atenda aos requisitos transitórios de 2ª ordem, diante de uma perturbação de torque constante ($T_{\text{pert}} = 0{,}05\text{ N}\cdot\text{m}$ a partir de $t = 4\text{ s}$), o PD apresenta um erro estacionário residual ($\theta_{ss,\text{erro}} = T_{\text{pert}} / K_P$). Já a adição isolada de ação integral (**PI**) sem ação derivativa torna o duplo integrador **instável**. Portanto, a combinação **PID** é necessária para garantir simultaneamente amortecimento/estabilidade (via $K_D$) e rejeição completa de perturbações constantes com erro nulo em regime permanente (via $K_I$).
