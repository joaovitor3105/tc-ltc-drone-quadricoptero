# Relatório Técnico — Teoria de Controle
## Tema 1: Modelagem e Estabilização de um Drone Quadricóptero (Eixo de Pitch)

**Engenharia de Computação — CEFET-MG, Campus Divinópolis — 2026/2**

| Integrante | GitHub | Seções |
| :--- | :--- | :--- |
| João Vitor | `@joaovitor3105` | Seção 1 (Itens 1–10) |
| João Siqueira | `@JohnPss` | Seção 2 (Itens 11–24, P e PI) |
| Hugo Henrique Marques | `@hugnarok` | Seção 4 (Itens 16–24, PID) |
| Bernardo Silva Andrade | `@BernardoSilvaAndrade` | Seção 3 (Itens 16–24, PD), Seção 5 (Itens 25–28) e montagem |

> Documento gerado por [`relatorio/montar_relatorio_final.py`](montar_relatorio_final.py). Não edite à mão:
> altere a seção correspondente e rode o script de novo.


## Sumário

- [Seção 1: Modelagem Matemática e Análise em Malha Fechada com Controlador Proporcional (Itens 1 a 10)](#seção-1-modelagem-matemática-e-análise-em-malha-fechada-com-controlador-proporcional-itens-1-a-10)
- [Seção 2: Lugar Geométrico das Raízes (LGR) com Controlador Proporcional e Projeto/Análise dos Controladores P e PI (Itens 11 a 24)](#seção-2-lugar-geométrico-das-raízes-lgr-com-controlador-proporcional-e-projetoanálise-dos-controladores-p-e-pi-itens-11-a-24)
- [Seção 3: Projeto e Análise do Controlador PD (Itens 16 a 24)](#seção-3-projeto-e-análise-do-controlador-pd-itens-16-a-24)
- [Seção 4: Projeto e Análise do Controlador PID (Itens 16 a 24)](#seção-4-projeto-e-análise-do-controlador-pid-itens-16-a-24)
- [Seção 5: Comparação dos Controladores e Conclusão (Itens 25 a 28)](#seção-5-comparação-dos-controladores-e-conclusão-itens-25-a-28)
- [Apêndice A — Códigos e Reprodução](#apêndice-a--códigos-e-reprodução)
- [Apêndice B — Código-Fonte](#apêndice-b--código-fonte)

---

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


---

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


---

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


---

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


---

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


---

## Apêndice A — Códigos e Reprodução

Instalação: `pip install -r requirements.txt`. Cada script roda a partir da raiz do repositório e regrava as figuras em `relatorio/figuras/` e os JSON em `teoria/`. A Seção 5 lê os JSON das Seções 2 a 4, então deve ser a última a rodar.

| Script | Conteúdo | Saídas |
| :--- | :--- | :--- |
| [`teoria/itens_01_a_10_modelagem_e_controlador_P.py`](../teoria/itens_01_a_10_modelagem_e_controlador_P.py) | Seção 1 — modelagem, G(s) e malha fechada com P | fig01–fig03 |
| [`teoria/itens_11_a_24_controladores_P_e_PI.py`](../teoria/itens_11_a_24_controladores_P_e_PI.py) | Seção 2 — LGR com P e controladores P/PI | fig04–fig11, resultados_P_PI.json |
| [`teoria/itens_16_a_24_controlador_PD.py`](../teoria/itens_16_a_24_controlador_PD.py) | Seção 3 — controlador PD | fig12–fig16, resultados_PD.json |
| [`teoria/itens_16_a_24_controlador_PID.py`](../teoria/itens_16_a_24_controlador_PID.py) | Seção 4 — controlador PID | fig17–fig21, resultados_PID.json |
| [`teoria/itens_25_a_28_comparacao_final.py`](../teoria/itens_25_a_28_comparacao_final.py) | Seção 5 — comparação final | fig22–fig23, resultados_comparacao.json |
| [`simulador/parametros.py`](../simulador/parametros.py) | Parâmetros físicos, limites e requisitos (compartilhado) | — |

```bash
python teoria/itens_01_a_10_modelagem_e_controlador_P.py
python teoria/itens_11_a_24_controladores_P_e_PI.py
python teoria/itens_16_a_24_controlador_PD.py
python teoria/itens_16_a_24_controlador_PID.py
python teoria/itens_25_a_28_comparacao_final.py
python relatorio/montar_relatorio_final.py
```

## Apêndice B — Código-Fonte

### `teoria/itens_01_a_10_modelagem_e_controlador_P.py`

Seção 1 — modelagem, G(s) e malha fechada com P.

```python
"""Itens 1 a 10 — Teoria de Controle (Tema 1: Drone Quadricóptero).

Executa os cálculos analíticos/numéricos de modelagem (Itens 1 a 5) e
análise em malha fechada com controlador proporcional K (Itens 6 a 10),
além de gerar as figuras para o relatório técnico em `relatorio/figuras/`.
"""

from pathlib import Path
import sys
import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch, Arc

# Garante importação de simulador.parametros
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (
    MASSA_KG,
    INERCIA_PITCH,
    GRAVIDADE,
    BRACO_MOTOR_M,
    EMPUXO_TOTAL_HOVER_N,
    EMPUXO_PAR_HOVER_N,
    EMPUXO_MOTOR_HOVER_N,
    TORQUE_MAX_HOVER_NM,
    THETA_REF_DEG,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)


def gerar_figura_dcl() -> Path:
    """Item 1: Gera o Diagrama de Corpo Livre (DCL) do drone no eixo de pitch."""
    fig, ax = plt.subplots(figsize=(9, 5.2), dpi=180)
    ax.set_xlim(-3.2, 3.2)
    ax.set_ylim(-2.0, 2.2)
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set_title(
        "Item 1 — Diagrama de Corpo Livre (DCL) do Drone Quadricóptero (Eixo de Pitch)",
        fontsize=12.5,
        fontweight="bold",
        pad=12,
    )

    # Linha horizontal de referência (theta = 0 deg)
    ax.plot([-2.7, 2.7], [0, 0], linestyle="--", color="#666666", linewidth=1.3, label="Referência horizontal (θ = 0°)")

    # Ângulo ilustrativo de inclinação pitch
    theta_deg = 16.0
    theta_rad = math.radians(theta_deg)
    cos_t, sin_t = math.cos(theta_rad), math.sin(theta_rad)

    # Braço longitudinal do drone (comprimento visual +-1.8)
    L_vis = 1.8
    x_tras, y_tras = -L_vis * cos_t, -L_vis * sin_t
    x_diant, y_diant = L_vis * cos_t, L_vis * sin_t

    # Corpo e braço do drone
    ax.plot([x_tras, x_diant], [y_tras, y_diant], color="#1f2937", linewidth=5.5, solid_capstyle="round")
    body = FancyBboxPatch(
        (-0.45, -0.15),
        0.90,
        0.30,
        boxstyle="round,pad=0.06,rounding_size=0.08",
        facecolor="#3b82f6",
        edgecolor="#1d4ed8",
        linewidth=2,
    )
    import matplotlib.transforms as mtransforms
    trans = mtransforms.Affine2D().rotate(theta_rad) + ax.transData
    body.set_transform(trans)
    ax.add_patch(body)

    # Centro de massa (CM)
    cm = Circle((0, 0), 0.08, facecolor="#facc15", edgecolor="#111827", linewidth=1.8, zorder=6)
    ax.add_patch(cm)
    ax.text(0.10, -0.26, "CM\n(m = 1,5 kg, I = 0,025 kg·m²)", fontsize=9.5, fontweight="bold", color="#111827")

    # Motores / hélices (traseiro e dianteiro)
    for (xm, ym, nome) in [(x_tras, y_tras, "Par Traseiro\n(2 motores)"), (x_diant, y_diant, "Par Dianteiro\n(2 motores)")]:
        ax.plot([xm - 0.28 * cos_t, xm + 0.28 * cos_t], [ym - 0.28 * sin_t + 0.14, ym + 0.28 * sin_t + 0.14], color="#111827", lw=3)
        motor_dot = Circle((xm, ym), 0.09, facecolor="#374151", edgecolor="#111827", zorder=5)
        ax.add_patch(motor_dot)

    # Vetor Peso P = m*g (vertical para baixo)
    seta_peso = FancyArrowPatch((0, 0), (0, -1.35), arrowstyle="-|>", mutation_scale=18, lw=2.4, color="#dc2626", zorder=5)
    ax.add_patch(seta_peso)
    ax.text(0.12, -1.25, "Peso: P = m·g = 14,715 N", color="#dc2626", fontsize=10, fontweight="bold")

    # Vetores de empuxo Td e Tt (perpendiculares ao braço do drone)
    nx, ny = -sin_t, cos_t
    len_td, len_tt = 1.35, 0.95  # Td > Tt para ilustrar torque de pitch positivo
    seta_td = FancyArrowPatch(
        (x_diant, y_diant),
        (x_diant + len_td * nx, y_diant + len_td * ny),
        arrowstyle="-|>",
        mutation_scale=18,
        lw=2.5,
        color="#16a34a",
        zorder=5,
    )
    seta_tt = FancyArrowPatch(
        (x_tras, y_tras),
        (x_tras + len_tt * nx, y_tras + len_tt * ny),
        arrowstyle="-|>",
        mutation_scale=18,
        lw=2.5,
        color="#0284c7",
        zorder=5,
    )
    ax.add_patch(seta_td)
    ax.add_patch(seta_tt)

    ax.text(
        x_diant + len_td * nx - 0.1,
        y_diant + len_td * ny + 0.08,
        "Empuxo Dianteiro: $T_d = 2F_d$\n(Braço $L = 0,20$ m)",
        color="#15803d",
        fontsize=9.5,
        fontweight="bold",
        ha="center",
    )
    ax.text(
        x_tras + len_tt * nx - 0.1,
        y_tras + len_tt * ny + 0.08,
        "Empuxo Traseiro: $T_t = 2F_t$\n(Braço $L = 0,20$ m)",
        color="#0369a1",
        fontsize=9.5,
        fontweight="bold",
        ha="center",
    )

    # Arco indicando o ângulo de pitch theta
    arco_theta = Arc((0, 0), 1.7, 1.7, angle=0, theta1=0, theta2=theta_deg, color="#7c3aed", lw=2.0)
    ax.add_patch(arco_theta)
    ax.text(0.95, 0.14, r"$\theta(t)$ (Pitch > 0)", color="#6d28d9", fontsize=10.5, fontweight="bold")

    # Indicação do torque de controle Tc e perturbação Td_ext
    arco_tc = Arc((0, 0), 0.85, 0.85, angle=0, theta1=35, theta2=145, color="#ea580c", lw=2.2)
    ax.add_patch(arco_tc)
    ax.text(0.0, 0.56, r"Torque líquido: $T_c(t) = L(T_d - T_t)$" + "\n" + r"Perturbação: $T_{\mathrm{pert}}(t)$ (a partir de $t=4$ s)",
            color="#c2410c", fontsize=9.5, fontweight="bold", ha="center")

    # Caixa resumo da equação de 2º grau
    resumo = (
        "Equação Diferencial (2º Grau):\n"
        r"$I\,\ddot{\theta}(t) = T_c(t) = L\,(T_d - T_t)$" + "\n"
        r"$0,025\,\ddot{\theta}(t) = T_c(t) \;\Rightarrow\; G(s) = \frac{\Theta(s)}{T_c(s)} = \frac{1}{0,025\,s^2} = \frac{40}{s^2}$"
    )
    ax.text(
        -3.0,
        -1.85,
        resumo,
        fontsize=9.5,
        bbox=dict(boxstyle="round,pad=0.5", facecolor="#f8fafc", edgecolor="#94a3b8"),
    )

    out_path = FIG_DIR / "fig01_diagrama_corpo_livre.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_figura_malha_aberta() -> Path:
    """Item 5: Polos/zeros de G(s) = 40/s^2 e resposta ao degrau de torque em malha aberta."""
    t = np.linspace(0, 2.0, 400)
    # Degrau de torque Tc(t) = 0.05 N.m -> theta(t) = 20 * t^2 [rad]
    torque_degrau = 0.05  # N.m
    theta_rad = 0.5 * (1.0 / INERCIA_PITCH) * torque_degrau * (t ** 2)
    theta_deg = np.degrees(theta_rad)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.3), dpi=180)

    # Subplot 1: Mapa de Polos e Zeros de G(s) = 40/s^2
    ax1.axhline(0, color="#64748b", lw=1)
    ax1.axvline(0, color="#64748b", lw=1)
    ax1.scatter([0, 0], [0, 0], marker="x", s=130, linewidths=2.5, color="#dc2626", label="Polos duplos na origem: $s_1 = s_2 = 0$")
    ax1.text(0.08, 0.12, "Polo duplo em $s = 0$\n(Multiplicidade 2)", color="#b91c1c", fontsize=9.5, fontweight="bold")
    ax1.set_xlim(-1.5, 1.5)
    ax1.set_ylim(-1.2, 1.2)
    ax1.set_xlabel(r"Eixo Real ($\sigma$)")
    ax1.set_ylabel(r"Eixo Imaginário ($j\omega$)")
    ax1.set_title(r"Mapa de Polos e Zeros — $G(s) = \frac{40}{s^2}$")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="lower left", fontsize=8.5)

    # Subplot 2: Resposta ao degrau de torque em malha aberta
    ax2.plot(t, theta_deg, color="#2563eb", lw=2.3, label=r"$\theta(t) = \frac{1}{2I} T_0 t^2$ ($T_0 = 0,05$ N·m)")
    ax2.set_xlabel("Tempo $t$ [s]")
    ax2.set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    ax2.set_title("Resposta ao Degrau de Torque em Malha Aberta (Instável)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper left", fontsize=8.5)
    ax2.text(
        0.15,
        theta_deg[-1] * 0.52,
        "Crescimento parabólico ilimitado\n($\\theta(t) \\to \\infty$ quando $t \\to \\infty$)\nPlanta Tipo 2 (duplo integrador)",
        fontsize=9,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#eff6ff", edgecolor="#93c5fd"),
    )

    out_path = FIG_DIR / "fig02_resposta_malha_aberta.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_figura_malha_fechada_P() -> Path:
    """Itens 6 a 10: Resposta em malha fechada com controlador proporcional K."""
    t = np.linspace(0, 4.0, 1000)
    valores_K = [0.1, 0.4, 1.0]
    cores = ["#2563eb", "#16a34a", "#dc2626"]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.4), dpi=180)

    # Subplot 1: Resposta temporal oscilatória pura theta(t) = theta_ref * (1 - cos(wn * t))
    ax1.axhline(THETA_REF_DEG, color="#111827", linestyle="--", lw=1.4, label=f"Referência ({THETA_REF_DEG:.0f}°)")
    for K, cor in zip(valores_K, cores):
        wn = math.sqrt(40.0 * K)
        # T(s) = 40K / (s^2 + 40K) -> resposta ao degrau unitário: 1 - cos(wn*t)
        theta_t = THETA_REF_DEG * (1.0 - np.cos(wn * t))
        ax1.plot(t, theta_t, color=cor, lw=1.8, label=f"$K = {K}$ ($\\omega_n = {wn:.2f}$ rad/s, $\\zeta = 0$)")

    ax1.set_xlabel("Tempo $t$ [s]")
    ax1.set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    ax1.set_title(r"Resposta ao Degrau ($10^\circ$) com Controlador P: $T(s) = \frac{40K}{s^2 + 40K}$")
    ax1.set_ylim(-1.0, 23.0)
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.legend(loc="upper right", fontsize=8.3)

    # Subplot 2: Polos de malha fechada no eixo imaginário em função de K
    ax2.axhline(0, color="#64748b", lw=1)
    ax2.axvline(0, color="#64748b", lw=1)
    for K, cor in zip(valores_K, cores):
        wn = math.sqrt(40.0 * K)
        ax2.scatter([0, 0], [wn, -wn], marker="x", s=110, linewidths=2.3, color=cor, label=f"$K = {K} \\Rightarrow s = \\pm j{wn:.2f}$")

    ax2.set_xlim(-2.0, 2.0)
    ax2.set_ylim(-7.5, 7.5)
    ax2.set_xlabel(r"Eixo Real ($\sigma$)")
    ax2.set_ylabel(r"Eixo Imaginário ($j\omega$)")
    ax2.set_title("Polos de Malha Fechada com Controlador P (Eixo Imaginário)")
    ax2.grid(True, linestyle=":", alpha=0.6)
    ax2.legend(loc="upper left", fontsize=8.3)
    ax2.text(
        0.15,
        -5.8,
        "Para todo $K > 0$:\n$\\zeta = 0$ (sem amortecimento)\nMarginalmente estável\n(oscilação permanente de $0^\\circ$ a $20^\\circ$)",
        fontsize=8.8,
        bbox=dict(boxstyle="round,pad=0.4", facecolor="#fef2f2", edgecolor="#fca5a5"),
    )

    out_path = FIG_DIR / "fig03_malha_fechada_controlador_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def main() -> None:
    print("=" * 72)
    print("TEORIA DE CONTROLE — TEMA 1 (DRONE QUADRICÓPTERO) — ITENS 1 A 10")
    print("=" * 72)
    print(f"1. Empuxo total em voo estacionário: T_total = m*g = {EMPUXO_TOTAL_HOVER_N:.3f} N")
    print(f"   - Empuxo por par (dianteiro/traseiro): {EMPUXO_PAR_HOVER_N:.4f} N")
    print(f"   - Empuxo por motor individual (4 motores): {EMPUXO_MOTOR_HOVER_N:.5f} N")
    print(f"2. Equação diferencial rotacional (2º grau): {INERCIA_PITCH} * d²theta/dt² = Tc(t)")
    print(f"3. Relação empuxo-torque: Tc(t) = L * (Td - Tt) = {BRACO_MOTOR_M} * (Td - Tt)")
    print(f"   - Limite de saturação mantendo voo estacionário: Tc in [{-TORQUE_MAX_HOVER_NM:.3f}, +{TORQUE_MAX_HOVER_NM:.3f}] N·m")
    print(f"4. Função de transferência em malha aberta (2º grau):")
    print(f"   G(s) = Theta(s)/Tc(s) = 1 / ({INERCIA_PITCH} * s²) = 40 / s²")
    print("5. Polos de G(s): s1 = 0, s2 = 0 (duplo integrador na origem; sem zeros finitos).")
    print("6. Malha fechada com controlador P (ganho K):")
    print("   T(s) = 40K / (s² + 40K)  |  Equação característica (2º grau): s² + 0*s + 40K = 0")
    print("7. Critério de Routh-Hurwitz: linha s¹ é identicamente nula (0).")
    print("   - Para K <= 0: instável.")
    print("   - Para K > 0: polos puramente imaginários s = ±j*sqrt(40K) (marginalmente estável).")
    print("   - Conclusão: NÃO EXISTE faixa de K que garanta estabilidade assintótica.")
    print("8. Resposta não oscilatória e assintoticamente estável com controlador P: IMPOSSÍVEL (zeta = 0 para todo K > 0).")

    f1 = gerar_figura_dcl()
    f2 = gerar_figura_malha_aberta()
    f3 = gerar_figura_malha_fechada_P()
    print("\nFiguras geradas com sucesso:")
    for f in (f1, f2, f3):
        print(f" - {f.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
```

### `teoria/itens_11_a_24_controladores_P_e_PI.py`

Seção 2 — LGR com P e controladores P/PI.

```python
"""Itens 11 a 24 — Teoria de Controle (Tema 1: Drone Quadricóptero).

Parte 1 (Itens 11 a 15): Lugar Geométrico das Raízes (LGR) com controlador
proporcional K e análise de estabilidade/desempenho.
Parte 2 (Itens 16 a 24): Projeto e análise completa dos controladores P e PI
no duplo integrador G(s) = 40 / s^2, incluindo LGR, resposta ao degrau de 10°,
diagramas de Bode, torque de controle vs. limites de empuxo dos motores,
rejeição de perturbação constante (0,05 N·m a partir de t = 4 s) e demonstração
das limitações matemáticas/computacionais.

Convenção de sinais (idêntica à Seção 1 — itens 1 a 10):
    I * d²theta/dt² = Tc_aplicado(t) + T_pert(t),
    com T_pert(t) = +0,05 N·m para 4 s <= t <= 10 s.

Gera as figuras fig04 a fig11 em `relatorio/figuras/` e salva o resumo
estruturado em `teoria/resultados_P_PI.json` (consumido nos itens 25 e 26).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp

# Garante importação de simulador.parametros
ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (
    BRACO_MOTOR_M,
    EMPUXO_MOTOR_HOVER_N,
    EMPUXO_MOTOR_MAX_N,
    EMPUXO_MOTOR_MIN_N,
    EMPUXO_PAR_HOVER_N,
    EMPUXO_TOTAL_HOVER_N,
    INERCIA_PITCH,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    THETA_REF_RAD,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = Path(__file__).resolve().parent / "resultados_P_PI.json"

# Ganho da planta G(s) = K_PLANTA / s^2 = (1 / I) / s^2 = 40 / s^2
K_PLANTA: float = 1.0 / INERCIA_PITCH

# Configurações selecionadas
GANHOS_P: list[float] = [0.1, 0.4, 1.0]
GANHOS_PI: list[tuple[float, float, str]] = [
    (0.4, 0.2, "PI-1 ($K_P=0{,}4$, $K_I=0{,}2$)"),
    (1.0, 1.0, "PI-2 ($K_P=1{,}0$, $K_I=1{,}0$)"),
]

# Estilo global consistente com fig01–fig03 e especificação visual
plt.rcParams.update(
    {
        "font.family": "DejaVu Sans",
        "font.size": 11,
        "axes.titlesize": 12.5,
        "axes.titleweight": "bold",
        "axes.labelsize": 11.5,
        "xtick.labelsize": 10.5,
        "ytick.labelsize": 10.5,
        "legend.fontsize": 10,
        "figure.facecolor": "#FFFFFF",
        "axes.facecolor": "#FFFFFF",
        "axes.edgecolor": "#475569",
        "axes.linewidth": 1.0,
        "grid.color": "#CBD5E1",
        "grid.linestyle": ":",
        "grid.linewidth": 0.9,
    }
)

CORES_P = ["#2563EB", "#16A34A", "#DC2626"]
CORES_PI = ["#7C3AED", "#EA580C"]


# ============================================================================
# Funções auxiliares de simulação, distribuição de empuxo e métricas
# ============================================================================


def empuxos_motores(tc_nm: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Calcula empuxo por motor dianteiro (Fd) e traseiro (Ft) [N].

    Mantém empuxo total de voo estacionário (Td + Tt = m*g = 14,715 N):
        Fd = 3,67875 + Tc / (4*L) = 3,67875 + 1,25 * Tc
        Ft = 3,67875 - Tc / (4*L) = 3,67875 - 1,25 * Tc
    """
    fator = 1.0 / (4.0 * BRACO_MOTOR_M)  # 1,25 N/(N·m)
    fd = EMPUXO_MOTOR_HOVER_N + fator * tc_nm
    ft = EMPUXO_MOTOR_HOVER_N - fator * tc_nm
    return fd, ft


def simular_controlador(
    kp: float,
    ki: float = 0.0,
    saturar: bool = True,
    com_perturbacao: bool = True,
    t_final: float = TEMPO_TOTAL_S,
    dt: float = 0.001,
) -> dict[str, np.ndarray]:
    """Integra numericamente a malha fechada com controlador P (ki=0) ou PI.

    Equação da planta (convenção da Seção 1):
        I * theta'' = Tc_aplicado(t) + T_pert(t)
    Lei de controle ideal:
        Tc_solicitado(t) = Kp * e(t) + Ki * integral(e(t) dt),  e(t) = theta_ref - theta(t)
    """
    t_eval = np.round(np.arange(0.0, t_final + dt * 0.5, dt), 6)

    def rhs(t: float, y: np.ndarray) -> list[float]:
        theta, omega, int_e = y
        erro = THETA_REF_RAD - theta
        tc_sol = kp * erro + ki * int_e
        if saturar:
            tc_apl = float(np.clip(tc_sol, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM))
        else:
            tc_apl = tc_sol
        t_pert = TORQUE_PERTURBACAO_NM if (com_perturbacao and t >= TEMPO_PERTURBACAO_S) else 0.0
        alpha = (tc_apl + t_pert) / INERCIA_PITCH
        return [omega, alpha, erro]

    # Integra por trechos para tratar exatamente a descontinuidade em t = 4 s
    if com_perturbacao and t_final > TEMPO_PERTURBACAO_S:
        t1 = t_eval[t_eval <= TEMPO_PERTURBACAO_S]
        t2 = t_eval[t_eval >= TEMPO_PERTURBACAO_S]
        sol1 = solve_ivp(
            rhs,
            (0.0, TEMPO_PERTURBACAO_S),
            [0.0, 0.0, 0.0],
            t_eval=t1,
            method="RK45",
            rtol=1e-9,
            atol=1e-11,
            max_step=0.005,
        )
        y0_2 = sol1.y[:, -1].tolist()
        sol2 = solve_ivp(
            rhs,
            (TEMPO_PERTURBACAO_S, t_final),
            y0_2,
            t_eval=t2,
            method="RK45",
            rtol=1e-9,
            atol=1e-11,
            max_step=0.005,
        )
        # Concatena sem duplicar t = 4,0 s
        t = np.concatenate([sol1.t, sol2.t[1:]])
        theta_rad = np.concatenate([sol1.y[0], sol2.y[0, 1:]])
        omega_rad_s = np.concatenate([sol1.y[1], sol2.y[1, 1:]])
        int_e = np.concatenate([sol1.y[2], sol2.y[2, 1:]])
    else:
        sol = solve_ivp(
            rhs,
            (0.0, t_final),
            [0.0, 0.0, 0.0],
            t_eval=t_eval,
            method="RK45",
            rtol=1e-9,
            atol=1e-11,
            max_step=0.005,
        )
        t = sol.t
        theta_rad = sol.y[0]
        omega_rad_s = sol.y[1]
        int_e = sol.y[2]

    erro_rad = THETA_REF_RAD - theta_rad
    tc_sol = kp * erro_rad + ki * int_e
    if saturar:
        tc_apl = np.clip(tc_sol, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM)
    else:
        tc_apl = tc_sol.copy()
    saturado = np.abs(tc_sol) > (TORQUE_MAX_HOVER_NM + 1e-12)
    fd, ft = empuxos_motores(tc_apl)

    return {
        "t": t,
        "theta_rad": theta_rad,
        "theta_deg": np.degrees(theta_rad),
        "omega_deg_s": np.degrees(omega_rad_s),
        "tc_sol": tc_sol,
        "tc_apl": tc_apl,
        "saturado": saturado,
        "fd": fd,
        "ft": ft,
    }


def _primeiro_cruzamento(t: np.ndarray, y: np.ndarray, nivel: float) -> float | None:
    """Retorna o primeiro instante (com interpolação linear) em que y(t) >= nivel."""
    idx = np.where(y >= nivel)[0]
    if len(idx) == 0:
        return None
    i = int(idx[0])
    if i == 0:
        return float(t[0])
    y0, y1 = float(y[i - 1]), float(y[i])
    t0, t1 = float(t[i - 1]), float(t[i])
    if abs(y1 - y0) < 1e-15:
        return t1
    return t0 + (nivel - y0) * (t1 - t0) / (y1 - y0)


def calcular_metricas_especificacao(sim: dict[str, np.ndarray]) -> dict[str, float | None]:
    """Calcula métricas exatamente segundo design/especificacao_graficos_e_requisitos.md (§4.3)."""
    t = sim["t"]
    th = sim["theta_deg"]
    ref = THETA_REF_DEG
    banda = 0.02 * ref  # 0,20°

    mask_deg = (t >= 0.0) & (t < TEMPO_PERTURBACAO_S)
    t_deg = t[mask_deg]
    th_deg = th[mask_deg]

    t10 = _primeiro_cruzamento(t_deg, th_deg, 0.10 * ref)
    t90 = _primeiro_cruzamento(t_deg, th_deg, 0.90 * ref)
    t_r = (t90 - t10) if (t10 is not None and t90 is not None) else None

    fora_deg = np.abs(th_deg - ref) > banda
    if fora_deg[-1]:
        t_s = None
    elif not np.any(fora_deg):
        t_s = 0.0
    else:
        t_s = float(t_deg[np.where(fora_deg)[0][-1]])

    pico = float(np.max(th_deg))
    m_p = max(0.0, (pico - ref) / ref * 100.0)

    mask_ss = (t >= 3.5) & (t < TEMPO_PERTURBACAO_S)
    e_ss = float(np.mean(np.abs(ref - th[mask_ss])))

    mask_pert = t >= TEMPO_PERTURBACAO_S
    t_pert = t[mask_pert]
    th_pert = th[mask_pert]
    fora_pert = np.abs(th_pert - ref) > banda
    if not np.any(fora_pert):
        t_rec = 0.0
    elif fora_pert[-1]:
        t_rec = None
    else:
        t_rec = float(t_pert[np.where(fora_pert)[0][-1]] - TEMPO_PERTURBACAO_S)

    e_fim = float(abs(ref - th_pert[-1]))

    return {
        "t_r_s": t_r,
        "t_s_s": t_s,
        "M_p_pct": m_p,
        "e_ss_deg": e_ss,
        "t_rec_s": t_rec,
        "e_fim_deg": e_fim,
    }


def frequencia_cruzamento_ganho_pi(kp: float, ki: float) -> float:
    """Resolve |40*(Kp*j*w + Ki) / (j*w)^3| = 1 exatamente por raízes polinomiais."""
    # w^6 - (40*Kp)^2 * w^2 - (40*Ki)^2 = 0
    coefs = [1.0, 0.0, 0.0, 0.0, -((K_PLANTA * kp) ** 2), 0.0, -((K_PLANTA * ki) ** 2)]
    raizes = np.roots(coefs)
    reais_pos = [float(r.real) for r in raizes if abs(r.imag) < 1e-8 and r.real > 0]
    return reais_pos[0]


def formatar_polos(polos: np.ndarray) -> list[str]:
    """Formata vetor de polos complexos para impressão e JSON."""
    res = []
    for p in polos:
        re, im = float(p.real), float(p.imag)
        if abs(re) < 1e-10:
            re = 0.0
        if abs(im) < 1e-10:
            res.append(f"{re:+.4f}")
        else:
            sinal = "+" if im >= 0 else "-"
            res.append(f"{re:+.4f} {sinal} j{abs(im):.4f}")
    return res


# ============================================================================
# Geração das Figuras (fig04 a fig11)
# ============================================================================


def gerar_fig04_lgr_P() -> Path:
    """Itens 11 a 15 e 19(P): LGR da planta com controlador proporcional K."""
    fig, ax = plt.subplots(figsize=(9.2, 5.8), dpi=180)

    # Região desejada de polos (Item 15 / 16): sigma <= -2,0 e zeta >= 0,5912
    zeta_req = abs(math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) / math.sqrt(
        math.pi**2 + (math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) ** 2
    )
    sigma_req = -4.0 / REQ_TEMPO_ACOMODACAO_MAX_S  # -2,0 s^-1
    tan_theta_req = math.sqrt(1.0 - zeta_req**2) / zeta_req

    sig_grid = np.linspace(-6.5, sigma_req, 300)
    w_cone = -sig_grid * tan_theta_req
    ax.fill_between(
        sig_grid,
        -w_cone,
        w_cone,
        color="#22C55E",
        alpha=0.16,
        label=r"Região desejada ($\sigma \leq -2{,}0\;\mathrm{s}^{-1}$ e $\zeta \geq 0{,}591$)",
        zorder=1,
    )
    ax.plot(sig_grid, w_cone, color="#15803D", ls="--", lw=1.2, alpha=0.85)
    ax.plot(sig_grid, -w_cone, color="#15803D", ls="--", lw=1.2, alpha=0.85)
    ax.plot(
        [sigma_req, sigma_req],
        [-abs(sigma_req) * tan_theta_req, abs(sigma_req) * tan_theta_req],
        color="#15803D",
        ls="--",
        lw=1.3,
        alpha=0.85,
    )
    ax.text(
        -4.4,
        0.0,
        "Região de Desempenho\nDesejada (SPE)\n$t_s \\leq 2{,}0$ s, $M_p \\leq 10\\%$\n(Interseção vazia c/ LGR)",
        color="#166534",
        fontsize=10,
        fontweight="bold",
        ha="center",
        va="center",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F0FDF4", edgecolor="#86EFAC"),
    )

    # Semiplano direito sombreado (instável)
    ax.axvspan(0.0, 3.2, color="#EF4444", alpha=0.07, zorder=0)
    ax.text(1.65, 7.15, "Semiplano Direito\n(Instável: $\\sigma > 0$)", color="#B91C1C", fontsize=9.8, ha="center", va="center")

    # Eixos coordenados
    ax.axhline(0, color="#64748B", lw=1.0, zorder=2)
    ax.axvline(0, color="#64748B", lw=1.0, zorder=2)

    # Ramos do LGR: todo o eixo imaginário (s = +-j*sqrt(40K))
    ax.plot([0, 0], [0, 8.0], color="#0F172A", lw=3.0, zorder=3, label=r"Ramos do LGR ($s = \pm j\sqrt{40K}$, $K > 0$)")
    ax.plot([0, 0], [0, -8.0], color="#0F172A", lw=3.0, zorder=3)

    # Setas indicando direção de crescimento de K
    for y_arr, dy in [(1.1, 0.45), (5.0, 0.45), (-1.1, -0.45), (-5.0, -0.45)]:
        ax.annotate(
            "",
            xy=(0, y_arr + dy),
            xytext=(0, y_arr),
            arrowprops=dict(arrowstyle="-|>", color="#0F172A", lw=2.2, mutation_scale=15),
            zorder=4,
        )

    # Polo duplo de malha aberta na origem
    ax.scatter(
        [0],
        [0],
        marker="x",
        s=190,
        linewidths=3.0,
        color="#111827",
        zorder=6,
        label="Polo duplo de MA: $p_1 = p_2 = 0$",
    )
    ax.annotate(
        "Polos de MA ($s=0$, mult. 2)\nPartida: $\\pm 90^\\circ$ | Centroide $\\sigma_a = 0$",
        xy=(0.0, 0.0),
        xytext=(0.32, -0.95),
        fontsize=9.5,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )

    # Polos de malha fechada para os 3 valores de K
    offsets_x = [0.22, 0.22, 0.22]
    for K, cor, dx in zip(GANHOS_P, CORES_P, offsets_x):
        wn = math.sqrt(K_PLANTA * K)
        ax.scatter(
            [0, 0],
            [wn, -wn],
            marker="s",
            s=85,
            color=cor,
            edgecolor="#FFFFFF",
            linewidth=1.1,
            zorder=7,
            label=f"$K = {K:.1f} \\Rightarrow s = \\pm j{wn:.2f}$ rad/s",
        )
        ax.text(dx, wn, f"$K={K:.1f}$ ($+j{wn:.2f}$)", color=cor, fontsize=9.8, fontweight="bold", va="center")
        ax.text(dx, -wn, f"$K={K:.1f}$ ($-j{wn:.2f}$)", color=cor, fontsize=9.8, fontweight="bold", va="center")

    ax.set_xlim(-6.5, 3.2)
    ax.set_ylim(-7.8, 8.0)
    ax.set_xlabel(r"Parte Real $\sigma$ [s$^{-1}$]")
    ax.set_ylabel(r"Parte Imaginária $j\omega$ [rad/s]")
    ax.set_title(r"Lugar Geométrico das Raízes (LGR) — Controlador P: $L_P(s) = \frac{40K}{s^2}$")
    ax.grid(True)
    ax.legend(loc="upper left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.2)

    out_path = FIG_DIR / "fig04_lgr_controlador_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig05_resposta_degrau_P(sims_p_sem_pert: dict[float, dict[str, np.ndarray]]) -> Path:
    """Item 20(P): Resposta ao degrau de 10° com controlador P (3 valores de K)."""
    fig, ax = plt.subplots(figsize=(10.2, 5.8), dpi=180)

    # Faixa de acomodação +-2% (9,8° a 10,2°)
    ax.axhspan(
        0.98 * THETA_REF_DEG,
        1.02 * THETA_REF_DEG,
        color="#22C55E",
        alpha=0.22,
        label=r"Faixa de acomodação $\pm 2\%$ ($9{,}8^\circ$ a $10{,}2^\circ$)",
    )
    ax.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.5, label=r"Referência $\theta_{\mathrm{ref}} = 10{,}0^\circ$")
    ax.axhline(
        1.10 * THETA_REF_DEG,
        color="#D97706",
        ls=":",
        lw=1.6,
        label=r"Limite de sobressinal $+10\%$ ($11{,}0^\circ$)",
    )
    ax.axvline(
        TEMPO_PERTURBACAO_S,
        color="#EA580C",
        ls="-.",
        lw=1.5,
        label=r"Fim da janela de degrau ($t = 4{,}0$ s)",
    )

    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_sem_pert[K]
        wn = math.sqrt(K_PLANTA * K)
        periodo = 2.0 * math.pi / wn
        mask = sim["t"] <= 5.0
        ax.plot(
            sim["t"][mask],
            sim["theta_deg"][mask],
            color=cor,
            lw=2.0,
            label=f"$K_P = {K:.1f}$ ($\\omega_n = {wn:.2f}$ rad/s, $T = {periodo:.2f}$ s)",
        )

    ax.annotate(
        "Pico permanente: $20{,}0^\\circ$ ($M_p = 100\\%$)\nNunca acomoda ($\\zeta = 0$)",
        xy=(1.57, 20.0),
        xytext=(0.15, 22.8),
        fontsize=9.8,
        fontweight="bold",
        color="#991B1B",
        arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.3),
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
    )

    ax.set_xlim(0.0, 5.0)
    ax.set_ylim(-1.2, 26.2)
    ax.set_xlabel("Tempo $t$ [s]")
    ax.set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    ax.grid(True)
    ax.legend(
        loc="lower center",
        bbox_to_anchor=(0.5, 1.02),
        ncol=2,
        framealpha=0.95,
        edgecolor="#CBD5E1",
        fontsize=9.3,
    )
    fig.suptitle(
        r"Resposta ao Degrau de Referência ($10^\circ$) — Controlador P (Sem Perturbação)",
        fontsize=12.8,
        fontweight="bold",
        y=0.985,
    )

    out_path = FIG_DIR / "fig05_resposta_degrau_P.png"
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig06_bode_P() -> Path:
    """Item 21(P): Diagrama de Bode de malha aberta compensada L_P(s) = 40K/s^2."""
    w = np.logspace(-1, 2, 1000)
    fig, (ax_mag, ax_ph) = plt.subplots(2, 1, figsize=(9.6, 6.4), dpi=180, sharex=True)

    ax_mag.axhline(0.0, color="#111827", ls="--", lw=1.2, label="0 dB (ganho unitário)")
    for K, cor in zip(GANHOS_P, CORES_P):
        mag_db = 20.0 * np.log10((K_PLANTA * K) / (w**2))
        w_cg = math.sqrt(K_PLANTA * K)
        ax_mag.semilogx(w, mag_db, color=cor, lw=2.1, label=f"$K_P = {K:.1f}$ ($\\omega_{{cg}} = {w_cg:.2f}$ rad/s)")
        ax_mag.scatter([w_cg], [0.0], color=cor, s=55, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)
        ax_mag.axvline(w_cg, color=cor, ls=":", lw=1.0, alpha=0.7)
        ax_ph.axvline(w_cg, color=cor, ls=":", lw=1.0, alpha=0.7)

    ax_mag.annotate(
        "Inclinação constante:\n$-40$ dB/década (duplo integrador)",
        xy=(0.3, 20.0 * math.log10(16.0 / 0.09)),
        xytext=(0.14, -45.0),
        fontsize=9.8,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.2),
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )
    ax_mag.set_ylabel("Magnitude $|L_P(j\\omega)|$ [dB]")
    ax_mag.set_ylim(-65, 65)
    ax_mag.set_title(r"Diagrama de Bode da Malha Aberta Compensada — Controlador P: $L_P(s) = \frac{40K_P}{s^2}$")
    ax_mag.grid(True, which="both")
    ax_mag.legend(loc="upper right", framealpha=0.95, edgecolor="#CBD5E1")

    # Fase constante em -180° para todos os K > 0
    fase = np.full_like(w, -180.0)
    ax_ph.axhline(-180.0, color="#DC2626", ls="--", lw=1.3, alpha=0.8)
    ax_ph.semilogx(w, fase, color="#0F172A", lw=2.4, label=r"$\angle L_P(j\omega) = -180^\circ$ (idêntica para todo $K_P > 0$)")
    for K, cor in zip(GANHOS_P, CORES_P):
        w_cg = math.sqrt(K_PLANTA * K)
        ax_ph.scatter([w_cg], [-180.0], color=cor, s=55, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)

    ax_ph.text(
        0.13,
        -156.0,
        "Margem de Fase: $\\mathrm{MF} = 180^\\circ + (-180^\\circ) = 0^\\circ$ (< $45^\\circ$)\n"
        "Margem de Ganho: indefinida (fase idêntica a $-180^\\circ$, sem cruzamento)",
        fontsize=9.5,
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.35", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
    )
    ax_ph.set_xlabel(r"Frequência $\omega$ [rad/s]")
    ax_ph.set_ylabel(r"Fase $\angle L_P(j\omega)$ [graus]")
    ax_ph.set_ylim(-225, -135)
    ax_ph.set_yticks([-225, -200, -180, -160, -135])
    ax_ph.grid(True, which="both")
    ax_ph.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1")

    out_path = FIG_DIR / "fig06_bode_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig07_torque_empuxo_P(sims_p_com_pert: dict[float, dict[str, np.ndarray]]) -> Path:
    """Item 22(P): Torque de controle Tc(t) vs saturação e empuxo por motor Fd/Ft."""
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10.2, 8.6), dpi=180, sharex=True)

    # Painel 1: Escala completa mostrando folga em relação à saturação +-2,943 N·m
    ax1.axhline(TORQUE_MAX_HOVER_NM, color="#DC2626", ls="--", lw=1.6, label=f"Saturação ($\\pm {TORQUE_MAX_HOVER_NM:.3f}$ N·m)")
    ax1.axhline(TORQUE_MIN_HOVER_NM, color="#DC2626", ls="--", lw=1.6)
    ax1.axhspan(TORQUE_MAX_HOVER_NM, 3.5, color="#EF4444", alpha=0.12)
    ax1.axhspan(-3.5, TORQUE_MIN_HOVER_NM, color="#EF4444", alpha=0.12)
    ax1.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.3)
    ax1.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.08)

    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_com_pert[K]
        ax1.plot(sim["t"], sim["tc_apl"], color=cor, lw=1.8, label=f"$K_P = {K:.1f}$ ($|T_c|_{{\\max}} = {np.max(np.abs(sim['tc_apl'])):.3f}$ N·m)")

    ax1.text(
        0.25,
        1.75,
        "Folga ampla em relação à saturação: mesmo para $K_P = 1{,}0$, $|T_c|_{\\max} = 0{,}274$ N·m ($9{,}3\\%$ do limite)\n"
        "Saturação no degrau só ocorreria para $K_P > 2{,}943 / 0{,}1745 \\approx 16{,}86$ N·m/rad",
        fontsize=9.4,
        color="#1E293B",
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )
    ax1.set_ylim(-3.45, 3.45)
    ax1.set_ylabel(r"$T_c(t)$ [N$\cdot$m] (escala total)")
    ax1.set_title("Esforço de Controle $T_c(t)$ e Empuxo por Motor — Controlador P (com Perturbação em $t = 4$ s)")
    ax1.grid(True)
    ax1.legend(loc="lower left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    # Painel 2: Zoom em Tc(t) para leitura nítida das formas de onda
    ax2.axhline(0.0, color="#64748B", lw=1.0)
    ax2.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.3, label=r"Perturbação $+0{,}05$ N$\cdot$m ($t \geq 4$ s)")
    ax2.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.08)
    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_com_pert[K]
        ax2.plot(sim["t"], sim["tc_apl"], color=cor, lw=1.8, label=f"$K_P = {K:.1f}$")
    ax2.set_ylim(-0.39, 0.26)
    ax2.set_ylabel(r"$T_c(t)$ [N$\cdot$m] (detalhe)")
    ax2.grid(True)
    ax2.legend(loc="lower left", ncol=4, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    # Painel 3: Empuxo por motor individual Fd(t) e Ft(t) para K_P = 1,0 (pior caso entre os 3)
    sim_k1 = sims_p_com_pert[1.0]
    ax3.axhline(EMPUXO_MOTOR_MAX_N, color="#DC2626", ls="--", lw=1.5, label=f"Limites por motor ($0$ a $8$ N)")
    ax3.axhline(EMPUXO_MOTOR_MIN_N, color="#DC2626", ls="--", lw=1.5)
    ax3.axhline(EMPUXO_MOTOR_HOVER_N, color="#475569", ls=":", lw=1.2, label=f"Voo estacionário ($F_0 = {EMPUXO_MOTOR_HOVER_N:.3f}$ N)")
    ax3.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.3)
    ax3.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.08)

    ax3.plot(sim_k1["t"], sim_k1["fd"], color="#16A34A", lw=2.0, label=r"$F_d(t)$ — motor dianteiro ($K_P = 1{,}0$)")
    ax3.plot(sim_k1["t"], sim_k1["ft"], color="#0284C7", lw=2.0, ls="--", label=r"$F_t(t)$ — motor traseiro ($K_P = 1{,}0$)")
    ax3.text(
        5.5,
        6.1,
        f"Para $K_P = 1{{,}}0$: $F_d, F_t \\in [{np.min(sim_k1['fd']):.2f};\\; {np.max(sim_k1['ft']):.2f}]$ N\n"
        f"Totalmente compatível com $[0;\\; 8]$ N (sem saturação)",
        fontsize=9.4,
        color="#14532D",
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#F0FDF4", edgecolor="#86EFAC"),
    )
    ax3.set_xlim(0.0, TEMPO_TOTAL_S)
    ax3.set_ylim(-0.5, 8.6)
    ax3.set_xlabel("Tempo $t$ [s]")
    ax3.set_ylabel("Empuxo por Motor $F_i(t)$ [N]")
    ax3.grid(True)
    ax3.legend(loc="lower left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    out_path = FIG_DIR / "fig07_torque_empuxo_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig08_perturbacao_P(sims_p_com_pert: dict[float, dict[str, np.ndarray]]) -> Path:
    """Item 23(P): Efeito da perturbação constante (+0,05 N·m em t >= 4 s) com P."""
    fig, (ax_top, ax_bot) = plt.subplots(2, 1, figsize=(10.2, 6.8), dpi=180, sharex=True)

    # Painel superior: todos os 3 valores de K (mostra o grande deslocamento de K = 0,1)
    ax_top.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.5)
    ax_top.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.10, label=r"Perturbação $+0{,}05$ N$\cdot$m ($t \geq 4$ s)")
    ax_top.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.3, label=r"Referência $\theta_{\mathrm{ref}} = 10{,}0^\circ$")

    for K, cor in zip(GANHOS_P, CORES_P):
        sim = sims_p_com_pert[K]
        centro_deg = THETA_REF_DEG + math.degrees(TORQUE_PERTURBACAO_NM / K)
        ax_top.plot(sim["t"], sim["theta_deg"], color=cor, lw=1.9, label=f"$K_P = {K:.1f}$ (novo centro: ${centro_deg:.2f}^\\circ$)")
        ax_top.plot([TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S], [centro_deg, centro_deg], color=cor, ls=":", lw=1.5, alpha=0.85)

    ax_top.text(
        0.22,
        36.0,
        r"Deslocamento do centro ($t \geq 4$ s):" + "\n" + r"$\Delta\theta_{\mathrm{eq}} = +\frac{T_{\mathrm{pert}}}{K_P}$ (sem amortecimento)",
        fontsize=9.5,
        fontweight="bold",
        color="#9A3412",
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#FFF7ED", edgecolor="#FDBA74"),
    )
    ax_top.set_ylim(-5.0, 76.0)
    ax_top.set_ylabel(r"Ângulo $\theta(t)$ [graus]")
    ax_top.set_title(r"Resposta à Perturbação Externa ($T_{\mathrm{pert}} = +0{,}05$ N$\cdot$m em $t \geq 4$ s) — Controlador P")
    ax_top.grid(True)
    ax_top.legend(loc="upper left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    # Painel inferior: zoom em K = 0,4 e K = 1,0 para visualizar claramente os centros deslocados
    ax_bot.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.5)
    ax_bot.axvspan(TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S, color="#FB923C", alpha=0.10)
    ax_bot.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.3, label=r"Referência ($10{,}0^\circ$)")
    ax_bot.axhspan(9.8, 10.2, color="#22C55E", alpha=0.20, label=r"Faixa $\pm 2\%$")

    for K, cor in zip(GANHOS_P[1:], CORES_P[1:]):
        sim = sims_p_com_pert[K]
        centro_deg = THETA_REF_DEG + math.degrees(TORQUE_PERTURBACAO_NM / K)
        ax_bot.plot(sim["t"], sim["theta_deg"], color=cor, lw=2.0, label=f"$K_P = {K:.1f}$")
        ax_bot.plot(
            [TEMPO_PERTURBACAO_S, TEMPO_TOTAL_S],
            [centro_deg, centro_deg],
            color=cor,
            ls=":",
            lw=1.8,
            label=f"Centro $K_P={K:.1f}$: ${centro_deg:.2f}^\\circ$ ($+{centro_deg - THETA_REF_DEG:.2f}^\\circ$)",
        )

    ax_bot.set_xlim(0.0, TEMPO_TOTAL_S)
    ax_bot.set_ylim(-2.0, 35.5)
    ax_bot.set_xlabel("Tempo $t$ [s]")
    ax_bot.set_ylabel(r"Ângulo $\theta(t)$ [graus] (detalhe)")
    ax_bot.grid(True)
    ax_bot.legend(loc="upper left", ncol=2, framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    out_path = FIG_DIR / "fig08_perturbacao_P.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig09_lgr_PI() -> Path:
    """Item 19(PI): LGR do sistema compensado com controlador PI (dois zeros z0 = Ki/Kp)."""
    fig, axes = plt.subplots(1, 2, figsize=(11.6, 5.4), dpi=180, sharey=True)

    for ax, (kp_sel, ki_sel, rotulo), cor in zip(axes, GANHOS_PI, CORES_PI):
        z0 = ki_sel / kp_sel
        sigma_a = z0 / 2.0

        # Sombreado do semiplano direito (instável)
        ax.axvspan(0.0, 2.2, color="#EF4444", alpha=0.10, zorder=0)
        ax.axhline(0, color="#64748B", lw=1.0, zorder=1)
        ax.axvline(0, color="#64748B", lw=1.0, zorder=1)

        # Calcula ramos do LGR variando Kp de 0+ até um ganho elevado
        k_vals = np.concatenate([np.logspace(-5, 0.8, 1200), np.linspace(6.3, 30.0, 300)])
        ramo_real = []
        ramo_pos = []
        ramo_neg = []
        for k in k_vals:
            raizes = np.roots([1.0, 0.0, K_PLANTA * k, K_PLANTA * k * z0])
            # Separa raiz real (menor |imag|) e par complexo conjugado
            idx_real = int(np.argmin(np.abs(raizes.imag)))
            r_real = raizes[idx_real]
            outros = [raizes[i] for i in range(3) if i != idx_real]
            outros.sort(key=lambda c: c.imag)
            ramo_real.append(r_real)
            ramo_neg.append(outros[0])
            ramo_pos.append(outros[1])

        ramo_real = np.array(ramo_real)
        ramo_pos = np.array(ramo_pos)
        ramo_neg = np.array(ramo_neg)

        ax.plot(ramo_real.real, ramo_real.imag, color="#0F172A", lw=2.4, zorder=3, label="Ramo real (SPE)")
        ax.plot(ramo_pos.real, ramo_pos.imag, color="#DC2626", lw=2.4, zorder=3, label="Ramos instáveis (SPD)")
        ax.plot(ramo_neg.real, ramo_neg.imag, color="#DC2626", lw=2.4, zorder=3)

        # Assíntota vertical em sigma_a = +z0/2
        ax.axvline(
            sigma_a,
            color="#D97706",
            ls="--",
            lw=1.5,
            zorder=2,
            label=f"Assíntotas $\\pm 90^\\circ$ ($\\sigma_a = +{sigma_a:.2f}$)",
        )
        ax.scatter([sigma_a], [0.0], marker="D", s=45, color="#D97706", zorder=5)

        # Polo triplo na origem e zero em -z0
        ax.scatter([0.0], [0.0], marker="x", s=180, linewidths=2.8, color="#111827", zorder=6, label="Polo triplo MA ($s=0$)")
        ax.scatter(
            [-z0],
            [0.0],
            marker="o",
            s=110,
            facecolor="#FFFFFF",
            edgecolor="#2563EB",
            linewidth=2.4,
            zorder=6,
            label=f"Zero MA ($s = -{z0:.2f}$)",
        )

        # Polos de malha fechada para o par escolhido (kp_sel, ki_sel)
        polos_mf = np.roots([1.0, 0.0, K_PLANTA * kp_sel, K_PLANTA * ki_sel])
        ax.scatter(
            polos_mf.real,
            polos_mf.imag,
            marker="s",
            s=85,
            color=cor,
            edgecolor="#FFFFFF",
            linewidth=1.1,
            zorder=7,
            label=f"Polos MF ({rotulo})",
        )

        # Anota polos complexos instáveis
        p_pos = polos_mf[np.argmax(polos_mf.imag)]
        p_real = polos_mf[np.argmin(np.abs(polos_mf.imag))]
        ax.annotate(
            f"$s_{{2,3}} = {p_pos.real:+.3f} \\pm j{abs(p_pos.imag):.2f}$\n(SPD — Instável!)",
            xy=(p_pos.real, p_pos.imag),
            xytext=(p_pos.real + 0.20, min(p_pos.imag + 0.3, 5.7)),
            fontsize=9.3,
            fontweight="bold",
            color="#991B1B",
            arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.2),
            bbox=dict(boxstyle="round,pad=0.28", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
        )
        ax.annotate(
            f"$s_1 = {p_real.real:.3f}$",
            xy=(p_real.real, 0.0),
            xytext=(p_real.real - 0.55, -1.55),
            fontsize=9.3,
            color="#1E293B",
            arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        )

        ax.text(1.35, -7.2, "SPD (Instável)", color="#B91C1C", fontsize=9.8, fontweight="bold", ha="center")
        ax.set_xlim(-2.1, 2.2)
        ax.set_ylim(-8.2, 8.2)
        ax.set_xlabel(r"Parte Real $\sigma$ [s$^{-1}$]")
        ax.set_title(f"LGR — {rotulo}\n$z_0 = K_I/K_P = {z0:.2f}$ rad/s | $\\sigma_a = +{sigma_a:.2f}$ s$^{{-1}}$")
        ax.grid(True)
        ax.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=8.7)

    axes[0].set_ylabel(r"Parte Imaginária $j\omega$ [rad/s]")
    fig.suptitle(r"Lugar Geométrico das Raízes (LGR) — Controlador PI: $L_{PI}(s) = \frac{40K_P(s + z_0)}{s^3}$", fontsize=13, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])

    out_path = FIG_DIR / "fig09_lgr_controlador_PI.png"
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig10_resposta_e_torque_PI(
    sims_pi_lin: dict[tuple[float, float], dict[str, np.ndarray]],
    sims_pi_sat: dict[tuple[float, float], dict[str, np.ndarray]],
) -> Path:
    """Itens 20 e 22(PI): Resposta ao degrau divergente (com/sem saturação) e torque saturando."""
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 7.6), dpi=180, sharex=True)

    for col, (kp, ki, rotulo) in enumerate(GANHOS_PI):
        sim_l = sims_pi_lin[(kp, ki)]
        sim_s = sims_pi_sat[(kp, ki)]
        ax_th = axes[0, col]
        ax_tc = axes[1, col]

        # Ângulo theta(t)
        ax_th.axhline(THETA_REF_DEG, color="#111827", ls="--", lw=1.2, label=r"Referência ($10^\circ$)")
        ax_th.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.2, alpha=0.8)
        ax_th.plot(sim_s["t"], sim_s["theta_deg"], color="#DC2626", lw=2.3, label=r"Com saturação ($\pm 2{,}943$ N$\cdot$m)")
        ax_th.plot(sim_l["t"], sim_l["theta_deg"], color="#2563EB", lw=1.7, ls="--", zorder=4, label="Sem saturação (linear)")

        sat_idx = np.where(sim_s["saturado"])[0]
        if len(sat_idx) > 0:
            t_sat = float(sim_s["t"][sat_idx[0]])
            ax_th.axvline(t_sat, color="#7C3AED", ls=":", lw=1.6, label=f"1ª saturação ($t = {t_sat:.2f}$ s)")
            ax_tc.axvline(t_sat, color="#7C3AED", ls=":", lw=1.6)
            ax_th.text(
                0.25,
                1150.0,
                f"Divergência rápida + integral windup\n"
                f"Linear: $|\\theta|_{{\\max}} = {np.max(np.abs(sim_l['theta_deg'])):.0f}^\\circ$\n"
                f"Saturado: $|\\theta|_{{\\max}} = {np.max(np.abs(sim_s['theta_deg'])):.0f}^\\circ$",
                fontsize=9.2,
                color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.3", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
            )
        else:
            ax_th.text(
                0.25,
                58.0,
                f"Oscilação exponencialmente crescente\n"
                f"$\\sigma = +0{{,}}246$ s$^{{-1}}$ (curvas coincidem\n"
                f"em $t \\leq 10$ s pois $|T_c| < 2{{,}}943$ N·m)",
                fontsize=9.2,
                color="#991B1B",
                bbox=dict(boxstyle="round,pad=0.3", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
            )

        ax_th.set_title(f"Resposta ao Degrau — {rotulo}")
        ax_th.grid(True)
        ax_th.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=8.8)

        # Torque Tc(t)
        ax_tc.axhline(TORQUE_MAX_HOVER_NM, color="#DC2626", ls="--", lw=1.5, label=r"Saturação ($\pm 2{,}943$ N$\cdot$m)")
        ax_tc.axhline(TORQUE_MIN_HOVER_NM, color="#DC2626", ls="--", lw=1.5)
        ax_tc.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.2, alpha=0.8)

        if len(sat_idx) > 0:
            ax_tc.axhspan(TORQUE_MAX_HOVER_NM, 12.0, color="#EF4444", alpha=0.11)
            ax_tc.axhspan(-12.0, TORQUE_MIN_HOVER_NM, color="#EF4444", alpha=0.11)
            ax_tc.plot(sim_s["t"], sim_s["tc_sol"], color="#7C3AED", lw=1.8, ls=":", label=r"$T_{c,\mathrm{solicitado}}$ (c/ windup)")
            ax_tc.plot(sim_s["t"], sim_s["tc_apl"], color="#0F766E", lw=2.2, label=r"$T_{c,\mathrm{aplicado}}$ (grampeado)")
            # Destaca trechos saturados em vermelho
            tc_sat_only = np.where(sim_s["saturado"], sim_s["tc_apl"], np.nan)
            ax_tc.plot(sim_s["t"], tc_sat_only, color="#DC2626", lw=3.0, label="Trecho saturado")
            ax_tc.set_ylim(-10.5, 10.5)
            ax_tc.text(
                0.25,
                6.2,
                f"Pico solicitado (com sat.): $|T_{{c,\\mathrm{{sol}}}}|_{{\\max}} = {np.max(np.abs(sim_s['tc_sol'])):.1f}$ N·m\n"
                f"Atuador trava em $\\pm 2{{,}}943$ N·m (eixo cortado em $\\pm 10{{,}}5$)",
                fontsize=8.9,
                color="#5B21B6",
                bbox=dict(boxstyle="round,pad=0.28", facecolor="#F5F3FF", edgecolor="#C4B5FD"),
            )
        else:
            ax_tc.axhspan(TORQUE_MAX_HOVER_NM, 3.6, color="#EF4444", alpha=0.11)
            ax_tc.axhspan(-3.6, TORQUE_MIN_HOVER_NM, color="#EF4444", alpha=0.11)
            ax_tc.plot(sim_s["t"], sim_s["tc_apl"], color="#0F766E", lw=2.1, label=r"$T_c(t)$ (cresce rumo à saturação)")
            ax_tc.set_ylim(-3.5, 3.5)
            ax_tc.text(
                0.25,
                1.7,
                f"$|T_c|_{{\\max}}(t \\leq 10\\,\\mathrm{{s}}) = {np.max(np.abs(sim_s['tc_apl'])):.3f}$ N·m\n"
                f"(atinge $\\pm 2{{,}}943$ N·m em $t \\approx 16{{,}}7$ s)",
                fontsize=9.1,
                color="#0F766E",
                bbox=dict(boxstyle="round,pad=0.28", facecolor="#F0FDFA", edgecolor="#99F6E4"),
            )

        ax_tc.set_xlim(0.0, TEMPO_TOTAL_S)
        ax_tc.set_xlabel("Tempo $t$ [s]")
        ax_tc.grid(True)
        ax_tc.legend(loc="lower left", framealpha=0.95, edgecolor="#CBD5E1", fontsize=8.6)

    axes[0, 0].set_ylabel(r"Ângulo de Pitch $\theta(t)$ [graus]")
    axes[1, 0].set_ylabel(r"Torque de Controle $T_c(t)$ [N$\cdot$m]")
    fig.suptitle("Instabilidade e Saturação do Atuador — Controlador PI (Degrau de $10^\\circ$ + Perturbação em $t = 4$ s)", fontsize=13, fontweight="bold", y=0.99)
    fig.tight_layout(rect=[0, 0, 1, 0.96])

    out_path = FIG_DIR / "fig10_resposta_degrau_e_torque_PI.png"
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


def gerar_fig11_bode_PI() -> Path:
    """Item 21(PI): Diagrama de Bode de malha aberta compensada L_PI(s) = 40(Kp*s + Ki)/s^3."""
    w = np.logspace(-1.5, 2.0, 1200)
    fig, (ax_mag, ax_ph) = plt.subplots(2, 1, figsize=(9.8, 6.6), dpi=180, sharex=True)

    ax_mag.axhline(0.0, color="#111827", ls="--", lw=1.2, label="0 dB (ganho unitário)")

    # Sombreado da região de fase abaixo de -180° (MF negativa)
    ax_ph.axhspan(-280.0, -180.0, color="#EF4444", alpha=0.10, label=r"Fase $< -180^\circ$ ($\mathrm{MF} < 0^\circ$)")
    ax_ph.axhline(-180.0, color="#DC2626", ls="--", lw=1.5, label=r"$-180^\circ$ (limite crítico)")
    ax_ph.axhline(-270.0, color="#64748B", ls=":", lw=1.1)

    for (kp, ki, rotulo), cor in zip(GANHOS_PI, CORES_PI):
        jw = 1j * w
        L_jw = K_PLANTA * (kp * jw + ki) / (jw**3)
        mag_db = 20.0 * np.log10(np.abs(L_jw))
        # Fase exata contínua em (-270°, -180°): -270° + atan(Kp*w/Ki)
        fase_deg = -270.0 + np.degrees(np.arctan2(kp * w, ki))

        w_cg = frequencia_cruzamento_ganho_pi(kp, ki)
        fase_cg = -270.0 + math.degrees(math.atan2(kp * w_cg, ki))
        mf_deg = 180.0 + fase_cg
        z0 = ki / kp

        ax_mag.semilogx(w, mag_db, color=cor, lw=2.2, label=f"{rotulo} ($z_0={z0:.1f}$, $\\omega_{{cg}}={w_cg:.2f}$ rad/s)")
        ax_mag.scatter([w_cg], [0.0], color=cor, s=60, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)
        ax_mag.axvline(w_cg, color=cor, ls=":", lw=1.1, alpha=0.75)

        ax_ph.semilogx(w, fase_deg, color=cor, lw=2.2, label=f"{rotulo} ($\\mathrm{{MF}} = {mf_deg:.2f}^\\circ$)")
        ax_ph.scatter([w_cg], [fase_cg], color=cor, s=60, zorder=5, edgecolor="#FFFFFF", linewidth=0.9)
        ax_ph.axvline(w_cg, color=cor, ls=":", lw=1.1, alpha=0.75)

        # Seta vertical mostrando a margem de fase negativa
        ax_ph.annotate(
            "",
            xy=(w_cg, fase_cg),
            xytext=(w_cg, -180.0),
            arrowprops=dict(arrowstyle="<->", color=cor, lw=1.8),
        )

    ax_mag.annotate(
        "Baixas freq. ($\\omega \\ll z_0$):\n$-60$ dB/década",
        xy=(0.08, 20.0 * math.log10(40.0 * 0.2 / (0.08**3))),
        xytext=(0.04, 15.0),
        fontsize=9.4,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )
    ax_mag.annotate(
        "Altas freq. ($\\omega \\gg z_0$):\n$-40$ dB/década",
        xy=(25.0, 20.0 * math.log10(40.0 * 1.0 / (25.0**2))),
        xytext=(12.0, 28.0),
        fontsize=9.4,
        color="#1E293B",
        arrowprops=dict(arrowstyle="->", color="#475569", lw=1.1),
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#F8FAFC", edgecolor="#CBD5E1"),
    )

    ax_mag.set_ylabel("Magnitude $|L_{PI}(j\\omega)|$ [dB]")
    ax_mag.set_ylim(-65, 115)
    ax_mag.set_title(r"Diagrama de Bode da Malha Aberta Compensada — Controlador PI: $L_{PI}(s) = \frac{40(K_P s + K_I)}{s^3}$")
    ax_mag.grid(True, which="both")
    ax_mag.legend(loc="upper right", framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.2)

    ax_ph.text(
        0.036,
        -186.0,
        "Fase sempre estritamente em $(-270^\\circ, -180^\\circ)$:\n"
        "• $\\mathrm{MF} < 0^\\circ$ para quaisquer $K_P, K_I > 0$\n"
        "• $\\mathrm{MG}$ indefinida (fase nunca cruza $-180^\\circ$)",
        fontsize=9.2,
        va="top",
        color="#991B1B",
        bbox=dict(boxstyle="round,pad=0.30", facecolor="#FEF2F2", edgecolor="#FCA5A5"),
    )
    ax_ph.set_xlabel(r"Frequência $\omega$ [rad/s]")
    ax_ph.set_ylabel(r"Fase $\angle L_{PI}(j\omega)$ [graus]")
    ax_ph.set_ylim(-278, -162)
    ax_ph.set_yticks([-270, -240, -210, -180])
    ax_ph.grid(True, which="both")
    ax_ph.legend(loc="lower right", framealpha=0.95, edgecolor="#CBD5E1", fontsize=9.0)

    out_path = FIG_DIR / "fig11_bode_PI.png"
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)
    return out_path


# ============================================================================
# Execução principal organizada por item (Itens 11 a 24)
# ============================================================================


def main() -> None:
    print("=" * 78)
    print("TEORIA DE CONTROLE — TEMA 1 (DRONE QUADRICÓPTERO) — ITENS 11 A 24 (P e PI)")
    print("=" * 78)
    print(f"Planta: G(s) = 1/(I*s²) = {K_PLANTA:.1f}/s²  (I = {INERCIA_PITCH} kg·m²)")
    print(f"Referência: theta_ref = {THETA_REF_DEG:.1f}° ({THETA_REF_RAD:.6f} rad)")
    print(f"Perturbação: T_pert = +{TORQUE_PERTURBACAO_NM:.2f} N·m para t in [{TEMPO_PERTURBACAO_S:.1f}, {TEMPO_TOTAL_S:.1f}] s")
    print(f"Saturação (hover): Tc in [{TORQUE_MIN_HOVER_NM:.3f}, +{TORQUE_MAX_HOVER_NM:.3f}] N·m | Motores: [{EMPUXO_MOTOR_MIN_N:.0f}, {EMPUXO_MOTOR_MAX_N:.0f}] N")
    print(f"Hover por motor: F0 = {EMPUXO_MOTOR_HOVER_N:.5f} N | Par: T0 = {EMPUXO_PAR_HOVER_N:.4f} N | Total: {EMPUXO_TOTAL_HOVER_N:.3f} N")

    # ------------------------------------------------------------------------
    # PARTE 1: ITENS 11 A 15 — LGR COM CONTROLADOR PROPORCIONAL
    # ------------------------------------------------------------------------
    print("\n" + "-" * 78)
    print("ITEM 11 & ITEM 12 — LGR com Controlador Proporcional K: L(s) = 40K / s²")
    print("-" * 78)
    print("Polos de MA: n = 2 (polo duplo na origem s = 0); Zeros de MA: m = 0.")
    print("Assíntotas: n - m = 2, ângulos = ±90°, centroide sigma_a = 0.")
    print("Ponto de partida: s = 0 (K = 0), ângulos de partida = ±90°.")
    print("Trajetória exata dos polos de MF: s_1,2(K) = ±j*sqrt(40*K) (todo o eixo jw).")

    print("\n" + "-" * 78)
    print("ITEM 13 & ITEM 14 — Três valores de K, polos, wn, zeta, período e t_r (1ª subida)")
    print("-" * 78)
    k_sat_degrau = TORQUE_MAX_HOVER_NM / THETA_REF_RAD
    print(f"Ganho máximo sem saturar no degrau de 10°: K_sat = {TORQUE_MAX_HOVER_NM:.3f} / {THETA_REF_RAD:.6f} = {k_sat_degrau:.2f} N·m/rad")
    for K in GANHOS_P:
        wn = math.sqrt(K_PLANTA * K)
        periodo = 2.0 * math.pi / wn
        freq_hz = 1.0 / periodo
        tr_ana = (math.acos(0.1) - math.acos(0.9)) / wn
        print(
            f"  K = {K:4.1f} -> s = ±j{wn:6.4f} rad/s | wn = {wn:.4f} rad/s | zeta = 0 | "
            f"T = {periodo:.4f} s (f = {freq_hz:.4f} Hz) | t_r (1ª subida) = {tr_ana:.4f} s"
        )

    print("\n" + "-" * 78)
    print("ITEM 15 — Região desejada de polos vs. LGR do controlador P")
    print("-" * 78)
    zeta_req = abs(math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) / math.sqrt(
        math.pi**2 + (math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) ** 2
    )
    sigma_req = -4.0 / REQ_TEMPO_ACOMODACAO_MAX_S
    wn_min_req = abs(sigma_req) / zeta_req
    print(f"Requisitos: M_p <= {REQ_SOBRESSINAL_MAX_PCT:.0f}% => zeta >= {zeta_req:.4f} (cone ±{math.degrees(math.acos(zeta_req)):.2f}°)")
    print(f"            t_s(2%) <= {REQ_TEMPO_ACOMODACAO_MAX_S:.1f} s => sigma <= {sigma_req:.2f} s^-1 (=> wn >= {wn_min_req:.2f} rad/s)")
    print("Conclusão Item 15: LGR tem Re(s) = 0 para todo K > 0 -> interseção VAZIA com região desejada.")

    # ------------------------------------------------------------------------
    # PARTE 2: ITENS 16 A 24 — CONTROLADORES P E PI
    # ------------------------------------------------------------------------
    print("\n" + "-" * 78)
    print("ITENS 16 A 24 — Simulação, Bode, Torque/Empuxo e Perturbação (P e PI)")
    print("-" * 78)

    sims_p_sem_pert: dict[float, dict[str, np.ndarray]] = {}
    sims_p_com_pert: dict[float, dict[str, np.ndarray]] = {}
    sims_pi_lin: dict[tuple[float, float], dict[str, np.ndarray]] = {}
    sims_pi_sat: dict[tuple[float, float], dict[str, np.ndarray]] = {}

    resultados_json: dict[str, Any] = {
        "metadados": {
            "tema": "Tema 1 — Drone Quadricóptero (Eixo de Pitch)",
            "planta": f"G(s) = {K_PLANTA:.0f}/s^2",
            "inercia_pitch_kg_m2": INERCIA_PITCH,
            "convencao_sinais": "I * theta'' = Tc_aplicado + T_pert (idêntica à Seção 1, itens 1-10)",
            "referencia_deg": THETA_REF_DEG,
            "referencia_rad": round(THETA_REF_RAD, 6),
            "perturbacao_Nm": TORQUE_PERTURBACAO_NM,
            "tempo_perturbacao_s": TEMPO_PERTURBACAO_S,
            "tempo_total_s": TEMPO_TOTAL_S,
            "saturacao_torque_hover_Nm": TORQUE_MAX_HOVER_NM,
            "limites_empuxo_motor_N": [EMPUXO_MOTOR_MIN_N, EMPUXO_MOTOR_MAX_N],
            "empuxo_hover_motor_N": EMPUXO_MOTOR_HOVER_N,
            "requisitos": {
                "t_r_max_s": REQ_TEMPO_SUBIDA_MAX_S,
                "t_s_max_s": REQ_TEMPO_ACOMODACAO_MAX_S,
                "M_p_max_pct": REQ_SOBRESSINAL_MAX_PCT,
                "e_ss_max_deg": REQ_ERRO_REGIME_MAX_DEG,
                "MF_min_deg": REQ_MARGEM_FASE_MIN_DEG,
            },
        },
        "configuracoes": [],
    }

    # --- Controlador P (3 valores de K) ---
    print("\n[CONTROLADOR P] C_P(s) = K_P | T_P(s) = 40*K_P / (s² + 40*K_P) | G_d,P(s) = 40 / (s² + 40*K_P)")
    for K in GANHOS_P:
        sim_sem = simular_controlador(kp=K, ki=0.0, saturar=True, com_perturbacao=False)
        sim_com = simular_controlador(kp=K, ki=0.0, saturar=True, com_perturbacao=True)
        sims_p_sem_pert[K] = sim_sem
        sims_p_com_pert[K] = sim_com

        met = calcular_metricas_especificacao(sim_com)
        wn = math.sqrt(K_PLANTA * K)
        periodo = 2.0 * math.pi / wn
        polos = np.array([1j * wn, -1j * wn])

        mask_deg = sim_com["t"] < TEMPO_PERTURBACAO_S
        tc_max_degrau = float(np.max(np.abs(sim_com["tc_sol"][mask_deg])))
        tc_max_total_sol = float(np.max(np.abs(sim_com["tc_sol"])))
        tc_max_total_apl = float(np.max(np.abs(sim_com["tc_apl"])))
        fd_min = float(min(np.min(sim_com["fd"]), np.min(sim_com["ft"])))
        fd_max = float(max(np.max(sim_com["fd"]), np.max(sim_com["ft"])))
        desloc_centro_deg = math.degrees(TORQUE_PERTURBACAO_NM / K)
        amp_pos_deg = math.degrees(
            math.sqrt(
                THETA_REF_RAD**2
                + (TORQUE_PERTURBACAO_NM / K) ** 2
                + 2.0 * THETA_REF_RAD * (TORQUE_PERTURBACAO_NM / K) * math.cos(TEMPO_PERTURBACAO_S * wn)
            )
        )

        print(
            f"  P (K_P={K:.1f}): polos=±j{wn:.4f} | t_r(1ª)={met['t_r_s']:.4f} s | t_s=N/A | "
            f"M_p={met['M_p_pct']:.1f}% | e_ss=N/A (|e|_méd={met['e_ss_deg']:.2f}°) | "
            f"MG=indefinida | MF=0.00° (w_cg={wn:.4f}) | "
            f"|Tc|_degrau={tc_max_degrau:.5f} N·m | |Tc|_total={tc_max_total_sol:.5f} N·m | "
            f"F_i in [{fd_min:.3f}, {fd_max:.3f}] N | pert: centro={THETA_REF_DEG + desloc_centro_deg:.2f}° (+{desloc_centro_deg:.2f}°), A_pós={amp_pos_deg:.2f}°"
        )

        resultados_json["configuracoes"].append(
            {
                "id": f"P_K{K:.1f}",
                "controlador": "P",
                "rotulo": f"P (K_P = {K:.1f})",
                "ganhos": {"K_P": K, "K_I": 0.0, "K_D": 0.0},
                "estabilidade": "marginalmente estável",
                "polos_malha_fechada": formatar_polos(polos),
                "polos_numericos": [{"real": 0.0, "imag": round(wn, 6)}, {"real": 0.0, "imag": round(-wn, 6)}],
                "wn_rad_s": round(wn, 4),
                "zeta": 0.0,
                "periodo_oscilacao_s": round(periodo, 4),
                "t_r_s": round(float(met["t_r_s"]), 4),
                "t_r_observacao": "1º cruzamento 10%-90% de oscilação permanente não amortecida",
                "t_s_s": "não se aplica",
                "M_p_pct": round(float(met["M_p_pct"]), 2),
                "e_ss_deg": "não se aplica",
                "e_ss_observacao": f"oscilação permanente entre 0° e 20° (média de |e| em [3,5; 4,0) s = {met['e_ss_deg']:.2f}°)",
                "margem_ganho_dB": "não se aplica",
                "margem_ganho_observacao": "fase identicamente -180° para todo w > 0 (não há cruzamento de fase)",
                "margem_fase_deg": 0.0,
                "omega_cg_rad_s": round(wn, 4),
                "omega_cf_rad_s": "não se aplica",
                "torque_max_solicitado_degrau_Nm": round(tc_max_degrau, 5),
                "torque_max_solicitado_total_Nm": round(tc_max_total_sol, 5),
                "torque_max_aplicado_Nm": round(tc_max_total_apl, 5),
                "saturacao_ocorre": False,
                "instante_primeira_saturacao_s": None,
                "empuxo_motor_min_N": round(fd_min, 4),
                "empuxo_motor_max_N": round(fd_max, 4),
                "perturbacao_deslocamento_centro_deg": round(desloc_centro_deg, 4),
                "perturbacao_novo_centro_deg": round(THETA_REF_DEG + desloc_centro_deg, 4),
                "perturbacao_amplitude_pos_deg": round(amp_pos_deg, 4),
                "t_rec_s": "não se aplica",
                "e_fim_deg": "não se aplica",
                "atende_requisitos": False,
                "motivo_reprovacao": "Amortecimento nulo (zeta = 0) para todo K > 0; oscilação perpétua de 0° a 20° (M_p = 100%, MF = 0°); sem recuperação após perturbação.",
            }
        )

    # --- Controlador PI (2 pares de ganhos) ---
    print("\n[CONTROLADOR PI] C_PI(s) = K_P + K_I/s | Eq. caract.: s³ + 0·s² + 40*K_P*s + 40*K_I = 0")
    print("Routh-Hurwitz (termo s² nulo -> epsilon -> 0+): 1ª col = [1, +eps, 40Kp - 40Ki/eps (<0), +40Ki] -> 2 trocas de sinal -> INSTÁVEL para todos Kp, Ki > 0.")
    for kp, ki, rotulo in GANHOS_PI:
        sim_l = simular_controlador(kp=kp, ki=ki, saturar=False, com_perturbacao=True)
        sim_s = simular_controlador(kp=kp, ki=ki, saturar=True, com_perturbacao=True)
        sims_pi_lin[(kp, ki)] = sim_l
        sims_pi_sat[(kp, ki)] = sim_s

        polos = np.roots([1.0, 0.0, K_PLANTA * kp, K_PLANTA * ki])
        # Ordena: par complexo conjugado primeiro, depois raiz real negativa
        polos = sorted(polos, key=lambda p: (-p.real, -p.imag))
        polos_arr = np.array(polos)

        z0 = ki / kp
        sigma_a = z0 / 2.0
        w_cg = frequencia_cruzamento_ganho_pi(kp, ki)
        fase_cg = -270.0 + math.degrees(math.atan2(kp * w_cg, ki))
        mf_deg = 180.0 + fase_cg

        sat_idx = np.where(sim_s["saturado"])[0]
        sat_ocorre = len(sat_idx) > 0
        t_first_sat = float(sim_s["t"][sat_idx[0]]) if sat_ocorre else None

        mask_deg = sim_s["t"] < TEMPO_PERTURBACAO_S
        tc_max_degrau = float(np.max(np.abs(sim_s["tc_sol"][mask_deg])))
        tc_max_total_sol_sat = float(np.max(np.abs(sim_s["tc_sol"])))
        tc_max_total_sol_lin = float(np.max(np.abs(sim_l["tc_sol"])))
        tc_max_total_apl = float(np.max(np.abs(sim_s["tc_apl"])))
        fd_min = float(min(np.min(sim_s["fd"]), np.min(sim_s["ft"])))
        fd_max = float(max(np.max(sim_s["fd"]), np.max(sim_s["ft"])))

        print(
            f"  PI (K_P={kp:.1f}, K_I={ki:.1f} | z0={z0:.2f}, sigma_a=+{sigma_a:.2f}):\n"
            f"     Polos MF = {formatar_polos(polos_arr)}\n"
            f"     Bode: w_cg={w_cg:.4f} rad/s | fase={fase_cg:.2f}° | MF={mf_deg:.2f}° | MG=não se aplica\n"
            f"     Linear [0-10 s]: max|theta|={np.max(np.abs(sim_l['theta_deg'])):.1f}° | max|Tc_sol|={tc_max_total_sol_lin:.3f} N·m\n"
            f"     Saturado [0-10 s]: max|theta|={np.max(np.abs(sim_s['theta_deg'])):.1f}° | max|Tc_sol|={tc_max_total_sol_sat:.3f} N·m | "
            f"max|Tc_apl|={tc_max_total_apl:.3f} N·m | satura={sat_ocorre} (t_sat={t_first_sat}) | F_i in [{fd_min:.3f}, {fd_max:.3f}] N"
        )

        resultados_json["configuracoes"].append(
            {
                "id": f"PI_Kp{kp:.1f}_Ki{ki:.1f}",
                "controlador": "PI",
                "rotulo": f"PI (K_P = {kp:.1f}, K_I = {ki:.1f})",
                "ganhos": {"K_P": kp, "K_I": ki, "K_D": 0.0},
                "zero_controlador_rad_s": round(-z0, 4),
                "centroide_lgr_s_inv": round(sigma_a, 4),
                "estabilidade": "instável",
                "polos_malha_fechada": formatar_polos(polos_arr),
                "polos_numericos": [
                    {"real": round(float(p.real), 6), "imag": round(float(p.imag), 6)} for p in polos_arr
                ],
                "wn_rad_s": "não se aplica",
                "zeta": "não se aplica",
                "periodo_oscilacao_s": "não se aplica",
                "t_r_s": "não se aplica",
                "t_s_s": "não se aplica",
                "M_p_pct": "não se aplica",
                "e_ss_deg": "não se aplica",
                "margem_ganho_dB": "não se aplica",
                "margem_ganho_observacao": "fase estritamente em (-270°, -180°); nunca cruza -180°",
                "margem_fase_deg": round(mf_deg, 2),
                "omega_cg_rad_s": round(w_cg, 4),
                "omega_cf_rad_s": "não se aplica",
                "torque_max_solicitado_degrau_Nm": round(tc_max_degrau, 5),
                "torque_max_solicitado_total_Nm": round(tc_max_total_sol_sat, 4),
                "torque_max_solicitado_linear_Nm": round(tc_max_total_sol_lin, 4),
                "torque_max_aplicado_Nm": round(tc_max_total_apl, 4),
                "saturacao_ocorre": sat_ocorre,
                "instante_primeira_saturacao_s": round(t_first_sat, 3) if t_first_sat is not None else None,
                "empuxo_motor_min_N": round(fd_min, 4),
                "empuxo_motor_max_N": round(fd_max, 4),
                "theta_max_linear_10s_deg": round(float(np.max(np.abs(sim_l["theta_deg"]))), 2),
                "theta_max_saturado_10s_deg": round(float(np.max(np.abs(sim_s["theta_deg"]))), 2),
                "perturbacao_deslocamento_centro_deg": "não se aplica",
                "t_rec_s": "não se aplica",
                "e_fim_deg": "não se aplica",
                "atende_requisitos": False,
                "motivo_reprovacao": "Termo s² ausente na equação característica s³ + 40K_P s + 40K_I = 0 -> 2 polos no SPD por Routh-Hurwitz para quaisquer K_P, K_I > 0 (MF < 0°; divergência exponencial e integral windup sob saturação).",
            }
        )

    # Salva JSON
    with JSON_OUT.open("w", encoding="utf-8") as fp:
        json.dump(resultados_json, fp, ensure_ascii=False, indent=2)
    print(f"\nJSON salvo com sucesso em: {JSON_OUT.relative_to(ROOT_DIR)}")

    # Gera todas as figuras (fig04 a fig11)
    figs = [
        gerar_fig04_lgr_P(),
        gerar_fig05_resposta_degrau_P(sims_p_sem_pert),
        gerar_fig06_bode_P(),
        gerar_fig07_torque_empuxo_P(sims_p_com_pert),
        gerar_fig08_perturbacao_P(sims_p_com_pert),
        gerar_fig09_lgr_PI(),
        gerar_fig10_resposta_e_torque_PI(sims_pi_lin, sims_pi_sat),
        gerar_fig11_bode_PI(),
    ]
    print("\nFiguras geradas com sucesso:")
    for f in figs:
        print(f" - {f.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
```

### `teoria/itens_16_a_24_controlador_PD.py`

Seção 3 — controlador PD.

```python
"""Itens 16 a 24 aplicados ao controlador PD — Teoria de Controle (Tema 1: Drone Quadricóptero).

Planta (Seção 1): G(s) = 1/(I s^2) = 40/s^2, com I*theta'' = Tc_aplicado + T_pert.
Controlador ideal: C(s) = K_P + K_D s (forma exigida pela disciplina, sem filtro derivativo).

Duas simulações são feitas para cada configuração:
  * "ideal" (linear, contínua): malha fechada exata
        Theta(s) = 40 (K_D s + K_P) / (s^2 + 40 K_D s + 40 K_P) * R(s)
                 + 40 / (s^2 + 40 K_D s + 40 K_P) * T_pert(s)
    O termo K_D * de/dt aplica um impulso K_D*theta_ref*delta(t) em t = 0 (zero em -K_P/K_D).
  * "realizável" (não linear, passo fixo dt = 0,1 ms): derivada discreta do erro
    (e[k]-e[k-1])/dt — o "chute derivativo" em t = 0 é limitado pela saturação
    |Tc| <= 2,943 N·m, exatamente como em `simulador/modelo.py`.

Gera fig12 a fig16 em `relatorio/figuras/` e `teoria/resultados_PD.json` (Itens 25-26).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (  # noqa: E402
    EMPUXO_MOTOR_MAX_N,
    EMPUXO_MOTOR_MIN_N,
    INERCIA_PITCH,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    THETA_REF_RAD,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)

# Reaproveita estilo, distribuição de empuxo e métricas da seção P/PI (mesma especificação §4.3)
from teoria.itens_11_a_24_controladores_P_e_PI import (  # noqa: E402
    calcular_metricas_especificacao,
    empuxos_motores,
    formatar_polos,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = Path(__file__).resolve().parent / "resultados_PD.json"

K_PLANTA: float = 1.0 / INERCIA_PITCH  # 40

# (K_P, K_D, rótulo). PD-3 é o projeto final (ver Item 18 no relatório).
GANHOS_PD: list[tuple[float, float, str]] = [
    (0.4, 0.14, "PD-1"),
    (2.0, 0.40, "PD-2"),
    (6.0, 1.20, "PD-3"),
]
CORES_PD = ["#0EA5E9", "#D97706", "#059669"]

ZETA_REQ = abs(math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0)) / math.sqrt(
    math.pi**2 + math.log(REQ_SOBRESSINAL_MAX_PCT / 100.0) ** 2
)
SIGMA_REQ = -4.0 / REQ_TEMPO_ACOMODACAO_MAX_S
KP_MIN_PERT = TORQUE_PERTURBACAO_NM / math.radians(REQ_ERRO_REGIME_MAX_DEG)  # 5,73 N·m/rad


# ============================================================================
# Análise analítica
# ============================================================================


def analise_analitica(kp: float, kd: float) -> dict[str, Any]:
    a1, a0 = K_PLANTA * kd, K_PLANTA * kp
    polos = np.roots([1.0, a1, a0])
    wn = math.sqrt(a0)
    zeta = a1 / (2.0 * wn)
    # |L(jw)| = 1  ->  w^4 - (40 Kd)^2 w^2 - (40 Kp)^2 = 0
    w2 = (a1**2 + math.sqrt(a1**4 + 4.0 * a0**2)) / 2.0
    w_cg = math.sqrt(w2)
    mf = math.degrees(math.atan2(kd * w_cg, kp))  # fase = -180° + atan(Kd w / Kp)
    e_pert_rad = TORQUE_PERTURBACAO_NM / kp
    return {
        "polos": polos,
        "wn": wn,
        "zeta": zeta,
        "zero": -kp / kd,
        "w_cg": w_cg,
        "mf": mf,
        "e_pert_deg": math.degrees(e_pert_rad),
        "tc_0plus_ideal": kp * THETA_REF_RAD - kd * a1 * THETA_REF_RAD,
    }


# ============================================================================
# Simulações
# ============================================================================


def simular_ideal(kp: float, kd: float, t_final: float = TEMPO_TOTAL_S, dt: float = 1e-4) -> dict[str, np.ndarray]:
    """Resposta linear exata (sem saturação), incluindo o zero do PD."""
    t = np.arange(0.0, t_final + dt / 2, dt)
    den = [1.0, K_PLANTA * kd, K_PLANTA * kp]
    ref = np.full_like(t, THETA_REF_RAD)
    pert = np.where(t >= TEMPO_PERTURBACAO_S, TORQUE_PERTURBACAO_NM, 0.0)
    _, th_r, _ = signal.lsim(([K_PLANTA * kd, K_PLANTA * kp], den), ref, t)
    _, th_p, _ = signal.lsim(([K_PLANTA], den), pert, t)
    th = th_r + th_p
    omega = np.gradient(th, t)
    e = THETA_REF_RAD - th
    tc = kp * e - kd * omega  # para t > 0 (o impulso em t = 0 é tratado à parte)
    fd, ft = empuxos_motores(tc)
    return {"t": t, "theta_rad": th, "theta_deg": np.degrees(th), "tc_sol": tc, "tc_apl": tc, "fd": fd, "ft": ft}


def simular_realizavel(
    kp: float, kd: float, com_perturbacao: bool = True, t_final: float = TEMPO_TOTAL_S, dt: float = 1e-4
) -> dict[str, np.ndarray]:
    """Passo fixo (Euler semi-implícito) com derivada discreta do erro e saturação."""
    n = int(round(t_final / dt)) + 1
    t = np.arange(n) * dt
    th = np.zeros(n)
    tc_sol = np.zeros(n)
    tc_apl = np.zeros(n)
    theta, omega, e_ant = 0.0, 0.0, 0.0  # erro anterior = 0 (theta_ref = 0 antes de t = 0)
    for k in range(n):
        e = THETA_REF_RAD - theta
        de = (e - e_ant) / dt
        e_ant = e
        u = kp * e + kd * de
        ua = min(max(u, TORQUE_MIN_HOVER_NM), TORQUE_MAX_HOVER_NM)
        tp = TORQUE_PERTURBACAO_NM if (com_perturbacao and t[k] >= TEMPO_PERTURBACAO_S) else 0.0
        th[k], tc_sol[k], tc_apl[k] = theta, u, ua
        omega += (ua + tp) / INERCIA_PITCH * dt
        theta += omega * dt
    fd, ft = empuxos_motores(tc_apl)
    return {
        "t": t,
        "theta_rad": th,
        "theta_deg": np.degrees(th),
        "tc_sol": tc_sol,
        "tc_apl": tc_apl,
        "saturado": np.abs(tc_sol) > TORQUE_MAX_HOVER_NM + 1e-12,
        "fd": fd,
        "ft": ft,
    }


def atende(m: dict[str, Any], mf: float, e_pert: float) -> bool:
    return (
        m["t_r_s"] is not None
        and m["t_r_s"] <= REQ_TEMPO_SUBIDA_MAX_S
        and m["t_s_s"] is not None
        and m["t_s_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
        and m["M_p_pct"] <= REQ_SOBRESSINAL_MAX_PCT
        and m["e_ss_deg"] <= REQ_ERRO_REGIME_MAX_DEG
        and mf >= REQ_MARGEM_FASE_MIN_DEG
        and e_pert <= REQ_ERRO_REGIME_MAX_DEG
        # Item 16(f): recuperação à faixa de ±2% em até 2 s após a perturbação
        and m["t_rec_s"] is not None
        and m["t_rec_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
    )


# ============================================================================
# Figuras
# ============================================================================


def _salvar(fig: plt.Figure, nome: str) -> Path:
    caminho = FIG_DIR / nome
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def fig12_lgr_pd() -> Path:
    fig, ax = plt.subplots(figsize=(9.2, 5.8), dpi=180)
    tan_req = math.sqrt(1 - ZETA_REQ**2) / ZETA_REQ
    sg = np.linspace(-80, SIGMA_REQ, 400)
    ax.fill_between(sg, sg * tan_req, -sg * tan_req, color="#22C55E", alpha=0.14,
                    label=rf"Região desejada ($\sigma\leq{SIGMA_REQ:.1f}$, $\zeta\geq{ZETA_REQ:.3f}$)")
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        z = kp / kd
        # LGR de L(s) = 40 K_D (s + z)/s^2 variando K_D (z fixo): círculo centro -z, raio z + eixo real s < -2z
        ang = np.linspace(0, 2 * np.pi, 400)
        ax.plot(-z + z * np.cos(ang), z * np.sin(ang), color=cor, lw=1.5, label=f"LGR {rot} (zero em $s=-{z:.2f}$)")
        ax.plot([-2 * z, -80], [0, 0], color=cor, lw=1.5)
        ax.plot(-z, 0, "o", mfc="white", mec=cor, ms=8, mew=2)
        p = analise_analitica(kp, kd)["polos"]
        ax.plot(p.real, p.imag, "x", color=cor, ms=11, mew=2.6,
                label=f"Polos MF {rot}: " + ", ".join(formatar_polos(p)))
    ax.plot(0, 0, "x", color="black", ms=12, mew=2.5, label="Polo duplo de MA ($s=0$)")
    ax.axhline(0, color="#334155", lw=0.8)
    ax.axvline(0, color="#334155", lw=0.8)
    ax.set_xlim(-60, 4)
    ax.set_ylim(-14, 14)
    ax.set_xlabel(r"Re$(s)$ [s$^{-1}$]")
    ax.set_ylabel(r"Im$(s)$ [rad/s]")
    ax.set_title("Fig. 12 — LGR do sistema compensado com PD: $L(s)=40(K_Ds+K_P)/s^2$")
    ax.grid(True)
    ax.legend(loc="lower left", fontsize=8.2)
    return _salvar(fig, "fig12_lgr_controlador_PD.png")


def fig13_degrau(sims_id: dict, sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.6), dpi=180)
    ax.add_patch(plt.Rectangle((0, THETA_REF_DEG * 0.98), TEMPO_PERTURBACAO_S, THETA_REF_DEG * 0.04,
                               color="#22C55E", alpha=0.15, label="Faixa de ±2%"))
    ax.axhline(THETA_REF_DEG * (1 + REQ_SOBRESSINAL_MAX_PCT / 100), color="#DC2626", ls="--", lw=1,
               label=r"Limite $M_p = 10\%$")
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2, label=r"Referência $10^\circ$")
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        s1, s2 = sims_id[rot], sims_re[rot]
        m = s1["t"] < TEMPO_PERTURBACAO_S
        ax.plot(s1["t"][m], s1["theta_deg"][m], color=cor, lw=1.4, ls="--", label=f"{rot} ideal ({kp}; {kd})")
        m = s2["t"] < TEMPO_PERTURBACAO_S
        ax.plot(s2["t"][m], s2["theta_deg"][m], color=cor, lw=2.2, label=f"{rot} realizável (saturação)")
    ax.set_xlim(0, 2.5)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 13 — Resposta ao degrau de $10^\circ$ com PD (ideal × realizável)")
    ax.grid(True)
    ax.legend(fontsize=8.5, loc="lower right", ncol=2)
    return _salvar(fig, "fig13_resposta_degrau_PD.png")


def fig14_bode() -> Path:
    w = np.logspace(-1, 3, 2000)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.2, 7.0), dpi=180, sharex=True)
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        L = K_PLANTA * (kp + 1j * kd * w) / (1j * w) ** 2
        an = analise_analitica(kp, kd)
        a1.semilogx(w, 20 * np.log10(np.abs(L)), color=cor, lw=2, label=rot)
        a2.semilogx(w, -180 + np.degrees(np.arctan2(kd * w, kp)),
                    color=cor, lw=2, label=f"{rot}: MF = {an['mf']:.1f}° em $\\omega_{{cg}}$ = {an['w_cg']:.2f} rad/s")
        a1.axvline(an["w_cg"], color=cor, ls=":", lw=1)
        a2.axvline(an["w_cg"], color=cor, ls=":", lw=1)
    a1.axhline(0, color="black", lw=0.9)
    a2.axhline(-180, color="black", lw=0.9)
    a2.axhline(-180 + REQ_MARGEM_FASE_MIN_DEG, color="#DC2626", ls="--", lw=1, label="MF mínima (45°)")
    a1.set_ylabel("|L(jω)| [dB]")
    a2.set_ylabel("∠L(jω) [°]")
    a2.set_xlabel("ω [rad/s]")
    a1.set_title("Fig. 14 — Bode de malha aberta compensada com PD (MG = ∞)")
    for a in (a1, a2):
        a.grid(True, which="both")
    a1.legend(fontsize=9)
    a2.legend(fontsize=8.5, loc="lower right")
    return _salvar(fig, "fig14_bode_PD.png")


def fig15_torque(sims_id: dict, sims_re: dict) -> Path:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.6, 7.4), dpi=180, sharex=True)
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        s1, s2 = sims_id[rot], sims_re[rot]
        a1.plot(s1["t"], s1["tc_sol"], color=cor, ls="--", lw=1.2, label=f"{rot} ideal (t>0⁺)")
        a1.plot(s2["t"], s2["tc_apl"], color=cor, lw=2, label=f"{rot} aplicado (saturado)")
        a2.plot(s2["t"], s2["fd"], color=cor, lw=1.8, label=f"{rot} $F_d$")
        a2.plot(s2["t"], s2["ft"], color=cor, lw=1.8, ls="-.", label=f"{rot} $F_t$")
    for lim in (TORQUE_MAX_HOVER_NM, TORQUE_MIN_HOVER_NM):
        a1.axhline(lim, color="#DC2626", ls="--", lw=1)
    for lim in (EMPUXO_MOTOR_MIN_N, EMPUXO_MOTOR_MAX_N):
        a2.axhline(lim, color="#DC2626", ls="--", lw=1)
    a1.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a2.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a1.set_ylim(-11, 4)
    a1.set_ylabel(r"$T_c$ [N·m]")
    a2.set_ylabel("Empuxo por motor [N]")
    a2.set_xlabel("Tempo [s]")
    a1.set_xlim(0, 1.2)
    a1.set_title("Fig. 15 — Torque de controle e empuxo dos motores com PD (zoom 0–1,2 s)")
    a1.grid(True)
    a2.grid(True)
    a1.legend(fontsize=8, ncol=2, loc="lower right")
    a2.legend(fontsize=8, ncol=3, loc="upper right")
    return _salvar(fig, "fig15_torque_empuxo_PD.png")


def fig16_perturbacao(sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.4), dpi=180)
    ax.axhspan(THETA_REF_DEG - REQ_ERRO_REGIME_MAX_DEG, THETA_REF_DEG + REQ_ERRO_REGIME_MAX_DEG,
               color="#22C55E", alpha=0.14, label=r"Tolerância $|e|\leq0{,}5^\circ$")
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2)
    ax.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls="--", lw=1, label="Perturbação +0,05 N·m")
    for (kp, kd, rot), cor in zip(GANHOS_PD, CORES_PD):
        s = sims_re[rot]
        e = analise_analitica(kp, kd)["e_pert_deg"]
        ax.plot(s["t"], s["theta_deg"], color=cor, lw=2, label=f"{rot}: desvio final = {e:.3f}°")
    ax.set_xlim(3.5, 10)
    ax.set_ylim(9, 18.5)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 16 — Rejeição de perturbação com PD: erro $T_{pert}/K_P \neq 0$")
    ax.grid(True)
    ax.legend(fontsize=9)
    return _salvar(fig, "fig16_perturbacao_PD.png")


# ============================================================================
# Execução por item
# ============================================================================


def _r(x: Any, n: int = 4) -> Any:
    return None if x is None else round(float(x), n)


def main() -> None:
    print("=" * 78)
    print("TEORIA DE CONTROLE — TEMA 1 — ITENS 16 A 24 APLICADOS AO CONTROLADOR PD")
    print("=" * 78)
    print(f"Planta G(s) = {K_PLANTA:.0f}/s² | C(s) = K_P + K_D s")
    print("Malha fechada: T(s) = 40(K_D s + K_P) / (s² + 40 K_D s + 40 K_P)")
    print(f"Requisito de perturbação: e_pert = T_pert/K_P <= 0,5°  =>  K_P >= {KP_MIN_PERT:.3f} N·m/rad")
    print(f"Requisito de M_p <= 10% => zeta >= {ZETA_REQ:.4f}; t_s <= 2 s => sigma <= {SIGMA_REQ:.1f}")

    sims_id, sims_re, sims_re_sp = {}, {}, {}
    res: dict[str, Any] = {
        "metadados": {
            "planta": "G(s) = 40/s^2",
            "controlador": "C(s) = K_P + K_D s (ideal)",
            "malha_fechada": "T(s) = 40(K_D s + K_P)/(s^2 + 40 K_D s + 40 K_P)",
            "simulacao_realizavel": "derivada discreta do erro, dt = 1e-4 s, saturação |Tc| <= 2,943 N·m",
            "K_P_min_para_perturbacao": round(KP_MIN_PERT, 4),
        },
        "configuracoes": [],
    }
    for kp, kd, rot in GANHOS_PD:
        an = analise_analitica(kp, kd)
        sims_id[rot] = simular_ideal(kp, kd)
        sims_re[rot] = simular_realizavel(kp, kd)
        sims_re_sp[rot] = simular_realizavel(kp, kd, com_perturbacao=False)
        m_id = calcular_metricas_especificacao(sims_id[rot])
        m_re = calcular_metricas_especificacao(sims_re[rot])
        s = sims_re[rot]
        tsol_pos = float(np.max(np.abs(s["tc_sol"][1:])))
        ok_id = atende(m_id, an["mf"], an["e_pert_deg"])
        ok_re = atende(m_re, an["mf"], an["e_pert_deg"])
        print(f"\n--- {rot}: K_P = {kp}, K_D = {kd} ---")
        print(f"  Polos MF: {formatar_polos(an['polos'])} | wn = {an['wn']:.3f} rad/s | zeta = {an['zeta']:.3f} | zero = {an['zero']:.3f}")
        print(f"  Bode: w_cg = {an['w_cg']:.3f} rad/s | MF = {an['mf']:.2f}° | MG = inf")
        for nome, m in (("ideal", m_id), ("realizável", m_re)):
            print(f"  [{nome:10s}] t_r = {m['t_r_s']:.3f} s | t_s = {m['t_s_s']:.3f} s | M_p = {m['M_p_pct']:.2f}% | "
                  f"e_ss = {m['e_ss_deg']:.4f}° | e_fim(pert) = {m['e_fim_deg']:.4f}° | t_rec = {m['t_rec_s']}")
        print(f"  Impulso derivativo ideal em t=0: {kd * THETA_REF_RAD:.4f} N·m·s | Tc(0+) ideal = {an['tc_0plus_ideal']:.3f} N·m")
        print(f"  Realizável: |Tc_sol| em t=0 = {abs(s['tc_sol'][0]):.1f} N·m (chute) | max |Tc_sol| t>0 = {tsol_pos:.3f} N·m")
        print(f"  Empuxo por motor: [{s['fd'].min():.3f}; {s['fd'].max():.3f}] / [{s['ft'].min():.3f}; {s['ft'].max():.3f}] N")
        print(f"  Atende requisitos? ideal: {ok_id} | realizável: {ok_re}")

        res["configuracoes"].append({
            "id": f"PD_Kp{kp}_Kd{kd}",
            "controlador": "PD",
            "rotulo": f"{rot} (K_P = {kp}, K_D = {kd})",
            "ganhos": {"K_P": kp, "K_I": 0.0, "K_D": kd},
            "estabilidade": "estável",
            "polos_malha_fechada": formatar_polos(an["polos"]),
            "zero_malha_fechada": _r(an["zero"]),
            "wn_rad_s": _r(an["wn"]),
            "zeta": _r(an["zeta"]),
            "ideal": {k: _r(v) for k, v in m_id.items()},
            "realizavel": {k: _r(v) for k, v in m_re.items()},
            "t_r_s": _r(m_re["t_r_s"]),
            "t_s_s": _r(m_re["t_s_s"]),
            "M_p_pct": _r(m_re["M_p_pct"]),
            "e_ss_deg": _r(m_re["e_ss_deg"]),
            "e_pert_teorico_deg": _r(an["e_pert_deg"]),
            "margem_ganho_dB": "infinita",
            "margem_fase_deg": _r(an["mf"], 2),
            "omega_cg_rad_s": _r(an["w_cg"]),
            "impulso_derivativo_ideal_Nms": _r(kd * THETA_REF_RAD),
            "torque_ideal_0plus_Nm": _r(an["tc_0plus_ideal"]),
            "torque_max_solicitado_t_pos_Nm": _r(tsol_pos),
            "torque_max_aplicado_Nm": _r(np.max(np.abs(s["tc_apl"]))),
            "saturacao_ocorre": bool(np.any(s["saturado"])),
            "empuxo_motor_min_N": _r(min(s["fd"].min(), s["ft"].min())),
            "empuxo_motor_max_N": _r(max(s["fd"].max(), s["ft"].max())),
            "atende_requisitos_ideal": ok_id,
            "atende_requisitos": ok_re,
        })

    figs = [fig12_lgr_pd(), fig13_degrau(sims_id, sims_re_sp), fig14_bode(),
            fig15_torque(sims_id, sims_re), fig16_perturbacao(sims_re)]
    for f in figs:
        print(f"Figura salva: {f.relative_to(ROOT_DIR)}")
    with JSON_OUT.open("w", encoding="utf-8") as fp:
        json.dump(res, fp, ensure_ascii=False, indent=2)
    print(f"JSON salvo em: {JSON_OUT.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
```

### `teoria/itens_16_a_24_controlador_PID.py`

Seção 4 — controlador PID.

```python
"""Itens 16 a 24 aplicados ao controlador PID — Teoria de Controle (Tema 1: Drone Quadricóptero).

Planta (Seção 1): G(s) = 40/s^2, com I*theta'' = Tc_aplicado + T_pert.
Controlador ideal: C(s) = K_P + K_I/s + K_D s.

A equação característica de 3ª ordem é comparada com
    (s^2 + 2 ζ ω_n s + ω_n^2)(s + p) = 0
e os ganhos saem por igualdade de coeficientes (alocação de polos).

A simulação realizável usa derivada sobre a medida (-K_D * omega), saturação
|Tc| <= 2,943 N·m e anti-windup por clamping, como em simulador/modelo.py.
O impulso derivativo do degrau (derivada sobre o erro) é tratado à parte.

Gera fig17 a fig21 em relatorio/figuras/ e teoria/resultados_PID.json.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (  # noqa: E402
    EMPUXO_MOTOR_MAX_N,
    EMPUXO_MOTOR_MIN_N,
    INERCIA_PITCH,
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_MARGEM_FASE_MIN_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    REQ_TEMPO_ACOMODACAO_MAX_S,
    REQ_TEMPO_SUBIDA_MAX_S,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    THETA_REF_RAD,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
from teoria.itens_11_a_24_controladores_P_e_PI import (  # noqa: E402
    calcular_metricas_especificacao,
    empuxos_motores,
    formatar_polos,
)

FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = Path(__file__).resolve().parent / "resultados_PID.json"

K_PLANTA: float = 1.0 / INERCIA_PITCH  # 40

# (zeta, wn, p, rótulo). PID-3 é o projeto final para o simulador.
PROJETOS: list[tuple[float, float, float, str]] = [
    (0.7, 4.0, 1.0, "PID-1"),
    (2.4, 5.0, 8.0, "PID-2"),
    (2.4, 5.0, 12.0, "PID-3"),
]
CORES = ["#0EA5E9", "#D97706", "#059669"]


def ganhos_de_polos(zeta: float, wn: float, polo: float) -> tuple[float, float, float]:
    """Iguala s^3 + 40 Kd s^2 + 40 Kp s + 40 Ki a (s^2 + 2 ζ ωn s + ωn^2)(s + p)."""
    kd = (2.0 * zeta * wn + polo) / K_PLANTA
    kp = (wn**2 + 2.0 * zeta * wn * polo) / K_PLANTA
    ki = (wn**2 * polo) / K_PLANTA
    return kp, ki, kd


GANHOS_PID: list[tuple[float, float, float, str]] = [
    (*ganhos_de_polos(z, wn, p), rot) for z, wn, p, rot in PROJETOS
]


def analise_analitica(kp: float, ki: float, kd: float) -> dict[str, Any]:
    polos = np.roots([1.0, K_PLANTA * kd, K_PLANTA * kp, K_PLANTA * ki])
    zeros_erro = np.roots([kd, kp, ki])  # derivada sobre o erro
    zero_medida = -ki / kp  # derivada sobre a medida: numerador Kp s + Ki
    wpc = math.sqrt(ki / kd)
    l_pc = K_PLANTA * kp * kd / ki
    # Reduzir o ganho de malha abaixo deste fator torna o sistema instável (Routh).
    k_crit = ki / (K_PLANTA * kd * kp)
    mg_reducao_db = -20.0 * math.log10(k_crit)

    coef = [
        1.0,
        -(K_PLANTA * kd) ** 2,
        2.0 * (K_PLANTA**2) * kd * ki - (K_PLANTA * kp) ** 2,
        -(K_PLANTA * ki) ** 2,
    ]
    raizes = np.roots(coef)
    cruzamentos = []
    for raiz in raizes:
        if abs(raiz.imag) < 1e-6 and raiz.real > 0:
            w = math.sqrt(float(raiz.real))
            real = -K_PLANTA * kp / w**2
            imag = K_PLANTA * (ki - kd * w**2) / w**3
            fase = math.degrees(math.atan2(imag, real))
            if fase > 0:
                fase -= 360.0
            cruzamentos.append((w, 180.0 + fase))
    w_cg, mf = max(cruzamentos, key=lambda item: item[0])
    return {
        "polos": polos,
        "zeros_erro": zeros_erro,
        "zero_medida": zero_medida,
        "w_pc": wpc,
        "l_pc": l_pc,
        "mg_reducao_db": mg_reducao_db,
        "w_cg": w_cg,
        "mf": mf,
        "impulso_derivativo_Nms": kd * THETA_REF_RAD,
        "tc_inicial_medida_Nm": kp * THETA_REF_RAD,
    }


def simular(
    kp: float,
    ki: float,
    kd: float,
    saturar: bool,
    com_perturbacao: bool = True,
    chute_no_degrau: bool = False,
    dt: float = 1e-4,
) -> dict[str, np.ndarray]:
    """Integra a malha. O modo realizável replica simulador/modelo.py: chute só em t = 0."""
    n = int(round(TEMPO_TOTAL_S / dt)) + 1
    t = np.arange(n) * dt
    theta_hist = np.zeros(n)
    tc_sol = np.zeros(n)
    tc_apl = np.zeros(n)
    theta = omega = integ = 0.0
    for k in range(n):
        erro = THETA_REF_RAD - theta
        derivada = erro / dt if (chute_no_degrau and t[k] < 1e-9) else -omega
        u = kp * erro + ki * integ + kd * derivada
        if saturar:
            ua = float(np.clip(u, TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM))
            empurra = (u > TORQUE_MAX_HOVER_NM and erro > 0.0) or (u < TORQUE_MIN_HOVER_NM and erro < 0.0)
            if not empurra:
                integ += erro * dt
        else:
            ua = u
            integ += erro * dt
        tp = TORQUE_PERTURBACAO_NM if (com_perturbacao and t[k] >= TEMPO_PERTURBACAO_S) else 0.0
        theta_hist[k] = theta
        tc_sol[k] = u
        tc_apl[k] = ua
        omega += (ua + tp) / INERCIA_PITCH * dt
        theta += omega * dt
    fd, ft = empuxos_motores(tc_apl)
    return {
        "t": t,
        "theta_deg": np.degrees(theta_hist),
        "tc_sol": tc_sol,
        "tc_apl": tc_apl,
        "saturado": np.abs(tc_sol - tc_apl) > 1e-9,
        "fd": fd,
        "ft": ft,
    }


def atende(m: dict[str, Any], mf: float) -> bool:
    return (
        m["t_r_s"] is not None
        and m["t_r_s"] <= REQ_TEMPO_SUBIDA_MAX_S
        and m["t_s_s"] is not None
        and m["t_s_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
        and m["M_p_pct"] <= REQ_SOBRESSINAL_MAX_PCT
        and m["e_ss_deg"] <= REQ_ERRO_REGIME_MAX_DEG
        and m["t_rec_s"] is not None
        and m["t_rec_s"] <= REQ_TEMPO_ACOMODACAO_MAX_S
        and m["e_fim_deg"] <= REQ_ERRO_REGIME_MAX_DEG
        and mf >= REQ_MARGEM_FASE_MIN_DEG
    )


def _salvar(fig: plt.Figure, nome: str) -> Path:
    caminho = FIG_DIR / nome
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def fig17_lgr() -> Path:
    fig, ax = plt.subplots(figsize=(9.2, 5.8), dpi=180)
    ks = np.geomspace(0.03, 4.0, 240)
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        ramos_re: list[list[float]] = [[] for _ in range(3)]
        ramos_im: list[list[float]] = [[] for _ in range(3)]
        anteriores: np.ndarray | None = None
        for k in ks:
            polos = np.roots([1.0, k * K_PLANTA * kd, k * K_PLANTA * kp, k * K_PLANTA * ki])
            if anteriores is None:
                polos = polos[np.argsort(polos.real)]
            else:
                ordem = []
                restantes = list(polos)
                for anterior in anteriores:
                    indice = min(range(len(restantes)), key=lambda j: abs(restantes[j] - anterior))
                    ordem.append(restantes.pop(indice))
                polos = np.array(ordem)
            anteriores = polos
            for i, polo in enumerate(polos):
                ramos_re[i].append(float(polo.real))
                ramos_im[i].append(float(polo.imag))
        for i in range(3):
            ax.plot(
                ramos_re[i],
                ramos_im[i],
                linestyle="none",
                marker=".",
                color=cor,
                ms=2.4,
                label=rot if i == 0 else None,
            )
        fechados = analise_analitica(kp, ki, kd)["polos"]
        ax.plot(fechados.real, fechados.imag, "x", color=cor, ms=10, mew=2.4)
        zeros = np.roots([kd, kp, ki])
        ax.plot(zeros.real, zeros.imag, "o", mfc="white", mec=cor, ms=7, mew=1.6)
    ax.plot(0, 0, "x", color="black", ms=12, mew=2.4, label="Polo triplo de MA (s = 0)")
    ax.axhline(0, color="#334155", lw=0.8)
    ax.axvline(0, color="#334155", lw=0.8)
    ax.set_xlim(-40, 3)
    ax.set_ylim(-8, 8)
    ax.set_xlabel(r"Re$(s)$ [s$^{-1}$]")
    ax.set_ylabel(r"Im$(s)$ [rad/s]")
    ax.set_title(r"Fig. 17 — LGR do PID: $L(s)=40(K_D s^2+K_P s+K_I)/s^3$, ganho variando")
    ax.grid(True)
    ax.legend(loc="lower left", fontsize=8.5)
    return _salvar(fig, "fig17_lgr_controlador_PID.png")


def fig18_degrau(sims_id: dict, sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.6), dpi=180)
    ax.axhspan(THETA_REF_DEG * 0.98, THETA_REF_DEG * 1.02, color="#22C55E", alpha=0.15, label="Faixa de ±2%")
    ax.axhline(THETA_REF_DEG * 1.10, color="#DC2626", ls="--", lw=1, label=r"Limite $M_p = 10\%$")
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2, label=r"Referência $10^\circ$")
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        m = sims_id[rot]["t"] < TEMPO_PERTURBACAO_S
        ax.plot(sims_id[rot]["t"][m], sims_id[rot]["theta_deg"][m], color=cor, lw=1.3, ls="--", label=f"{rot} linear")
        m = sims_re[rot]["t"] < TEMPO_PERTURBACAO_S
        ax.plot(sims_re[rot]["t"][m], sims_re[rot]["theta_deg"][m], color=cor, lw=2.2, label=f"{rot} realizável")
    ax.set_xlim(0, 4)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 18 — Resposta ao degrau de $10^\circ$ com PID (antes da perturbação)")
    ax.grid(True)
    ax.legend(fontsize=8, loc="lower right", ncol=2)
    return _salvar(fig, "fig18_resposta_degrau_PID.png")


def fig19_bode() -> Path:
    w = np.logspace(-1, 2.5, 2000)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.2, 7.0), dpi=180, sharex=True)
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        real = -K_PLANTA * kp / w**2
        imag = K_PLANTA * (ki - kd * w**2) / w**3
        fase = np.degrees(np.arctan2(imag, real))
        fase = np.where(fase > 0, fase - 360.0, fase)
        an = analise_analitica(kp, ki, kd)
        a1.semilogx(w, 20 * np.log10(np.hypot(real, imag)), color=cor, lw=2, label=rot)
        a2.semilogx(w, fase, color=cor, lw=2, label=f"{rot}: MF = {an['mf']:.1f}°")
        a1.axvline(an["w_cg"], color=cor, ls=":", lw=1)
        a2.axvline(an["w_cg"], color=cor, ls=":", lw=1)
    a1.axhline(0, color="black", lw=0.9)
    a2.axhline(-180, color="black", lw=0.9)
    a2.axhline(-180 + REQ_MARGEM_FASE_MIN_DEG, color="#DC2626", ls="--", lw=1, label="MF mínima (45°)")
    a1.set_ylabel("|L(jω)| [dB]")
    a2.set_ylabel("∠L(jω) [°]")
    a2.set_xlabel("ω [rad/s]")
    a1.set_title("Fig. 19 — Bode de malha aberta compensada com PID")
    for eixo in (a1, a2):
        eixo.grid(True, which="both")
    a1.legend(fontsize=9)
    a2.legend(fontsize=8.5, loc="lower right")
    return _salvar(fig, "fig19_bode_PID.png")


def fig20_torque(sims_re: dict) -> Path:
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.6, 7.2), dpi=180, sharex=True)
    for (kp, ki, kd, rot), cor in zip(GANHOS_PID, CORES):
        s = sims_re[rot]
        a1.plot(s["t"], s["tc_apl"], color=cor, lw=2, label=rot)
        a2.plot(s["t"], s["fd"], color=cor, lw=1.8, label=f"{rot} $F_d$")
        a2.plot(s["t"], s["ft"], color=cor, lw=1.8, ls="-.", label=f"{rot} $F_t$")
    for lim in (TORQUE_MAX_HOVER_NM, TORQUE_MIN_HOVER_NM):
        a1.axhline(lim, color="#DC2626", ls="--", lw=1)
    for lim in (EMPUXO_MOTOR_MIN_N, EMPUXO_MOTOR_MAX_N):
        a2.axhline(lim, color="#DC2626", ls="--", lw=1)
    a1.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a2.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls=":", lw=1)
    a1.set_xlim(0, 6)
    a1.set_ylabel(r"$T_c$ aplicado [N·m]")
    a2.set_ylabel("Empuxo por motor [N]")
    a2.set_xlabel("Tempo [s]")
    a1.set_title("Fig. 20 — Torque de controle e empuxo dos motores com PID")
    a1.grid(True)
    a2.grid(True)
    a1.legend(fontsize=8.5, loc="upper right")
    a2.legend(fontsize=8, ncol=3, loc="upper right")
    return _salvar(fig, "fig20_torque_empuxo_PID.png")


def fig21_perturbacao(sims_re: dict) -> Path:
    fig, ax = plt.subplots(figsize=(9.6, 5.4), dpi=180)
    ax.axhspan(
        THETA_REF_DEG - REQ_ERRO_REGIME_MAX_DEG,
        THETA_REF_DEG + REQ_ERRO_REGIME_MAX_DEG,
        color="#22C55E",
        alpha=0.14,
        label=r"Tolerância $|e|\leq 0{,}5^\circ$",
    )
    ax.axhline(THETA_REF_DEG, color="black", ls=":", lw=1.2)
    ax.axvline(TEMPO_PERTURBACAO_S, color="#64748B", ls="--", lw=1, label="Perturbação +0,05 N·m")
    for (_kp, _ki, _kd, rot), cor in zip(GANHOS_PID, CORES):
        s = sims_re[rot]
        m = calcular_metricas_especificacao(s)
        rec = "não recupera" if m["t_rec_s"] is None else f"recupera em {m['t_rec_s']:.2f} s"
        ax.plot(s["t"], s["theta_deg"], color=cor, lw=2, label=f"{rot}: {rec}")
    ax.set_xlim(3.5, 10)
    ax.set_ylim(8.5, 14)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"$\theta(t)$ [°]")
    ax.set_title(r"Fig. 21 — Rejeição da perturbação com PID: erro final nulo")
    ax.grid(True)
    ax.legend(fontsize=9)
    return _salvar(fig, "fig21_perturbacao_PID.png")


def _r(x: Any, n: int = 4) -> Any:
    return None if x is None else round(float(x), n)


def main() -> None:
    print("=" * 78)
    print("TEORIA DE CONTROLE — TEMA 1 — ITENS 16 A 24 APLICADOS AO CONTROLADOR PID")
    print("=" * 78)
    sims_id: dict[str, dict[str, np.ndarray]] = {}
    sims_re: dict[str, dict[str, np.ndarray]] = {}
    res: dict[str, Any] = {
        "metadados": {
            "planta": "G(s) = 40/s^2",
            "controlador": "C(s) = K_P + K_I/s + K_D s",
            "malha_fechada": "den = s^3 + 40 K_D s^2 + 40 K_P s + 40 K_I",
            "alocacao": "(s^2 + 2 zeta wn s + wn^2)(s + p)",
            "simulacao_linear": "derivada na medida, sem saturação, dt = 1e-4 s",
            "simulacao_realizavel": "chute derivativo só em t = 0, anti-windup, |Tc| <= 2,943 N·m, dt = 1e-4 s",
            "projeto_final": "PID-3",
        },
        "configuracoes": [],
    }
    for zeta, wn, polo, rot in PROJETOS:
        kp, ki, kd = ganhos_de_polos(zeta, wn, polo)
        an = analise_analitica(kp, ki, kd)
        sims_id[rot] = simular(kp, ki, kd, saturar=False, chute_no_degrau=False)
        sims_re[rot] = simular(kp, ki, kd, saturar=True, chute_no_degrau=True)
        m_id = calcular_metricas_especificacao(sims_id[rot])
        m_re = calcular_metricas_especificacao(sims_re[rot])
        s = sims_re[rot]
        ok = atende(m_re, an["mf"])
        print(f"\n--- {rot}: zeta={zeta}, wn={wn}, p={polo} ---")
        print(f"  K_P = {kp:.4f} | K_I = {ki:.4f} | K_D = {kd:.4f}")
        print(f"  Polos MF: {formatar_polos(an['polos'])}")
        print(f"  Zeros (derivada no erro): {formatar_polos(an['zeros_erro'])} | zero na medida: {an['zero_medida']:.4f}")
        print(f"  Bode: w_cg = {an['w_cg']:.3f} rad/s | MF = {an['mf']:.2f}° | redução de ganho até instabilidade = {an['mg_reducao_db']:.2f} dB")
        for nome, m in (("linear", m_id), ("realizável", m_re)):
            print(
                f"  [{nome:10s}] t_r = {m['t_r_s']} | t_s = {m['t_s_s']} | M_p = {m['M_p_pct']:.2f}% | "
                f"e_ss = {m['e_ss_deg']:.4f}° | t_rec = {m['t_rec_s']} | e_fim = {m['e_fim_deg']:.4f}°"
            )
        depois = s["t"] > 1e-9
        print(f"  Tc inicial (medida) = {an['tc_inicial_medida_Nm']:.3f} N·m | impulso se derivada no erro = {an['impulso_derivativo_Nms']:.4f} N·m·s")
        print(
            f"  |Tc_sol|_max = {float(np.max(np.abs(s['tc_sol']))):.3f} N·m | "
            f"|Tc_apl|_max = {float(np.max(np.abs(s['tc_apl']))):.3f} N·m | "
            f"|Tc_apl|_max t>0 = {float(np.max(np.abs(s['tc_apl'][depois]))):.3f} N·m | "
            f"satura = {bool(np.any(s['saturado']))}"
        )
        print(f"  Empuxo [N]: Fd [{s['fd'].min():.3f}; {s['fd'].max():.3f}] Ft [{s['ft'].min():.3f}; {s['ft'].max():.3f}]")
        print(f"  Atende requisitos (realizável)? {ok}")
        res["configuracoes"].append({
            "id": f"PID_Kp{kp:.4g}_Ki{ki:.4g}_Kd{kd:.4g}",
            "controlador": "PID",
            "rotulo": rot,
            "projeto_polos": {"zeta": zeta, "wn_rad_s": wn, "polo_real": polo},
            "ganhos": {"K_P": round(kp, 4), "K_I": round(ki, 4), "K_D": round(kd, 4)},
            "ganhos_finais_simulador": rot == "PID-3",
            "estabilidade": "estável",
            "polos_malha_fechada": formatar_polos(an["polos"]),
            "zeros_derivada_no_erro": formatar_polos(an["zeros_erro"]),
            "zero_derivada_na_medida": _r(an["zero_medida"]),
            "linear": {k: _r(v) for k, v in m_id.items()},
            "realizavel": {k: _r(v) for k, v in m_re.items()},
            "t_r_s": _r(m_re["t_r_s"]),
            "t_s_s": _r(m_re["t_s_s"]),
            "M_p_pct": _r(m_re["M_p_pct"]),
            "e_ss_deg": _r(m_re["e_ss_deg"]),
            "t_rec_s": _r(m_re["t_rec_s"]),
            "e_fim_deg": _r(m_re["e_fim_deg"]),
            "margem_fase_deg": _r(an["mf"], 2),
            "omega_cg_rad_s": _r(an["w_cg"]),
            "margem_reducao_ganho_dB": _r(an["mg_reducao_db"], 2),
            "margem_aumento_ganho": "infinita",
            "impulso_derivativo_no_erro_Nms": _r(an["impulso_derivativo_Nms"]),
            "torque_inicial_derivada_na_medida_Nm": _r(an["tc_inicial_medida_Nm"]),
            "torque_max_solicitado_Nm": _r(np.max(np.abs(s["tc_sol"]))),
            "torque_max_aplicado_Nm": _r(np.max(np.abs(s["tc_apl"]))),
            "torque_max_aplicado_apos_degrau_Nm": _r(np.max(np.abs(s["tc_apl"][s["t"] > 1e-9]))),
            "saturacao_ocorre": bool(np.any(s["saturado"])),
            "empuxo_motor_min_N": _r(min(float(s["fd"].min()), float(s["ft"].min()))),
            "empuxo_motor_max_N": _r(max(float(s["fd"].max()), float(s["ft"].max()))),
            "atende_requisitos": ok,
        })

    figs = [
        fig17_lgr(),
        fig18_degrau(sims_id, sims_re),
        fig19_bode(),
        fig20_torque(sims_re),
        fig21_perturbacao(sims_re),
    ]
    for caminho in figs:
        print(f"Figura salva: {caminho.relative_to(ROOT_DIR)}")
    with JSON_OUT.open("w", encoding="utf-8") as arquivo:
        json.dump(res, arquivo, ensure_ascii=False, indent=2)
    print(f"JSON salvo em: {JSON_OUT.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
```

### `teoria/itens_25_a_28_comparacao_final.py`

Seção 5 — comparação final.

```python
"""Itens 25 a 28 — Comparação final dos controladores P, PI, PD e PID (Tema 1: Drone Quadricóptero).

Lê os resultados já exportados pelas seções anteriores:
    teoria/resultados_P_PI.json  (Itens 11-24, P e PI)
    teoria/resultados_PD.json    (Itens 16-24, PD)
    teoria/resultados_PID.json   (Itens 16-24, PID)

e simula novamente um representante de cada controlador **com o mesmo modelo
realizável** (o de `teoria/itens_16_a_24_controlador_PID.py`, que replica
`simulador/modelo.py`): derivada do erro com chute só em t = 0, saturação
|Tc| <= 2,943 N·m, anti-windup por clamping e perturbação de +0,05 N·m em t >= 4 s.

Saídas:
    relatorio/figuras/fig22_comparacao_respostas.png  (Item 26 — gráfico único)
    relatorio/figuras/fig23_comparacao_perturbacao.png (Item 27)
    teoria/resultados_comparacao.json                 (Item 25 — tabela)
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import matplotlib.pyplot as plt
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from simulador.parametros import (  # noqa: E402
    REQ_ERRO_REGIME_MAX_DEG,
    REQ_SOBRESSINAL_MAX_PCT,
    TEMPO_PERTURBACAO_S,
    TEMPO_TOTAL_S,
    THETA_REF_DEG,
    TORQUE_MAX_HOVER_NM,
    TORQUE_MIN_HOVER_NM,
    TORQUE_PERTURBACAO_NM,
)
from teoria.itens_11_a_24_controladores_P_e_PI import calcular_metricas_especificacao  # noqa: E402
from teoria.itens_16_a_24_controlador_PID import simular  # noqa: E402

TEORIA_DIR = Path(__file__).resolve().parent
FIG_DIR = ROOT_DIR / "relatorio" / "figuras"
FIG_DIR.mkdir(parents=True, exist_ok=True)
JSON_OUT = TEORIA_DIR / "resultados_comparacao.json"

# Representante de cada família: o melhor ajuste de cada seção.
# P e PI nunca atendem; escolhem-se os de maior ganho testado (mais "rápidos").
REPRESENTANTES: list[dict[str, Any]] = [
    {"rotulo": "P", "id": "P_K1.0", "arquivo": "resultados_P_PI.json", "cor": "#DC2626", "ls": ":"},
    {"rotulo": "PI", "id": "PI_Kp0.4_Ki0.2", "arquivo": "resultados_P_PI.json", "cor": "#7C3AED", "ls": "-."},
    {"rotulo": "PD", "id": "PD_Kp6.0_Kd1.2", "arquivo": "resultados_PD.json", "cor": "#D97706", "ls": "--"},
    {"rotulo": "PID", "id": "PID_Kp7.825_Ki7.5_Kd0.9", "arquivo": "resultados_PID.json", "cor": "#059669", "ls": "-"},
]

NA = "não se aplica"


def carregar_configuracoes() -> dict[str, dict[str, Any]]:
    todas: dict[str, dict[str, Any]] = {}
    for nome in ("resultados_P_PI.json", "resultados_PD.json", "resultados_PID.json"):
        with (TEORIA_DIR / nome).open(encoding="utf-8") as fp:
            for cfg in json.load(fp)["configuracoes"]:
                todas[cfg["id"]] = cfg
    return todas


def _num(x: Any) -> float | None:
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) else None


def linha_tabela(cfg: dict[str, Any]) -> dict[str, Any]:
    """Normaliza os campos dos três JSONs (cada seção usou nomes ligeiramente diferentes)."""
    g = cfg["ganhos"]
    torque = cfg.get("torque_max_aplicado_apos_degrau_Nm",
                     cfg.get("torque_max_solicitado_t_pos_Nm", cfg.get("torque_max_solicitado_total_Nm")))
    desvio = cfg.get("e_fim_deg", cfg.get("e_pert_teorico_deg"))
    mg = cfg.get("margem_aumento_ganho", cfg.get("margem_ganho_dB"))
    return {
        "id": cfg["id"],
        "controlador": cfg["controlador"],
        "rotulo": cfg["rotulo"],
        "K_P": g["K_P"],
        "K_I": g["K_I"],
        "K_D": g["K_D"],
        "estabilidade": cfg["estabilidade"],
        "t_r_s": cfg["t_r_s"],
        "t_s_s": cfg["t_s_s"],
        "M_p_pct": cfg["M_p_pct"],
        "e_ss_deg": cfg["e_ss_deg"],
        "desvio_pert_deg": desvio,
        "t_rec_s": cfg.get("t_rec_s"),
        "margem_ganho": mg,
        "margem_fase_deg": cfg["margem_fase_deg"],
        "torque_max_Nm": torque,
        "atende": bool(cfg["atende_requisitos"]),
    }


def simular_representante(cfg: dict[str, Any]) -> dict[str, np.ndarray]:
    g = cfg["ganhos"]
    return simular(g["K_P"], g["K_I"], g["K_D"], saturar=True, com_perturbacao=True, chute_no_degrau=True)


def fig22_comparacao(sims: dict[str, dict[str, np.ndarray]]) -> Path:
    fig, ax = plt.subplots(figsize=(10.4, 5.8), dpi=180)
    ax.axhspan(THETA_REF_DEG * 0.98, THETA_REF_DEG * 1.02, color="#22C55E", alpha=0.18, label="Faixa de ±2%")
    ax.axhline(THETA_REF_DEG, color="black", lw=1.3, label=r"Referência $\theta_{ref}=10^\circ$")
    ax.axhline(THETA_REF_DEG * (1 + REQ_SOBRESSINAL_MAX_PCT / 100), color="#64748B", ls="--", lw=1,
               label=r"Limite $M_p=10\%$ (11°)")
    ax.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.1, label="Perturbação +0,05 N·m (t = 4 s)")
    for rep in REPRESENTANTES:
        s = sims[rep["rotulo"]]
        fraco = rep["rotulo"] in ("P", "PI")
        ax.plot(s["t"], s["theta_deg"], color=rep["cor"], ls=rep["ls"], lw=1.3 if fraco else 2.6,
                alpha=0.55 if fraco else 1.0, label=rep["legenda"] + (" — instável" if rep["rotulo"] == "PI" else ""),
                zorder=2 if fraco else 4)
    ax.set_xlim(0, TEMPO_TOTAL_S)
    ax.set_ylim(-2, 24)
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel(r"Ângulo de pitch $\theta(t)$ [°]")
    ax.set_title(r"Fig. 22 — Comparação das respostas temporais: P × PI × PD × PID (degrau de $10^\circ$)",
                 fontweight="bold")
    ax.grid(True, ls=":", color="#CBD5E1")
    ax.legend(fontsize=8.6, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, framealpha=1)
    caminho = FIG_DIR / "fig22_comparacao_respostas.png"
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def fig23_perturbacao(sims: dict[str, dict[str, np.ndarray]]) -> Path:
    """Item 27: só PD e PID (P oscila ±10° e PI diverge; ver Fig. 22)."""
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10.4, 7.6), dpi=180, sharex=True)
    a1.axhspan(-REQ_ERRO_REGIME_MAX_DEG, REQ_ERRO_REGIME_MAX_DEG, color="#FDE68A", alpha=0.35,
               label=r"Desvio final permitido $|e|\leq0{,}5^\circ$")
    a1.axhspan(-0.02 * THETA_REF_DEG, 0.02 * THETA_REF_DEG, color="#22C55E", alpha=0.25,
               label=r"Faixa de recuperação $\pm2\%$ ($\pm0{,}2^\circ$)")
    a1.axhline(0, color="black", lw=1.1)
    a2.axhline(-TORQUE_PERTURBACAO_NM, color="black", ls=":", lw=1.2,
               label=r"$-T_{pert}=-0{,}05$ N·m (torque necessário em regime)")
    for a in (a1, a2):
        a.axvline(TEMPO_PERTURBACAO_S, color="#EA580C", ls="-.", lw=1.1)
        a.grid(True, ls=":", color="#CBD5E1")
    for rep in REPRESENTANTES:
        if rep["rotulo"] not in ("PD", "PID"):
            continue
        s = sims[rep["rotulo"]]
        a1.plot(s["t"], s["theta_deg"] - THETA_REF_DEG, color=rep["cor"], ls=rep["ls"], lw=2.4, label=rep["legenda"])
        a2.plot(s["t"], s["tc_apl"], color=rep["cor"], ls=rep["ls"], lw=2.2, label=rep["rotulo"])
    a1.set_xlim(3.5, TEMPO_TOTAL_S)
    a1.set_ylim(-0.3, 0.75)
    a2.set_ylim(-0.08, 0.03)
    a1.set_ylabel(r"Desvio $\theta(t)-\theta_{ref}$ [°]")
    a2.set_ylabel(r"$T_c$ aplicado [N·m]")
    a2.set_xlabel("Tempo [s]")
    a1.set_title("Fig. 23 — Rejeição da perturbação de +0,05 N·m em t = 4 s: PD × PID", fontweight="bold")
    a1.legend(fontsize=8.6, loc="upper right")
    a2.legend(fontsize=9, loc="upper right")
    caminho = FIG_DIR / "fig23_comparacao_perturbacao.png"
    fig.tight_layout()
    fig.savefig(caminho, bbox_inches="tight")
    plt.close(fig)
    return caminho


def main() -> None:
    configs = carregar_configuracoes()
    tabela = [linha_tabela(c) for c in configs.values()]

    print("=" * 78)
    print("ITEM 25 — TABELA COMPARATIVA (todas as configurações das Seções 2 a 4)")
    print("=" * 78)
    for lin in tabela:
        print(f"{lin['rotulo']:<28} t_r={lin['t_r_s']!s:<8} t_s={lin['t_s_s']!s:<8} Mp={lin['M_p_pct']!s:<8} "
              f"ess={lin['e_ss_deg']!s:<8} pert={lin['desvio_pert_deg']!s:<8} MF={lin['margem_fase_deg']!s:<7} "
              f"Tc={lin['torque_max_Nm']!s:<8} atende={lin['atende']}")

    print("\n" + "=" * 78)
    print("ITENS 26-27 — Simulação dos representantes no mesmo modelo realizável")
    print("=" * 78)
    sims: dict[str, dict[str, np.ndarray]] = {}
    resumo: list[dict[str, Any]] = []
    for rep in REPRESENTANTES:
        cfg = configs[rep["id"]]
        g = cfg["ganhos"]
        rep["legenda"] = f"{rep['rotulo']} ($K_P$={g['K_P']:g}, $K_I$={g['K_I']:g}, $K_D$={g['K_D']:g})"
        s = simular_representante(cfg)
        sims[rep["rotulo"]] = s
        m = calcular_metricas_especificacao(s)
        t, th = s["t"], s["theta_deg"]
        janela = t >= 9.0
        pos = t >= TEMPO_PERTURBACAO_S
        info = {
            "rotulo": rep["rotulo"],
            "id": rep["id"],
            "metricas_resimuladas": {k: (None if v is None else round(float(v), 4)) for k, v in m.items()},
            "theta_max_deg": round(float(np.max(np.abs(th))), 3),
            "pico_desvio_pos_pert_deg": round(float(np.max(np.abs(th[pos] - THETA_REF_DEG))), 4),
            "desvio_medio_9_10s_deg": round(float(np.mean(th[janela] - THETA_REF_DEG)), 4),
            "tc_medio_9_10s_Nm": round(float(np.mean(s["tc_apl"][janela])), 4),
            "satura_apos_t0": bool(np.any(s["saturado"][1:])),
        }
        resumo.append(info)
        print(f"{rep['rotulo']:>4}: |theta|max = {info['theta_max_deg']:8.3f}° | pico desvio pós-pert = "
              f"{info['pico_desvio_pos_pert_deg']:8.4f}° | desvio médio 9-10 s = {info['desvio_medio_9_10s_deg']:8.4f}° | "
              f"Tc médio 9-10 s = {info['tc_medio_9_10s_Nm']:+.4f} N·m | satura após t=0: {info['satura_apos_t0']}")
        print(f"      métricas: {info['metricas_resimuladas']}")

    for f in (fig22_comparacao(sims), fig23_perturbacao(sims)):
        print(f"Figura salva: {f.relative_to(ROOT_DIR)}")

    saida = {
        "metadados": {
            "fontes": ["teoria/resultados_P_PI.json", "teoria/resultados_PD.json", "teoria/resultados_PID.json"],
            "modelo_resimulacao": "teoria/itens_16_a_24_controlador_PID.simular (chute em t=0, saturação ±2,943 N·m, "
                                  "anti-windup por clamping, perturbação +0,05 N·m em t>=4 s)",
            "limites_torque_Nm": [TORQUE_MIN_HOVER_NM, TORQUE_MAX_HOVER_NM],
        },
        "tabela_item_25": tabela,
        "representantes_itens_26_27": resumo,
        "controlador_recomendado": "PID_Kp7.825_Ki7.5_Kd0.9",
    }
    with JSON_OUT.open("w", encoding="utf-8") as fp:
        json.dump(saida, fp, ensure_ascii=False, indent=2)
    print(f"JSON salvo em: {JSON_OUT.relative_to(ROOT_DIR)}")


if __name__ == "__main__":
    main()
```

### `simulador/parametros.py`

Parâmetros físicos, limites e requisitos (compartilhado).

```python
"""Parâmetros físicos, limites de saturação e requisitos do Tema 1 (Drone Quadricóptero).

Arquivo compartilhado entre os scripts de Teoria de Controle (`teoria/`)
e o simulador gráfico de Laboratório de Teoria de Controle (`simulador/`).
"""

import math

# 1. Parâmetros físicos da planta (Tema 1)
MASSA_KG: float = 1.50              # Massa total m [kg]
INERCIA_PITCH: float = 0.025        # Momento de inércia I [kg·m²]
GRAVIDADE: float = 9.81             # Aceleração gravitacional g [m/s²]
BRACO_MOTOR_M: float = 0.20         # Braço de alavanca longitudinal L [m]
NUM_MOTORES: int = 4                # 2 pares (dianteiro e traseiro)

# 2. Equilíbrio em voo estacionário (hover)
EMPUXO_TOTAL_HOVER_N: float = MASSA_KG * GRAVIDADE           # 14.715 N
EMPUXO_PAR_HOVER_N: float = EMPUXO_TOTAL_HOVER_N / 2.0       # 7.3575 N por par
EMPUXO_MOTOR_HOVER_N: float = EMPUXO_TOTAL_HOVER_N / 4.0     # 3.67875 N por motor

# 3. Limites de saturação dos motores e do torque de controle
EMPUXO_MOTOR_MIN_N: float = 0.0
EMPUXO_MOTOR_MAX_N: float = 8.0
EMPUXO_PAR_MIN_N: float = 0.0
EMPUXO_PAR_MAX_N: float = 16.0

# Limite simétrico de torque mantendo sustentação (Td + Tt = m*g = 14.715 N):
# O par que reduz empuxo atinge 0 N quando |Tc| = 2 * L * EMPUXO_PAR_HOVER_N = 2.943 N·m
TORQUE_MAX_HOVER_NM: float = 2.0 * BRACO_MOTOR_M * EMPUXO_PAR_HOVER_N  # +2.943 N·m
TORQUE_MIN_HOVER_NM: float = -TORQUE_MAX_HOVER_NM                      # -2.943 N·m

# Limite físico absoluto (um par em 16 N e outro em 0 N): ±3.20 N·m
TORQUE_MAX_ABS_NM: float = BRACO_MOTOR_M * EMPUXO_PAR_MAX_N            # +3.20 N·m
TORQUE_MIN_ABS_NM: float = -TORQUE_MAX_ABS_NM                          # -3.20 N·m

# 4. Cenário de simulação e perturbação
THETA_INICIAL_DEG: float = 0.0
THETA_REF_DEG: float = 10.0
THETA_REF_RAD: float = math.radians(THETA_REF_DEG)

TEMPO_TOTAL_S: float = 10.0
TEMPO_PERTURBACAO_S: float = 4.0
TORQUE_PERTURBACAO_NM: float = 0.05

# 5. Requisitos de desempenho (Item 16)
REQ_TEMPO_SUBIDA_MAX_S: float = 0.8
REQ_TEMPO_ACOMODACAO_MAX_S: float = 2.0
REQ_SOBRESSINAL_MAX_PCT: float = 10.0
REQ_ERRO_REGIME_MAX_DEG: float = 0.5
REQ_MARGEM_FASE_MIN_DEG: float = 45.0
```
