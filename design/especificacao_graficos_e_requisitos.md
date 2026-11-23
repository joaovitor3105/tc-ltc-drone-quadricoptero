# Especificação dos Gráficos Temporais e Retângulo de Requisitos (Design Congelado & Simulador)

**Referência:** Issue #2 — Entrega 1: Design Congelado (LTC) e Base Visual para a Issue #10 (`simulador/graficos.py`)  
**Responsável:** @JohnPss (Pessoa 2)  
**Consumidores diretos:** @hugnarok (Issue #3 — arte estática do Design Congelado), @BernardoSilvaAndrade (Issue #4 — revisão do Design Congelado / layout GUI) e @JohnPss (Issue #10 — gráficos animados em `matplotlib`)  
**Base física e constantes compartilhadas:** [`design/especificacao_variaveis_e_limites.md`](especificacao_variaveis_e_limites.md) e [`simulador/parametros.py`](../simulador/parametros.py)

> [!NOTE]
> Todos os valores numéricos exibidos nas curvas e no preview estático ([`preview_graficos_requisitos.png`](preview_graficos_requisitos.png)) foram obtidos com **ganhos PID ilustrativos** ($K_P = 8{,}00$, $K_I = 8{,}00$, $K_D = 0{,}90$, derivada sobre a medida) apenas para validação visual do Design Congelado. Os **ganhos finais do controlador virão da Issue #7** (@hugnarok).

---

## 1. Objetivo e Posição no Layout (Tela 16:9)

Este documento detalha, de forma unificada para a arte estática do **Design Congelado (Entrega 1)** e para a implementação animada da **Simulação Final (Entrega 2)**, o layout, escalas, elementos visuais, paleta de cores e regras matemáticas de avaliação dos dois gráficos temporais e do retângulo de requisitos exigidos pelas Seções 1.1, 2.1 e 2.2 do `LTC_Trabalho_Grafico.pdf`.

### Proposta de Layout Completo para a Imagem do Design Congelado (@hugnarok, Issue #3)

Abaixo está a proposta de distribuição em tela **16:9** (ex.: `1920 × 1080 px` ou `1600 × 900 px`), preservando o quadro de variáveis no **canto superior esquerdo** (requisito obrigatório 1 da Seção 1.1), a representação animada do drone com vento, a equação estática do controlador, os dois gráficos temporais empilhados com o mesmo eixo de tempo e o retângulo de requisitos à direita:

```text
+-----------------------------------------------------------------------+------------------------------+
|  [QUADRO DE VARIÁVEIS — CANTO SUP. ESQ.]                              |   EQUAÇÃO DO CONTROLADOR     |
|  +-------------------------------+                                    |   (Estática — Seção 1.1.3)   |
|  | t      =  4.20 s              |        ANIMAÇÃO DO DRONE           |                              |
|  | theta  =  9.85 ° (ref: 10.0°) |       + PERTURBAÇÃO (VENTO)        |               K_I            |
|  | omega  = -0.42 °/s            |                                    |  C(s) = K_P + --- + K_D s    |
|  | Tc     =  0.18 N·m (±2.94)    |      ~ ~   ___[DRONE]___  10°      |                s             |
|  | Fd     =  3.90 N (0..8 N)     |    ~ folhas   /  0°  \  - - -      |                              |
|  | Ft     =  3.45 N (0..8 N)     |   (t >= 4 s) /        \            |  Planta: G(s) = 40 / s²      |
|  | T_pert =  0.05 N·m (t >= 4 s) |                                    |  (valores finais: Issue #7)  |
|  +-------------------------------+                                    |                              |
+-----------------------------------------------------------------------+------------------------------+
|  GRÁFICO 1 — Variável Controlada: Ângulo de Pitch θ(t) [°]            |  RETÂNGULO DE REQUISITOS     |
|   14° |                  : : : : : : : : : : : : : (Perturbação)      |  (Avaliação PASS / FAIL)     |
|   10° |-----/‾‾‾‾‾\_____^__________________________ Ref 10° / ±2%     |                              |
|    0° |____/            | t = 4 s                                     |  1. Tempo de subida   [PASS] |
|   -2° +-----------------+--------------------------+                  |  2. Tempo acomodação  [PASS] |
+-------+---------------------------------------------------------------+  3. Máx. sobressinal  [PASS] |
|  GRÁFICO 2 — Variável Manipulada: Torque de Controle Tc(t) [N·m]      |  4. Erro regime perm. [PASS] |
| +3.5  |  - - - - - - - - - - - - - - - - - - - - - Saturação +2,943   |  5. Recuperação vent. [PASS] |
|  0.0  | |\_______________\_________________________ Tc apl. / sol.    |                              |
| -3.5  |  - - - - - - - - - - - - - - - - - - - - - Saturação -2,943   |  [✔ TODOS ATENDIDOS (5/5)]   |
|       0   1   2   3   4   5   6   7   8   9  10   Tempo t [s]         |  Estados: PASS | FAIL | AGU. |
+-----------------------------------------------------------------------+------------------------------+
|<-------------------------- ~66% da largura -------------------------->|<------ ~34% da largura ----->|
```

**Proporções recomendadas (16:9):**
- **Faixa superior (~38% da altura):** à esquerda (~66% da largura), palco de animação do drone + perturbação com o **Quadro de Variáveis** fixado no canto superior esquerdo (em cartão limpo semitransparente, como no simulador do carro da Figura 1 do PDF); à direita (~34% da largura), caixa estática da equação $C(s) = K_P + \frac{K_I}{s} + K_D s$.
- **Faixa inferior (~62% da altura):** exatamente o bloco validado em [`preview_graficos_requisitos.png`](preview_graficos_requisitos.png) — Gráfico 1 e Gráfico 2 empilhados com o mesmo eixo $t \in [0,\; 10]\text{ s}$ à esquerda (~66% da largura) e o **Retângulo de Requisitos (PASS/FAIL)** ocupando a coluna direita (~34% da largura).

### Preview Visual de Referência

![Preview dos gráficos temporais e retângulo de requisitos](preview_graficos_requisitos.png)

*(Figura gerada automaticamente por [`design/gerar_preview_graficos.py`](gerar_preview_graficos.py) com constantes de [`simulador/parametros.py`](../simulador/parametros.py).)*

---

## 2. Gráfico 1 — Variável Controlada $\theta(t)$

### 2.1 Títulos, Rótulos e Escalas Fixas

| Propriedade | Especificação Exata |
| :--- | :--- |
| **Título** | `Gráfico 1 — Variável Controlada: Ângulo de Pitch θ(t)` (alinhado à esquerda) |
| **Rótulo do eixo X** | `Tempo t [s]` *(compartilhado com o Gráfico 2; números do eixo X exibidos apenas no Gráfico 2 para evitar repetição visual, mantendo os ticks alinhados)* |
| **Faixa do eixo X** | Fixa: $[0{,}0;\; 10{,}0]\text{ s}$, ticks principais a cada $1\text{ s}$ (`0, 1, 2, ..., 10`) |
| **Rótulo do eixo Y** | `Ângulo de Pitch θ [°]` *(equivalente a `graus`, usando o símbolo `°` para maior limpeza em projeção)* |
| **Faixa do eixo Y** | Fixa: $[-2{,}0;\; 14{,}0]^\circ$, ticks principais a cada $2^\circ$ (`-2, 0, 2, 4, 6, 8, 10, 12, 14`) |
| **Grade** | Pontilhada (`:`), cor `#CBD5E1`, espessura `0,9 pt`, `alpha = 0,80` |
| **Legenda** | Canto inferior direito (`lower right`), fundo branco `#FFFFFF` (`alpha = 0,95`), borda `#CBD5E1` — região naturalmente vazia após o transitório inicial ($t > 1\text{ s}$, $\theta \approx 10^\circ$) |

**Justificativa da escala vertical $[-2^\circ;\; 14^\circ]$:**
Embora o texto inicial da Issue #2 citasse $0^\circ$ a $15^\circ$, adotou-se $[-2^\circ;\; 14^\circ]$ em conformidade com o rascunho de [`especificacao_variaveis_e_limites.md`](especificacao_variaveis_e_limites.md):
1. A margem inferior de $2^\circ$ evita que o ponto inicial $(0\text{ s},\; 0^\circ)$ fique colado à moldura do eixo e acomoda eventual sub-sinal sem cortar a curva.
2. O teto em $14^\circ$ mostra com folga a referência ($10^\circ$), o limite de sobressinal ($11^\circ$) e eventuais picos didáticos de controladores mal-sintonizados (até $+40\%$ de sobressinal), mantendo boa resolução visual para a faixa estreita de $\pm 2\%$ ($[9{,}8^\circ;\; 10{,}2^\circ]$) e para o desvio causado pela perturbação em $t = 4\text{ s}$.
3. Manter os limites fixos durante toda a simulação evita reescalonamentos bruscos e permite *blitting* eficiente na animação (#10).

### 2.2 Elementos Visuais Obrigatórios

| Elemento | Estilo Visual | Função Didática |
| :--- | :--- | :--- |
| **Curva $\theta(t)$** | Linha sólida `-`, azul royal `#2563EB`, espessura `2,4 pt` | Trajetória da variável controlada ao longo de $0\text{–}10\text{ s}$ |
| **Referência $\theta_{\text{ref}} = 10{,}0^\circ$** | Linha horizontal tracejada `--`, grafite `#111827`, `1,4 pt` | Degrau alvo da manobra ($0^\circ \to 10^\circ$ em $t = 0$) |
| **Faixa de acomodação $\pm 2\%$** | Faixa horizontal sombreada verde `#22C55E` (`alpha = 0,18`) em $[9{,}8^\circ;\; 10{,}2^\circ]$ | Referência visual imediata para o tempo de acomodação $t_s$ e recuperação da perturbação |
| **Limite de sobressinal ($+10\%$)** | Linha horizontal pontilhada `:`, âmbar `#D97706`, `1,5 pt` em $11{,}0^\circ$ | Teto admissível de pico ($M_p \le 10\%$) sem competir com a linha de referência |
| **Marcas de 10% e 90%** | Segmentos pontilhados curtos `#64748B` (`1,0 pt`, `alpha = 0,75`) em $1{,}0^\circ$ e $9{,}0^\circ$ no trecho inicial ($t \in [0;\; 0{,}85]\text{ s}$) com rótulos discretos `10% (1°)` e `90% (9°)` + círculos vazados nos cruzamentos $(t_{10}, 1^\circ)$ e $(t_{90}, 9^\circ)$ | Permite leitura visual direta do tempo de subida $t_r = t_{90} - t_{10}$ sem poluir o resto do gráfico |
| **Entrada da perturbação ($t = 4\text{ s}$)** | Linha vertical traço-ponto `-.`, laranja `#EA580C`, `1,5 pt` em $t = 4{,}0\text{ s}$ + região sombreada em $[4;\; 10]\text{ s}$ (`#FB923C`, `alpha = 0,09`) + rótulo no topo `Perturbação: +0,05 N·m (t ≥ 4 s)` | Identifica o intervalo exato de atuação do vento externo |
| **Marcador de ponto atual** *(versão animada #10)* | Círculo preenchido (`o`, tamanho `52 pt²`), azul `#2563EB` com borda branca `#FFFFFF` (`1,5 pt`), em $(t_k,\; \theta(t_k))$ | Sincroniza o olhar do espectador entre o instante da animação do drone e a posição exata no gráfico |

> **Convenção oficial de sinal da perturbação:** em conformidade com as Seções 1 e 2 do relatório técnico (`relatorio/secao_1_a_10_modelagem_e_malha_fechada_P.md` e `relatorio/secao_11_a_24_LGR_e_controladores_P_PI.md`), adota-se a dinâmica com perturbação aditiva $I\ddot{\theta}(t) = T_{c,\text{aplicado}}(t) + T_{\text{pert}}(t)$, com $T_{\text{pert}}(t) = +0{,}05\text{ N}\cdot\text{m}$ para $t \ge 4\text{ s}$. Assim, a entrada do vento em $t = 4\text{ s}$ provoca um breve desvio positivo de $\theta(t)$ acima de $10^\circ$ ($+0{,}33^\circ$ no preview ilustrativo) e exige esforço compensatório em regime $T_c \to -0{,}05\text{ N}\cdot\text{m}$ para cancelar a perturbação e restaurar $\theta = 10^\circ$.

---

## 3. Gráfico 2 — Variável Manipulada $T_c(t)$

### 3.1 Títulos, Rótulos e Escalas Fixas

| Propriedade | Especificação Exata |
| :--- | :--- |
| **Título** | `Gráfico 2 — Variável Manipulada: Torque de Controle Tc(t)` (alinhado à esquerda) |
| **Rótulo do eixo X** | `Tempo t [s]` (faixa fixa $[0{,}0;\; 10{,}0]\text{ s}$, ticks `0..10`, alinhado verticalmente ao Gráfico 1) |
| **Rótulo do eixo Y** | `Torque de Controle Tc [N·m]` |
| **Faixa do eixo Y** | Fixa: $[-3{,}5;\; +3{,}5]\text{ N}\cdot\text{m}$, ticks principais `[-3, -2, -1, 0, 1, 2, 3]` |
| **Grade e linha zero** | Grade pontilhada `#CBD5E1` (`0,9 pt`, `alpha = 0,80`) + linha horizontal de referência zero `#94A3B8` (`0,9 pt`) |
| **Legenda** | Canto inferior esquerdo (`lower left`, 2 colunas), fundo branco `#FFFFFF` (`alpha = 0,95`), borda `#CBD5E1` |

**Justificativa da escala vertical fixa $[-3{,}5;\; +3{,}5]\text{ N}\cdot\text{m}$:**
1. Os limites físicos de saturação mantendo o voo estacionário ($T_d + T_t = mg = 14{,}715\text{ N}$ e $F_i \in [0,\; 8]\text{ N}$ por motor) valem exatamente $\pm 2{,}943\text{ N}\cdot\text{m}$ (`TORQUE_MAX_HOVER_NM` e `TORQUE_MIN_HOVER_NM` em `simulador/parametros.py`).
2. Fixar o eixo Y em $\pm 3{,}5\text{ N}\cdot\text{m}$ garante que **ambas as linhas de saturação apareçam sempre visíveis** desde o instante inicial, atendendo diretamente ao requisito 4 da Seção 1.1 do PDF.
3. A folga de $\approx 0{,}56\text{ N}\cdot\text{m}$ além de $\pm 2{,}943\text{ N}\cdot\text{m}$ permite visualizar claramente a zona proibida sombreada e o excesso da curva pontilhada do **torque solicitado** ($T_{c,\text{sol}}$) sempre que o controlador pedir mais torque do que os motores podem entregar.

### 3.2 Elementos Visuais Obrigatórios

| Elemento | Estilo Visual | Função Didática |
| :--- | :--- | :--- |
| **Linhas de saturação ($\pm 2{,}943\text{ N}\cdot\text{m}$)** | Horizontais tracejadas `--`, vermelho `#DC2626`, `1,6 pt`, com rótulos diretos `Saturação superior (+2,943 N·m)` e `Saturação inferior (−2,943 N·m)` | Limite físico do atuador em voo estacionário |
| **Regiões além do limite** | Sombreado vermelho suave `#EF4444` (`alpha = 0,14`) em $[+2{,}943;\; +3{,}5]$ e $[-3{,}5;\; -2{,}943]\text{ N}\cdot\text{m}$ | Evidencia a zona fisicamente inalcançável pelo atuador |
| **Torque aplicado $T_{c,\text{aplicado}}(t)$** | Linha sólida `-`, azul-petróleo (teal) `#0F766E`, espessura `2,3 pt` | Esforço de controle efetivamente entregue aos motores (após saturação) |
| **Torque solicitado $T_{c,\text{solicitado}}(t)$** | Linha pontilhada `:`, roxo `#7C3AED`, espessura `1,9 pt`, `alpha = 0,90` | Comando calculado pelo controlador antes do saturador; coincide com a curva sólida fora da saturação e se destaca acima/abaixo de $\pm 2{,}943\text{ N}\cdot\text{m}$ quando satura |
| **Trechos saturados destacados** | Sobreposição de traço espesso vermelho `#DC2626` (`3,2 pt`) sobre $T_{c,\text{aplicado}}(t)$ nos instantes com `saturado == True` (e aviso visual `SATURAÇÃO ATIVA` na versão animada) | Chama atenção imediata do avaliador durante a demonstração de saturação |
| **Indicação da perturbação ($+0{,}05\text{ N}\cdot\text{m}$)** | Linha vertical `-.` em $t = 4\text{ s}$ + região sombreada laranja $[4;\; 10]\text{ s}$ + **degrau fino tracejado** (`#EA580C`, `--`, `1,3 pt`) em $T_{\text{pert}}(t) = +0{,}05\text{ N}\cdot\text{m}$ + anotação com seta `Regime c/ vento: Tc → −0,05 N·m` | **Decisão justificada:** evita um segundo eixo Y (que confundiria a leitura da escala de saturação), mas conecta visualmente a perturbação de $+0{,}05\text{ N}\cdot\text{m}$ ao valor permanente de $T_c = -0{,}05\text{ N}\cdot\text{m}$ necessário para cancelar o vento |
| **Marcador de ponto atual** *(versão animada #10)* | Círculo preenchido (`o`, tamanho `52 pt²`), `#0F766E` com borda branca `#FFFFFF` (`1,5 pt`) em $(t_k,\; T_{c,\text{aplicado}}(t_k))$ | Acompanha o instante atual sincronizado com o Gráfico 1 |

### 3.3 Cenário Nominal vs. Modo Demonstração de Saturação (Seção 2.2 / Issue #9)

Na manobra nominal ($0^\circ \to 10^\circ$) com um controlador PID bem sintonizado e derivada sobre a medida, o torque exigido permanece bem abaixo do teto de $\pm 2{,}943\text{ N}\cdot\text{m}$ (no preview ilustrativo, o pico é de $+1{,}40\text{ N}\cdot\text{m}$, cerca de $47{,}6\%$ da capacidade). Isso é fisicamente desejável em operação normal, mas a **Seção 2.2 do PDF** exige explicitamente na apresentação final:

> *"O simulador deve implementar a saturação da variável manipulada e sua atuação deve ser demonstrada."*

Portanto:
- **No cenário nominal (padrão):** o Gráfico 2 exibe $T_{c,\text{aplicado}}$ e $T_{c,\text{solicitado}}$ sobrepostos dentro da faixa segura, com os limites de $\pm 2{,}943\text{ N}\cdot\text{m}$ sempre visíveis.
- **No "Modo Demonstração de Saturação" (a implementar no backend — Issue #9, @joaovitor3105):** o simulador deverá oferecer um botão/atalho que acione um cenário de teste de saturação (por exemplo, degrau amplo $0^\circ \to 35^\circ$, ganho $K_P$ elevado ou rajada intensa), fazendo $T_{c,\text{solicitado}}$ ultrapassar $\pm 2{,}943\text{ N}\cdot\text{m}$ enquanto $T_{c,\text{aplicado}}$ fica grampeado em vermelho na linha tracejada. O módulo `simulador/graficos.py` (#10) já estará preparado para destacar automaticamente qualquer instante em que `saturado == True`.

---

## 4. Retângulo de Requisitos (PASS / FAIL)

### 4.1 Layout e Texto Exato das 5 Linhas

O retângulo fica posicionado na coluna direita, ao lado dos dois gráficos, dentro de um cartão branco com cabeçalho escuro (`REQUISITOS DE DESEMPENHO` / `Avaliação Automática (PASS / FAIL)`). Cada critério da Seção 2.2 do PDF ocupa um bloco limpo com **nome**, **limite especificado**, **valor medido** e **badge de status**:

| # | Critério (texto exato) | Limite exibido | Valor medido *(preview ilustrativo)* | Status *(preview)* |
| :-: | :--- | :--- | :--- | :---: |
| 1 | `1. Tempo de subida (10–90%)` | `Limite: ≤ 0,80 s` | `Medido: 0,16 s` | `✔ PASS` |
| 2 | `2. Tempo de acomodação (±2%)` | `Limite: ≤ 2,00 s` | `Medido: 1,85 s` | `✔ PASS` |
| 3 | `3. Máximo sobressinal` | `Limite: ≤ 10,0 %` | `Medido: 8,9 %` | `✔ PASS` |
| 4 | `4. Erro em regime permanente` | `Limite: ≤ 0,50 °` | `Medido: 0,02 °` | `✔ PASS` |
| 5 | `5. Recuperação (pert. t ≥ 4 s)` | `Limite: ≤ 2,00 s (e_f ≤ 0,50°)` | `Medido: 0,79 s (e_f = 0,00°)` | `✔ PASS` |

Abaixo das 5 linhas há:
1. **Banner de veredito geral:** `✔ TODOS OS REQUISITOS ATENDIDOS (5/5)` (verde) ou `✘ REQUISITOS PENDENTES (k/5)` (vermelho) / `… AVALIANDO SIMULAÇÃO` (cinza durante a execução).
2. **Legenda dos 3 estados visuais** (`✔ PASS`, `✘ FAIL`, `… AGUARD.`).
3. **Rodapé técnico:** margem de fase ($76{,}3^\circ \ge 45^\circ$), pico de $|T_c|$ e aviso explícito de que os ganhos do preview são ilustrativos.

### 4.2 Estados Visuais dos Badges

| Estado | Texto no Badge | Cor de Fundo | Cor do Texto | Cor da Borda | Significado |
| :--- | :---: | :---: | :---: | :---: | :--- |
| **Aprovado** | `✔ PASS` | `#DCFCE7` | `#15803D` | `#16A34A` | Critério avaliado e dentro do limite |
| **Reprovado** | `✘ FAIL` | `#FEE2E2` | `#B91C1C` | `#DC2626` | Critério violado (ou não atingido ao fim da janela) |
| **Aguardando** | `… AGUARD.` | `#F1F5F9` | `#475569` | `#94A3B8` | Janela temporal ainda em andamento durante a animação |

*(Caso algum ambiente sem `DejaVu Sans` não renderize `✔`/`✘`, o fallback obrigatório é exibir `PASS` / `FAIL` / `AGUARD.` com as mesmas cores de caixa.)*

### 4.3 Definição Computacional Exata das Métricas (Pronta para Código — Issue #10)

Seja o vetor de tempo $t_k \in [0,\; 10]\text{ s}$, a saída angular em graus $\theta(t_k)$, a referência $\theta_{\text{ref}} = 10{,}0^\circ$, a faixa de acomodação de $\pm 2\%$ dada por:
$$\mathcal{B}_{2\%} = \big[\theta_{\text{ref}} - 0{,}02\,\theta_{\text{ref}},\; \theta_{\text{ref}} + 0{,}02\,\theta_{\text{ref}}\big] = [9{,}80^\circ;\; 10{,}20^\circ]$$
e o instante de entrada da perturbação $t_{\text{pert}} = 4{,}0\text{ s}$.

Todos os 4 critérios da resposta ao degrau são avaliados **exclusivamente na janela pré-perturbação** $J_{\text{degrau}} = \{t_k : 0 \le t_k < 4{,}0\text{ s}\}$:

1. **Tempo de subida ($t_r$):**
   $$t_{10} = \min\{t \in J_{\text{degrau}} : \theta(t) \ge 1{,}0^\circ\}, \qquad t_{90} = \min\{t \in J_{\text{degrau}} : \theta(t) \ge 9{,}0^\circ\}$$
   $$t_r = t_{90} - t_{10}$$
   *(com interpolação linear entre as amostras adjacentes ao cruzamento para eliminar erro de discretização).*  
   **Aprovação:** ambos $t_{10}$ e $t_{90}$ existem em $J_{\text{degrau}}$ **e** $t_r \le 0{,}80\text{ s}$.

2. **Tempo de acomodação ($t_s$):**
   $$t_s = \min\big\{t_k \in J_{\text{degrau}} : |\theta(t_j) - 10{,}0^\circ| \le 0{,}20^\circ \;\forall\, t_j \in J_{\text{degrau}},\; t_j \ge t_k\big\}$$
   *(primeiro instante amostrado garantidamente dentro de $[9{,}80^\circ;\; 10{,}20^\circ]$ após a última saída da faixa em $[0,\; 4)\text{ s}$ — isto é, $t_{\text{últ.\ fora} + 1}$, definição discreta conservadora alinhada a `simulador/modelo.py`; se a última amostra de $J_{\text{degrau}}$ ainda estiver fora da faixa, define-se $t_s = \text{None}$ → `FAIL`).*  
   **Aprovação:** $t_s$ definido **e** $t_s \le 2{,}00\text{ s}$.

3. **Máximo sobressinal ($M_p$):**
   $$M_p = \max\!\left(0,\; \frac{\max_{t \in J_{\text{degrau}}} \theta(t) - 10{,}0^\circ}{10{,}0^\circ}\right) \times 100\%$$
   **Aprovação:** $M_p \le 10{,}0\%$.

4. **Erro em regime permanente ($e_{ss}$):**
   $$e_{ss} = \frac{1}{|J_{ss}|} \sum_{t_k \in J_{ss}} \big|10{,}0^\circ - \theta(t_k)\big|, \qquad J_{ss} = \{t_k : 3{,}5\text{ s} \le t_k < 4{,}0\text{ s}\}$$
   **Aprovação:** $e_{ss} \le 0{,}50^\circ$.

5. **Recuperação da perturbação ($t_{\text{rec}}$ e $e_{\text{fim}}$) — critério objetivo proposto:**
   Na janela pós-perturbação $J_{\text{pert}} = \{t_k : 4{,}0\text{ s} \le t_k \le 10{,}0\text{ s}\}$, define-se:
   $$t_{\text{rec}} = \begin{cases} 0{,}0\text{ s}, & \text{se } |\theta(t_k) - 10{,}0^\circ| \le 0{,}20^\circ \;\forall t_k \in J_{\text{pert}} \\[4pt] \min\{t_k \in J_{\text{pert}} : |\theta(t_j) - 10{,}0^\circ| \le 0{,}20^\circ \;\forall t_j \ge t_k\} - 4{,}0\text{ s}, & \text{se } \theta(10\text{ s}) \in \mathcal{B}_{2\%} \\[4pt] \text{None}, & \text{caso contrário} \end{cases}$$
   $$e_{\text{fim}} = \big|10{,}0^\circ - \theta(10{,}0\text{ s})\big|$$
   *(alinhado à mesma definição discreta conservadora de `simulador/modelo.py`: primeiro instante após a última saída da faixa $\pm 2\%$ em que $\theta$ entra e permanece dentro de $[9{,}80^\circ;\; 10{,}20^\circ]$).*  
   **Aprovação:** $t_{\text{rec}}$ definido, $t_{\text{rec}} \le 2{,}00\text{ s}$ (ou seja, $\theta$ retorna e permanece na faixa $\pm 2\%$ até $t = 6{,}0\text{ s}$) **e** $e_{\text{fim}} \le 0{,}50^\circ$.  
   *Coerência com o enunciado:* a Seção 1.1 (item 5) pede explicitamente o *"tempo de recuperação após uma perturbação"*, e o critério de $\le 2{,}00\text{ s}$ na faixa de $\pm 2\%$ espelha exatamente o requisito de acomodação do degrau, somado à verificação de rejeição em regime ($e_{\text{fim}} \le 0{,}50^\circ$).

### 4.4 Transição de Estados Durante a Animação (Quando Sai de `AGUARD.`)

Para dar feedback vivo e honesto durante a apresentação em sala (sem exibir um falso `PASS` antes de a janela acabar):

| Critério | Permanece em `… AGUARD.` | Antecipa `✘ FAIL` (falha imediata) | Consolida `✔ PASS` / `✘ FAIL` |
| :--- | :--- | :--- | :--- |
| **1. Tempo de subida** | Enquanto $\theta$ não cruzou $9{,}0^\circ$ e $t < 4{,}0\text{ s}$ | Se $t_{10}$ já ocorreu e $t - t_{10} > 0{,}80\text{ s}$ antes de cruzar $9{,}0^\circ$ | Assim que $\theta$ cruza $9{,}0^\circ$ (ou em $t = 4{,}0\text{ s}$ se nunca cruzou → `FAIL`) |
| **2. Tempo de acomodação** | Enquanto $t < 4{,}0\text{ s}$ (e sem violação após $2{,}0\text{ s}$) | Se em qualquer $t \in (2{,}0;\; 4{,}0)\text{ s}$ ocorrer $|\theta(t) - 10^\circ| > 0{,}20^\circ$ | Em $t = 4{,}0\text{ s}$ (`PASS` se ficou em $\mathcal{B}_{2\%}$ para todo $t \in [2{,}0;\; 4{,}0)$) |
| **3. Máximo sobressinal** | Enquanto $t < 4{,}0\text{ s}$ e $\max \theta \le 11{,}0^\circ$ | No exato frame em que $\theta(t) > 11{,}0^\circ$ dentro de $[0,\; 4)\text{ s}$ | Em $t = 4{,}0\text{ s}$ (`PASS` se $M_p \le 10{,}0\%$) |
| **4. Erro em regime** | Enquanto $t < 4{,}0\text{ s}$ *(pode exibir média parcial a partir de $t = 3{,}5\text{ s}$ ainda em `AGUARD.`)* | — | Em $t = 4{,}0\text{ s}$ (após fechar a janela $[3{,}5;\; 4{,}0)\text{ s}$) |
| **5. Recuperação** | Durante $0 \le t < 10{,}0\text{ s}$ (e sem violação após $6{,}0\text{ s}$) | Se em qualquer $t > 6{,}0\text{ s}$ ocorrer $|\theta(t) - 10^\circ| > 0{,}20^\circ$ | Em $t = 10{,}0\text{ s}$ (`PASS` se $t_{\text{rec}} \le 2{,}00\text{ s}$ e $e_{\text{fim}} \le 0{,}50^\circ$) |

---

## 5. Paleta de Cores e Tipografia

Paleta escolhida para alto contraste em projetores de sala de aula (fundo claro, cores distinguíveis inclusive em daltonismo vermelho-verde pela combinação de matiz + estilo de traço):

### 5.1 Tabela de Cores e Traços

| Elemento | Cor (Hex) | Opacidade (`alpha`) | Estilo de Linha | Espessura (`lw`) |
| :--- | :---: | :---: | :---: | :---: |
| Fundo geral da janela / figura | `#F8FAFC` | `1,00` | — | — |
| Fundo dos gráficos e cartões | `#FFFFFF` | `1,00` | — | — |
| Bordas dos eixos e cartões | `#CBD5E1` / `#94A3B8` | `1,00` | Sólida `-` | `1,1–1,5 pt` |
| Grade dos gráficos | `#CBD5E1` | `0,80` | Pontilhada `:` | `0,9 pt` |
| Curva $\theta(t)$ (Gráfico 1) | `#2563EB` | `1,00` | Sólida `-` | `2,4 pt` |
| Referência $10{,}0^\circ$ | `#111827` | `1,00` | Tracejada `--` | `1,4 pt` |
| Faixa de acomodação $\pm 2\%$ | `#22C55E` | `0,18` | Preenchimento | — |
| Limite de sobressinal $11{,}0^\circ$ | `#D97706` | `1,00` | Pontilhada `:` | `1,5 pt` |
| Marcas $10\%$ e $90\%$ ($t_r$) | `#64748B` | `0,75` | Pontilhada `:` | `1,0 pt` |
| Linha vertical / degrau perturbação | `#EA580C` | `1,00` / `0,85` | Traço-ponto `-.` / `--` | `1,5 pt` / `1,3 pt` |
| Região sombreada perturbação ($4\text{–}10\text{ s}$) | `#FB923C` | `0,09` | Preenchimento | — |
| Curva $T_{c,\text{aplicado}}(t)$ (Gráfico 2) | `#0F766E` | `1,00` | Sólida `-` | `2,3 pt` |
| Curva $T_{c,\text{solicitado}}(t)$ (Gráfico 2) | `#7C3AED` | `0,90` | Pontilhada `:` | `1,9 pt` |
| Linhas de saturação $\pm 2{,}943\text{ N}\cdot\text{m}$ | `#DC2626` | `1,00` | Tracejada `--` | `1,6 pt` |
| Trecho saturado destacado | `#DC2626` | `1,00` | Sólida `-` | `3,2 pt` |
| Região além da saturação | `#EF4444` | `0,14` | Preenchimento | — |
| Badge `✔ PASS` (fundo / texto / borda) | `#DCFCE7` / `#15803D` / `#16A34A` | `1,00` | Sólida `-` | `1,4 pt` |
| Badge `✘ FAIL` (fundo / texto / borda) | `#FEE2E2` / `#B91C1C` / `#DC2626` | `1,00` | Sólida `-` | `1,4 pt` |
| Badge `… AGUARD.` (fundo / texto / borda) | `#F1F5F9` / `#475569` / `#94A3B8` | `1,00` | Sólida `-` | `1,4 pt` |

### 5.2 Tipografia (Legível em Projetor de Sala de Aula)

| Uso | Família Recomendada | Tamanho Mínimo | Peso | Cor |
| :--- | :--- | :---: | :---: | :---: |
| Título principal da tela / seção | `DejaVu Sans` (ou `Inter` / `Segoe UI`) | `13,5–16 pt` | Bold | `#0F172A` |
| Títulos dos Gráficos 1 e 2 e Cabeçalho do Retângulo | `DejaVu Sans` | `12–13 pt` | Bold | `#0F172A` / `#FFFFFF` |
| Rótulos dos eixos X e Y | `DejaVu Sans` | `12 pt` | Bold | `#0F172A` |
| Números dos ticks e linhas do Retângulo de Requisitos | `DejaVu Sans` / `DejaVu Sans Mono` (valores) | `10,5–12 pt` *(em 1080p escalar para $\ge 12\text{ pt}$)* | Regular / Bold | `#0F172A` / `#475569` |
| Legendas e anotações secundárias | `DejaVu Sans` | `9,5–11 pt` | Regular | `#334155` |

---

## 6. Notas para a Implementação Animada (Issue #10 — `simulador/graficos.py`)

### 6.1 Estratégia com `matplotlib` (`FuncAnimation` + Blitting)

Para manter taxa fluida ($\ge 30\text{ FPS}$) em sincronia com a animação do drone sem sobrecarregar a CPU:

1. **Artistas estáticos (criados uma única vez na inicialização do painel):**
   - Eixos com limites fixos (`xlim = (0, 10)`, `ylim_g1 = (-2, 14)`, `ylim_g2 = (-3.5, 3.5)`), títulos, rótulos e grades.
   - Gráfico 1: faixa $\pm 2\%$ (`axhspan`), linha de referência $10^\circ$, linha de sobressinal $11^\circ$, marcas $10\%/90\%$, linha vertical $t = 4\text{ s}$, região sombreada $4\text{–}10\text{ s}$ e rótulo da perturbação.
   - Gráfico 2: regiões sombreadas de saturação, linhas tracejadas em $\pm 2{,}943\text{ N}\cdot\text{m}$, linha zero, linha/região de perturbação e degrau de $T_{\text{pert}}(t)$.
   - Retângulo de requisitos: moldura externa, cabeçalho, caixas fixas das 5 linhas, nomes e limites.

2. **Artistas dinâmicos (atualizados a cada frame $k$ e retornados na lista do `blit=True`):**
   - Gráfico 1: `line_theta.set_data(t[:k+1], theta[:k+1])`, `dot_theta.set_offsets([[t[k], theta[k]]])`.
   - Gráfico 2: `line_tc_apl.set_data(...)`, `line_tc_sol.set_data(...)`, `line_tc_sat.set_data(t[:k+1], np.where(sat[:k+1], tc_apl[:k+1], np.nan))`, `dot_tc.set_offsets([[t[k], tc_apl[k]]])`.
   - Retângulo de requisitos: atualização via `text.set_text(...)` para os 5 valores medidos + `badge_patch.set_facecolor/set_edgecolor(...)` e `badge_text.set_text(...)` apenas quando houver mudança de estado (`AGUARD.` → `PASS`/`FAIL`), minimizando redesenhos.

3. **Importação de constantes:** todas as referências físicas e metas de desempenho devem ser importadas diretamente de `simulador.parametros` — nunca duplicadas em `simulador/graficos.py`.

### 6.2 Contrato de Dados Esperado do Backend e Adaptador Oficial (Issue #9 — @joaovitor3105)

O módulo `simulador/graficos.py` (`PainelGraficos`) aceita **tanto** o contrato original desta especificação (`EstadoSimulacao`, dicionário ou vetores NumPy) **quanto diretamente** os objetos `EstadoDrone` produzidos pelo backend real `simulador/modelo.py` (`SimuladorDrone.step()`, `sim.historico` e `simular_trajetoria_completa()`), através do adaptador explícito [`simulador/adaptador_backend.py`](../simulador/adaptador_backend.py).

#### Mapeamento Exato de Campos (`EstadoDrone` → Contrato 6.2)

| Campo no Backend (`EstadoDrone`, `simulador/modelo.py`) | Campo no Contrato 6.2 (`EstadoSimulacao`) | Tipo | Unidade | Descrição |
| :--- | :--- | :---: | :---: | :--- |
| `t` | `t` | `float` | $\text{s}$ | Tempo atual da simulação ($0 \le t \le 10$) |
| `theta_deg` | `theta` | `float` | $^\circ$ | Ângulo de pitch $\theta(t)$ em graus *(o backend também expõe `theta_rad`)* |
| `theta_ref_deg` | `theta_ref` | `float` | $^\circ$ | Referência angular $\theta_{\text{ref}}(t)$ ($10{,}0^\circ$ no nominal) |
| `tc_solicitado_nm` | `tc_solicitado` | `float` | $\text{N}\cdot\text{m}$ | Torque calculado pelo controlador antes da saturação |
| `tc_efetivo_nm` | `tc_aplicado` | `float` | $\text{N}\cdot\text{m}$ | Torque efetivamente aplicado após saturação em $\pm 2{,}943\text{ N}\cdot\text{m}$ |
| `saturado` | `saturado` | `bool` | — | `True` quando $|T_{c,\text{solicitado}} - T_{c,\text{efetivo}}| > 10^{-6}\text{ N}\cdot\text{m}$ |
| `torque_perturbacao_nm` | `t_pert` | `float` | $\text{N}\cdot\text{m}$ | Torque de perturbação ativo ($0{,}00$ para $t < 4\text{ s}$; $+0{,}05$ para $t \ge 4\text{ s}$, convenção $I\ddot{\theta} = T_c + T_{\text{pert}}$) |

*(Campos complementares expostos em `EstadoDrone` para a animação do drone e o quadro de variáveis no canto superior esquerdo: `omega_deg_s`, `alpha_deg_s2`, `erro_deg`, `empuxo_motor_diant_n`, `empuxo_motor_tras_n`, `empuxo_par_diant_n`, `empuxo_par_tras_n`, `vento_ativo`, `torque_min_nm`, `torque_max_nm` e o helper `como_dicionario_painel()`.)*

**Funções do adaptador (`simulador/adaptador_backend.py`) e métodos de entrada em `PainelGraficos`:**
- **Adaptador explícito (`simulador/adaptador_backend.py`):**
  - `estado_do_backend(estado_drone) -> EstadoSimulacao` — converte explicitamente um `EstadoDrone` (ou `dict` com nomes do backend) para o contrato 6.2;
  - `normalizar_estado(estado) -> EstadoSimulacao` — aceita tanto `EstadoDrone` quanto o contrato 6.2 (usada internamente por `PainelGraficos`);
  - `trajetoria_do_backend(estados) -> TrajetoriaPainel` — converte em lote `list[EstadoDrone]` (ex.: `sim.historico` ou `simular_trajetoria_completa()`) para vetores NumPy prontos para `FuncAnimation`.
- **Metadados do controlador (opcionais, informados uma vez na inicialização ou via `definir_metadados_controlador`):** `margem_fase_deg: float | None` (exibida no rodapé técnico do retângulo de requisitos) e `nota_rodape: str | None` (ex.: `"Backend: simulador/modelo.py (#9)"`). Para cenários de demonstração de saturação com resposta rápida bem amortecida, `PainelGraficos` também aceita `zoom_saturacao_s: float | None` (ex.: `0.08` para exibir um zoom animado de `0–80 ms` no Gráfico 2 evidenciando $T_{c,\text{sol}}$ vs. $T_{c,\text{apl}}$).
- **Métodos de atualização compatíveis com `FuncAnimation(..., blit=True)` (aceitam `EstadoDrone` diretamente):**
  - `atualizar(estado)` — recebe 1 amostra (`EstadoDrone` de `sim.step()` ou contrato 6.2), acumula no histórico e retorna a lista de artistas dinâmicos;
  - `atualizar_lote(estados)` ou `registrar_passo(estado)` + `renderizar()` — permite integrar vários subpassos por frame e renderizar uma única vez;
  - `definir_historico_backend(estados)` / `definir_trajetoria(traj, indice_fim)` / `definir_historico(...)` — atualizam diretamente a partir de `sim.historico`, `TrajetoriaPainel` ou fatias de vetores NumPy pré-simulados;
  - `limpar()` — reinicia o painel ao estado `AGUARD.` (pronto para `init_func` e botão de reinício).

---

## 7. Checklist da Issue #2

- [x] **Especificar Gráfico 1 (Variável Controlada):** Ângulo de Pitch $\theta(t)$ em graus (escala fixa $-2^\circ$ a $14^\circ$, justificada na Seção 2.1), linha horizontal de referência ($10^\circ$), faixa de acomodação ($\pm 2\%$), limite de sobressinal ($11^\circ$), marcas de $10\%/90\%$, marcação temporal de $t = 4\text{ s}$ e janela de $0$ a $10\text{ s}$ — **Seção 2** e [`preview_graficos_requisitos.png`](preview_graficos_requisitos.png).
- [x] **Especificar Gráfico 2 (Variável Manipulada):** Torque de controle $T_c(t)$ em $\text{N}\cdot\text{m}$ (escala fixa $\pm 3{,}5\text{ N}\cdot\text{m}$) com linhas tracejadas vermelhas e regiões sombreadas indicando os limites de **saturação** ($\pm 2{,}943\text{ N}\cdot\text{m}$), curvas de torque aplicado vs. solicitado, destaque de trechos saturados e nota sobre o modo de demonstração de saturação — **Seção 3** e [`preview_graficos_requisitos.png`](preview_graficos_requisitos.png).
- [x] **Especificar o texto/layout do retângulo de requisitos:** Tempo de subida ($\le 0{,}8\text{ s}$), Tempo de acomodação ($\le 2\text{ s}$), Sobressinal máximo ($\le 10\%$), Erro em regime permanente ($\le 0{,}5^\circ$) e Recuperação após perturbação ($t \ge 4\text{ s}$, critério objetivo $\le 2{,}00\text{ s}$ e $e_{\text{fim}} \le 0{,}50^\circ$), com estados `PASS`/`FAIL`/`AGUARD.` e fórmulas exatas prontas para código — **Seção 4** e [`preview_graficos_requisitos.png`](preview_graficos_requisitos.png).
- [x] **Passar especificação para @hugnarok montar a imagem final:** Proposta de wireframe completo 16:9 (**Seção 1**), paleta/tipografia exatas (**Seção 5**) e imagem de referência gerada por código ([`preview_graficos_requisitos.png`](preview_graficos_requisitos.png)).
