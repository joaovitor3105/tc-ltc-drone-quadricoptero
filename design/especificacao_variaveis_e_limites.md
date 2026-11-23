# Especificação de Variáveis de Interesse, Unidades e Limites Físicos (Design Congelado & Simulador)

**Referência:** Issue #1 — Entrega 1: Design Congelado (LTC) e Base da Modelagem (Tema 1: Drone Quadricóptero)
**Responsável:** @joaovitor3105 (Pessoa 1)

---

## 1. Parâmetros Físicos do Drone (Enunciado Tema 1)

| Grandeza | Símbolo | Valor | Unidade |
| :--- | :---: | :---: | :---: |
| Massa total do drone | $m$ | $1{,}50$ | $\text{kg}$ |
| Momento de inércia (eixo de pitch) | $I$ | $0{,}025$ | $\text{kg}\cdot\text{m}^2$ |
| Aceleração gravitacional | $g$ | $9{,}81$ | $\text{m/s}^2$ |
| Braço de alavanca longitudinal por motor | $L$ | $0{,}20$ | $\text{m}$ |
| Quantidade de motores | $N_m$ | $4$ ($2$ dianteiros + $2$ traseiros) | — |
| Faixa de empuxo de **cada motor** | $F_i$ | $[0{,}00,\; 8{,}00]$ | $\text{N}$ |
| Faixa de empuxo de **cada par** (2 motores) | $T_d,\; T_t$ | $[0{,}00,\; 16{,}00]$ | $\text{N}$ |
| Ângulo inicial / Referência da manobra | $\theta(0) \to \theta_{\text{ref}}$ | $0^\circ \to 10^\circ$ ($0{,}1745\text{ rad}$) | graus ($^\circ$) |
| Perturbação externa (vento/torque) | $T_{\text{pert}}(t)$ | $+0{,}05$ (para $4\text{ s} \le t \le 10\text{ s}$) | $\text{N}\cdot\text{m}$ |
| Tempo total de simulação | $t_{\text{sim}}$ | $10{,}0$ | $\text{s}$ |

---

## 2. Cálculo do Voo Estacionário e dos Limites de Saturação

### 2.1 Condição Inicial de Voo Estacionário ($\theta = 0^\circ$, $T_c = 0$)
Para sustentar o peso do drone em equilíbrio vertical:
$$T_{\text{total}} = T_d + T_t = m \cdot g = 1{,}5 \times 9{,}81 = 14{,}715\text{ N}$$

- **Empuxo nominal por par (dianteiro / traseiro):**
  $$T_{d,0} = T_{t,0} = \frac{14{,}715}{2} = 7{,}3575\text{ N}$$
- **Empuxo nominal por motor (cada um dos 4 motores):**
  $$F_{d,0} = F_{t,0} = \frac{14{,}715}{4} = 3{,}67875\text{ N}$$

### 2.2 Convenção de Sinais e Distribuição de Empuxo
Adotando $\theta > 0$ como inclinação longitudinal positiva (par dianteiro subindo em relação ao traseiro):
$$T_c(t) = L \cdot \big(T_d(t) - T_t(t)\big) = 0{,}20 \cdot \big(2 F_d(t) - 2 F_t(t)\big) = 0{,}40 \cdot \big(F_d(t) - F_t(t)\big)$$

Mantendo a condição de sustentação vertical do enunciado ($T_d + T_t = m g = 14{,}715\text{ N}$) com variação diferencial simétrica ($\Delta T / 2 = \frac{T_c}{2L}$):
- **Empuxo de cada par:**
  $$T_d(t) = 7{,}3575 + \frac{T_c(t)}{0{,}40} = 7{,}3575 + 2{,}5\,T_c(t)$$
  $$T_t(t) = 7{,}3575 - \frac{T_c(t)}{0{,}40} = 7{,}3575 - 2{,}5\,T_c(t)$$
- **Empuxo de cada motor individual:**
  $$F_d(t) = 3{,}67875 + 1{,}25\,T_c(t)$$
  $$F_t(t) = 3{,}67875 - 1{,}25\,T_c(t)$$

### 2.3 Limites de Saturação da Variável Manipulada ($T_c$)
1. **Limite mantendo sustentação constante ($T_d + T_t = 14{,}715\text{ N}$) e $0 \le F_i \le 8\text{ N}$:**
   - Para um motor não cair abaixo de $0\text{ N}$ ($3{,}67875 - 1{,}25\,|T_c| \ge 0$):
     $$|T_c| \le \frac{3{,}67875}{1{,}25} = 2{,}943\text{ N}\cdot\text{m}$$
   - Para um motor não ultrapassar $8\text{ N}$ ($3{,}67875 + 1{,}25\,|T_c| \le 8$):
     $$|T_c| \le \frac{8 - 3{,}67875}{1{,}25} = 3{,}457\text{ N}\cdot\text{m}$$
   - O limite mais restritivo ocorre quando o par que reduz empuxo atinge $0\text{ N}$ (e o par oposto atinge $14{,}715\text{ N}$, ou $7{,}3575\text{ N}$ por motor):
     $$\boxed{T_{c,\min} = -2{,}943\text{ N}\cdot\text{m}, \qquad T_{c,\max} = +2{,}943\text{ N}\cdot\text{m}}$$
2. **Limite físico absoluto saturando cada motor individualmente em $[0,\; 8]\text{ N}$:**
   - Caso um par opere no teto ($2 \times 8 = 16\text{ N}$) e o outro no piso ($0\text{ N}$):
     $$\boxed{T_{c,\text{abs}} = \pm L \cdot 16 = \pm 3{,}20\text{ N}\cdot\text{m}}$$

> **Recomendação para os gráficos (@JohnPss) e Design Congelado (@hugnarok):**
> - No gráfico da variável manipulada $T_c(t)$, desenhar as linhas horizontais tracejadas de saturação em **$\pm 2{,}943\text{ N}\cdot\text{m}$** (ou indicar a faixa $[-2{,}94,\; +2{,}94]\text{ N}\cdot\text{m}$ equivalente a $F_i \in [0,\; 8]\text{ N}$ em voo estacionário).

---

## 3. Variáveis de Interesse no Canto Superior Esquerdo (Layout da Interface)

De acordo com os itens **1.1 (requisito 1)** e **2.1** do `LTC_Trabalho_Grafico.pdf`, o quadro no **canto superior esquerdo** da tela (tanto no Design Congelado quanto na Simulação Final) deve exibir as seguintes variáveis atualizadas continuamente:

```text
t      =   4.20 s
theta  =   9.85 °      (ref: 10.0 °)
omega  =  -0.42 °/s
Tc     =   0.18 N·m    (sat: ±2.94 N·m)
Fd     =   3.90 N/mot  (lim: 0 a 8 N)
Ft     =   3.45 N/mot  (lim: 0 a 8 N)
T_pert =   0.05 N·m    (t >= 4.0 s)
```

### Tabela de Variáveis para o Mockup (@hugnarok) e GUI (@BernardoSilvaAndrade)

| Rótulo na Tela | Significado | Unidade | Valor Exemplo (no Mockup Estático) |
| :--- | :--- | :---: | :--- |
| `t` | Tempo de simulação | $\text{s}$ | `4.50 s` |
| `θ (Pitch)` | Ângulo de inclinação longitudinal (e referência) | $^\circ$ | `9.80 ° (ref: 10.0 °)` |
| `ω` | Velocidade angular de pitch ($\dot{\theta}$) | $^\circ/\text{s}$ | `-0.35 °/s` |
| `Tc` | Torque de controle aplicado (variável manipulada) | $\text{N}\cdot\text{m}$ | `0.12 N·m (sat: ±2.94 N·m)` |
| `Fd / Ft` | Empuxo por motor dianteiro e traseiro | $\text{N}$ | `Fd = 3.83 N | Ft = 3.53 N (0..8 N)` |
| `Td (Vento)` | Torque de perturbação externa | $\text{N}\cdot\text{m}$ | `0.05 N·m (ATIVO a partir de 4s)` |

---

## 4. Resumo Visual para os Gráficos (@JohnPss) e Animação (@hugnarok)

> **Especificação detalhada (Issue #2):** ver [`design/especificacao_graficos_e_requisitos.md`](especificacao_graficos_e_requisitos.md) e o preview de referência [`design/preview_graficos_requisitos.png`](preview_graficos_requisitos.png).

1. **Gráfico 1 — Variável Controlada:**
   - Grandeza: **Ângulo de Pitch $\theta(t)$**
   - Unidade no eixo Y: `Ângulo de Pitch θ [graus]` (escala sugerida: `-2°` a `14°`)
   - Referência: linha tracejada em `10.0°` (degrau de `0°` para `10°` em `t = 0 s`)
   - Eixo X: `Tempo t [s]` de `0` a `10 s` (com linha vertical tracejada em `t = 4 s` indicando entrada da perturbação)
2. **Gráfico 2 — Variável Manipulada:**
   - Grandeza: **Torque de Controle $T_c(t)$**
   - Unidade no eixo Y: `Torque de Controle Tc [N·m]`
   - Saturação: linhas horizontais tracejadas vermelhas em **`+2.943 N·m`** e **`-2.943 N·m`** (correspondentes ao limite físico de `0 a 8 N` por motor mantendo o voo estacionário)
   - Eixo X: `Tempo t [s]` de `0` a `10 s`
3. **Retângulo de Requisitos (PASS / FAIL):**
   - `Tempo de subida (10-90%) : <= 0.80 s`
   - `Tempo de acomodação (2%) : <= 2.00 s`
   - `Máximo sobressinal       : <= 10.0 %`
   - `Erro regime permanente   : <= 0.50 °`
   - `Recuperação perturbação  : PASS / FAIL (após t = 4 s)`
