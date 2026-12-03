"""Gera o Relatório Técnico Final de Teoria de Controle em PDF enxuto (~16-18 páginas).

Cobre explicitamente TODOS os 28 itens do enunciado `TEMAS_PROJETO.pdf` (Tema 1:
Drone Quadricóptero — Eixo de Pitch), embutindo as 23 figuras geradas pelos scripts
em `teoria/`, sem repetições entre seções e sem colar 2.700 linhas de formatação
Matplotlib no corpo do documento.

Uso (na raiz do repositório):
    python3 relatorio/gerar_relatorio_pdf.py
"""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys

RELATORIO_DIR = Path(__file__).resolve().parent
ROOT_DIR = RELATORIO_DIR.parent
FIG_DIR = RELATORIO_DIR / "figuras"
SAIDA_PDF = RELATORIO_DIR / "RELATORIO_FINAL.pdf"


def _fig(nome: str) -> str:
    caminho = FIG_DIR / nome
    if not caminho.exists():
        raise FileNotFoundError(f"Figura não encontrada: {caminho}")
    return str(caminho)


def montar_html() -> str:
    return f"""<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="UTF-8">
<title>Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)</title>
<style>
  @page {{
    size: A4;
    margin: 15mm 14mm 16mm 14mm;
    @top-left {{
      content: "Relatório Técnico — Teoria de Controle (Tema 1: Drone Quadricóptero)";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.4pt;
      color: #64748B;
    }}
    @top-right {{
      content: "CEFET-MG · Eng. de Computação · 2026/2";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.4pt;
      color: #64748B;
    }}
    @bottom-left {{
      content: "João Vitor · João Siqueira · Hugo H. Marques · Bernardo S. Andrade";
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.4pt;
      color: #64748B;
    }}
    @bottom-right {{
      content: "Página " counter(page) " de " counter(pages);
      font-family: 'DejaVu Sans', Arial, sans-serif;
      font-size: 7.6pt;
      font-weight: bold;
      color: #334155;
    }}
  }}
  @page :first {{
    margin-top: 12mm;
    @top-left {{ content: none; }}
    @top-right {{ content: none; }}
  }}

  * {{ box-sizing: border-box; }}
  body {{
    font-family: 'DejaVu Sans', Arial, Helvetica, sans-serif;
    color: #1E293B;
    font-size: 8.8pt;
    line-height: 1.44;
    margin: 0;
    text-align: justify;
  }}

  /* Capa / Cabeçalho Principal */
  .cover-banner {{
    background: linear-gradient(135deg, #0F172A 0%, #1E293B 100%);
    color: #FFFFFF;
    padding: 18px 22px;
    border-radius: 9px;
    border-bottom: 4px solid #1D4ED8;
    margin-bottom: 12px;
    text-align: left;
  }}
  .cover-inst {{
    font-size: 8pt;
    letter-spacing: 0.6px;
    text-transform: uppercase;
    color: #93C5FD;
    font-weight: bold;
    margin-bottom: 5px;
  }}
  .cover-banner h1 {{
    margin: 0 0 5px 0;
    font-size: 16pt;
    line-height: 1.2;
    color: #FFFFFF;
  }}
  .cover-sub {{
    margin: 0;
    font-size: 9.2pt;
    color: #CBD5E1;
  }}

  /* Títulos */
  h2 {{
    font-size: 11.4pt;
    color: #0F172A;
    margin: 13px 0 6px 0;
    padding: 4px 9px;
    background: #EFF6FF;
    border-left: 4px solid #1D4ED8;
    border-radius: 0 5px 5px 0;
    page-break-after: avoid;
    text-align: left;
  }}
  h3 {{
    font-size: 9.5pt;
    color: #0F172A;
    margin: 9px 0 3.5px 0;
    padding-bottom: 2px;
    border-bottom: 1px solid #CBD5E1;
    page-break-after: avoid;
    text-align: left;
  }}
  .item-tag {{
    display: inline-block;
    background: #1D4ED8;
    color: #FFFFFF;
    font-size: 7.5pt;
    font-weight: bold;
    padding: 1px 6px;
    border-radius: 4px;
    margin-right: 5px;
    vertical-align: 1px;
  }}

  p {{ margin: 0 0 5.5px 0; }}
  ul, ol {{ margin: 2px 0 6px 0; padding-left: 17px; }}
  li {{ margin-bottom: 2.5px; }}

  /* Equações */
  .eq {{
    background: #F8FAFC;
    border: 1px solid #CBD5E1;
    border-left: 3.5px solid #1D4ED8;
    border-radius: 5px;
    padding: 5.5px 10px;
    margin: 5px 0 7px 0;
    text-align: center;
    font-family: 'DejaVu Serif', Georgia, serif;
    font-size: 9.2pt;
    color: #0F172A;
    page-break-inside: avoid;
  }}
  .eq-dark {{
    background: #0F172A;
    color: #F8FAFC;
    border: none;
    border-radius: 6px;
    padding: 6.5px 10px;
    margin: 6px 0 7px 0;
    text-align: center;
    font-family: 'DejaVu Sans Mono', monospace;
    font-size: 8.8pt;
    page-break-inside: avoid;
  }}
  .eq-dark .hl {{ color: #38BDF8; font-weight: bold; }}
  .eq-dark .ok {{ color: #4ADE80; font-weight: bold; }}

  code {{
    background: #E2E8F0;
    color: #0F172A;
    font-family: 'DejaVu Sans Mono', monospace;
    font-size: 7.8pt;
    padding: 0.5px 3.5px;
    border-radius: 3px;
  }}
  pre {{
    background: #0F172A;
    color: #E2E8F0;
    font-family: 'DejaVu Sans Mono', monospace;
    font-size: 7.2pt;
    line-height: 1.36;
    padding: 8px 10px;
    border-radius: 6px;
    margin: 5px 0 8px 0;
    white-space: pre-wrap;
    page-break-inside: avoid;
  }}

  /* Caixas */
  .box {{
    background: #F8FAFC;
    border: 1px solid #CBD5E1;
    border-radius: 6px;
    padding: 7px 10px;
    margin: 5px 0 7px 0;
    page-break-inside: avoid;
  }}
  .box-blue {{ background: #EFF6FF; border-color: #BFDBFE; border-left: 4px solid #1D4ED8; }}
  .box-green {{ background: #F0FDF4; border-color: #BBF7D0; border-left: 4px solid #16A34A; }}
  .box-red {{ background: #FEF2F2; border-color: #FECACA; border-left: 4px solid #DC2626; }}
  .box-amber {{ background: #FFFBEB; border-color: #FDE68A; border-left: 4px solid #D97706; }}

  /* Tabelas */
  table {{
    width: 100%;
    border-collapse: collapse;
    margin: 5px 0 8px 0;
    font-size: 7.8pt;
    text-align: left;
    page-break-inside: avoid;
  }}
  th {{
    background: #0F172A;
    color: #FFFFFF;
    padding: 4.5px 5.5px;
    font-weight: bold;
  }}
  td {{
    padding: 4px 5.5px;
    border-bottom: 1px solid #E2E8F0;
    vertical-align: top;
  }}
  tr:nth-child(even) td {{ background: #F8FAFC; }}
  tr.win td {{ background: #DCFCE7; font-weight: bold; }}
  .c {{ text-align: center; }}

  /* Figuras */
  .fig {{
    text-align: center;
    margin: 5px 0 8px 0;
    page-break-inside: avoid;
  }}
  .fig img {{
    max-width: 100%;
    border: 1px solid #CBD5E1;
    border-radius: 5px;
  }}
  .fig-cap {{
    font-size: 7.4pt;
    color: #475569;
    margin-top: 2.5px;
    font-style: italic;
    text-align: center;
  }}
  .fig-row {{
    display: flex;
    gap: 8px;
    margin: 5px 0 8px 0;
    page-break-inside: avoid;
    align-items: flex-start;
  }}
  .fig-row .fig {{
    flex: 1;
    margin: 0;
  }}
  .fig-row .fig img {{
    max-height: 170px;
    width: auto;
    max-width: 100%;
  }}

  .badge {{
    display: inline-block;
    padding: 1px 5px;
    border-radius: 3px;
    font-size: 7pt;
    font-weight: bold;
  }}
  .b-ok {{ background: #DCFCE7; color: #166534; border: 1px solid #86EFAC; }}
  .b-no {{ background: #FEE2E2; color: #991B1B; border: 1px solid #FCA5A5; }}

  .page-break {{ page-break-before: always; }}
</style>
</head>
<body>

<!-- ==================== PÁGINA 1: CAPA COMPACTA + SUMÁRIO + PARÂMETROS ==================== -->
<div class="cover-banner">
  <div class="cover-inst">CEFET-MG · Campus Divinópolis · Engenharia de Computação · 2026/2</div>
  <h1>Relatório Técnico — Teoria de Controle</h1>
  <p class="cover-sub">Tema 1: Modelagem e Estabilização de um Drone Quadricóptero (Eixo de Pitch) — Itens 1 a 28</p>
</div>

<table>
  <thead>
    <tr><th>Integrante</th><th>GitHub</th><th>Responsabilidade Principal no Relatório</th></tr>
  </thead>
  <tbody>
    <tr><td><strong>João Vitor</strong></td><td><code>@joaovitor3105</code></td><td>Seção 1 — Modelagem, Planta G(s), Malha Fechada P e Routh-Hurwitz (Itens 1–10)</td></tr>
    <tr><td><strong>João Siqueira</strong></td><td><code>@JohnPss</code></td><td>Seção 2 — LGR com P e Análise dos Controladores P e PI (Itens 11–24)</td></tr>
    <tr><td><strong>Bernardo Silva Andrade</strong></td><td><code>@BernardoSilvaAndrade</code></td><td>Seção 3 — Controlador PD (Itens 16–24) e Seção 5 — Comparação e Conclusão (Itens 25–28)</td></tr>
    <tr><td><strong>Hugo Henrique Marques</strong></td><td><code>@hugnarok</code></td><td>Seção 4 — Controlador PID por Alocação de 3ª Ordem e Bode (Itens 16–24)</td></tr>
  </tbody>
</table>

<div class="box box-blue">
  <strong>Resumo Executivo e Cenário do Projeto:</strong> Analisa-se a estabilização longitudinal (eixo de <em>pitch</em>) de um drone quadricóptero simétrico (<code>m = 1,5 kg</code>, <code>I = 0,025 kg·m²</code>, <code>g = 9,81 m/s²</code>, braço <code>L = 0,20 m</code>, 4 motores de <code>0</code> a <code>8 N</code>). Partindo do voo estacionário (<code>θ(0) = 0°</code>, <code>θ'(0) = 0</code>), exige-se manobra angular em degrau <strong>0° → 10°</strong> e rejeição a uma perturbação externa constante de torque <strong>T<sub>pert</sub> = +0,05 N·m</strong> aplicada em <strong>t ∈ [4 s, 10 s]</strong>. Demonstra-se analítica e computacionalmente que P oscila indefinidamente, PI é incondicionalmente instável, PD estabiliza mas não rejeita a perturbação dentro da faixa de ±2%, e o <strong>PID-3 (K<sub>P</sub> = 7,825; K<sub>I</sub> = 7,500; K<sub>D</sub> = 0,900)</strong> é o único controlador que cumpre simultaneamente todos os requisitos de desempenho, estabilidade e limites físicos dos motores.
</div>

<table>
  <thead>
    <tr><th style="width:14%">Seção</th><th style="width:20%">Itens Cobertos</th><th>Conteúdo</th></tr>
  </thead>
  <tbody>
    <tr><td><strong>Seção 1</strong></td><td>Itens 1 a 10</td><td>Diagrama de Corpo Livre, 2ª Lei de Newton, empuxos, G(s) = 40/s², malha aberta, malha fechada P e Routh-Hurwitz</td></tr>
    <tr><td><strong>Seção 2</strong></td><td>Itens 11 a 15</td><td>Lugar Geométrico das Raízes (LGR) da planta com controlador proporcional P</td></tr>
    <tr><td><strong>Seção 3</strong></td><td>Itens 16 a 24 (P e PI)</td><td>Requisitos (Item 16) e projeto/análise completa dos controladores P e PI (inviabilidade matemática)</td></tr>
    <tr><td><strong>Seção 4</strong></td><td>Itens 16 a 24 (PD)</td><td>Projeto do controlador PD via 2ª ordem, LGR, Bode, esforço de controle e limitação diante do vento</td></tr>
    <tr><td><strong>Seção 5</strong></td><td>Itens 16 a 24 (PID)</td><td>Projeto do PID por alocação de 3ª ordem, LGR, Bode (estabilidade condicional), saturação e rejeição ao vento</td></tr>
    <tr><td><strong>Seção 6</strong></td><td>Itens 25 a 28</td><td>Tabela comparativa geral, gráfico único, análise comparativa da perturbação e conclusão técnica</td></tr>
    <tr><td><strong>Apêndice</strong></td><td>Códigos Python</td><td>Scripts de reprodução, repositório e núcleo matemático do modelo realizável com saturação e anti-windup</td></tr>
  </tbody>
</table>

<!-- ==================== SEÇÃO 1: ITENS 1 A 10 ==================== -->
<div class="page-break"></div>
<h2>Seção 1 — Modelagem Matemática e Malha Fechada com Controlador P (Itens 1 a 10)</h2>

<h3><span class="item-tag">Item 1</span> Diagrama de Corpo Livre (DCL) e Convenção de Sinais</h3>
<p>Adota-se em todas as etapas a convenção: <strong>θ(t) &gt; 0</strong> quando o nariz (par dianteiro) inclina-se para cima, e <strong>T<sub>c</sub>(t) &gt; 0</strong> quando tende a aumentar θ(t) (T<sub>d</sub> &gt; T<sub>t</sub>). A força peso <strong>P = m·g</strong> atua no centro de massa (CM) e não produz torque em torno do CM; o par dianteiro gera torque <code>+L·T<sub>d</sub></code>, o par traseiro <code>−L·T<sub>t</sub></code> e o vento aplica <code>+T<sub>pert</sub></code> a partir de <code>t = 4 s</code>.</p>

<div class="fig">
  <img src="{_fig('fig01_diagrama_corpo_livre.png')}" style="max-height: 175px;" alt="Fig. 1 — DCL">
  <div class="fig-cap">Figura 1 — Diagrama de Corpo Livre (DCL) do quadricóptero no eixo de pitch.</div>
</div>

<h3><span class="item-tag">Item 2</span> Segunda Lei de Newton: Voo Estacionário e Equação Diferencial de Pitch</h3>
<p><strong>a) Equilíbrio vertical em hover (∑F<sub>y</sub> = 0):</strong> <code>T<sub>total</sub> = T<sub>d</sub> + T<sub>t</sub> = m·g = 1,5 × 9,81 = 14,715 N</code>. Pela simetria sem rotação inicial (∑M<sub>CM</sub> = 0 ⇒ T<sub>d,0</sub> = T<sub>t,0</sub>), cada par fornece <strong>T<sub>d,0</sub> = T<sub>t,0</sub> = 7,3575 N</strong> e cada motor individual fornece <strong>F<sub>d,0</sub> = F<sub>t,0</sub> = 3,67875 N</strong> (dentro de 0–8 N).</p>
<p><strong>b) Dinâmica rotacional (∑M<sub>CM</sub> = I·θ''):</strong> desprezando resistência aerodinâmica, acoplamentos e dinâmica interna dos motores:</p>
<div class="eq">I · θ''(t) = T<sub>c</sub>(t) + T<sub>pert</sub>(t) &nbsp;&nbsp;⇒&nbsp;&nbsp; <strong>0,025 · θ''(t) = T<sub>c</sub>(t) &nbsp;⇔&nbsp; θ''(t) = 40 · T<sub>c</sub>(t)</strong> &nbsp;(para T<sub>pert</sub> = 0)</div>

<h3><span class="item-tag">Item 3</span> Relação entre Diferença de Empuxo dos Pares e Torque de Controle</h3>
<p>Sendo ΔT(t) = T<sub>d</sub>(t) − T<sub>t</sub>(t) com L = 0,20 m e dois motores por par (T<sub>d</sub> = 2F<sub>d</sub>, T<sub>t</sub> = 2F<sub>t</sub>):</p>
<div class="eq"><strong>T<sub>c</sub>(t) = L · (T<sub>d</sub> − T<sub>t</sub>) = 0,20 · ΔT(t) = 0,40 · (F<sub>d</sub> − F<sub>t</sub>)</strong></div>
<p>Mantendo sustentação constante em hover (<code>T<sub>d</sub> + T<sub>t</sub> = 14,715 N</code>), a distribuição simétrica resulta em <code>T<sub>d,t</sub> = 7,3575 ± 2,5·T<sub>c</sub></code> e, por motor individual, <strong><code>F<sub>d,t</sub> = 3,67875 ± 1,25·T<sub>c</sub></code></strong>. Como <code>0 ≤ F<sub>i</sub> ≤ 8 N</code>, o motor que reduz empuxo atinge <strong>0 N</strong> antes do outro atingir 8 N, definindo o limite simétrico de saturação em hover: <strong><code>|T<sub>c,max</sub>| = 3,67875 / 1,25 = 2,943 N·m</code></strong> (limite físico absoluto: ±3,20 N·m com um par em 16 N e outro em 0 N).</p>

<h3><span class="item-tag">Item 4</span> Função de Transferência da Planta G(s) = Θ(s)/T<sub>c</sub>(s)</h3>
<p>Aplicando Laplace à EDO <code>I·θ''(t) = T<sub>c</sub>(t)</code> com condições iniciais nulas (<code>θ(0) = 0</code>, <code>θ'(0) = 0</code>):</p>
<div class="eq-dark"><span class="hl">G(s) = Θ(s) / T<sub>c</sub>(s) = 1 / (I·s²) = 1 / (0,025·s²) = 40 / s²</span></div>

<h3><span class="item-tag">Item 5</span> Polos, Zeros, Classificação Dinâmica e Resposta ao Degrau em Malha Aberta</h3>
<ul>
  <li><strong>Polos e Zeros:</strong> nenhum zero finito; <strong>polo duplo na origem</strong> (<code>s₁ = s₂ = 0</code>). Comparando <code>s² = 0</code> com <code>s² + 2ζω<sub>n</sub>s + ω<sub>n</sub>²</code>, tem-se <code>ω<sub>n</sub> = 0</code> e <code>ζ</code> indefinido (sem mola restauradora nem amortecimento).</li>
  <li><strong>Classificação e Malha Aberta:</strong> sistema de <strong>2ª ordem, Tipo 2 (duplo integrador)</strong>, <strong>instável no sentido BIBO</strong> devido ao polo de multiplicidade 2 em s = 0. Para um degrau de torque <code>T<sub>c</sub>(s) = T₀/s</code>, obtém-se <code>Θ(s) = 40T₀/s³ ⇒ θ(t) = 20·T₀·t² → ∞</code> (crescimento parabólico ilimitado — Figura 2).</li>
</ul>

<h3><span class="item-tag">Item 6</span> Malha Fechada e Equação Característica com Controlador Proporcional K</h3>
<p>Com realimentação unitária negativa (<code>H(s) = 1</code>) e <code>C(s) = K</code>, a função de transferência e a equação característica de 2º grau são:</p>
<div class="eq"><strong>T(s) = C(s)G(s) / [1 + C(s)G(s)] = 40K / (s² + 40K)</strong> &nbsp;&nbsp;|&nbsp;&nbsp; <strong>Δ(s) = s² + 0·s + 40K = 0</strong></div>

<h3><span class="item-tag">Item 7</span> Critério de Routh-Hurwitz para o Controlador Proporcional</h3>
<p>Para <code>Δ(s) = s² + 0·s + 40K = 0</code>, a tabela de Routh apresenta primeira coluna <code>[s²: 1; s¹: 0; s⁰: 40K]</code>. Para <code>K ≤ 0</code>, há polo no SPD ou duplo na origem (<strong>instável</strong>). Para <code>K &gt; 0</code>, a linha <code>s¹</code> é identicamente nula (<code>a₁ = 0</code>), indicando raízes puramente imaginárias <code>s<sub>1,2</sub> = ±j√(40K)</code> (<strong>marginalmente estável</strong>). <strong>Conclusão explícita:</strong> <em>não existe nenhum valor ou faixa de K que garanta estabilidade assintótica apenas com controlador proporcional.</em></p>

<h3><span class="item-tag">Item 8</span> Investigação de Resposta Não Oscilatória e Assintoticamente Estável</h3>
<p>Exigiria raízes reais estritamente negativas (<code>ζ ≥ 1</code>). Porém, comparando <code>s² + 0·s + 40K</code> com <code>s² + 2ζω<sub>n</sub>s + ω<sub>n</sub>²</code>, resulta <code>2ζω<sub>n</sub> = 0 ⇒ ζ = 0</code> para todo <code>K &gt; 0</code>. Logo, <strong>não existe nenhum K</strong> que proporcione resposta não oscilatória e assintoticamente estável.</p>

<h3><span class="item-tag">Item 9</span> Influência de K sobre Polos, Frequência Natural (ω<sub>n</sub>) e Amortecimento (ζ)</h3>
<p>Para <code>K &gt; 0</code>: <code>s<sub>1,2</sub> = ±j√(40K)</code>, <strong><code>ω<sub>n</sub> = √(40K)</code></strong> (aumentar K acelera as oscilações) e <strong><code>ζ = 0</code></strong> (constante e independente de K). Para degrau de 10°, <code>θ(t) = 10°·[1 − cos(ω<sub>n</sub>t)]</code> oscila indefinidamente entre 0° e 20° (M<sub>p</sub> = 100%) — Figura 3.</p>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig02_resposta_malha_aberta.png')}" alt="Fig. 2">
    <div class="fig-cap">Figura 2 — Polos e resposta parabólica em malha aberta.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig03_malha_fechada_controlador_P.png')}" alt="Fig. 3">
    <div class="fig-cap">Figura 3 — Malha fechada com P: oscilação perpétua (ζ = 0).</div>
  </div>
</div>

<h3><span class="item-tag">Item 10</span> Limitações do Controlador P e Necessidade de Outras Ações de Controle</h3>
<p>O controlador P age como uma mola torsional sem atrito (<code>ζ = 0</code>), impedindo acomodação. Para introduzir amortecimento e mover os polos ao semiplano esquerdo (SPE), é indispensável a <strong>ação derivativa (K<sub>D</sub>s)</strong>. Além disso, para eliminar o erro permanente diante do vento constante em <code>t = 4 s</code>, torna-se necessária a <strong>ação integral (K<sub>I</sub>/s)</strong> combinada à derivativa (PID), já que a ação integral isolada (PI) desestabiliza o duplo integrador.</p>

<!-- ==================== SEÇÃO 2: ITENS 11 A 15 (LGR P) ==================== -->
<h2>Seção 2 — Lugar Geométrico das Raízes (LGR) com Controlador P (Itens 11 a 15)</h2>

<h3><span class="item-tag">Item 11</span> e <span class="item-tag">Item 12</span> Traçado do LGR, Polos de Malha Aberta, Ramos e Trajetória</h3>
<p>Com <code>L<sub>P</sub>(s) = K·40/s²</code>, há <code>n = 2</code> polos de malha aberta na origem (<code>p₁ = p₂ = 0</code>) e <code>m = 0</code> zeros finitos. Aplicando as regras de Evans: o LGR possui <code>n = 2</code> ramos que partem da origem com ângulos das assíntotas <code>θ<sub>a</sub> = ±90°</code> e centroide <code>σ<sub>a</sub> = 0</code>. Portanto, para <code>0 &lt; K &lt; ∞</code>, os dois ramos percorrem exclusivamente o <strong>eixo imaginário jω</strong> (<code>s = ±j√(40K)</code>), sem jamais adentrar o SPE (Figura 4).</p>

<h3><span class="item-tag">Item 13</span> Três Valores Positivos de K e Polos Correspondentes</h3>
<table>
  <thead>
    <tr><th class="c">Ganho K</th><th class="c">Polos de MF (s<sub>1,2</sub>)</th><th class="c">ω<sub>n</sub> [rad/s]</th><th class="c">ζ</th><th class="c">Período T [s]</th><th>Comportamento Temporal (θ<sub>ref</sub> = 10°)</th></tr>
  </thead>
  <tbody>
    <tr><td class="c"><strong>0,1</strong></td><td class="c">±j 2,000</td><td class="c">2,00</td><td class="c">0</td><td class="c">3,14 s</td><td>Oscilação lenta e contínua entre 0° e 20°</td></tr>
    <tr><td class="c"><strong>0,4</strong></td><td class="c">±j 4,000</td><td class="c">4,00</td><td class="c">0</td><td class="c">1,57 s</td><td>Frequência dobrada; mesma amplitude de 0° a 20°</td></tr>
    <tr><td class="c"><strong>1,0</strong></td><td class="c">±j 6,325</td><td class="c">6,32</td><td class="c">0</td><td class="c">0,99 s</td><td>Oscilação rápida (≈ 1 Hz); ainda sem amortecimento</td></tr>
  </tbody>
</table>

<h3><span class="item-tag">Item 14</span> e <span class="item-tag">Item 15</span> Relação Polos × Desempenho e Impossibilidade de Atender Requisitos Só com K</h3>
<p>A estabilidade assintótica exige <code>Re(s) &lt; 0</code>; os requisitos <code>t<sub>s</sub> ≤ 2 s</code> e <code>M<sub>p</sub> ≤ 10%</code> definem a região desejada <code>σ ≤ −2,00 s⁻¹</code> e <code>ζ ≥ 0,591</code> (hachurada na Figura 4). Como todo o LGR do controlador P permanece sobre <code>σ = 0</code>, sua interseção com a região desejada é vazia. Aumentar K apenas acelera o primeiro cruzamento (t<sub>r</sub> cai de 0,51 s para 0,16 s), mas <code>M<sub>p</sub> = 100%</code> e <code>t<sub>s</sub></code> inexiste. Logo, <strong>ajustar apenas K nunca atende aos requisitos</strong>.</p>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig04_lgr_controlador_P.png')}" alt="Fig. 4">
    <div class="fig-cap">Figura 4 — LGR da planta com P: ramos sobre jω fora da região desejada.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig05_resposta_degrau_P.png')}" alt="Fig. 5">
    <div class="fig-cap">Figura 5 — Resposta ao degrau de 10° para K = 0,1; 0,4 e 1,0.</div>
  </div>
</div>

<!-- ==================== SEÇÃO 3: ITEM 16 + CONTROLADORES P E PI ==================== -->
<h2>Seção 3 — Requisitos (Item 16) e Controladores P e PI (Itens 17 a 24)</h2>

<h3><span class="item-tag">Item 16</span> Requisitos de Desempenho da Manobra Angular (0° → 10°)</h3>
<div class="box box-blue">
  <strong>Requisitos comuns a todos os controladores (P, PI, PD e PID):</strong>
  <strong>(a)</strong> Tempo de subida (10–90%): <strong>t<sub>r</sub> ≤ 0,8 s</strong> ·
  <strong>(b)</strong> Tempo de acomodação (±2%, 9,8°–10,2°): <strong>t<sub>s</sub> ≤ 2,0 s</strong> ·
  <strong>(c)</strong> Sobressinal máximo: <strong>M<sub>p</sub> ≤ 10%</strong> (θ ≤ 11°) ·
  <strong>(d)</strong> Erro em regime permanente: <strong>e<sub>ss</sub> ≤ 0,5°</strong> ·
  <strong>(e)</strong> Margem de fase: <strong>MF ≥ 45°</strong> ·
  <strong>(f) Perturbação (+0,05 N·m em t = 4 s):</strong> retorno à faixa de ±2% (±0,2°) em até 2 s e desvio final ≤ 0,5°, respeitando empuxo <strong>0–8 N/motor</strong> (<code>|T<sub>c</sub>| ≤ 2,943 N·m</code> em hover).
</div>

<h3><span class="item-tag">Itens 17–18</span> Funções de Transferência e Escolha dos Ganhos (P e PI)</h3>
<p><strong>Controlador P:</strong> <code>C<sub>P</sub>(s) = K<sub>P</sub></code>, <code>T<sub>P</sub>(s) = 40K<sub>P</sub> / (s² + 40K<sub>P</sub>)</code>. Avaliaram-se <code>K<sub>P</sub> ∈ {{0,1; 0,4; 1,0}}</code> para cobrir de respostas lentas a rápidas (<code>ω<sub>n</sub> = 2,0 a 6,32 rad/s</code>).</p>
<p><strong>Controlador PI:</strong> <code>C<sub>PI</sub>(s) = K<sub>P</sub> + K<sub>I</sub>/s = (K<sub>P</sub>s + K<sub>I</sub>)/s</code>, malha aberta <code>L<sub>PI</sub>(s) = 40(K<sub>P</sub>s + K<sub>I</sub>)/s³</code> e malha fechada de <strong>3º grau</strong>:</p>
<div class="eq"><strong>T<sub>PI</sub>(s) = (40K<sub>P</sub>s + 40K<sub>I</sub>) / (s³ + 0·s² + 40K<sub>P</sub>s + 40K<sub>I</sub>)</strong></div>
<p>Adotaram-se duas sintonias representativas — <strong>PI-1</strong> (<code>K<sub>P</sub> = 0,4; K<sub>I</sub> = 0,2</code>, zero em −0,5) e <strong>PI-2</strong> (<code>K<sub>P</sub> = 1,0; K<sub>I</sub> = 1,0</code>, zero em −1,0) — para evidenciar a instabilidade estrutural tanto em ganho moderado quanto elevado.</p>

<h3><span class="item-tag">Itens 19–21</span> LGR, Resposta ao Degrau e Diagramas de Bode (P e PI)</h3>
<ul>
  <li><strong>Controlador P:</strong> LGR no eixo jω (Fig. 4); degrau oscila de 0° a 20° (Fig. 5); em Bode (Fig. 6), <code>∠L<sub>P</sub>(jω) ≡ −180°</code> para todo ω &gt; 0, resultando em <strong>MF = 0,00°</strong> e margem de ganho não aplicável.</li>
  <li><strong>Controlador PI:</strong> possui polo triplo em s = 0 e 1 zero real em <code>−K<sub>I</sub>/K<sub>P</sub></code>. O centroide das assíntotas vale <code>σ<sub>a</sub> = +K<sub>I</sub>/(2K<sub>P</sub>) &gt; 0</code>, forçando <strong>2 ramos para o SPD</strong> a ±60° (Fig. 9). Os polos de MF ficam em <code>+0,246 ± j4,023</code> e <code>−0,493</code> (PI-1) e <code>+0,488 ± j6,381</code> e <code>−0,977</code> (PI-2). No tempo (Fig. 10), a oscilação cresce exponencialmente (|θ| = 87,9° no PI-1 e 1639° no PI-2). Em Bode (Fig. 11), o integrador soma −90° aos −180° da planta, gerando <strong>MF negativa</strong> (<strong>−7,10°</strong> no PI-1 e <strong>−8,93°</strong> no PI-2).</li>
</ul>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig06_bode_P.png')}" alt="Fig. 6">
    <div class="fig-cap">Figura 6 — Bode do P: fase fixa em −180° (MF = 0°).</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig07_torque_empuxo_P.png')}" alt="Fig. 7">
    <div class="fig-cap">Figura 7 — Torque e empuxo do P (sem saturação).</div>
  </div>
</div>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig08_perturbacao_P.png')}" alt="Fig. 8">
    <div class="fig-cap">Figura 8 — Perturbação no P: desloca centro da oscilação.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig09_lgr_controlador_PI.png')}" alt="Fig. 9">
    <div class="fig-cap">Figura 9 — LGR do PI: 2 ramos invadem o SPD (instável).</div>
  </div>
</div>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig10_resposta_degrau_e_torque_PI.png')}" alt="Fig. 10">
    <div class="fig-cap">Figura 10 — Resposta divergente e saturação do PI.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig11_bode_PI.png')}" alt="Fig. 11">
    <div class="fig-cap">Figura 11 — Bode do PI: fase &lt; −180° (MF negativa).</div>
  </div>
</div>

<h3><span class="item-tag">Itens 22–23</span> Torque, Limites de Empuxo e Perturbação Externa (P e PI)</h3>
<ul>
  <li><strong>Torque e saturação (Item 22):</strong> no P, <code>|T<sub>c</sub>|<sub>max</sub> ≤ 0,274 N·m</code> (sem saturação, motores em 3,34–4,02 N — Fig. 7). No PI-1, o torque atinge 0,562 N·m em 10 s (divergindo); no PI-2, a divergência força saturação em <code>t = 5,87 s</code> (pede 37,65 N·m, cortado em ±2,943 N·m com <em>windup</em> severo — Fig. 10).</li>
  <li><strong>Perturbação em t = 4 s (Item 23):</strong> no P (Fig. 8), o vento desloca o centro de oscilação em <code>+T<sub>pert</sub>/K<sub>P</sub></code> (para 38,65° em K=0,1; 17,16° em K=0,4; 12,86° em K=1,0), mantendo oscilação perpétua. No PI, não cabe avaliar rejeição em malha instável (o Teorema do Valor Final <em>não se aplica</em> com polos no SPD).</li>
</ul>

<h3><span class="item-tag">Item 24</span> Demonstração Matemática da Inviabilidade de P e PI</h3>
<div class="box box-red">
  <p><strong>1) Controlador P:</strong> em <code>Δ<sub>P</sub>(s) = s² + 0·s + 40K<sub>P</sub> = 0</code>, tem-se <code>ζ = 0</code> e <code>Re(s<sub>1,2</sub>) = 0</code> para todo <code>K<sub>P</sub> &gt; 0</code> ⇒ <code>M<sub>p</sub> = 100%</code>, <code>MF = 0°</code> e <code>t<sub>s</sub></code> inexistente.</p>
  <p style="margin-bottom:0;"><strong>2) Controlador PI:</strong> em <code>Δ<sub>PI</sub>(s) = s³ + 0·s² + 40K<sub>P</sub>s + 40K<sub>I</sub> = 0</code>, o coeficiente <code>a₂ = 0</code> viola imediatamente a condição necessária de Routh-Hurwitz (substituindo <code>0 → ε⁺</code>, a 1ª coluna resulta em <code>[+, +, 40K<sub>P</sub> − 40K<sub>I</sub>/ε &lt; 0, +]</code> → <strong>exatamente 2 trocas de sinal</strong>, logo <strong>2 polos no SPD</strong> para quaisquer <code>K<sub>P</sub>, K<sub>I</sub> &gt; 0</code>). Pelas relações de Vieta, <code>r₁ + r₂ + r₃ = 0</code> com <code>r₁ = −α &lt; 0</code> implica <code>Re(r<sub>2,3</sub>) = +α/2 &gt; 0</code>. <strong>Conclusão:</strong> estabilizar 40/s² exige ação derivativa.</p>
</div>

<!-- ==================== SEÇÃO 4: CONTROLADOR PD ==================== -->
<h2>Seção 4 — Projeto e Análise do Controlador PD (Itens 16 a 24)</h2>

<h3><span class="item-tag">Itens 17–18</span> Funções de Transferência e Sintonia via Relações de 2ª Ordem (PD)</h3>
<p>Com <code>C<sub>PD</sub>(s) = K<sub>P</sub> + K<sub>D</sub>s</code>, a malha aberta é <code>L<sub>PD</sub>(s) = 40(K<sub>D</sub>s + K<sub>P</sub>)/s²</code> e as FTs de malha fechada (2º grau exato) são:</p>
<div class="eq"><strong>T<sub>PD</sub>(s) = (40K<sub>D</sub>s + 40K<sub>P</sub>) / (s² + 40K<sub>D</sub>s + 40K<sub>P</sub>)</strong> &nbsp;&nbsp;|&nbsp;&nbsp; <strong>Θ(s)/T<sub>pert</sub>(s) = 40 / (s² + 40K<sub>D</sub>s + 40K<sub>P</sub>)</strong></div>
<p>O termo <code>40K<sub>D</sub>s</code> completa a equação de 2º grau (estável por Routh-Hurwitz para todo <code>K<sub>P</sub>, K<sub>D</sub> &gt; 0</code>). Igualando diretamente com <code>s² + 2ζω<sub>n</sub>s + ω<sub>n</sub>²</code>:</p>
<div class="eq-dark"><span class="hl">K<sub>P</sub> = ω<sub>n</sub>² / 40</span> &nbsp;&nbsp;|&nbsp;&nbsp; <span class="hl">K<sub>D</sub> = 2·ζ·ω<sub>n</sub> / 40</span> &nbsp;&nbsp;(ex. PD-1: ζ = 0,7, ω<sub>n</sub> = 4 ⇒ K<sub>P</sub> = 0,40; K<sub>D</sub> = 0,14)</div>
<p>Com o projeto direto PD-1, obtêm-se analiticamente <code>M<sub>p</sub> = 4,6%</code>, <code>t<sub>s</sub> ≈ 4/(ζω<sub>n</sub>) = 1,43 s</code> e <code>t<sub>r</sub> ≈ 0,53 s</code> (confirmados na simulação realizável: <code>4,60%</code>, <code>1,49 s</code> e <code>0,53 s</code>). Porém, para reduzir o desvio de perturbação (<code>e<sub>pert</sub> = 0,05/K<sub>P</sub> ≤ 0,5° ⇒ K<sub>P</sub> ≥ 5,73</code>) e compensar o sobressinal causado pelo zero em <code>−K<sub>P</sub>/K<sub>D</sub></code>, testaram-se 3 sintonias:</p>

<table>
  <thead>
    <tr><th>Config.</th><th class="c">K<sub>P</sub></th><th class="c">K<sub>D</sub></th><th class="c">ω<sub>n</sub> [rad/s]</th><th class="c">ζ</th><th class="c">Zero</th><th class="c">Polos de MF</th><th class="c">t<sub>r</sub> [s]</th><th class="c">t<sub>s</sub> [s]</th><th class="c">M<sub>p</sub> [%]</th><th class="c">MF [°]</th><th class="c">Desvio Vento</th></tr>
  </thead>
  <tbody>
    <tr><td>PD-1</td><td class="c">0,40</td><td class="c">0,14</td><td class="c">4,00</td><td class="c">0,70</td><td class="c">−2,86</td><td class="c">−2,80 ± j2,86</td><td class="c">0,532</td><td class="c">1,490</td><td class="c">4,60</td><td class="c">65,2</td><td class="c">7,162°</td></tr>
    <tr><td>PD-2</td><td class="c">2,00</td><td class="c">0,40</td><td class="c">8,94</td><td class="c">0,89</td><td class="c">−5,00</td><td class="c">−8,00 ± j4,00</td><td class="c">0,320</td><td class="c">0,518</td><td class="c">0,18</td><td class="c">73,3</td><td class="c">1,432°</td></tr>
    <tr><td><strong>PD-3</strong></td><td class="c"><strong>6,00</strong></td><td class="c"><strong>1,20</strong></td><td class="c"><strong>15,49</strong></td><td class="c"><strong>1,55</strong></td><td class="c"><strong>−5,00</strong></td><td class="c"><strong>−42,33 e −5,67</strong></td><td class="c"><strong>0,394</strong></td><td class="c"><strong>0,715</strong></td><td class="c"><strong>0,00</strong></td><td class="c"><strong>84,1</strong></td><td class="c"><strong>0,477°</strong></td></tr>
  </tbody>
</table>

<h3><span class="item-tag">Itens 19–21</span> LGR, Resposta ao Degrau e Diagrama de Bode (PD)</h3>
<ul>
  <li><strong>LGR (Item 19 — Fig. 12):</strong> com 2 polos em s = 0 e 1 zero em <code>−z = −K<sub>P</sub>/K<sub>D</sub></code>, o LGR é uma <strong>circunferência no SPE</strong> de centro <code>−z</code> e raio <code>z</code>, garantindo estabilidade assintótica para qualquer ganho positivo.</li>
  <li><strong>Degrau (Item 20 — Fig. 13):</strong> no modelo realizável (saturação em ±2,943 N·m), o PD-3 sobe sem sobressinal (<code>t<sub>r</sub> = 0,394 s</code>, <code>t<sub>s</sub> = 0,715 s</code>, <code>M<sub>p</sub> = 0%</code>, <code>e<sub>ss</sub> = 0°</code> pois a planta é Tipo 2). No modelo linear ideal sem saturação, o zero em <code>−z</code> amplifica o pico (21,0% no PD-1; 7,2% no PD-3).</li>
  <li><strong>Bode (Item 21 — Fig. 14):</strong> o zero real adianta a fase de −180° para −90° em alta frequência → <strong>MG = ∞</strong> e <strong>MF entre 65,2° e 84,1°</strong> (muito acima de 45°).</li>
</ul>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig12_lgr_controlador_PD.png')}" alt="Fig. 12">
    <div class="fig-cap">Figura 12 — LGR do PD: circunferência contida no SPE.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig13_resposta_degrau_PD.png')}" alt="Fig. 13">
    <div class="fig-cap">Figura 13 — Degrau de 10° com PD (ideal vs. realizável).</div>
  </div>
</div>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig14_bode_PD.png')}" alt="Fig. 14">
    <div class="fig-cap">Figura 14 — Bode do PD: MG = ∞ e MF = 65° a 84°.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig15_torque_empuxo_PD.png')}" alt="Fig. 15">
    <div class="fig-cap">Figura 15 — Torque e empuxo do PD (t &gt; 0 até 1,03 N·m).</div>
  </div>
</div>

<h3><span class="item-tag">Itens 22–24</span> Torque, Perturbação e Demonstração Matemática da Limitação do PD</h3>
<div class="fig-row" style="align-items: center;">
  <div style="flex: 1.15;">
    <p><strong>Esforço e chute derivativo (Item 22 — Fig. 15):</strong> no degrau em t = 0, a derivada do erro produz um chute cortado em 2,943 N·m por 1 passo; para t &gt; 0, o PD-3 usa no máximo <strong>1,033 N·m</strong> (35% do limite, motores em 2,39–4,97 N).</p>
    <p><strong>Limitação sob perturbação (Itens 23–24 — Fig. 16):</strong> aplicando o Teorema do Valor Final a <code>Θ(s)/T<sub>pert</sub>(s)</code> para um degrau de torque <code>T<sub>pert</sub>/s = 0,05/s</code>:</p>
    <div class="eq"><strong>θ<sub>pert</sub>(∞) = lim<sub>s→0</sub> s · [40 / (s² + 40K<sub>D</sub>s + 40K<sub>P</sub>)] · (0,05/s) = 0,05 / K<sub>P</sub> ≠ 0</strong></div>
    <p style="margin-bottom:0;">No PD-3 (<code>K<sub>P</sub> = 6</code>), resulta em erro permanente de <strong>0,477°</strong> — <strong>fora da faixa de recuperação de ±0,2°</strong>! Para caber em ±0,2° seria necessário <code>K<sub>P</sub> ≥ 14,3</code> (torque em 88% do limite). Logo, o PD <em>nunca zera</em> perturbações constantes por falta de integrador.</p>
  </div>
  <div class="fig" style="flex: 0.9;">
    <img src="{_fig('fig16_perturbacao_PD.png')}" style="max-height: 185px;" alt="Fig. 16">
    <div class="fig-cap">Figura 16 — Perturbação no PD: erro permanente de 0,48° no PD-3.</div>
  </div>
</div>

<!-- ==================== SEÇÃO 5: CONTROLADOR PID ==================== -->
<h2>Seção 5 — Projeto e Análise do Controlador PID (Itens 16 a 24)</h2>

<h3><span class="item-tag">Itens 17–18</span> Funções de Transferência e Alocação de Polos de 3ª Ordem (PID)</h3>
<p>Com <code>C<sub>PID</sub>(s) = K<sub>P</sub> + K<sub>I</sub>/s + K<sub>D</sub>s = (K<sub>D</sub>s² + K<sub>P</sub>s + K<sub>I</sub>)/s</code> e <code>L<sub>PID</sub>(s) = 40(K<sub>D</sub>s² + K<sub>P</sub>s + K<sub>I</sub>)/s³</code>, as FTs em malha fechada são de <strong>3º grau</strong>:</p>
<div class="eq"><strong>T<sub>PID</sub>(s) = 40(K<sub>D</sub>s² + K<sub>P</sub>s + K<sub>I</sub>) / (s³ + 40K<sub>D</sub>s² + 40K<sub>P</sub>s + 40K<sub>I</sub>)</strong> &nbsp;|&nbsp; <strong>Θ(s)/T<sub>pert</sub>(s) = 40s / (s³ + 40K<sub>D</sub>s² + 40K<sub>P</sub>s + 40K<sub>I</sub>)</strong></div>
<p>Pelo critério de Routh-Hurwitz, a estabilidade exige <code>K<sub>P</sub>, K<sub>I</sub>, K<sub>D</sub> &gt; 0</code> e <strong><code>K<sub>I</sub> &lt; 40·K<sub>P</sub>·K<sub>D</sub></code></strong>. Igualando o denominador ao polinômio desejado de 3ª ordem <code>(s² + 2ζω<sub>n</sub>s + ω<sub>n</sub>²)(s + p)</code>:</p>
<div class="eq-dark"><span class="ok">K<sub>D</sub> = (2ζω<sub>n</sub> + p) / 40</span> &nbsp;|&nbsp; <span class="ok">K<sub>P</sub> = (ω<sub>n</sub>² + 2ζω<sub>n</sub>·p) / 40</span> &nbsp;|&nbsp; <span class="ok">K<sub>I</sub> = (ω<sub>n</sub>² · p) / 40</span></div>

<table>
  <thead>
    <tr><th>Config.</th><th class="c">ζ</th><th class="c">ω<sub>n</sub></th><th class="c">p</th><th class="c">(K<sub>P</sub>; K<sub>I</sub>; K<sub>D</sub>)</th><th>Polos de MF</th><th>Zeros</th><th class="c">t<sub>r</sub> [s]</th><th class="c">t<sub>s</sub> [s]</th><th class="c">M<sub>p</sub> [%]</th><th class="c">MF [°]</th><th class="c">Atende?</th></tr>
  </thead>
  <tbody>
    <tr><td>PID-1</td><td class="c">0,70</td><td class="c">4</td><td class="c">1</td><td class="c">(0,540; 0,400; 0,165)</td><td>−2,80±j2,86; −1,00</td><td>−2,14; −1,13</td><td class="c">0,375</td><td class="c">3,196</td><td class="c">24,55</td><td class="c">63,8</td><td class="c"><span class="badge b-no">NÃO</span></td></tr>
    <tr><td>PID-2</td><td class="c">2,40</td><td class="c">5</td><td class="c">8</td><td class="c">(5,425; 5,000; 0,800)</td><td>−22,91; −8,00; −1,09</td><td>−5,68; −1,10</td><td class="c">0,203</td><td class="c">2,211</td><td class="c">10,07</td><td class="c">78,2</td><td class="c"><span class="badge b-no">NÃO</span></td></tr>
    <tr class="win"><td>PID-3</td><td class="c">2,40</td><td class="c">5</td><td class="c">12</td><td class="c">(7,825; 7,500; 0,900)</td><td>−22,91; −12,00; −1,09</td><td>−7,60; −1,10</td><td class="c">0,161</td><td class="c">1,904</td><td class="c">8,71</td><td class="c">76,6</td><td class="c"><span class="badge b-ok">SIM</span></td></tr>
  </tbody>
</table>
<p><strong>Justificativa matemática do PID-3:</strong> <code>K<sub>D</sub> = (24+12)/40 = 0,900</code>, <code>K<sub>P</sub> = (25+24·12)/40 = 7,825</code>, <code>K<sub>I</sub> = (25·12)/40 = 7,500</code>. Como os dois zeros do PID amplificam o sobressinal, adota-se fator sobreamortecido (<code>ζ = 2,4</code>): o zero em <strong>−1,097</strong> praticamente <strong>cancela o polo lento em −1,091</strong>, garantindo simultaneamente <code>M<sub>p</sub> = 8,71% ≤ 10%</code> e <code>t<sub>s</sub> = 1,904 s ≤ 2 s</code>.</p>

<h3><span class="item-tag">Itens 19–21</span> LGR, Resposta ao Degrau e Diagrama de Bode (PID)</h3>
<ul>
  <li><strong>LGR (Item 19 — Fig. 17):</strong> possui polo triplo na origem e 2 zeros reais. Para ganhos abaixo do limiar crítico <code>k<sub>crit</sub> = K<sub>I</sub>/(40K<sub>P</sub>K<sub>D</sub>) = 0,0266</code> (−31,5 dB), dois ramos entram no SPD; no ganho nominal, os 3 polos estão firmemente no SPE (<strong>estabilidade condicional</strong>).</li>
  <li><strong>Degrau (Item 20 — Fig. 18):</strong> as respostas linear e realizável coincidem (<code>t<sub>r</sub> = 0,161 s</code>, <code>t<sub>s</sub> = 1,904 s</code>, <code>M<sub>p</sub> = 8,71%</code>, <code>e<sub>ss</sub> = 0,027°</code>), atendendo com folga a todos os requisitos transitórios.</li>
  <li><strong>Bode (Item 21 — Fig. 19):</strong> cruzamento de ganho em <code>ω<sub>cg</sub> = 36,78 rad/s</code> com <strong>MF = 76,6°</strong> (≥ 45°). A margem para <em>aumentar</em> o ganho é <strong>∞</strong> (fase tende a −90°), mas a margem para <em>reduzir</em> o ganho é de <strong>31,5 dB</strong> devido à estabilidade condicional.</li>
</ul>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig17_lgr_controlador_PID.png')}" alt="Fig. 17">
    <div class="fig-cap">Figura 17 — LGR do PID: 3 polos no SPE (estab. condicional).</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig18_resposta_degrau_PID.png')}" alt="Fig. 18">
    <div class="fig-cap">Figura 18 — Resposta ao degrau de 10° com PID-1/2/3.</div>
  </div>
</div>

<div class="fig-row">
  <div class="fig">
    <img src="{_fig('fig19_bode_PID.png')}" alt="Fig. 19">
    <div class="fig-cap">Figura 19 — Bode do PID: MF = 76,6° e margem de redução 31,5 dB.</div>
  </div>
  <div class="fig">
    <img src="{_fig('fig20_torque_empuxo_PID.png')}" alt="Fig. 20">
    <div class="fig-cap">Figura 20 — Torque e empuxo do PID-3 (t &gt; 0 até 1,36 N·m).</div>
  </div>
</div>

<h3><span class="item-tag">Itens 22–24</span> Torque, Saturação, Rejeição da Perturbação e Compromissos (PID)</h3>
<div class="fig-row" style="align-items: center;">
  <div style="flex: 1.15;">
    <p><strong>Torque e chute derivativo (Item 22 — Fig. 20):</strong> no instante t = 0, a derivada do erro de um degrau perfeito solicita impulso de área <code>K<sub>D</sub>·θ<sub>ref</sub> = 0,157 N·m·s</code> (<code>1572 N·m</code> em Δt = 0,1 ms; <code>158 N·m</code> em Δt = 1 ms no simulador), cortado pela saturação em 2,943 N·m por 1 único passo. Para t &gt; 0, o pico é de apenas <strong>1,355 N·m</strong> (46% do limite) com motores dentro de 0–8 N.</p>
    <p><strong>Rejeição total ao vento (Item 23 — Fig. 21):</strong> o zero na origem (<code>40s</code> no numerador de <code>Θ/T<sub>pert</sub></code>) garante erro estacionário <strong>nulo</strong> (<code>lim<sub>s→0</sub> = 0</code>). Em t = 4 s, o PID-3 desvia apenas <strong>0,337°</strong>, retorna à faixa de ±0,2° em <strong>0,843 s</strong> e termina em <strong>0,001°</strong> (motores em 3,62 / 3,74 N).</p>
    <p style="margin-bottom:0;"><strong>Compromissos (Item 24):</strong> ganhos mais altos, estabilidade condicional (−31,5 dB) e sensibilidade ao chute derivativo (eliminável com derivada na medida <code>−K<sub>D</sub>θ'</code> ou filtro derivativo).</p>
  </div>
  <div class="fig" style="flex: 0.9;">
    <img src="{_fig('fig21_perturbacao_PID.png')}" style="max-height: 185px;" alt="Fig. 21">
    <div class="fig-cap">Figura 21 — Perturbação no PID: erro zerado em 0,84 s.</div>
  </div>
</div>

<!-- ==================== SEÇÃO 6: COMPARAÇÃO E CONCLUSÃO (ITENS 25 A 28) ==================== -->
<h2>Seção 6 — Comparação Final dos Controladores e Conclusão (Itens 25 a 28)</h2>

<h3><span class="item-tag">Item 25</span> Tabela Comparativa Completa (P, PI, PD e PID)</h3>
<p>Resultados consolidados no mesmo modelo realizável (saturação <code>|T<sub>c</sub>| ≤ 2,943 N·m</code>, anti-windup por clamping e perturbação <code>+0,05 N·m</code> em <code>t = 4 s</code>). "n.a." indica métrica inexistente por ausência de convergência.</p>

<table>
  <thead>
    <tr>
      <th>Controlador</th><th class="c">(K<sub>P</sub>; K<sub>I</sub>; K<sub>D</sub>)</th><th class="c">Estabilidade</th>
      <th class="c">t<sub>r</sub> [s]</th><th class="c">t<sub>s</sub> [s]</th><th class="c">M<sub>p</sub> [%]</th>
      <th class="c">e<sub>ss</sub> [°]</th><th class="c">Desv. Vento</th><th class="c">t<sub>rec</sub> [s]</th>
      <th class="c">MG</th><th class="c">MF [°]</th><th class="c">|T<sub>c</sub>|<sub>max</sub>*</th><th class="c">Atende?</th>
    </tr>
  </thead>
  <tbody>
    <tr><td>P (0,1)</td><td class="c">(0,1; 0; 0)</td><td class="c">Marginal</td><td class="c">0,510†</td><td class="c">n.a.</td><td class="c">100</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">0,0</td><td class="c">0,101</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>P (0,4)</td><td class="c">(0,4; 0; 0)</td><td class="c">Marginal</td><td class="c">0,255†</td><td class="c">n.a.</td><td class="c">100</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">0,0</td><td class="c">0,076</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>P (1,0)</td><td class="c">(1,0; 0; 0)</td><td class="c">Marginal</td><td class="c">0,161†</td><td class="c">n.a.</td><td class="c">100</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">0,0</td><td class="c">0,274</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>PI-1</td><td class="c">(0,4; 0,2; 0)</td><td class="c"><strong>Instável</strong></td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">−7,1</td><td class="c">0,562</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>PI-2</td><td class="c">(1,0; 1,0; 0)</td><td class="c"><strong>Instável</strong></td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">n.a.</td><td class="c">−8,9</td><td class="c">37,65 (sat.)</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>PD-1</td><td class="c">(0,4; 0; 0,14)</td><td class="c">Estável</td><td class="c">0,532</td><td class="c">1,490</td><td class="c">4,60</td><td class="c">0,000</td><td class="c">7,162°</td><td class="c">n.a.</td><td class="c">∞</td><td class="c">65,2</td><td class="c">0,068</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>PD-2</td><td class="c">(2,0; 0; 0,40)</td><td class="c">Estável</td><td class="c">0,320</td><td class="c">0,518</td><td class="c">0,18</td><td class="c">0,000</td><td class="c">1,432°</td><td class="c">n.a.</td><td class="c">∞</td><td class="c">73,3</td><td class="c">0,344</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>PD-3</td><td class="c">(6,0; 0; 1,20)</td><td class="c">Estável</td><td class="c">0,394</td><td class="c">0,715</td><td class="c">0,00</td><td class="c">0,000</td><td class="c">0,477°</td><td class="c">n.a.</td><td class="c">∞</td><td class="c">84,1</td><td class="c">1,033</td><td class="c"><span class="badge b-no">Não (rec.)</span></td></tr>
    <tr><td>PID-1</td><td class="c">(0,54; 0,40; 0,165)</td><td class="c">Estável</td><td class="c">0,375</td><td class="c">3,196</td><td class="c">24,55</td><td class="c">0,116</td><td class="c">0,025°</td><td class="c">3,926</td><td class="c">∞**</td><td class="c">63,8</td><td class="c">0,092</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr><td>PID-2</td><td class="c">(5,425; 5,0; 0,80)</td><td class="c">Estável</td><td class="c">0,203</td><td class="c">2,211</td><td class="c">10,07</td><td class="c">0,038</td><td class="c">0,001°</td><td class="c">1,257</td><td class="c">∞**</td><td class="c">78,2</td><td class="c">0,937</td><td class="c"><span class="badge b-no">Não</span></td></tr>
    <tr class="win">
      <td>PID-3</td><td class="c">(7,825; 7,5; 0,90)</td><td class="c">Estável</td>
      <td class="c">0,161</td><td class="c">1,904</td><td class="c">8,71</td>
      <td class="c">0,027</td><td class="c">0,001°</td><td class="c">0,843</td>
      <td class="c">∞**</td><td class="c">76,6</td><td class="c">1,355</td><td class="c"><span class="badge b-ok">Sim</span></td>
    </tr>
  </tbody>
</table>
<p style="font-size:7.3pt; color:#475569; margin-top:-4px;">*Torque máximo [N·m] para t &gt; 0 (sem o chute derivativo de 1 passo em t = 0). †1º cruzamento 10–90% de oscilação pura. **MG = ∞ para aumento de ganho; PID-3 possui margem de redução de 31,5 dB (estabilidade condicional).</p>

<h3><span class="item-tag">Item 26</span> Gráfico Único Comparativo das Respostas Temporais</h3>
<div class="fig">
  <img src="{_fig('fig22_comparacao_respostas.png')}" style="max-height: 225px;" alt="Fig. 22">
  <div class="fig-cap">Figura 22 — Respostas temporais comparadas (P K=1, PI-1, PD-3 e PID-3) diante do degrau de 10° e vento em t = 4 s.</div>
</div>

<h3><span class="item-tag">Item 27</span> Análise Comparativa Diante da Perturbação Externa (t = 4 s)</h3>
<div class="fig-row" style="align-items: center;">
  <div class="fig" style="flex: 1.05;">
    <img src="{_fig('fig23_comparacao_perturbacao.png')}" style="max-height: 190px;" alt="Fig. 23">
    <div class="fig-cap">Figura 23 — Rejeição da perturbação (+0,05 N·m): PD-3 × PID-3.</div>
  </div>
  <div style="flex: 1;">
    <p>Em regime, <code>I·θ'' = T<sub>c</sub> + T<sub>pert</sub> = 0</code> exige <code>T<sub>c</sub> = −0,05 N·m</code> em qualquer controlador estável (painel inferior da Fig. 23). A diferença está em <em>como</em> cada estrutura gera esse torque:</p>
    <ul style="margin-bottom:0;">
      <li><strong>P e PI:</strong> não convergem (P oscila em torno de 12,86°; PI diverge a 87,9°).</li>
      <li><strong>PD-3:</strong> só gera <code>−0,05 N·m</code> mantendo erro fixo <code>e = −0,05/K<sub>P</sub> = −0,477°</code> (não volta à faixa de ±0,2°).</li>
      <li><strong>PID-3:</strong> o integrador acumula até produzir <code>−0,05 N·m</code> com <strong>erro nulo</strong> (pico de apenas 0,34° em t = 4,27 s, retorno à faixa de ±2% em <strong>0,84 s</strong> e desvio final 0,001°).</li>
    </ul>
  </div>
</div>

<h3><span class="item-tag">Item 28</span> Conclusão Técnica e Melhor Compromisso</h3>
<div class="box box-green">
  <p><strong>1. Controlador selecionado:</strong> somente o <strong>PID-3</strong> (<code>K<sub>P</sub> = 7,825; K<sub>I</sub> = 7,500; K<sub>D</sub> = 0,900</code>) atende simultaneamente a todos os requisitos do Tema 1 e é adotado no simulador gráfico de LTC.</p>
  <p><strong>2. Limitações de cada família no duplo integrador 40/s²:</strong> o <strong>P</strong> não possui amortecimento (<code>ζ = 0</code>); o <strong>PI</strong> viola Routh-Hurwitz (falta <code>s²</code>) e é sempre instável; o <strong>PD</strong> estabiliza rapidamente (<code>t<sub>s</sub> = 0,72 s</code>, <code>M<sub>p</sub> = 0%</code>), mas não rejeita perturbações constantes; o <strong>PID</strong> supera todas essas limitações ao custo de estabilidade condicional (−31,5 dB) e do chute derivativo inicial (controlado pela saturação).</p>
  <p style="margin-bottom:0;"><strong>3. Melhor compromisso e trabalhos futuros:</strong> o PID-3 equilibra <strong>estabilidade robusta</strong> (<code>MF = 76,6°</code>), <strong>rapidez</strong> (<code>t<sub>r</sub> = 0,16 s</code>, <code>t<sub>s</sub> = 1,90 s</code>), <strong>precisão e rejeição do vento</strong> (<code>0,84 s</code>, <code>e<sub>f</sub> = 0,001°</code>) e <strong>viabilidade física</strong> (<code>|T<sub>c</sub>| ≤ 1,36 N·m</code> = 46% do limite, motores entre 0 e 8 N). Como melhorias futuras, recomenda-se usar derivada sobre a medida (<code>−K<sub>D</sub>θ'</code>) ou filtro derivativo para eliminar o chute em t = 0, além de modelar a dinâmica elétrica dos motores.</p>
</div>

<!-- ==================== APÊNDICE: CÓDIGOS PYTHON ==================== -->
<div class="page-break"></div>
<h2>Apêndice — Códigos de Simulação em Python e Reprodução dos Resultados</h2>

<p>Todos os scripts de análise analítica, geração de figuras (<code>fig01</code>–<code>fig23</code>), validação numérica e simulação gráfica acompanham esta entrega na pasta <code>teoria/</code> e <code>simulador/</code> do repositório oficial (<code>github.com/joaovitor3105/tc-ltc-drone-quadricoptero</code>). Para reproduzir integralmente todos os gráficos e tabelas:</p>
<div class="eq-dark">pip install -r requirements.txt &nbsp;&amp;&amp;&nbsp; python3 teoria/itens_01_a_10_modelagem_e_controlador_P.py &nbsp;&amp;&amp;&nbsp; ... &nbsp;&amp;&amp;&nbsp; python3 teoria/itens_25_a_28_comparacao_final.py</div>

<table>
  <thead>
    <tr><th style="width:41%">Script Python</th><th>Escopo no Relatório</th><th style="width:24%">Saídas Geradas</th></tr>
  </thead>
  <tbody>
    <tr><td><code>simulador/parametros.py</code></td><td>Parâmetros físicos compartilhados (m, I, L, limites 0–8 N e metas)</td><td>Constantes globais</td></tr>
    <tr><td><code>simulador/modelo.py</code></td><td>Backend físico realizável: EDO, PID, saturação ±2,943 N·m, anti-windup</td><td>Trajetórias + GUI LTC</td></tr>
    <tr><td><code>teoria/itens_01_a_10_modelagem_e_controlador_P.py</code></td><td>Seção 1 — DCL, malha aberta, malha fechada P e Routh-Hurwitz</td><td><code>fig01</code>–<code>fig03</code></td></tr>
    <tr><td><code>teoria/itens_11_a_24_controladores_P_e_PI.py</code></td><td>Seções 2–3 — LGR do P e projeto/análise completa de P e PI</td><td><code>fig04</code>–<code>fig11</code>, <code>resultados_P_PI.json</code></td></tr>
    <tr><td><code>teoria/itens_16_a_24_controlador_PD.py</code></td><td>Seção 4 — Sintonia de 2ª ordem, LGR, Bode, degrau e vento (PD)</td><td><code>fig12</code>–<code>fig16</code>, <code>resultados_PD.json</code></td></tr>
    <tr><td><code>teoria/itens_16_a_24_controlador_PID.py</code></td><td>Seção 5 — Alocação 3ª ordem, LGR, Bode, degrau e vento (PID)</td><td><code>fig17</code>–<code>fig21</code>, <code>resultados_PID.json</code></td></tr>
    <tr><td><code>teoria/itens_25_a_28_comparacao_final.py</code></td><td>Seção 6 — Tabela comparativa, gráfico único e análise do vento</td><td><code>fig22</code>–<code>fig23</code>, <code>resultados_comparacao.json</code></td></tr>
  </tbody>
</table>

<h3>Núcleo Matemático da Simulação Realizável (<code>simulador/modelo.py</code> &amp; <code>teoria/</code>)</h3>
<p>Abaixo apresenta-se o trecho essencial de cálculo do controle PID, saturação física dos motores (0–8 N), anti-windup por clamping e integração cinemática rotacional utilizado de forma unificada nas simulações teóricas e no simulador gráfico de LTC:</p>

<pre>
# Parâmetros físicos (simulador/parametros.py)
MASSA_KG, INERCIA_PITCH, GRAVIDADE, BRACO_MOTOR_M = 1.50, 0.025, 9.81, 0.20
EMPUXO_PAR_HOVER_N = (MASSA_KG * GRAVIDADE) / 2.0        # 7.3575 N por par (3.67875 N/motor)
TORQUE_MAX_HOVER_NM = 2.0 * BRACO_MOTOR_M * EMPUXO_PAR_HOVER_N  # ±2.943 N·m

# Sintonia final por alocação de 3ª ordem — PID-3 (teoria/itens_16_a_24_controlador_PID.py)
zeta, wn, p = 2.4, 5.0, 12.0
K_D = (2 * zeta * wn + p) / 40.0                         # 0.900 N·m·s/rad
K_P = (wn**2 + 2 * zeta * wn * p) / 40.0                 # 7.825 N·m/rad
K_I = (wn**2 * p) / 40.0                                 # 7.500 N·m/(rad·s)

def passo_simulacao(theta, omega, integral, t, theta_ref, dt=1e-3):
    erro = theta_ref - theta
    derivada = (erro / dt) if t &lt; 1e-9 else (-omega)     # Derivada do erro (chute apenas em t=0)
    integ_cand = integral + erro * dt
    tc_sol = K_P * erro + K_I * integ_cand + K_D * derivada

    # Distribuição diferencial e saturação física (0 a 8 N/motor; ±2,943 N·m em hover)
    tc_sat = max(-TORQUE_MAX_HOVER_NM, min(TORQUE_MAX_HOVER_NM, tc_sol))
    delta_par = tc_sat / (2.0 * BRACO_MOTOR_M)
    fd_motor = max(0.0, min(8.0, (EMPUXO_PAR_HOVER_N + delta_par) / 2.0))
    ft_motor = max(0.0, min(8.0, (EMPUXO_PAR_HOVER_N - delta_par) / 2.0))
    tc_efetivo = BRACO_MOTOR_M * (2.0 * fd_motor - 2.0 * ft_motor)

    # Anti-windup por clamping (congela integrador se saturado na mesma direção do erro)
    if not ((tc_sol &gt; TORQUE_MAX_HOVER_NM and erro &gt; 0) or (tc_sol &lt; -TORQUE_MAX_HOVER_NM and erro &lt; 0)):
        integral = integ_cand

    # Dinâmica rotacional (I * theta'' = Tc + T_pert) e integração cinemática exata no subpasso
    t_pert = 0.05 if t &gt;= 4.0 else 0.0
    alpha = (tc_efetivo + t_pert) / INERCIA_PITCH
    theta_novo = theta + omega * dt + 0.5 * alpha * (dt ** 2)
    omega_novo = omega + alpha * dt
    return theta_novo, omega_novo, integral, tc_sol, tc_efetivo, fd_motor, ft_motor
</pre>

<div class="box box-blue" style="margin-top:6px;">
  <strong>Observação de Reprodutibilidade:</strong> Os arquivos completos de análise em frequência (LGR e Bode via <code>python-control</code>), geração de gráficos e tabelas JSON acompanham integralmente este relatório em formato digital (<code>teoria/*.py</code> e <code>simulador/*.py</code>), evitando a inclusão de ~2.700 linhas de formatação gráfica no documento impresso.
</div>

</body>
</html>
"""


def main() -> None:
    html = montar_html()
    html_tmp = RELATORIO_DIR / "_relatorio_tmp.html"
    try:
        html_tmp.write_text(html, encoding="utf-8")
        subprocess.run(
            ["weasyprint", str(html_tmp), str(SAIDA_PDF)],
            check=True,
        )
    finally:
        if html_tmp.exists():
            html_tmp.unlink()
    tam_mb = SAIDA_PDF.stat().st_size / (1024 * 1024)
    print(f"PDF gerado com sucesso: {SAIDA_PDF.relative_to(ROOT_DIR)} ({tam_mb:.2f} MB)")


if __name__ == "__main__":
    main()
