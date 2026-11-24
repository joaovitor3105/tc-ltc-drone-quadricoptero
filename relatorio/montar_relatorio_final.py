"""Monta `relatorio/RELATORIO_FINAL.md` a partir das seções de cada integrante.

Uso (na raiz do repositório):
    python relatorio/montar_relatorio_final.py

1. Concatena as Seções 1 a 5 na ordem dos itens, removendo o cabeçalho repetido
   "# Relatório Técnico — ..." de cada arquivo.
2. Gera um sumário com os títulos de seção.
3. Anexa (Apêndice A) a lista dos códigos Python, com o comando para reproduzir cada
   figura, e (Apêndice B) o código-fonte completo de todos os scripts de `teoria/`.

Rodar de novo sempre que alguma seção for alterada: o arquivo final é gerado, não editado à mão.
"""

from __future__ import annotations

import re
from pathlib import Path

RELATORIO_DIR = Path(__file__).resolve().parent
ROOT_DIR = RELATORIO_DIR.parent
SAIDA = RELATORIO_DIR / "RELATORIO_FINAL.md"

SECOES = [
    "secao_1_a_10_modelagem_e_malha_fechada_P.md",
    "secao_11_a_24_LGR_e_controladores_P_PI.md",
    "secao_16_a_24_controlador_PD.md",
    "secao_16_a_24_controlador_PID.md",
    "secao_25_a_28_comparacao_e_conclusao.md",
]

CODIGOS = [
    ("teoria/itens_01_a_10_modelagem_e_controlador_P.py", "Seção 1 — modelagem, G(s) e malha fechada com P", "fig01–fig03"),
    ("teoria/itens_11_a_24_controladores_P_e_PI.py", "Seção 2 — LGR com P e controladores P/PI", "fig04–fig11, resultados_P_PI.json"),
    ("teoria/itens_16_a_24_controlador_PD.py", "Seção 3 — controlador PD", "fig12–fig16, resultados_PD.json"),
    ("teoria/itens_16_a_24_controlador_PID.py", "Seção 4 — controlador PID", "fig17–fig21, resultados_PID.json"),
    ("teoria/itens_25_a_28_comparacao_final.py", "Seção 5 — comparação final", "fig22–fig23, resultados_comparacao.json"),
    ("simulador/parametros.py", "Parâmetros físicos, limites e requisitos (compartilhado)", "—"),
]

CABECALHO = """# Relatório Técnico — Teoria de Controle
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

"""


def _limpar_secao(texto: str) -> str:
    linhas = texto.splitlines()
    if linhas and linhas[0].startswith("# Relatório Técnico"):
        linhas = linhas[1:]
    return "\n".join(linhas).strip() + "\n"


def _ancora(titulo: str) -> str:
    """Âncora no estilo do GitHub: minúsculas, sem pontuação, espaços viram '-'."""
    a = titulo.strip().lower()
    a = re.sub(r"[^\w\- ]", "", a)
    return a.replace(" ", "-")


def main() -> None:
    corpos = [_limpar_secao((RELATORIO_DIR / nome).read_text(encoding="utf-8")) for nome in SECOES]

    sumario = ["## Sumário", ""]
    for corpo in corpos:
        titulo = next(l for l in corpo.splitlines() if l.startswith("## "))[3:]
        sumario.append(f"- [{titulo}](#{_ancora(titulo)})")
    sumario += ["- [Apêndice A — Códigos e Reprodução](#apêndice-a--códigos-e-reprodução)",
                "- [Apêndice B — Código-Fonte](#apêndice-b--código-fonte)", ""]

    partes = [CABECALHO, "\n".join(sumario), "---\n"]
    for corpo in corpos:
        partes += [corpo, "\n---\n"]

    partes.append("## Apêndice A — Códigos e Reprodução\n")
    partes.append("Instalação: `pip install -r requirements.txt`. Cada script roda a partir da raiz do repositório "
                  "e regrava as figuras em `relatorio/figuras/` e os JSON em `teoria/`. A Seção 5 lê os JSON das "
                  "Seções 2 a 4, então deve ser a última a rodar.\n")
    partes.append("| Script | Conteúdo | Saídas |\n| :--- | :--- | :--- |")
    for caminho, desc, saidas in CODIGOS:
        partes.append(f"| [`{caminho}`](../{caminho}) | {desc} | {saidas} |")
    partes.append("\n```bash")
    for caminho, _, _ in CODIGOS:
        if caminho.startswith("teoria/"):
            partes.append(f"python {caminho}")
    partes.append("python relatorio/montar_relatorio_final.py\n```\n")

    partes.append("## Apêndice B — Código-Fonte\n")
    for caminho, desc, _ in CODIGOS:
        fonte = (ROOT_DIR / caminho).read_text(encoding="utf-8").rstrip()
        partes.append(f"### `{caminho}`\n\n{desc}.\n\n```python\n{fonte}\n```\n")

    SAIDA.write_text("\n".join(partes), encoding="utf-8")
    print(f"Relatório final gerado: {SAIDA.relative_to(ROOT_DIR)} ({SAIDA.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
