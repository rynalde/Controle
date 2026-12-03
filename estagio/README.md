# Estágio: voo no CrazySim

Decola até 0,5 m, paira 5 s e pousa no CrazySim (high-level commander do firmware), pelo cflib.
Usa `simulador/crazysim.py` (`CrazySim`, `Ligacao`); o CrazySim precisa estar instalado (`crazysim.instalar()`
ou o botão da GUI de `simulador/`).

```bash
uv run python -m estagio
```

Opções: `--altura` (m, padrão 0,5), `--tempo` (s em hover, padrão 5) e `--sem-janela` (sem o visualizador
do MuJoCo; use se o drone não sair do chão por falta de OpenGL).
