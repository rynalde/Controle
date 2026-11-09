# Cadernos de estudo

App Next.js com os cadernos de estudo de controle:

- **Caderno do Levitador Pneumático** (`/levitador`): acompanha as atividades das Fases 1–3 (modelagem, análise da dinâmica, projeto do PID).
- **Caderno de Controle de Formação** (`/formacao`): migrado do HTML original (cópia intacta em `../Pneumatico/docs/caderno-original/`).

> Copiado de `../Pneumatico/caderno/` em 2026-11-09. A partir daqui as duas cópias evoluem separadamente; os caminhos `docs/fases/` e `knowledge/` citados no conteúdo ficam no repositório `Pneumatico`. O plano da Quinzena 2 está em `../PLANO_Q2_Levitador_Crazyflie.md`.

## Rodar

```bash
cd caderno
npm install
npm run dev      # http://localhost:3000
npm run build    # gera a versão estática e confere os tipos
```

## Como o conteúdo está organizado

```
content/
  cadernos.ts            registro: cadernos, ordem das seções, títulos do sumário
  _markers.html          setas usadas pelas figuras SVG (compartilhadas)
  levitador/NN-*.html    uma seção por arquivo
  formacao/NN-*.html
lib/widgets/*.js         código dos gráficos e simulações interativas
app/notebook.css         estilos do caderno (cores, caixas, figuras, widgets)
```

Cada seção é um fragmento HTML:

```html
<section id="minha-secao">
  <div class="sec-head"><span class="sec-num">04</span><h2>Título</h2></div>
  <p class="sub">Subtítulo em uma linha.</p>
  <p>Texto com fórmula inline \( G(s) = \frac{1}{s+1} \) ou em bloco \[ \dot x = Ax + Bu \]</p>
</section>
```

Para adicionar uma seção: crie o arquivo em `content/<caderno>/` e acrescente uma linha em `sections` no `content/cadernos.ts` (o `id` precisa ser igual ao da `<section>`).

Caixas didáticas prontas (veja `notebook.css`): `.key` (ideia-chave), `.try` (tente), `.warn` (atenção), `.table-wrap` + `table`, `figure` + `.fig-scroll` + `svg`, `.widget` (simulações), `.status.todo|doing|done` (estado das entregas).

As fórmulas usam KaTeX, renderizado no servidor (`\( … \)` inline, `\[ … \]` em bloco).

## Aulas animadas (estilo 3Blue1Brown)

Feitas com [manim-web](https://github.com/maloyan/manim-web) (Manim para navegador; precisa de WebGL).

```
lib/aulas/player.js           player: cena + legenda + Próximo/Recomeçar/contínuo/áudio
lib/aulas/index.js            registro das aulas
lib/aulas/formacao-01a.js     aula da seção 01a (massa-mola em espaço de estados)
lib/aulas/formacao-08.js      aula da seção 08 (polos e estabilidade)
content/narracao/*.md         texto falado de cada passo (com tags do ElevenLabs v4)
public/audio/<aula>/NN.mp3    áudio de cada passo (01.mp3, 02.mp3, ...)
```

Para pôr uma aula numa seção: `<div class="aula" data-aula="ID"></div>` no HTML da seção e uma linha em `lib/aulas/index.js`.
Cada passo tem `caption` (legenda) e `run(scene, ctx, M)` (animação). Fórmulas: use o helper `tex()` da aula,
que espera o KaTeX desenhar antes de animar (no manim-web isso é assíncrono).

Áudio: gerado no ElevenLabs (voz Leo Antonio, modelo Eleven v4) com as tags `[pausa]`, `[devagar]`,
`[suavemente]`, `[com empolgação]`, `[em tom brincalhão]`. Se o MP3 de um passo não existir, a aula roda só com legenda.

Cuidados com o manim-web (aprendidos na prática): não use `<` em fórmulas (use `\lt`); não use `\color{}` (a
fórmula some); `getPart()` só é confiável quando as partes não cortam chaves `{}`; deixe o conteúdo na tela até
o passo seguinte, para a narração não terminar com o quadro vazio.
