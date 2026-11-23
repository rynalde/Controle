/**
 * Registro dos cadernos. Para adicionar uma seção:
 *   1. crie o arquivo HTML em content/<slug>/ (veja o README);
 *   2. acrescente uma linha em `sections`, na ordem em que deve aparecer.
 * `id` vira a âncora (#id) e precisa ser igual ao id da <section> no arquivo.
 */
export type Section = { id: string; num: string; title: string; file: string };

export type Caderno = {
  slug: string;
  title: string;
  eyebrow: string;
  description: string;
  /** arquivo da capa (header.hero) */
  cover: string;
  sections: Section[];
  /** quais widgets interativos carregar */
  widgets?: "formacao" | "levitador";
};

export const cadernos: Caderno[] = [
  {
    slug: "levitador",
    title: "Caderno do Levitador Pneumático",
    eyebrow: "Projeto de controle · Fases 1 a 3",
    description:
      "Do zero ao PID: o que é controle, como modelar a bola no tubo, como analisar a dinâmica e como projetar o controlador. Segue as atividades das três fases.",
    cover: "00-capa.html",
    widgets: "levitador",
    sections: [
      { id: "roteiro", num: "01", title: "O roteiro das fases", file: "01-roteiro.html" },
      { id: "sistema", num: "02", title: "O sistema em uma página", file: "02-sistema.html" },
      { id: "controle", num: "03", title: "O que é controle", file: "03-controle.html" },
      { id: "motor", num: "04", title: "Fase 1 · O motor do ventilador", file: "04-motor.html" },
      { id: "forcas", num: "05", title: "Fase 1 · As forças na bola", file: "05-forcas.html" },
      { id: "linearizacao", num: "06", title: "Fase 1 · Equilíbrio e linearização", file: "06-linearizacao.html" },
      { id: "transferencia", num: "07", title: "Fase 1 · Funções de transferência", file: "07-transferencia.html" },
      { id: "estados", num: "08", title: "Fase 1 · Espaço de estados", file: "08-estados.html" },
      { id: "degrau", num: "09", title: "Fase 2 · Degrau e impulso", file: "09-degrau.html" },
      { id: "lgr", num: "10", title: "Fase 2 · Polos, zeros e lugar das raízes", file: "10-lgr.html" },
      { id: "bode", num: "11", title: "Fase 2 · Bode e margens", file: "11-bode.html" },
    ],
  },
  {
    slug: "formacao",
    title: "Caderno de Controle de Formação",
    eyebrow: "LCP/UFMA · Estágio supervisionado",
    description:
      "Do modelo físico de um Crazyflie até três drones voando em triângulo: espaço de estados, leis de formação, polos, colisões e laboratório interativo.",
    cover: "00-capa.html",
    widgets: "formacao",
    sections: [
      { id: "s1", num: "01", title: "O mapa do sistema", file: "01-s1.html" },
      { id: "s1a", num: "01a", title: "Massa-mola passo a passo", file: "02-s1a.html" },
      { id: "s2", num: "02", title: "O quadricóptero em espaço de estados", file: "03-s2.html" },
      { id: "s2a", num: "02a", title: "O modelo não linear do drone, passo a passo", file: "03a-s2a.html" },
      { id: "s3", num: "03", title: "O modelo que usamos", file: "04-s3.html" },
      { id: "s3a", num: "03a", title: "Do modelo ao computador: controlabilidade, ZOH e o passo T_s", file: "04a-s3a.html" },
      { id: "s3b", num: "03b", title: "Modelo em espaço de estados e controlador de trajetória do quadricóptero", file: "04b-s3b.html" },
      { id: "s4", num: "04", title: "Descrevendo uma formação", file: "05-s4.html" },
      { id: "s5", num: "05", title: "Estrutura virtual", file: "06-s5.html" },
      { id: "s6", num: "06", title: "Líder-seguidor", file: "07-s6.html" },
      { id: "s7", num: "07", title: "Consenso e grafos", file: "08-s7.html" },
      { id: "s8", num: "08", title: "Polos e estabilidade", file: "09-s8.html" },
      { id: "s9", num: "09", title: "Formação em movimento", file: "10-s9.html" },
      { id: "s10", num: "10", title: "Prevenção de colisões", file: "11-s10.html" },
      { id: "lab", num: "11", title: "Laboratório", file: "12-lab.html" },
      { id: "s12", num: "12", title: "O que vamos praticar", file: "13-s12.html" },
      { id: "refs", num: "13", title: "Referências", file: "14-refs.html" },
    ],
  },
];

export const getCaderno = (slug: string) => cadernos.find((c) => c.slug === slug);
