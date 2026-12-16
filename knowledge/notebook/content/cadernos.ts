/**
 * Registro dos cadernos. Para adicionar uma seção:
 *   1. crie o arquivo HTML em content/<slug>/ (veja o README);
 *   2. acrescente uma linha em `sections`, na ordem em que deve aparecer.
 * `id` vira a âncora (#id) e precisa ser igual ao id da <section> no arquivo.
 */
type Section = { id: string; num: string; title: string; file: string };

export type Caderno = {
  slug: string;
  title: string;
  eyebrow: string;
  description: string;
  /** arquivo da capa (header.hero) */
  cover: string;
  sections: Section[];
  /** quais widgets interativos carregar */
  widgets?: "formacao";
};

export const cadernos: Caderno[] = [
  {
    slug: "formation",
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
