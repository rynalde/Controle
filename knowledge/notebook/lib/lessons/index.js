/* Registro das aulas animadas. No HTML do caderno: <div class="aula" data-aula="ID"></div> */
export const aulas = {
  'formation-01a': () => import('./formacao-01a.js'),
  'formation-08': () => import('./formacao-08.js'),
};
