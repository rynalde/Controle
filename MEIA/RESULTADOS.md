# Resultados: MEIA, primeira iteração (2026-11-25)

Tudo em simulação. Uma execução por linha. Os números foram tirados de `MEIA/results/*.json`, exceto as duas últimas tabelas, que vêm das execuções registadas em `README.md` (secções 9 e 10), entretanto sobrescritas.

## Parâmetros

| Item | Valor |
|---|---|
| Drones | 3, modelo cf2x_L250 do CrazySim (firmware cf2 SITL + MuJoCo) |
| Q̂ do modelo (g·60000/PWM_hover; PWM_hover = 42726) | 13,78 m/s² |
| Reserva δ | 0,3 m/s² |
| Degradação física (cenário `fisica`) | força dos rotores do A1 × 0,80 a partir de t = 5 s → 11,02 m/s² |
| Exigências físicas (`fisica`) | F1 13,21 · F2 11,62 · F3 9,81 m/s² |
| Valores sintéticos (Fase B e `degradacao`) | A1 13,5 · A2 11,8 · A3 13,5; F1 12,0 · F2 11,0 · F3 9,81 m/s² |
| Critério de cumprimento | drone atribuído a < 10 cm da referência da função (pose verdadeira) |

## Fase B: lógica sem física (R, com histerese)

| Cenário (A1 depois de 5 s) | rígida | heurística | Húngaro | CBAA | CA-CBAA |
|---|---|---|---|---|---|
| leve (13,0) | 1,00 | 1,00 | 1,00 | 1,00 | 1,00 |
| significativa (10,5) | 0,75 | 1,00 | 1,00 | 0,75 | 1,00 |
| crítica (9,0) | 0,75 | 0,75 | 0,75 | 0,75 | 0,75 |

| Cenário | Margem mínima, rígida / CBAA | Margem mínima, heurística / Húngaro / CA-CBAA | Mensagens CA-CBAA |
|---|---|---|---|
| significativa | −1,50 | 0,69 | 30 |
| crítica | −3,00 | 0,80 (A1 sem função) | 24 |

## CrazySim: missões de 3 drones

| Execução | R | Realocações (t, motivo) | Atribuição final | Distância mín. | z mín. A1 | Abort |
|---|---|---|---|---|---|---|
| hover (10 s) | 1,000 | — | A1 F1, A2 F2, A3 F3 | 1,00 m | 1,02 m | não |
| degradação virtual | 0,777 | 5,00 s inviabilidade | A1 F3, A2 F2, A3 F1 | 0,58 m | 1,01 m | não |
| física, rígida | 0,299 | — | A1 F1, A2 F2, A3 F3 | 1,00 m | 0,24 m | A1, t = 6,32 s |
| física, oracle | 0,656 | 5,00 s inviabilidade | A1 F3, A2 F2, A3 F1 | 0,62 m | 0,35 m | não |
| física, estimador imediato | 0,344 | 5,68 s (A1 → F2); 7,14 s (A1 → F3) | A1 F3, A2 F2, A3 F1 | 0,48 m | 0,28 m | não |
| física, estimador + esperar | 0,628 | 8,66 s inviabilidade | A1 F3, A2 F2, A3 F1 | 0,62 m | 0,28 m | não |

## Erro de seguimento e saturação

| Execução | Erro RMS A1 / A2 / A3 (cm) | Erro máx. A1 / A2 / A3 (cm) | PWM saturado A1 | Atraso máx. da física |
|---|---|---|---|---|
| hover | 2,3 / 2,7 / 2,4 | 7,7 / 7,7 / 7,7 | — | 6 ms |
| degradação virtual | 4,0 / 2,2 / 3,8 | 10,9 / 7,6 / 11,4 | — | 4 ms |
| física, rígida | 24,6 / 2,6 / 2,4 | 97,5 / 7,7 / 7,7 | 33 % | 5 ms |
| física, oracle | 15,4 / 3,0 / 4,0 | 63,2 / 7,7 / 10,2 | 14 % | 9 ms |
| física, estimador imediato | 5,2 / 2,8 / 4,3 | 35,0 / 7,7 / 10,5 | 13 % | 3 ms |
| física, estimador + esperar | 16,7 / 2,3 / 3,7 | 71,8 / 7,7 / 10,2 | 13 % | 25 ms |

## Estimador de capacidade (janela de 3 s)

| Execução | Deteção (A1) | Q̂ na 1.ª decisão | Q̂ final A1 | Média da janela nos últimos 3 s, A1 / A2 / A3 | Mín. da janela antes da falha, A1 / A2 / A3 |
|---|---|---|---|---|---|
| imediato | 0,66 s | 13,05 | 11,01 | 11,03 / 13,77 / 13,78 | 13,25 / 13,62 / 13,61 |
| esperar | 0,66 s | 10,92 | 10,92 | 11,03 / 13,76 / 13,76 | 13,34 / 13,59 / 13,67 |
| oracle (referência) | — | 11,02 | 11,02 | — | — |

Escolha da janela (offline, em 6 voos):

| Janela | Maior queda falsa abaixo de 13,51 | Falha real confirmada (0,5 s) |
|---|---|---|
| 1 s | 1,00 s | 0,50 a 0,56 s |
| 2 s | 0,46 s | 0,58 a 0,66 s |
| 3 s | 0,40 s | 0,54 a 0,56 s |

## Início da transição do drone degradado (cenário `fisica`, oracle)

| Versão | z mín. A1 | Erro máx. A1 depois de parar | R |
|---|---|---|---|
| referência salta para o ponto, sem verificação | 0,37 m | 63 cm | 0,72 |
| travagem suave a 90 %, sem δ | 0,25 m | 16 cm | 0,59 |
| travagem a 90 %, com δ | 0,23 m | 27 cm | 0,60 |
| travagem a 100 % | 0,28 m | 29 cm | 0,61 |
| segurar a posição medida | 0,35 m | 9,8 cm | 0,66 |
