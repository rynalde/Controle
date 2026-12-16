---
type: Roteiro de narração
title: "Narração · Aula formation-01a (Espaço de estados com massa-mola)"
description: Texto da narração da aula formation-01a, usado para gerar o áudio
---

# Narração · Aula formation-01a (Espaço de estados com massa-mola)

Texto para gerar o áudio no ElevenLabs (voz Leo Antonio, modelo Eleven v4).
Tags do v4 entre colchetes: [pausa], [devagar], [suavemente], [com empolgação], [em tom brincalhão].
Um parágrafo por passo; o arquivo de cada passo vai em `public/audio/formation-01a/NN.mp3`.

## 01
[com empolgação] Um modelo em espaço de estados responde uma pergunta só. [pausa] Sabendo como o sistema está agora... e o que eu estou fazendo com ele agora... [pausa] como ele vai mudar no próximo instante?

## 02
O exemplo é bem simples: um bloco preso a uma parede. [pausa] A mola puxa o bloco de volta, com uma força proporcional à distância. [pausa] O amortecedor freia, com uma força proporcional à velocidade. [pausa] E a força F... [devagar] é a única coisa que nós escolhemos.

## 03
Pela lei de Newton, massa vezes aceleração é igual à soma das forças. [pausa] [devagar] A mola entra como menos k vezes y. O amortecedor, como menos c vezes a velocidade. E a entrada, como mais F. [pausa] Os sinais de menos querem dizer uma coisa só: contra o movimento.

## 04
[em tom brincalhão] Só que tem um problema. [pausa] Nessa equação aparece a aceleração, que é uma segunda derivada. E o espaço de estados só aceita primeiras derivadas. [pausa] O truque é trocar uma equação de segunda ordem... por duas equações de primeira ordem.

## 05
Quais números eu preciso saber agora para prever o futuro? [pausa] Olhe estes dois blocos, na mesma posição. Um está parado. O outro está passando rápido. [pausa] Os futuros são completamente diferentes! [pausa] Então o estado precisa de dois números: [devagar] a posição e a velocidade.

## 06
Agora derivamos cada estado. [pausa] A derivada da posição é a velocidade: [devagar] x um ponto é igual a x dois. [pausa] E isolando a aceleração na equação de Newton, a segunda linha só depende de x um, de x dois, e da força F.

## 07
Cada coeficiente vai para o seu lugar numa matriz. [pausa] O que multiplica o estado forma a matriz A: ela diz como o sistema evolui sozinho. [pausa] O que multiplica a entrada forma a matriz B: ela diz como o empurrão entra.

## 08
Com massa um, amortecimento dois e mola cinco, os polos são os autovalores de A: [devagar] menos um, mais ou menos dois j. [pausa] A parte real, negativa, faz o movimento morrer. [pausa] A parte imaginária faz o bloco balançar.

## 09
[com empolgação] Puxe o bloco um metro... e solte! [pausa] A posição oscila, por causa da parte imaginária, dentro de um envelope que encolhe como e elevado a menos t, por causa da parte real. [pausa] [suavemente] O sistema é estável: o bloco volta ao repouso.
