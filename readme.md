# Projeto 2 - Cinemática e controle por velocidade do UR5

Integrante: Cláudio Henrique da Costa Santos

## O robô e a aplicação
UR5 (modelo do CoppeliaSim), aplicado a um cordão de solda / passe sobre uma bancada.
A cena está em `simulacao/scene1.ttt`.

## Requisitos
- Python 3.15.2
- CoppeliaSim Edu 4.10.0 (rev. 0), 64 bits on *https://www.coppeliarobotics.com/*
- Instalar as bibliotecas: `pip install -r requirements.txt` (numpy, matplotlib e coppeliasim-zmqremoteapi-client)

## Antes de rodar os scripts que usam o simulador
1. Abra `simulacao/scene1.ttt` no CoppeliaSim.
2. Deixe a simulação **parada** (os scripts dão play e stop sozinhos).
3. Feche janelas de propriedades abertas no simulador.
A cena já tem o script do UR5 desativado e as 6 juntas em modo de velocidade.

## Como rodar
Rode sempre a partir da raiz do repositório (`python caminho/do/script.py`).

| Parte | Script | Simulador? | Saída |
|---|---|---|---|
| A - FK vs. simulador | `testes/valida_fk.py` | sim | terminal e `figuras/tabela_fk.csv` |
| B - IK, ida e volta | `testes/teste_ik.py` | não | terminal |
| B - várias soluções | `testes/ik_multiplas_sim.py` | sim (Enter avança, `q` sai) | terminal |
| C - jacobiana x dif. finitas | `testes/teste_jacobiana.py` | não | terminal |
| C - singularidades | `testes/singularidades.py` | não | terminal |
| C - singularidade no simulador | `testes/mostra_singularidade.py` | sim (menu, `q` sai) | terminal |
| C - mapa de w | `testes/mapa_w.py` | não | `figuras/mapa_w.png` e CSV |
| C - elipsoides | `testes/elipsoides.py` | não | `figuras/elipsoides.png` |
| D - cenário 1 | `cenarios/cenario1.py` | sim | `figuras/cenario1.png` e `.csv` |
| D - cenário 2 | `cenarios/cenario2.py` | sim | `figuras/cenario2_*.png` e `.csv` |
| D - cenário 3 | `cenarios/cenario3.py` | sim | `figuras/cenario3_*.png` e `.csv` |
| Evidências do IA.md | `testes/evidencia_ep2.py` | sim | `figuras/ia/ep2_antes_depois.txt` |
| Evidências do IA.md | `testes/evidencia_cenario2.py` (aceita `--ideal`) | não | `figuras/ia/ep5_cenario2_ramo*.txt` |
| Evidência do IA.md (episódio 1) | `testes/diagnostico_velocidade.py` | sim | terminal |

`figuras/ia/ep1_teste_com_sleep.py` é a versão original, com erro, mantida **sem alteração** como evidência do episódio 1 do
`IA.md`. Não faz parte dos testes do projeto.

Os três cenários:
- **Cenário 1:** Reta de 25 cm na direção +y a 0,10 m/s (perfil trapezoidal), orientação mantida, longe de singularidade.
- **Cenário 2:** Subida vertical até cerca de 1 mm da fronteira do espaço de trabalho (singularidade de cotovelo) e volta, a até 0,45 m/s, executada duas vezes: pseudo-inversa pura e DLS.
- **Cenário 3:** Cordão circular (R = 0,10 m, plano horizontal, 0,10 m/s, orientação mantida) em duas posições, A (bem dentro do alcance) e B (parte do círculo perto da base).

Os cenários rodam em tempo real (de 3 a 7 s cada execução). Para rodar mais rápido, crie a planta com `PlantaSim(q0, DT, tempo_real=False)`.

Os scripts dos cenários aceitam `--ideal` (por exemplo `python cenarios/cenario1.py --ideal`): rodam com um modelo
cinemático em Python, sem simulador, e gravam arquivos com sufixo `_ideal` em `figuras/`.
Esses arquivos servem só para conferir o código e **não** são os resultados do relatório.

Os resultados do simulador variam um pouco entre rodadas (a dinâmica das juntas não é determinística nos mínimos detalhes).

## Estrutura
- `cinematica/`: `ur5.py` (fkine), `ikine.py`, `ik_multiplas.py`, `jacobiana.py` (J, manipulabilidade), `controle.py` (resolved-rate, trajetórias)
- `cenarios/`: scripts dos cenários 1, 2 e 3, `planta.py` (ligação com o simulador) e `graficos.py`
- `simulacao/`: cena do CoppeliaSim
- `testes/`: validações, demonstrações e scripts de evidência
- `figuras/`: gráficos (PNG) e dados (CSV); `figuras/ia/` guarda as evidências do `IA.md`

## Decisões de modelagem
- DH **clássico**. Há dois conjuntos de dimensões em `cinematica/ur5.py`: `DH_UR` (valores publicados pela Universal Robots) e
  `DH_SIM`, **calibrado por mínimos quadrados** contra o modelo do CoppeliaSim (d1 e d6 absorvem a origem da base `/UR5` e o
  objeto da ponta `connection`). O `fkine` usa `DH_SIM`.
- Offsets de junta entre o zero do simulador e o do DH: `[-90, -90, 0, -90, 0, -90]` graus.
- Jacobiana geométrica 6x6, expressa no referencial da **base** (velocidade linear e angular).
- IK numérica por DLS iterativo, com passo limitado (0,5 rad por iteração) e reinícios aleatórios opcionais.
- Controle: `q_dot = J+ (x_d_dot + K e)`, com K = 5 e passo de simulação de 0,01 s (modo stepping).
  Cenário 1: DLS com lambda = 0,01. Cenário 2: pseudo-inversa pura e DLS com lambda = 0,05. Cenário 3: DLS com lambda = 0,02.
  O erro de pose usa a posição e o vetor de rotação da orientação, no referencial da base.
- Gráficos dos cenários: `q`, `q_dot` e a pose da ponta são **medidos no simulador**; a velocidade da ferramenta realizada é a
  derivada numérica da posição medida.
- Limites: |q_dot| <= 180 graus/s e |q| <= 360 graus, em todas as seis juntas.
  Fonte: Universal Robots, "UR5 Technical Specifications" (06/2023),
  https://www.universal-robots.com/media/1828033/ur5_tech_spec_web_en.pdf.
  Se um limite seria violado, o vetor `q_dot` inteiro é escalado (mantém a direção do movimento); a junta que sairia do limite
  de posição é parada.

## Resultados principais (rodada do simulador)
| Item | Resultado |
|---|---|
| A: FK x simulador (11 configurações, incluindo limites) | erro de posição <= 0,03 mm, orientação 0,0000° |
| B: IK, ida e volta (200 configurações) | sucesso 95,5% (semente próxima), 89,0% (semente fixa), 99,0% (semente fixa + 10 reinícios); erro máximo igual à tolerância (1e-3 mm) |
| B: múltiplas soluções | 8 soluções para uma mesma pose, erro de pose de 0,025 a 0,031 mm no simulador |
| C: jacobiana x diferenças finitas | erro máximo 3,5e-10 (200 configurações) |
| C: singularidades | cotovelo (fronteira), punho e ombro (internas); det J = a2 a3 sin(q3) sin(q5) [a2 sin(q2) + a3 sin(q2+q3) - d5 sin(q2+q3+q4)] |
| D, cenário 1 | erro de posição máximo 0,38 mm, sem acionar limites |
| D, cenário 2, pseudo-inversa | sigma_min mínimo 0,0022, erro máximo 1,6 mm, pico de q_dot comandado 4,20 rad/s (limite 3,14), 45 passos escalados, terminou no outro ramo do cotovelo |
| D, cenário 2, DLS | sigma_min mínimo 0,0492, erro máximo 12,5 mm, pico de q_dot 2,90 rad/s, voltou à configuração inicial |
| D, cenário 3, posição A | erro máximo 0,5 mm, velocidade da ferramenta 0,100 m/s, q_dot varia por um fator de 3,3 |
| D, cenário 3, posição B | erro máximo 45,9 mm num trecho do círculo, sigma_min mínimo 0,002 |

## Limitações conhecidas
- IK: com semente fixa a taxa de sucesso é menor que 100% (mínimos locais); com reinícios aleatórios fica perto de 99%.
- Colisões não são verificadas: algumas das 8 soluções da IK deixam o braço contorcido, e o simulador não avisa.
- A manutenção da orientação da ferramenta é feita pelo controlador (o erro de orientação entra no comando), mas o erro de
  orientação não é plotado nas figuras dos cenários; só o erro de posição aparece.
- Cenário 2: no simulador a pseudo-inversa cruzou a singularidade de cotovelo e terminou no outro ramo da solução;
  no modelo ideal isso não ocorreu. A causa não foi estabelecida.
- Cenário 3, posição B: parte do círculo fica fora do alcance com a orientação fixa, então a ferramenta sai da trajetória
  nesse trecho (erro de até cerca de 46 mm).

## Uso de IA
Ver `IA.md`.

## Relatório

### Parte A - Cinemática direta
`fkine(q)` usa DH **clássico** (`cinematica/ur5.py`). O zero de junta do modelo do CoppeliaSim difere do zero do DH, e as
dimensões do modelo diferem ligeiramente da folha de dados (ver tabela). Por isso o `fkine` usa offsets de junta
`[-90, -90, 0, -90, 0, -90]` graus e dimensões calibradas por mínimos quadrados contra a pose lida no simulador.

| Parâmetro | Folha de dados (UR) | Calibrado ao modelo do simulador |
|---|---|---|
| d1 | 89,159 mm | 74,55 mm |
| a2 | -425,0 mm | -425,09 mm |
| a3 | -392,25 mm | -392,15 mm |
| d4 | 109,15 mm | 110,0 mm |
| d5 | 94,65 mm | 94,76 mm |
| d6 | 82,3 mm | 74,93 mm |

`d1` e `d6` diferem mais porque absorvem a origem da base (`/UR5`) e a posição do objeto da ponta (`connection`) no modelo.

Validação contra o simulador em 11 configurações que **não** entraram na calibração (`testes/valida_fk.py`, `figuras/tabela_fk.csv`):

| Configuração | Erro de posição [mm] | Erro de orientação [graus] |
|---|---|---|
| home | 0,020 | 0,0000 |
| limite mínimo (todas as juntas a -360°) | 0,020 | 0,0000 |
| limite máximo (todas as juntas a +360°) | 0,020 | 0,0000 |
| limites alternados | 0,020 | 0,0000 |
| aleatória 1 a 7 | 0,029 / 0,030 / 0,024 / 0,022 / 0,028 / 0,027 / 0,023 | 0,0000 |

Critério (< 1 mm e < 0,5°): atendido com folga. Os limites de ±360° coincidem com o home no DH (a cinemática é periódica), então
essas configurações testam pouco a cinemática e muito a leitura do simulador nos limites.

### Parte B - Cinemática inversa
`ikine` (`cinematica/ikine.py`): DLS iterativo, passo limitado a 0,5 rad por iteração, erro de pose no referencial da base.
Nunca devolve resultado sem aviso: informa `ok`, o motivo e o erro final. Falha se não convergir (mínimo local, singularidade ou
pose inalcançável) ou se a solução violar limite de junta.

Teste de ida e volta (`testes/teste_ik.py`), 200 configurações aleatórias dentro dos limites:

| Semente | Sucesso | Erro máx. de posição | Erro máx. de orientação | Iterações médias |
|---|---|---|---|---|
| q + ruído de 0,5 rad | 191/200 (95,5%) | 9,9e-4 mm | 3,6e-5° | 15,3 |
| fixa, sem conhecer a resposta | 178/200 (89,0%) | 1,0e-3 mm | 4,7e-5° | 22,3 |
| fixa + até 10 reinícios aleatórios | 198/200 (99,0%) | 1,0e-3 mm | 4,7e-5° | 22,6 (só da tentativa que convergiu) |

O erro máximo é a própria tolerância do algoritmo (1 µm). Das falhas com semente fixa, as que investiguei eram mínimos locais em poses
alcançáveis. Casos de erro: uma pose a 2 m da base e uma pose válida com limites de ±1 rad são rejeitadas com mensagem
(`testes/teste_ik.py`).

**Múltiplas soluções** (`testes/ik_multiplas_sim.py`). Para uma pose da ferramenta (obtida de `q = [0,3, -0,6, 2,0, 0,4, 0,9, 0,3]`),
a busca por sementes aleatórias achou 8 soluções distintas. O rótulo do ramo é o sinal dos três fatores do determinante da jacobiana
(ombro, cotovelo, punho). Todas foram posicionadas no simulador, e a ferramenta ficou na mesma pose em todas:

| # | Ramo (ombro, cotovelo, punho) | q [graus] | Erro de pose no simulador [mm] |
|---|---|---|---|
| 1 | (-1, -1, -1) | 17,2; 90,8; -104,7; -63,0; -51,6; -162,8 | 0,029 |
| 2 | (-1, -1, 1) | 17,2; 73,0; -114,6; 144,7; 51,6; 17,2 | 0,025 |
| 3 | (-1, 1, -1) | 17,2; -7,9; 104,7; -173,7; -51,6; -162,8 | 0,029 |
| 4 | (-1, 1, 1) | 17,2; -34,4; 114,6; 22,9; 51,6; 17,2 | 0,031 |
| 5 | (1, -1, -1) | -113,3; 30,9; -107,8; -50,8; -105,6; -33,0 | 0,031 |
| 6 | (1, -1, 1) | -113,3; 9,5; -111,4; 154,3; 105,6; 147,0 | 0,027 |
| 7 | (1, 1, -1) | -113,3; -70,6; 107,8; -164,8; -105,6; -33,0 | 0,029 |
| 8 | (1, 1, 1) | -113,3; -95,2; 111,4; 36,1; 105,6; 147,0 | 0,031 |

**Como o código escolhe uma:** A mais próxima da configuração atual (distância angular respeitando a periodicidade de 2π). Para uma
configuração atual perturbada em torno de `q`, escolheu a solução 4. Em outras poses aleatórias a busca achou 8 ou 4 soluções; não
verifiquei se as poses com 4 realmente têm só 4. A IK não verifica colisão, e o simulador também não avisa.

### Parte C - Cinemática diferencial
**Jacobiana.** Geométrica, 6x6, no referencial da **base** (linhas 1-3: velocidade linear; 4-6: angular). Validada contra
diferenças finitas de `fkine` em 200 configurações aleatórias: erro máximo de 3,5e-10 (`testes/teste_jacobiana.py`).

**Singularidades.** O determinante tem forma fechada (conferida numericamente em 500 configurações, diferença máxima de 1e-16,
`testes/singularidades.py`):

`det J = a2 · a3 · sin(q3) · sin(q5) · [ a2 sin(q2) + a3 sin(q2+q3) - d5 sin(q2+q3+q4) ]`

| Singularidade | Condição | Classificação | `σ_min` medido | Interpretação |
|---|---|---|---|---|
| Cotovelo | sin q3 = 0 (braço esticado ou dobrado) | de fronteira | 8e-17 (q3 = 0) | a ferramenta não consegue se mover ao longo do eixo do braço |
| Punho | sin q5 = 0 (eixos 4 e 6 alinhados) | interna | 2e-17 | não interpretada fisicamente |
| Ombro | fator entre colchetes = 0 | interna | 3e-16 | não interpretada fisicamente |
| Home (q3 = q5 = 0) | cotovelo e punho ao mesmo tempo | dupla | 7e-18 | |

Para o cotovelo, o vetor singular à esquerda da jacobiana (a direção que "some") tem parte linear `[-0,031; 0,575; -0,817]`
(saída de `testes/singularidades.py`). Essa direção é paralela à reta do ombro até a ferramenta (cosseno de -0,999); essa comparação
foi feita num cálculo auxiliar, que não está no repositório. Para o punho e o ombro, o vetor singular mistura unidades (m e rad) e
não permite uma leitura física confiável, por isso essa interpretação foi omitida.

**Uma singularidade no simulador** (`testes/mostra_singularidade.py`): braço esticado (q3 = 0) com `σ_min` = 8,2e-17, comparado a
q3 = 0,35 (`σ_min` = 0,0575, `w` = 0,0145) e a q3 = 2,0 (`σ_min` = 0,1247, `w` = 0,0283).

| q3 = 0 (singular) | q3 = 0,35 | q3 = 2,0 |
|---|---|---|
| ![](figuras/sing_cotovelo_q3_0.png) | ![](figuras/sing_cotovelo_perto_q3_035.png) | ![](figuras/sing_cotovelo_dobrado_q3_20.png) |

**Mapa de `w`** (`testes/mapa_w.py`), com as singularidades marcadas. Painel esquerdo: `q2 x q3` com `q1`, `q4`, `q5` e `q6` fixos
(cotovelo em branco, ombro em vermelho); painel direito: `q4 x q5` com `q2` e `q3` fixos (punho em branco). `w` máximo: 0,0936 e 0,0366.
Os valores de `w` misturam unidades; só a comparação entre regiões tem significado.

![Mapa de w](figuras/mapa_w.png)

**Elipsoides de manipulabilidade de velocidade linear** (`testes/elipsoides.py`), `‖q_dot‖ = 1 rad/s`, mesma escala nos três.
A câmera varia entre os painéis, de propósito, para mostrar o achatamento.

| Configuração | σ(Jv) | κ(J) | σ_min(J) | w |
|---|---|---|---|---|
| bem condicionada (q3 = 2,0) | 0,674 / 0,355 / 0,218 | 15,6 | 0,125 | 0,0283 |
| intermediária (q3 = 0,35) | 1,061 / 0,386 / 0,064 | 35,7 | 0,058 | 0,0145 |
| perto da singularidade (q3 = 0,03) | 1,072 / 0,531 / 0,016 | 416 | 0,005 | 0,0018 |

Perto da singularidade, só um semi-eixo colapsa (0,016); os outros dois continuam grandes, então o elipsoide vira um disco achatado.

![Elipsoides](figuras/elipsoides.png)

### Parte D - Controle por velocidade
**Lei de controle** (`cinematica/controle.py`): `q_dot = J+ (x_d_dot + K e)`, K = 5, passo de simulação de 0,01 s (modo stepping),
juntas do simulador em modo de velocidade (`sim.setJointTargetVelocity`). O erro `e` usa a pose **medida** (`q` lido do simulador).
Os gráficos mostram `q`, `q_dot` e a posição da ponta **medidos no simulador**; a velocidade da ferramenta realizada é a derivada
numérica da posição medida.

**Limites** (Universal Robots, *UR5 Technical Specifications*, 06/2023): ±360° e ±180°/s em todas as juntas, marcados nos gráficos
(tracejado). Se o comando violaria o limite de velocidade, o vetor `q_dot` inteiro é escalado (mantém a direção do movimento); a junta
que sairia do limite de posição é parada. Na prática, só o escalonamento foi exercitado (cenário 2).

**Cenário 1 - cordão de solda em reta** (reta de 25 cm em +y, 0,10 m/s trapezoidal, orientação mantida, DLS com λ = 0,01):
erro de posição máximo 0,38 mm (final 0,244 mm), `σ_min` mínimo 0,125, máximo de `q_dot` em valor absoluto 0,226 rad/s, nenhum limite acionado.
A velocidade realizada segue o trapézio; o erro cresce nas rampas e cai no trecho de velocidade constante.

![Cenário 1](figuras/cenario1.png)

**Cenário 2 - passe perto da singularidade de cotovelo** (subida vertical de 0,387 m, a 1 mm do limite alcançável com a orientação
fixa, e volta, até 0,45 m/s; pseudo-inversa pura x DLS com λ = 0,05, a mesma trajetória):

| | Pseudo-inversa pura | DLS (λ = 0,05) |
|---|---|---|
| `σ_min` mínimo | 0,0022 | 0,0492 |
| `w` mínimo | 4,4e-4 | 1,0e-2 |
| Erro de rastreamento máximo | 1,6 mm | 12,5 mm |
| Pico de `q_dot` comandado (antes dos limites) | 4,20 rad/s (limite 3,14) | 2,90 rad/s |
| Passos com escalonamento | 45 | 0 |
| Configuração final | **outro ramo** (cotovelo trocado) | igual à inicial |

Na pseudo-inversa, `q3` passou por zero (|q3| mínimo = 0,014 rad) e terminou em -2,0. A configuração final
`[0,3; 1,275; -2,0; 2,526; 0,9; 0,3]` é a solução 2 da lista da Parte B, enquanto a inicial é a solução 4: mudou só o sinal do cotovelo.
O DLS evitou a singularidade, ao custo de mais erro. No modelo cinemático ideal a pseudo-inversa **não** cruzou zero (|q3| mínimo = 0,028),
então a troca de ramo só apareceu no simulador. A causa não foi estabelecida (hipóteses não verificadas: saturação de `q3` no limite
de velocidade e dinâmica das juntas). Só testei λ = 0,05.

![Cenário 2, comparação](figuras/cenario2_comparacao.png)
![Cenário 2, pseudo-inversa](figuras/cenario2_pinv.png)
![Cenário 2, DLS](figuras/cenario2_dls.png)

**Cenário 3 - cordão circular** (R = 0,10 m, plano horizontal, 0,10 m/s trapezoidal, orientação mantida, DLS com λ = 0,02, uma volta, em duas posições):

| | A (bem dentro do alcance) | B (círculo deslocado, perto da base) |
|---|---|---|
| `σ_min` mínimo | 0,125 | 0,002 |
| Erro máximo | 0,5 mm | 45,9 mm |
| `‖v‖` no trecho constante | 0,100 ± 0,000 m/s | 0,099 ± 0,018 m/s |
| Máx. de `q_dot` (valor absoluto) no trecho constante | de 0,14 a 0,48 rad/s (razão 3,3) | de 0,20 a 2,34 rad/s (razão 11,5) |
| Passos escalados | 0 | 0 |

*Por que exige controle de velocidade:* a qualidade do cordão depende da velocidade da ferramenta ser constante. Para manter 0,10 m/s,
a velocidade das juntas precisa variar por um fator de 3,3 ao longo do círculo A, então velocidades de junta fixas não serviriam. O
resolved-rate converte a velocidade desejada da ferramenta em `q_dot` a cada instante, com a pose medida.

*O que revelou sobre o robô:* o espaço de trabalho não é uniforme. O mesmo círculo é seguido com erro de 0,5 mm em A, enquanto em B o trecho
mais próximo da base não é seguido: a vista de cima mostra a trajetória realizada cortando caminho nesse arco, o erro chega a cerca de 46 mm
e `σ_min` cai a 0,002. A velocidade da ferramenta também deixa de ser constante nesse trecho: pelo gráfico, cai a cerca de 0,04 m/s
(em torno de 3,1 s), sobe a cerca de 0,147 m/s (em torno de 3,9 s), cai de novo a cerca de 0,07 m/s (em torno de 4,4 s) e só volta a
0,10 m/s depois de cerca de 4,9 s (valores lidos do gráfico, aproximados). Em testes de alcançabilidade por IK feitos durante o
desenvolvimento (não incluídos no repositório), esse arco ficou fora do alcance com a orientação fixa. O DLS mantém as juntas dentro do
limite (pico de 2,34 rad/s), mas não cria alcance que o robô não tem. A posição da peça em relação à base deve ser escolhida com o mapa de `w`.

![Cenário 3, posição A](figuras/cenario3_A.png)
![Cenário 3, posição B](figuras/cenario3_B.png)
![Cenário 3, vista de cima](figuras/cenario3_trajetoria.png)

### Discussão
- **Calibração entre modelo e simulador.** O DH da folha de dados não reproduzia o modelo do CoppeliaSim (zero de junta e dimensões
  diferentes). Só a comparação com a pose lida do simulador expôs isso. A validação em configurações fora da calibração mostrou erro de
  0,03 mm.
- **Compromisso do DLS.** No cenário 2, o DLS manteve as juntas abaixo do limite e o robô na mesma configuração, mas rastreou pior (12,5 mm
  contra 1,6 mm). A pseudo-inversa rastreou melhor, mas cruzou a singularidade, saturou o limite de velocidade de junta e terminou
  em outro ramo da solução, o que num cordão de solda seria um problema real. O λ não foi otimizado.
- **Modelo cinemático x simulador.** A troca de ramo da pseudo-inversa não apareceu no modelo ideal; no cenário 3 o modelo ideal
  previu bem o simulador. Não sei dizer por que a diferença aparece num caso e no outro.
- **Limitações.** A IK tem 89% de sucesso com semente fixa (99% com reinícios) e não verifica colisão. O erro de orientação não é
  plotado nos cenários (o controlador o inclui, mas a manutenção da orientação não está demonstrada numa figura). A interpretação física
  das singularidades de punho e ombro não foi verificada. Cada cenário foi rodado numa única rodada do simulador.
