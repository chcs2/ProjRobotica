# Diário de IA

Ferramenta usada em todo o projeto: Claude (Anthropic), Sonnet 5.5, pelo chat (claude.ai).
A IA escreveu a maior parte do código e das explicações. Todas as validações (comparação com o simulador,
testes, execução dos cenários) foram rodadas por mim, e os números citados vêm dessas execuções.

| # | Tema | Tipo | Evidência em figuras/ia/ |
|---|---|---|---|
| 1 | Teste de velocidade da junta | erro da IA, detectado e corrigido | ep1_antes_teste.png, ep1_depois_diagnostico.png |
| 2 | fkine não batia com o simulador | erro da IA, detectado e corrigido | ep2_antes_depois.txt, ep2_matrizes_sim_dh.png, ep2_tabela_antes_depois.png |
| 3 | Jacobiana | uso verificado (sem erro) | ep3_jacobiana_passou.png |
| 4 | Menu de singularidades | afirmação errada da IA, detectada por medição | figuras/demo_singularidades.txt |
| 5 | Cenário 2: troca de ramo da pseudo-inversa | resultado do modelo ideal não se confirmou no simulador | ep5_cenario2_ramo.txt, ep5_cenario2_ramo_ideal.txt, ep5_terminal_simulador.png, ep5_terminal_ideal.png, ep5_cenario2_pinv.png |

Episódios de intervenção com evidência completa: 1, 2 e 5. O episódio 3 é uso verificado (a IA acertou) e o 4 é
parcial, porque a saída da versão anterior não foi salva em arquivo.

## Episódio 1 — 2026-11-28 — Teste de velocidade da junta
- **Ferramenta / modelo:** Claude (Anthropic), Sonnet 5.5
- **Objetivo:** Verificar se as juntas do UR5 respondem a setJointTargetVelocity
- **Pedido (resumo):** "Como testar o controle por velocidade pelo Python"
- **O que veio:** script com startSimulation, velocidade 0,2 rad/s, time.sleep(2) e leitura da posição
- **Estava correto?** Parcialmente
- **Como verificaram:** Rodei o script e obtive q = 8,74 rad (esperado ≈ 0,4 rad). A IA propôs um diagnóstico em modo stepping imprimindo t, q e v; eu o rodei
- **Intervenção:** no diagnóstico, v = 0,2 rad/s e q cresceu 0,1 rad a cada 0,5 s, então o controle por velocidade estava certo. O erro era usar sleep (tempo real) com o tempo do simulador, que avançou cerca de 44 s enquanto o Python esperava 2 s. Passei a usar o modo stepping (client.step()) em todos os scripts
- **Evidência:** figuras/ia/ep1_antes_teste.png (saída 8,74 rad) e figuras/ia/ep1_depois_diagnostico.png (v = 0,2000 rad/s); código: figuras/ia/ep1_teste_com_sleep.py (original, não alterado) e testes/diagnostico_velocidade.py

## Episódio 2 — 2026-11-28 — fkine do UR5 não batia com o simulador
- **Ferramenta / modelo:** Claude (Anthropic), Sonnet 5.5
- **Objetivo:** Implementar fkine(q) do UR5 e validar contra a pose do efetuador no CoppeliaSim
- **Pedido (resumo):** "Monte a tabela DH do UR5 e o fkine"
- **O que veio:** DH clássico com os parâmetros da folha de dados da Universal Robots, sem offsets de junta
- **Estava correto?** Não. Em q = 0, o DH deixa o braço deitado e o simulador o deixa em pé. Nas 13 configurações testadas, o erro de orientação ficou entre 94° e 178° e o de posição entre 16 mm e 1,55 m
- **Como verificaram:** Comparei a matriz 4x4 calculada com a lida no simulador, em q = 0 e depois em 13 configurações (home, uma junta de cada vez a +60° e seis aleatórias)
- **Intervenção:** com as matrizes que enviei, a IA fez uma busca numérica e propôs os offsets [-90°, -90°, 0°, -90°, 0°, -90°]. Com eles a orientação zerou (0,000°), mas o erro de posição continuou entre 9 e 18,5 mm e variava de uma configuração para outra, o que mostrou que não era um deslocamento fixo. A IA então calibrou as seis dimensões do DH ao modelo do simulador (d1 e d6 absorvem a origem da base e da ponta). Meu papel foi rodar as comparações com o simulador e validar o resultado em 11 configurações novas, que não entraram na calibração: erro < 0,03 mm e 0,0000° (figuras/tabela_fk.csv)
- **Evidência:** figuras/ia/ep2_antes_depois.txt (o mesmo teste, rodado de novo depois, reproduziu os números originais: 15,90 mm no home e 9,15 a 18,51 mm nas aleatórias, antes da calibração; 0,016 a 0,029 mm depois), prints figuras/ia/ep2_matrizes_sim_dh.png e figuras/ia/ep2_tabela_antes_depois.png

## Episódio 3 — 2026-11-28 — Jacobiana geométrica do UR5
- **Ferramenta / modelo:** Claude (Anthropic), Sonnet 5.5
- **Objetivo:** implementar J(q) 6x6 no referencial da base e validar
- **Pedido (resumo):** "Corrija a jacobiana a seguir e valide contra diferenças finitas"
- **O que veio:** Jacobiana geométrica (Jv_i = z_{i-1} x (p_e - p_{i-1}), Jw_i = z_{i-1}) e um teste de diferenças finitas
- **Estava correto?** Sim
- **Como verificaram:** Rodei o teste em 200 configurações aleatórias: erro máximo 3,5e-10 (critério 1e-6). No home, sigma_min ≈ 7e-18, que bate com a previsão de que ele é singular
- **Intervenção:** Nenhuma. Verifiquei antes de seguir em frente, porque referencial e ordem das linhas linear/angular são pontos de erro comuns
- **Evidência:** figuras/ia/ep3_jacobiana_passou.png (saída do teste_jacobiana.py)

## Episódio 4 — 2026-11-28 — Menu de singularidades: afirmação errada e arredondamento
- **Ferramenta / modelo:** Claude (Anthropic), Sonnet 5.5
- **Objetivo:** Posicionar o UR5 em configurações singulares e próximas no simulador
- **Pedido (resumo):** "Mostrar uma singularidade no simulador"
- **O que veio:** Menu com 6 configurações. A IA afirmou que sigma_min cresce com q3 e fixou q2 = -0,583 (arredondado) na opção do ombro
- **Estava correto?** Não, em dois pontos
- **Como verificaram:** Rodei o menu e li o sigma_min impresso. A opção 3 (q3 = 1,2) deu 0,0352, menor que a opção 2 (q3 = 0,35), que deu 0,0575, contrariando a afirmação. A opção 5 deu 1,3e-5 em vez de ~1e-16, por causa do arredondamento de q2
- **Intervenção:** a IA apontou a afirmação errada na mensagem seguinte, ao calcular os valores esperados, antes de eu rodar o menu. Eu confirmei nos valores medidos e troquei a opção 3 por q3 = 2,0, que deu sigma_min = 0,1247 (figuras/demo_singularidades.txt). A opção 5 não entrou nas figuras nem no relatório
- **Evidência:** figuras/demo_singularidades.txt (opções 1 a 3, depois da correção). A saída da versão anterior não foi salva em arquivo

## Episódio 5 — AAAA-MM-DD — Cenário 2: o modelo ideal não previu a troca de ramo do cotovelo
- **Ferramenta / modelo:** Claude (Anthropic), Sonnet 5.5
- **Objetivo:** Comparar pseudo-inversa pura e DLS numa trajetória que se aproxima da singularidade de cotovelo
- **Pedido (resumo):** "Ajude-me com o cenário 2: passagem perto de uma singularidade, pseudo-inversa x DLS"
- **O que veio:** Script do cenário 2 com uma subida vertical até cerca de 1 mm da fronteira do espaço de trabalho, e volta. A IA descreveu a trajetória como "tangenciar" a singularidade de cotovelo e, com base no modelo ideal (sem dinâmica), descreveu o efeito esperado da pseudo-inversa como um pico de velocidade de junta na inversão, sem prever troca de ramo (que não aparecia no modelo)
- **Estava correto?** Parcialmente. O pico de velocidade (4,20 rad/s comandado, 45 passos escalados) ocorreu como descrito, mas no simulador a pseudo-inversa cruzou a singularidade e terminou no outro ramo da solução, o que o modelo ideal não mostrava
- **Como verificaram:** Rodei o cenário no simulador e li os CSV (testes/evidencia_cenario2.py). Na pseudo-inversa, q3 trocou de sinal (|q3| mínimo = 0,014 rad em t = 1,08 s) e terminou em -2,0. A configuração final [0,3 1,275 -2,0 2,526 0,9 0,3] é a solução 2 da lista de 8 soluções da IK (Parte B), enquanto a inicial é a solução 4: mudou apenas o sinal do cotovelo. sigma_min terminou em 0,139 contra 0,125 no início. No DLS, as juntas voltaram à configuração inicial (q3 final = 1,999). No modelo ideal, com o mesmo script, q3 não trocou de sinal (|q3| mínimo = 0,028)
- **Intervenção:** a IA percebeu a troca de ramo ao ler o gráfico que enviei, e eu confirmei nos dados dos CSV. A descrição do resultado passou a ser "a pseudo-inversa cruzou a singularidade e terminou no outro ramo, e o DLS a evitou ao custo de mais erro de rastreamento (12,5 mm contra 1,6 mm)", em vez de "tangenciou". A causa da diferença entre modelo ideal e simulador não foi estabelecida; as hipóteses (saturação de q3 no limite de velocidade e dinâmica das juntas) não foram verificadas
- **O que a IA sozinha não fez:** prever o comportamento no simulador. A troca de ramo só apareceu na execução com dinâmica real
- **Evidência:** figuras/ia/ep5_cenario2_ramo.txt (simulador) e figuras/ia/ep5_cenario2_ramo_ideal.txt (modelo ideal), prints figuras/ia/ep5_terminal_simulador.png e figuras/ia/ep5_terminal_ideal.png, e cópias das figuras figuras/ia/ep5_cenario2_pinv.png e figuras/ia/ep5_cenario2_comparacao.png
