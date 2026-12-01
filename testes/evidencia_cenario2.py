import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import numpy as np

# Uso:  python testes/evidencia_cenario2.py          -> dados do simulador (figuras/cenario2_*.csv)
#       python testes/evidencia_cenario2.py _ideal   -> dados do modelo ideal (figuras/cenario2_*_ideal.csv)
sufixo = sys.argv[1] if len(sys.argv) > 1 else ''
origem = 'modelo ideal (sem simulador)' if sufixo else 'simulador'

np.set_printoptions(precision=3, suppress=True)
saida = []
def p(txt=''):
    print(txt); saida.append(txt)

p(f"Cenário 2 - configuração das juntas no início e no fim de cada execução (dados do {origem})")
p(f"Colunas lidas de figuras/cenario2_*{sufixo}.csv: q1..q6 e sigma_min\n")
for nome in ('pinv', 'dls'):
    A = np.loadtxt(os.path.join(RAIZ, 'figuras', f'cenario2_{nome}{sufixo}.csv'), delimiter=',', skiprows=1)
    t, q, smin = A[:, 0], A[:, 1:7], A[:, 29]
    i0 = int(np.argmin(np.abs(q[:, 2])))
    cruzou = bool(np.any(np.sign(q[1:, 2]) != np.sign(q[0, 2])))
    p(f"[{nome}] q inicial = {q[0]}")
    p(f"[{nome}] q final   = {q[-1]}")
    p(f"[{nome}] q3 passou por zero (trocou de sinal)? {'SIM' if cruzou else 'não'}   |q3| mínimo = {abs(q[i0, 2]):.3f} rad em t = {t[i0]:.2f} s")
    p(f"[{nome}] sigma_min inicial = {smin[0]:.3f}   final = {smin[-1]:.3f}\n")

os.makedirs(os.path.join(RAIZ, 'figuras', 'ia'), exist_ok=True)
with open(os.path.join(RAIZ, 'figuras', 'ia', f'ep5_cenario2_ramo{sufixo}.txt'), 'w', encoding='utf-8') as f:
    f.write('\n'.join(saida) + '\n')