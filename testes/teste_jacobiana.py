import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from cinematica.ur5 import fkine
from cinematica.jacobiana import jacobiana, medidas

def jac_dif_finitas(q, d=1e-6):
    J = np.zeros((6, 6))
    for i in range(6):
        e = np.zeros(6); e[i] = d
        Tp, Tm = fkine(q + e), fkine(q - e)
        J[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * d)
        A = Tp[:3, :3] @ Tm[:3, :3].T            # rotação relativa (pequena)
        S = (A - A.T) / 2
        J[3:, i] = np.array([S[2, 1], S[0, 2], S[1, 0]]) / (2 * d)   # omega na base
    return J

rng = np.random.default_rng(7)
erros = []
for _ in range(200):
    q = rng.uniform(-np.pi, np.pi, 6)
    erros.append(np.abs(jacobiana(q) - jac_dif_finitas(q)).max())
print(f"200 configurações aleatórias: erro máximo |J - J_dif.finitas| = {max(erros):.2e}")
print("PASSOU" if max(erros) < 1e-6 else "FALHOU")

np.set_printoptions(precision=4, suppress=True)
for nome, q in [('home (q=0)', np.zeros(6)),
                ('q=[0,-0.8,1.2,0.5,0.9,0.3]', np.array([0, -0.8, 1.2, 0.5, 0.9, 0.3]))]:
    w, k, smin = medidas(jacobiana(q))
    print(f"{nome}: w={w:.4g}  kappa={k:.4g}  sigma_min={smin:.4g}")