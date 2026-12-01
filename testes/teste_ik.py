import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import numpy as np
from cinematica.ur5 import fkine
from cinematica.ikine import ikine, erro_pose

N = 200
rng = np.random.default_rng(11)
Q = rng.uniform(-np.pi, np.pi, (N, 6))                   # configurações válidas (dentro dos limites)
SEMENTE_FIXA = np.array([0.3, -0.6, 2.0, 0.4, 0.9, 0.3]) # semente única, sem conhecer a resposta

def roda(nome, semente_de, reinicios=0):
    ok = 0; erros_p = []; erros_o = []; iters = []; falhas = []
    for i, q in enumerate(Q):
        Td = fkine(q)
        r = ikine(Td, q0=semente_de(q), reinicios=reinicios)
        if r.ok:
            e = erro_pose(fkine(r.q), Td)            # volta: fkine(ikine(T)) ≈ T
            ok += 1; erros_p.append(np.linalg.norm(e[:3])); erros_o.append(np.linalg.norm(e[3:]))
            iters.append(r.iteracoes)
        else:
            falhas.append((i, r.motivo))
    print(f"[{nome}] sucesso = {ok}/{N} ({100*ok/N:.1f}%)  "
          f"erro máx pos = {max(erros_p)*1000:.2e} mm  erro máx ori = {np.degrees(max(erros_o)):.2e}°  "
          f"iterações médias = {np.mean(iters):.1f}")
    return ok, falhas

# (a) semente próxima da resposta, (b) semente fixa, (c) semente fixa + até 10 reinícios aleatórios
ra = roda("(a) semente = q + ruído(0,5 rad)", lambda q: q + rng.normal(0, 0.5, 6))
rb = roda("(b) semente fixa", lambda q: SEMENTE_FIXA)
rc = roda("(c) semente fixa + 10 reinícios", lambda q: SEMENTE_FIXA, reinicios=10)

# Casos de erro: o código não pode devolver lixo em silêncio
print("\nCasos de erro:")
T_longe = np.eye(4); T_longe[:3, 3] = [2.0, 0, 0]
r = ikine(T_longe, q0=SEMENTE_FIXA)
print(f"  pose a 2 m da base: ok = {r.ok}  ({r.motivo})")
T_ok = fkine(np.array([2.5, -0.6, 2.0, 0.4, 0.9, 0.3]))
r = ikine(T_ok, q0=SEMENTE_FIXA, limites=(-1.0, 1.0))
print(f"  pose válida, mas limites de ±1 rad: ok = {r.ok}  ({r.motivo})")