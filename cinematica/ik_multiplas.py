import numpy as np
from cinematica.ur5 import fkine, DH_SIM
from cinematica.ikine import ikine, erro_pose

a2, a3, d5 = DH_SIM[1, 0], DH_SIM[2, 0], DH_SIM[4, 2]

def ramo(q):
    """Rótulo da família de solução: sinais dos três fatores do det J
    (ombro, cotovelo, punho). Cada combinação de sinais é um ramo distinto."""
    S = a2*np.sin(q[1]) + a3*np.sin(q[1]+q[2]) - d5*np.sin(q[1]+q[2]+q[3])
    return (int(np.sign(S)), int(np.sign(np.sin(q[2]))), int(np.sign(np.sin(q[4]))))

def dif_angular(qa, qb):
    """Distância entre configurações, respeitando a periodicidade de 2*pi."""
    d = (qa - qb + np.pi) % (2*np.pi) - np.pi
    return np.linalg.norm(d)

def ikine_todas(Td, n_sementes=300, seed=0, tol_unica=1e-3, **kw):
    """Procura soluções distintas por várias sementes aleatórias."""
    rng = np.random.default_rng(seed)
    sols = []
    for _ in range(n_sementes):
        r = ikine(Td, q0=rng.uniform(-np.pi, np.pi, 6), **kw)
        if r.ok and all(dif_angular(r.q, s) > tol_unica for s in sols):
            sols.append(r.q)
    return sols

def escolhe(sols, q_atual):
    """Critério do código: a solução mais próxima da configuração atual."""
    return min(sols, key=lambda s: dif_angular(s, q_atual))