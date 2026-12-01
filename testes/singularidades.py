import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from cinematica.ur5 import DH_SIM
from cinematica.jacobiana import jacobiana, medidas

a2, a3, d4, d5 = DH_SIM[1, 0], DH_SIM[2, 0], DH_SIM[3, 2], DH_SIM[4, 2]

def S_ombro(q):
    """Fator do ombro, na convenção de q do simulador."""
    return a2*np.sin(q[1]) + a3*np.sin(q[1]+q[2]) - d5*np.sin(q[1]+q[2]+q[3])

def det_analitico(q):
    return a2*a3*np.sin(q[2])*np.sin(q[4])*S_ombro(q)

# 1) Verifica o determinante em forma fechada contra o numérico
rng = np.random.default_rng(3)
err = max(abs(np.linalg.det(jacobiana(q)) - det_analitico(q))
          for q in rng.uniform(-np.pi, np.pi, (500, 6)))
print(f"|det J numérico - fórmula| máximo em 500 configurações: {err:.2e}")

# 2) Resolve S_ombro = 0 em q2 por bisseção (q1, q3..q6 fixos)
def raiz_ombro(q, lo=-1.0, hi=0.0):
    f = lambda q2: S_ombro(np.r_[q[0], q2, q[2:]])
    assert f(lo) * f(hi) < 0, "sem mudança de sinal no intervalo"
    for _ in range(80):
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if f(lo) * f(mid) <= 0 else (mid, hi)
    return (lo + hi) / 2

q_ombro = np.array([0.3, 0.0, 1.0, 0.5, 0.9, 0.3])
q_ombro[1] = raiz_ombro(q_ombro)

casos = {
    'cotovelo (q3=0, braço esticado)':     (np.array([0.3, -0.6, 0.0, 0.4, 0.9, 0.3]), 'fronteira'),
    'punho (q5=0, eixos 4 e 6 alinhados)': (np.array([0.3, -0.8, 1.2, 0.5, 0.0, 0.3]), 'interna'),
    'ombro (S=0, punho junto ao eixo 1)':  (q_ombro, 'interna'),
    'referência (bem condicionada)':       (np.array([0.3, -0.8, 1.2, 0.5, 0.9, 0.3]), '-'),
}

np.set_printoptions(precision=3, suppress=True)
print()
for nome, (q, tipo) in casos.items():
    J = jacobiana(q)
    U, s, Vt = np.linalg.svd(J)
    w, kappa, smin = medidas(J)
    print(f"{nome}  [{tipo}]")
    print(f"   q = {q}")
    print(f"   sigma_min = {smin:.3e}   w = {w:.3e}")
    print(f"   direção que 'some' (último vetor singular à esquerda, base):")
    print(f"      linear  = {U[:3, -1]}   angular = {U[3:, -1]}")