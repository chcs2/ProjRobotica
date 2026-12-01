import numpy as np

# DH clássico: [a, alpha, d] em metros e radianos, theta = sinal*q + offset
# Parâmetros da folha de dados da Universal Robots (UR5)
DH_UR = np.array([
    [ 0.0,      np.pi/2, 0.089159],
    [-0.425,    0.0,     0.0],
    [-0.39225,  0.0,     0.0],
    [ 0.0,      np.pi/2, 0.10915],
    [ 0.0,     -np.pi/2, 0.09465],
    [ 0.0,      0.0,     0.0823],
])

# Dimensões ajustadas ao modelo do CoppeliaSim (calibração por mínimos quadrados;
# d1 e d6 absorvem a origem da base /UR5 e o objeto da ponta "connection")
DH_SIM = np.array([
    [ 0.0,      np.pi/2, 0.07455],
    [-0.42509,  0.0,     0.0],
    [-0.39215,  0.0,     0.0],
    [ 0.0,      np.pi/2, 0.1100],
    [ 0.0,     -np.pi/2, 0.09476],
    [ 0.0,      0.0,     0.07493],
])

# Offsets de junta entre o zero do modelo do simulador e o zero do DH
OFFSET_SIM = np.array([-1, -1, 0, -1, 0, -1]) * np.pi / 2

def dh_matrix(a, alpha, d, theta):
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st*ca,  st*sa, a*ct],
        [st,  ct*ca, -ct*sa, a*st],
        [0,   sa,     ca,    d],
        [0,   0,      0,     1],
    ])

def fkine(q, dh=DH_SIM, offset=OFFSET_SIM):
    """q: 6 ângulos em rad (convenção do simulador). Devolve T (4x4) base -> ponta."""
    q = np.asarray(q, dtype=float)
    T = np.eye(4)
    for i in range(6):
        a, alpha, d = dh[i]
        T = T @ dh_matrix(a, alpha, d, q[i] + offset[i])
    return T