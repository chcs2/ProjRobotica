import numpy as np
from cinematica.ur5 import DH_SIM, OFFSET_SIM, dh_matrix

def frames(q, dh=DH_SIM, offset=OFFSET_SIM):
    """Devolve [T0, T1, ..., T6]: poses dos referenciais DH na base."""
    Ts = [np.eye(4)]
    for i in range(6):
        a, alpha, d = dh[i]
        Ts.append(Ts[-1] @ dh_matrix(a, alpha, d, q[i] + offset[i]))
    return Ts

def jacobiana(q):
    """Jacobiana geométrica 6x6, expressa no referencial da BASE.
    Linhas 0-2: velocidade linear [m/s por rad/s]; linhas 3-5: angular [rad/s por rad/s].
    Junta i gira em torno de z_{i-1}: Jv_i = z x (p_e - p_{i-1}), Jw_i = z."""
    Ts = frames(q)
    pe = Ts[6][:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z = Ts[i][:3, 2]
        p = Ts[i][:3, 3]
        J[:3, i] = np.cross(z, pe - p)
        J[3:, i] = z
    return J

def medidas(J):
    """Manipulabilidade w, número de condição kappa e sigma_min."""
    s = np.linalg.svd(J, compute_uv=False)
    w = np.sqrt(max(np.linalg.det(J @ J.T), 0.0))
    kappa = s[0] / s[-1] if s[-1] > 1e-12 else np.inf
    return w, kappa, s[-1]