import numpy as np
from dataclasses import dataclass
from cinematica.ur5 import fkine
from cinematica.jacobiana import jacobiana

LIM_PADRAO = (-2*np.pi, 2*np.pi)     # limites de junta do modelo do simulador (±360°)

@dataclass
class ResultadoIK:
    q: np.ndarray        # solução (ou a melhor tentativa, se ok = False)
    ok: bool
    iteracoes: int
    erro_pos: float      # m
    erro_ori: float      # rad
    motivo: str

def erro_pose(T, Td):
    """Erro de pose [posição; orientação] no referencial da base (mesmo da jacobiana)."""
    ep = Td[:3, 3] - T[:3, 3]
    Re = Td[:3, :3] @ T[:3, :3].T
    v = 0.5 * np.array([Re[2, 1]-Re[1, 2], Re[0, 2]-Re[2, 0], Re[1, 0]-Re[0, 1]])
    c = (np.trace(Re) - 1) / 2
    s = np.linalg.norm(v)
    if s < 1e-9 and c < 0:                      # ângulo ~ 180°: eixo pela diagonal
        eixo = np.sqrt(np.maximum((np.diag(Re) + 1) / 2, 0))
        eo = np.pi * eixo
    elif s < 1e-12:
        eo = np.zeros(3)
    else:
        eo = np.arctan2(s, c) * v / s
    return np.r_[ep, eo]

def _ik_uma_vez(Td, q0, lam, max_iter, tol_pos, tol_ori, limites, passo_max):
    q = np.array(q0, dtype=float)
    ep = eo = np.inf
    for k in range(1, max_iter + 1):
        e = erro_pose(fkine(q), Td)
        ep, eo = np.linalg.norm(e[:3]), np.linalg.norm(e[3:])
        if ep < tol_pos and eo < tol_ori:
            break
        J = jacobiana(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(6), e)
        n = np.max(np.abs(dq))
        if n > passo_max:                        # limita o passo por iteração
            dq *= passo_max / n
        q = q + dq
    else:
        return ResultadoIK(q, False, max_iter, ep, eo,
                           "não convergiu (mínimo local, singularidade ou pose inalcançável)")
    # as juntas são periódicas no DH: leva a solução para [-pi, pi] e confere os limites
    qw = (q + np.pi) % (2*np.pi) - np.pi
    if np.any(qw < limites[0]) or np.any(qw > limites[1]):
        return ResultadoIK(qw, False, k, ep, eo, "solução viola limite de junta")
    return ResultadoIK(qw, True, k, ep, eo, "ok")

def ikine(Td, q0=None, lam=0.02, max_iter=300, tol_pos=1e-6, tol_ori=1e-6,
          limites=LIM_PADRAO, passo_max=0.5, reinicios=0, rng=None):
    """IK numérica por DLS iterativo. Nunca devolve lixo em silêncio: veja .ok e .motivo.
    q0: semente (a solução devolvida tende a ser a mais próxima dela).
    reinicios: se falhar, tenta até N sementes aleatórias antes de desistir."""
    q0 = np.zeros(6) if q0 is None else np.array(q0, dtype=float)
    r = _ik_uma_vez(Td, q0, lam, max_iter, tol_pos, tol_ori, limites, passo_max)
    if r.ok or reinicios == 0:
        return r
    rng = np.random.default_rng(0) if rng is None else rng
    melhor = r
    for _ in range(reinicios):
        r = _ik_uma_vez(Td, rng.uniform(-np.pi, np.pi, 6), lam, max_iter,
                        tol_pos, tol_ori, limites, passo_max)
        if r.ok:
            return r
        if r.erro_pos < melhor.erro_pos:
            melhor = r
    return melhor