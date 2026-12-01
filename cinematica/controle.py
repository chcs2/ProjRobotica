import numpy as np
from cinematica.ur5 import fkine
from cinematica.jacobiana import jacobiana, medidas
from cinematica.ikine import erro_pose

# Limites do UR5 (folha de dados: ±360° e 180°/s por junta; confirme na sua folha)
QDOT_MAX = np.full(6, np.pi)             # rad/s
Q_MIN, Q_MAX = -2*np.pi, 2*np.pi         # rad

def inversa(J, modo='dls', lam=0.02, eps=0.05, lam_max=0.1):
    """Inversa de J: 'pinv' (pseudo-inversa pura), 'dls' (λ fixo) ou 'dls_adapt' (λ em função de σ_min)."""
    if modo == 'pinv':
        return np.linalg.pinv(J)
    if modo == 'dls_adapt':
        smin = np.linalg.svd(J, compute_uv=False)[-1]
        lam = 0.0 if smin >= eps else lam_max * np.sqrt(1 - (smin/eps)**2)
    return J.T @ np.linalg.inv(J @ J.T + lam**2 * np.eye(6))

def aplica_limites(q, qdot, dt):
    """Escala o vetor inteiro para respeitar |qdot_i| <= QDOT_MAX (mantém a direção do movimento)
    e para qualquer junta que sairia do limite de posição no próximo passo."""
    flags = {'escalou': False, 'parou': False, 'pico_bruto': float(np.max(np.abs(qdot)))}
    s = np.min(QDOT_MAX / np.maximum(np.abs(qdot), 1e-12))
    if s < 1.0:
        qdot = qdot * s
        flags['escalou'] = True
    prox = q + qdot * dt
    fora = (prox < Q_MIN) | (prox > Q_MAX)
    if fora.any():
        qdot = qdot.copy(); qdot[fora] = 0.0
        flags['parou'] = True
    return qdot, flags

def comando(q, Td, vd, K=5.0, modo='dls', lam=0.02, dt=0.01):
    """Um passo de resolved-rate:  qdot = J† ( xd_dot + K (xd - x) ).
    q: configuração MEDIDA; Td: pose desejada (4x4); vd: velocidade linear desejada (3,)."""
    e = erro_pose(fkine(q), Td)
    v = np.r_[vd, np.zeros(3)] + K * e
    J = jacobiana(q)
    qdot = inversa(J, modo, lam) @ v
    qdot, flags = aplica_limites(q, qdot, dt)
    return qdot, e, flags

class RetaTrapezoidal:
    """Reta de p0 na direção 'dir' por 'dist' metros, perfil trapezoidal (ou triangular se curta)."""
    def __init__(self, p0, direcao, dist, vmax, amax):
        self.p0 = np.asarray(p0, float); self.u = np.asarray(direcao, float) / np.linalg.norm(direcao)
        self.dist, self.vmax, self.amax = dist, vmax, amax
        if dist < vmax**2 / amax:                       # triangular
            self.vpk = np.sqrt(dist * amax); self.ta = self.vpk / amax; self.T = 2 * self.ta
        else:
            self.vpk = vmax; self.ta = vmax / amax; self.T = dist / vmax + self.ta
    def __call__(self, t):
        t = np.clip(t, 0, self.T); a, ta, T = self.amax, self.ta, self.T
        if t < ta:               s, sd = 0.5*a*t**2, a*t
        elif t < T - ta:         s, sd = 0.5*a*ta**2 + self.vpk*(t-ta), self.vpk
        else:                    tr = T - t; s, sd = self.dist - 0.5*a*tr**2, a*tr
        return self.p0 + self.u * s, self.u * sd

class IdaEVolta:
    """Vai de p0 até p0 + dir*dist e volta, cada perna com perfil trapezoidal (velocidade zero na inversão)."""
    def __init__(self, p0, direcao, dist, vmax, amax):
        self.ida = RetaTrapezoidal(p0, direcao, dist, vmax, amax)
        self.volta = RetaTrapezoidal(np.asarray(p0, float) + self.ida.u * dist, -self.ida.u, dist, vmax, amax)
        self.T1 = self.ida.T; self.T = 2 * self.T1
        self.ta = self.ida.ta; self.vpk = self.ida.vpk
    def __call__(self, t):
        return self.ida(t) if t < self.T1 else self.volta(t - self.T1)

class Circulo:
    """Círculo num plano horizontal (z constante), percorrido 'voltas' vezes, com perfil trapezoidal de
    velocidade tangencial. Começa em p0; o centro fica a 'raio' de p0 na direção 'alfa' (rad)."""
    def __init__(self, p0, raio, alfa, vmax, amax, voltas=1.0):
        self.p0 = np.asarray(p0, float); self.R = raio
        self.c = self.p0 + raio * np.array([np.cos(alfa), np.sin(alfa), 0.0])
        self.th0 = alfa + np.pi
        arco = 2 * np.pi * raio * voltas
        self.perfil = RetaTrapezoidal(np.zeros(3), [1, 0, 0], arco, vmax, amax)
        self.T, self.ta, self.vpk = self.perfil.T, self.perfil.ta, self.perfil.vpk
    def __call__(self, t):
        pos, vel = self.perfil(t)
        s, sd = pos[0], vel[0]
        th = self.th0 + s / self.R
        p = self.c + self.R * np.array([np.cos(th), np.sin(th), 0.0])
        v = sd * np.array([-np.sin(th), np.cos(th), 0.0])
        return p, v