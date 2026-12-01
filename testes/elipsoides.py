import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from cinematica.jacobiana import jacobiana, medidas

configs = [
    ('Bem condicionada',  np.array([0.3, -0.6, 2.0,  0.4, 0.9, 0.3])),
    ('Intermediária',     np.array([0.3, -0.6, 0.35, 0.4, 0.9, 0.3])),
    ('Perto de singularidade (cotovelo, q3 = 0,03)', np.array([0.3, -0.6, 0.03, 0.4, 0.9, 0.3])),
]

u, v = np.mgrid[0:2*np.pi:60j, 0:np.pi:30j]
esfera = np.array([np.cos(u)*np.sin(v), np.sin(u)*np.sin(v), np.cos(v)])

fig = plt.figure(figsize=(15, 5.2))
lim = 1.15
linhas = []
for k, (nome, q) in enumerate(configs):
    J = jacobiana(q)
    Jv = J[:3, :]                                   # parte linear, na base
    U, s, _ = np.linalg.svd(Jv)                     # semi-eixos = U * s
    pts = np.tensordot(U @ np.diag(s), esfera, axes=(1, 0))
    w, kappa, smin = medidas(J)
    ax = fig.add_subplot(1, 3, k+1, projection='3d')
    ax.plot_surface(*pts, alpha=0.45, cmap='viridis', linewidth=0)
    for i, cor in enumerate(['r', 'g', 'b']):
        e = U[:, i] * s[i]
        ax.plot([-e[0], e[0]], [-e[1], e[1]], [-e[2], e[2]], color=cor, lw=2)
    ax.set_xlim(-lim, lim); ax.set_ylim(-lim, lim); ax.set_zlim(-lim, lim)
    ax.set_box_aspect((1, 1, 1)); ax.tick_params(labelsize=7)
    d = 0.89*U[:, 1] + 0.45*U[:, 2]                                   # Câmera ao longo do eixo médio: mostra o achatamento
    ax.view_init(elev=np.degrees(np.arcsin(d[2])), azim=np.degrees(np.arctan2(d[1], d[0])))
    ax.set_xlabel('vx [m/s]'); ax.set_ylabel('vy [m/s]'); ax.set_zlabel('vz [m/s]')
    ax.set_title(f"{nome}\nσ(Jv) = {s[0]:.3f} / {s[1]:.3f} / {s[2]:.3f}\n"
                 f"κ(J) = {kappa:.1f},  σmin(J) = {smin:.3f},  w = {w:.4f}", fontsize=9)
    linhas.append((nome, s, kappa, smin, w))

fig.suptitle('Elipsoides de manipulabilidade de velocidade linear (||q̇|| = 1 rad/s), mesma escala', y=1.0)
plt.tight_layout()
os.makedirs(os.path.join(RAIZ, 'figuras'), exist_ok=True)
plt.savefig(os.path.join(RAIZ, 'figuras', 'elipsoides.png'), dpi=150)
for nome, s, kappa, smin, w in linhas:
    print(f"{nome}: sigma(Jv) = {np.round(s, 4)}  kappa(J) = {kappa:.1f}  sigma_min(J) = {smin:.4f}  w = {w:.5f}")