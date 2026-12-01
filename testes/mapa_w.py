import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from cinematica.ur5 import DH_SIM
from cinematica.jacobiana import jacobiana, medidas

a2, a3, d5 = DH_SIM[1, 0], DH_SIM[2, 0], DH_SIM[4, 2]
def S_ombro(q):
    return a2*np.sin(q[1]) + a3*np.sin(q[1]+q[2]) - d5*np.sin(q[1]+q[2]+q[3])

N = 181
ang = np.linspace(-np.pi, np.pi, N)
deg = np.degrees(ang)

def mapa(base, i, j):
    """w e sigma_min variando as juntas i (linhas, eixo y) e j (colunas, eixo x)."""
    W = np.zeros((N, N)); SM = np.zeros((N, N)); SO = np.zeros((N, N))
    for a, vi in enumerate(ang):
        for b, vj in enumerate(ang):
            q = base.copy(); q[i] = vi; q[j] = vj
            w, _, smin = medidas(jacobiana(q))
            W[a, b], SM[a, b], SO[a, b] = w, smin, S_ombro(q)
    return W, SM, SO

fig, ax = plt.subplots(1, 2, figsize=(13, 5.2))

# Painel 1: q2 (y) x q3 (x) -> cotovelo e ombro; q4 e q5 fixos
base1 = np.array([0.3, 0, 0, 0.4, 0.9, 0.3])
W1, SM1, SO1 = mapa(base1, 1, 2)
cs = ax[0].contourf(deg, deg, W1, levels=30, cmap='viridis')
fig.colorbar(cs, ax=ax[0], label='w = sqrt(det(J Jᵀ))')
ax[0].contour(deg, deg, SO1, levels=[0], colors='red', linewidths=2)
for v in (-180, 0, 180):
    ax[0].axvline(v, color='white', ls='--', lw=1.5)
ax[0].plot([], [], color='red', lw=2, label='ombro (fator S = 0)')
ax[0].plot([], [], color='white', ls='--', label='cotovelo (q3 = 0, ±180°)')
ax[0].set(xlabel='q3 [°]', ylabel='q2 [°]',
          title='Mapa de w: q2 × q3  (q1=17°, q4=23°, q5=52°, q6=17°)')
ax[0].legend(loc='lower right', fontsize=8)

# Painel 2: q5 (y) x q4 (x) -> punho; q2 e q3 fixos
base2 = np.array([0.3, -0.6, 2.0, 0, 0, 0.3])
W2, SM2, SO2 = mapa(base2, 4, 3)   # linhas = q5 (eixo y), colunas = q4 (eixo x)
cs = ax[1].contourf(deg, deg, W2, levels=30, cmap='viridis')
fig.colorbar(cs, ax=ax[1], label='w = sqrt(det(J Jᵀ))')
for v in (-180, 0, 180):
    ax[1].axhline(v, color='white', ls='--', lw=1.5)
ax[1].plot([], [], color='white', ls='--', label='punho (q5 = 0, ±180°)')
ax[1].set(xlabel='q4 [°]', ylabel='q5 [°]',
          title='Mapa de w: q4 × q5  (q2=-34°, q3=115°)')
ax[1].legend(loc='lower right', fontsize=8)

plt.tight_layout()
os.makedirs(os.path.join(RAIZ, 'figuras'), exist_ok=True)
plt.savefig(os.path.join(RAIZ, 'figuras', 'mapa_w.png'), dpi=150)
np.savetxt(os.path.join(RAIZ, 'figuras', 'mapa_w_q2q3.csv'), W1, delimiter=',')
np.savetxt(os.path.join(RAIZ, 'figuras', 'mapa_w_q4q5.csv'), W2, delimiter=',')
print("Salvo em figuras/mapa_w.png (+ CSVs)")
print(f"painel 1: w máx = {W1.max():.4f}   painel 2: w máx = {W2.max():.4f}")