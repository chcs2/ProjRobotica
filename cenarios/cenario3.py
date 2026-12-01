import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from cinematica.ur5 import fkine
from cinematica.jacobiana import jacobiana, medidas
from cinematica.controle import comando, Circulo
from cenarios.planta import PlantaSim, PlantaIdeal
from cenarios.graficos import figura_tres_paineis

IDEAL = '--ideal' in sys.argv
DT = 0.01
K = 5.0
LAM = 0.02          # DLS com λ fixo, igual nas duas execuções

# Cordão de solda circular numa bancada (plano horizontal, z constante), orientação da tocha mantida.
# Mesmo círculo (R = 0,10 m, 1 volta, 0,10 m/s) em duas posições: A (bem dentro do alcance) e B (deslocado).
q0 = np.array([0.3, -0.6, 2.0, 0.4, 0.9, 0.3])
T0 = fkine(q0)
RAIO, VMAX, AMAX = 0.10, 0.10, 0.20
CASOS = {'A': np.radians(150), 'B': np.radians(300)}    # direção do centro a partir do ponto inicial

def executa(alfa):
    traj = Circulo(T0[:3, 3], RAIO, alfa, VMAX, AMAX)
    planta = PlantaIdeal(q0, DT) if IDEAL else PlantaSim(q0, DT)
    dt = DT if IDEAL else planta.dt
    t_ini = planta.ler()[0]
    linhas = []
    for k in range(int((traj.T + 0.5) / dt)):
        t, q, qd_med, T_med = planta.ler()
        p_d, v_d = traj(t - t_ini)
        Td = np.eye(4); Td[:3, :3] = T0[:3, :3]; Td[:3, 3] = p_d
        qdot, e, f = comando(q, Td, v_d, K=K, modo='dls', lam=LAM, dt=dt)
        w, _, smin = medidas(jacobiana(q))
        linhas.append((t - t_ini, *q, *qdot, *qd_med, *p_d, *T_med[:3, 3], *v_d, w, smin,
                       f['pico_bruto'], int(f['escalou']), int(f['parou'])))
        planta.comanda(qdot); planta.passo()
    planta.fim()
    A = np.array(linhas)
    L = dict(t=A[:, 0], q=A[:, 1:7], qdot_cmd=A[:, 7:13], qdot_med=A[:, 13:19],
             p_des=A[:, 19:22], p_med=A[:, 22:25], v_des=A[:, 25:28], w=A[:, 28], smin=A[:, 29],
             bruto=A[:, 30], escalou=A[:, 31], parou=A[:, 32])
    L['v_med'] = np.gradient(L['p_med'], L['t'], axis=0)
    L['erro'] = np.linalg.norm(L['p_des'] - L['p_med'], axis=1) * 1000
    return A, L, traj

suf = '_ideal' if IDEAL else ''
os.makedirs(os.path.join(RAIZ, 'figuras'), exist_ok=True)
R = {}
for nome, alfa in CASOS.items():
    A, L, traj = executa(alfa); R[nome] = L
    with open(os.path.join(RAIZ, 'figuras', f'cenario3_{nome}{suf}.csv'), 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['t'] + [f'q{i+1}' for i in range(6)] + [f'qdot_cmd{i+1}' for i in range(6)]
                    + [f'qdot_med{i+1}' for i in range(6)] + ['xd', 'yd', 'zd', 'x', 'y', 'z', 'vxd', 'vyd', 'vzd',
                       'w', 'smin', 'pico_bruto', 'escalou', 'parou'])
        wr.writerows(A)
    i = int(np.argmin(L['smin']))
    figura_tres_paineis(L, f'Cenário 3 - cordão circular, posição {nome} (UR5, resolved-rate DLS, λ = {LAM})',
                        os.path.join(RAIZ, 'figuras', f'cenario3_{nome}{suf}.png'),
                        [(traj.ta, 'fim da aceleração'), (L['t'][i], 'σ_min mínimo'), (traj.T - traj.ta, 'início da desaceleração')])
    cr = (L['t'] > traj.ta) & (L['t'] < traj.T - traj.ta)
    vmed = np.linalg.norm(L['v_med'], axis=1)[cr]
    qmax = np.abs(L['qdot_med']).max(axis=1)[cr]
    print(f"[{nome}] σ_min mín = {L['smin'].min():.3f}  erro máx = {L['erro'].max():.1f} mm  "
          f"‖v‖ no trecho constante = {vmed.mean():.3f} ± {vmed.std():.3f} m/s  "
          f"máx|q̇| no trecho constante: de {qmax.min():.2f} a {qmax.max():.2f} rad/s (razão {qmax.max()/qmax.min():.1f})  "
          f"pico de q̇ = {np.abs(L['qdot_med']).max():.2f} rad/s  passos escalados = {int(L['escalou'].sum())}")

# Vista de cima: trajetória desejada x realizada, colorida por σ_min
fig, ax = plt.subplots(1, 2, figsize=(12, 5.5), sharex=True, sharey=True)
vmin = min(L['smin'].min() for L in R.values()); vmax = max(L['smin'].max() for L in R.values())
for a, (nome, L) in zip(ax, R.items()):
    a.plot(L['p_des'][:, 0], L['p_des'][:, 1], 'k--', lw=1, label='desejada')
    sc = a.scatter(L['p_med'][:, 0], L['p_med'][:, 1], c=L['smin'], s=8, cmap='viridis', vmin=vmin, vmax=vmax, label='realizada')
    a.plot(0, 0, 'r^', ms=10, label='eixo da base')
    a.set(title=f'Posição {nome}', xlabel='x [m]', ylabel='y [m]'); a.set_aspect('equal'); a.grid(alpha=0.3); a.legend(fontsize=8)
fig.colorbar(sc, ax=ax, label='σ_min ao longo da trajetória')
fig.suptitle('Cenário 3 - vista de cima do cordão circular (mesma escala e mesma barra de cores)')
plt.savefig(os.path.join(RAIZ, 'figuras', f'cenario3_trajetoria{suf}.png'), dpi=130)