import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import csv
import numpy as np
from cinematica.ur5 import fkine
from cinematica.jacobiana import jacobiana, medidas
from cinematica.controle import comando, RetaTrapezoidal
from cenarios.planta import PlantaSim, PlantaIdeal
from cenarios.graficos import figura_tres_paineis

IDEAL = '--ideal' in sys.argv          # python cenarios/cenario1.py --ideal  -> sem simulador
DT = 0.01
K = 5.0
LAM = 0.01                              # DLS com λ pequeno: longe de singularidade

# Cordão de solda: reta de 25 cm na direção +y, a 0,10 m/s (trapezoidal), orientação mantida
q0 = np.array([0.3, -0.6, 2.0, 0.4, 0.9, 0.3])
T0 = fkine(q0)
traj = RetaTrapezoidal(T0[:3, 3], [0, 1, 0], dist=0.25, vmax=0.10, amax=0.20)

planta = PlantaIdeal(q0, DT) if IDEAL else PlantaSim(q0, DT)
dt = DT if IDEAL else planta.dt
t_ini = planta.ler()[0]
linhas = []
for k in range(int((traj.T + 0.5) / dt)):
    t, q, qd_med, T_med = planta.ler()
    p_d, v_d = traj(t - t_ini)
    Td = np.eye(4); Td[:3, :3] = T0[:3, :3]; Td[:3, 3] = p_d      # orientação constante
    qdot, e, flags = comando(q, Td, v_d, K=K, modo='dls', lam=LAM, dt=dt)
    w, _, smin = medidas(jacobiana(q))
    linhas.append((t - t_ini, *q, *qdot, *qd_med, *p_d, *T_med[:3, 3], *v_d, w, smin,
                   int(flags['escalou']), int(flags['parou'])))
    planta.comanda(qdot); planta.passo()
planta.fim()

A = np.array(linhas)
L = dict(t=A[:, 0], q=A[:, 1:7], qdot_cmd=A[:, 7:13], qdot_med=A[:, 13:19],
         p_des=A[:, 19:22], p_med=A[:, 22:25], v_des=A[:, 25:28], w=A[:, 28], smin=A[:, 29])
L['v_med'] = np.gradient(L['p_med'], L['t'], axis=0)        # velocidade medida da ferramenta

os.makedirs(os.path.join(RAIZ, 'figuras'), exist_ok=True)
sufixo = '_ideal' if IDEAL else ''
with open(os.path.join(RAIZ, 'figuras', f'cenario1{sufixo}.csv'), 'w', newline='') as f:
    wr = csv.writer(f)
    wr.writerow(['t'] + [f'q{i+1}' for i in range(6)] + [f'qdot_cmd{i+1}' for i in range(6)]
                + [f'qdot_med{i+1}' for i in range(6)] + ['xd', 'yd', 'zd', 'x', 'y', 'z', 'vxd', 'vyd', 'vzd',
                   'w', 'smin', 'escalou', 'parou'])
    wr.writerows(A)

instantes = [(traj.ta, 'fim da aceleração'), (traj.T - traj.ta, 'início da desaceleração'), (traj.T, 'fim da reta')]
figura_tres_paineis(L, 'Cenário 1 - cordão de solda em reta (UR5, resolved-rate DLS)',
                    os.path.join(RAIZ, 'figuras', f'cenario1{sufixo}.png'), instantes)

e = np.linalg.norm(L['p_des'] - L['p_med'], axis=1) * 1000
print(f"erro de posição medido: máx = {e.max():.2f} mm, final = {e[-1]:.3f} mm")
print(f"σ_min mínimo = {L['smin'].min():.3f}   |q̇| máx medida = {np.abs(L['qdot_med']).max():.3f} rad/s")
print(f"passos com escalonamento de velocidade: {int(A[:, 30].sum())}   com parada por limite de posição: {int(A[:, 31].sum())}")