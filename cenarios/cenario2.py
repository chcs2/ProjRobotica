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
from cinematica.controle import comando, IdaEVolta, QDOT_MAX
from cenarios.planta import PlantaSim, PlantaIdeal
from cenarios.graficos import figura_tres_paineis

IDEAL = '--ideal' in sys.argv
DT = 0.01
K = 5.0
LAM_DLS = 0.05      # λ fixo: ~σ_min já "pequeno" (<0,05) é onde a inversa passa a amplificar demais

# Passe de solda subindo na vertical até quase esticar o braço (fronteira da singularidade de cotovelo)
# e voltando. Com orientação fixa, a ferramenta só alcança ~0,388 m acima do início (verificado por IK).
q0 = np.array([0.3, -0.6, 2.0, 0.4, 0.9, 0.3])
T0 = fkine(q0)
DIST, VMAX, AMAX = 0.387, 0.45, 2.0
traj = IdaEVolta(T0[:3, 3], [0, 0, 1], DIST, VMAX, AMAX)

def executa(modo, lam):
    planta = PlantaIdeal(q0, DT) if IDEAL else PlantaSim(q0, DT)
    dt = DT if IDEAL else planta.dt
    t_ini = planta.ler()[0]
    linhas = []
    for k in range(int((traj.T + 0.5) / dt)):
        t, q, qd_med, T_med = planta.ler()
        p_d, v_d = traj(t - t_ini)
        Td = np.eye(4); Td[:3, :3] = T0[:3, :3]; Td[:3, 3] = p_d
        qdot, e, f = comando(q, Td, v_d, K=K, modo=modo, lam=lam, dt=dt)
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
    return A, L

suf = '_ideal' if IDEAL else ''
os.makedirs(os.path.join(RAIZ, 'figuras'), exist_ok=True)
R = {}
for nome, modo, lam in (('pinv', 'pinv', 0.0), ('dls', 'dls', LAM_DLS)):
    A, L = executa(modo, lam); R[nome] = L
    with open(os.path.join(RAIZ, 'figuras', f'cenario2_{nome}{suf}.csv'), 'w', newline='') as f:
        wr = csv.writer(f)
        wr.writerow(['t'] + [f'q{i+1}' for i in range(6)] + [f'qdot_cmd{i+1}' for i in range(6)]
                    + [f'qdot_med{i+1}' for i in range(6)] + ['xd', 'yd', 'zd', 'x', 'y', 'z', 'vxd', 'vyd', 'vzd',
                       'w', 'smin', 'pico_bruto', 'escalou', 'parou'])
        wr.writerows(A)
    i = int(np.argmin(L['smin']))
    figura_tres_paineis(L, f"Cenário 2 - passe perto da singularidade de cotovelo ({'pseudo-inversa pura' if nome == 'pinv' else f'DLS, λ = {LAM_DLS}'})",
                        os.path.join(RAIZ, 'figuras', f'cenario2_{nome}{suf}.png'),
                        [(traj.T1, 'inversão (extremo)'), (L['t'][i], 'σ_min mínimo')])
    print(f"[{nome}] σ_min mín = {L['smin'].min():.4f}  w mín = {L['w'].min():.2e}  erro máx = {L['erro'].max():.1f} mm  "
          f"pico de q̇ comandado (antes dos limites) = {L['bruto'].max():.2f} rad/s  pico medido = {np.abs(L['qdot_med']).max():.2f} rad/s  "
          f"passos escalados = {int(L['escalou'].sum())}")

# Comparação: mesmas escalas, curvas no mesmo gráfico
fig, ax = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
cores = {'pinv': 'C3', 'dls': 'C0'}; rot = {'pinv': 'pseudo-inversa pura', 'dls': f'DLS (λ = {LAM_DLS})'}
for n, L in R.items():
    ax[0].plot(L['t'], L['bruto'], color=cores[n], label=f'{rot[n]} - comandado (antes dos limites)')
    ax[0].plot(L['t'], np.abs(L['qdot_med']).max(axis=1), color=cores[n], ls=':', label=f'{rot[n]} - medido')
    ax[1].plot(L['t'], L['erro'], color=cores[n], label=rot[n])
    ax[2].plot(L['t'], L['w'], color=cores[n], label=rot[n])
    ax[3].plot(L['t'], L['smin'], color=cores[n], label=rot[n])
ax[0].axhline(QDOT_MAX[0], color='k', ls='--', lw=1, label='limite de velocidade de junta (180°/s)')
ax[0].set_ylabel('máx |q̇i| [rad/s]'); ax[1].set_ylabel('‖e‖ [mm]'); ax[2].set_ylabel('w'); ax[3].set_ylabel('σ_min')
ax[3].set_xlabel('tempo [s]'); ax[0].set_title('Cenário 2 - pseudo-inversa pura × DLS (mesma trajetória e mesma escala)')
for a in ax:
    a.grid(alpha=0.3); a.legend(fontsize=7, loc='upper right'); a.axvline(traj.T1, color='gray', ls=':', lw=1.2)
plt.tight_layout(); plt.savefig(os.path.join(RAIZ, 'figuras', f'cenario2_comparacao{suf}.png'), dpi=130)