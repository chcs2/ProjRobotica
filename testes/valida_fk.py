import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import csv
import numpy as np
from cinematica.ur5 import fkine
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

base = sim.getObject('/UR5')
joints = [sim.getObject('/UR5/joint', {'index': i}) for i in range(6)]
tip = next(h for h in sim.getObjectsInTree(base)
           if sim.getObjectAlias(h) == 'connection')

def pose_sim(q):
    for h, qi in zip(joints, q):
        sim.setJointPosition(h, float(qi))
    M = np.array(sim.getObjectMatrix(tip, base)).reshape(3, 4)
    return np.vstack([M, [0, 0, 0, 1]])

def erros(Tc, Ts):
    ep = np.linalg.norm(Tc[:3, 3] - Ts[:3, 3]) * 1000
    c = (np.trace(Tc[:3, :3].T @ Ts[:3, :3]) - 1) / 2
    return ep, np.degrees(np.arccos(np.clip(c, -1, 1)))

L = 2 * np.pi   # limite de junta do modelo: ±360°
rng = np.random.default_rng(42)
configs = {
    'home': np.zeros(6),
    'limite_min': -L * np.ones(6),
    'limite_max':  L * np.ones(6),
    'limite_misto': L * np.array([1, -1, 1, -1, 1, -1]),
}
for k in range(7):
    configs[f'aleatoria{k+1}'] = rng.uniform(-np.pi, np.pi, 6)

linhas = []
print(f"{'config':14s} {'e_pos[mm]':>10s} {'e_ori[deg]':>11s}")
for nome, q in configs.items():
    ep, eo = erros(fkine(q), pose_sim(q))
    linhas.append([nome, round(ep, 3), round(eo, 4)])
    print(f"{nome:14s} {ep:10.3f} {eo:11.4f}")

pose_sim(np.zeros(6))   # volta ao home

os.makedirs(os.path.join(RAIZ, 'figuras'), exist_ok=True)
with open(os.path.join(RAIZ, 'figuras', 'tabela_fk.csv'), 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['config', 'erro_pos_mm', 'erro_ori_graus'])
    w.writerows(linhas)