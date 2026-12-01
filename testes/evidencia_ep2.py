import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import numpy as np
from cinematica.ur5 import fkine, DH_UR, DH_SIM, OFFSET_SIM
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

SEM_OFFSET = np.zeros(6)
saida = []
def p(txt=''):
    print(txt); saida.append(txt)

np.set_printoptions(precision=4, suppress=True)
p("=== ESTÁGIO 1 (versão da IA): DH da folha de dados, SEM offsets, em q = 0 ===")
p("SIM:"); p(str(pose_sim(np.zeros(6))))
p("DH:");  p(str(fkine(np.zeros(6), DH_UR, SEM_OFFSET)))

rng = np.random.default_rng(0)
configs = {'home': np.zeros(6)}
for i in range(6):
    q = np.zeros(6); q[i] = np.radians(60); configs[f'q{i+1}=+60deg'] = q
for k in range(6):
    configs[f'aleatoria{k+1}'] = rng.uniform(-np.pi, np.pi, 6)

p()
p("Erro de pose (posição [mm] / orientação [graus]) contra o simulador, nas mesmas 13 configurações:")
p("  1 = DH da folha, sem offsets | 2 = DH da folha + offsets de junta | 3 = DH calibrado + offsets (final)")
p(f"{'config':14s} | {'1: pos':>9s} {'ori':>8s} | {'2: pos':>9s} {'ori':>8s} | {'3: pos':>9s} {'ori':>8s}")
for nome, q in configs.items():
    Ts = pose_sim(q)
    e1 = erros(fkine(q, DH_UR, SEM_OFFSET), Ts)
    e2 = erros(fkine(q, DH_UR, OFFSET_SIM), Ts)
    e3 = erros(fkine(q, DH_SIM, OFFSET_SIM), Ts)
    p(f"{nome:14s} | {e1[0]:9.1f} {e1[1]:8.2f} | {e2[0]:9.2f} {e2[1]:8.3f} | {e3[0]:9.3f} {e3[1]:8.4f}")

pose_sim(np.zeros(6))   # volta ao home
os.makedirs(os.path.join(RAIZ, 'figuras', 'ia'), exist_ok=True)
with open(os.path.join(RAIZ, 'figuras', 'ia', 'ep2_antes_depois.txt'), 'w', encoding='utf-8') as f:
    f.write('\n'.join(saida) + '\n')