import sys, os
RAIZ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, RAIZ)

import numpy as np
from cinematica.ur5 import fkine
from cinematica.ikine import erro_pose
from cinematica.ik_multiplas import ikine_todas, ramo, escolhe
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

base = sim.getObject('/UR5')
joints = [sim.getObject('/UR5/joint', {'index': i}) for i in range(6)]
tip = next(h for h in sim.getObjectsInTree(base)
           if sim.getObjectAlias(h) == 'connection')

def posiciona(q):
    for h, qi in zip(joints, q):
        sim.setJointPosition(h, float(qi))

def pose_sim():
    M = np.array(sim.getObjectMatrix(tip, base)).reshape(3, 4)
    return np.vstack([M, [0, 0, 0, 1]])

q_ref = np.array([0.3, -0.6, 2.0, 0.4, 0.9, 0.3])
Td = fkine(q_ref)

print("Procurando soluções (pode levar cerca de 1 minuto)...")
sols = ikine_todas(Td, n_sementes=300)
sols.sort(key=ramo)
print(f"\n{len(sols)} soluções para a MESMA pose da ferramenta:\n")
np.set_printoptions(precision=1, suppress=True)
for i, s in enumerate(sols):
    print(f"  {i+1}: q = {np.degrees(s)} °   ramo (ombro, cotovelo, punho) = {ramo(s)}")

# Critério de escolha: a mais próxima da configuração atual
q_atual = q_ref + np.array([0.2, -0.1, 0.1, 0.1, -0.1, 0.2])
esc = escolhe(sols, q_atual)
idx = next(i for i, s in enumerate(sols) if s is esc)
print(f"\nConfiguração atual (q_ref perturbada): {np.degrees(q_atual)} °")
print(f"Solução escolhida pelo código (mais próxima): {idx+1}  ramo = {ramo(esc)}")

print("\nSimulação deve estar PARADA. Enter mostra a próxima solução no simulador (q + Enter sai).")
for i, s in enumerate(sols):
    if input(f"> solução {i+1}/{len(sols)} ").strip() == 'q':
        break
    posiciona(s)
    e = erro_pose(pose_sim(), Td)
    print(f"   ramo {ramo(s)}:  erro de pose no simulador = "
          f"{np.linalg.norm(e[:3])*1000:.3f} mm, {np.degrees(np.linalg.norm(e[3:])):.4f}°")

posiciona(np.zeros(6))