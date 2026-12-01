import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np
from cinematica.jacobiana import jacobiana, medidas
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')
joints = [sim.getObject('/UR5/joint', {'index': i}) for i in range(6)]

def posiciona(q):
    for h, qi in zip(joints, q):
        sim.setJointPosition(h, float(qi))

configs = {
    '1': ('cotovelo SINGULAR (q3 = 0)',      [0.3, -0.6, 0.0, 0.4, 0.9, 0.3]),
    '2': ('cotovelo perto (q3 = 0,35)',      [0.3, -0.6, 0.35, 0.4, 0.9, 0.3]),
    '3': ('cotovelo bem dobrado (q3 = 2,0)', [0.3, -0.6, 2.0, 0.4, 0.9, 0.3]),
    '4': ('punho SINGULAR (q5 = 0)',         [0.3, -0.8, 1.2, 0.5, 0.0, 0.3]),
    '5': ('ombro SINGULAR',                  [0.3, -0.5830283082414442, 1.0, 0.5, 0.9, 0.3]),
    '6': ('home (singular duplo)',           [0, 0, 0, 0, 0, 0]),
}

print("Simulação deve estar PARADA. Escolha uma configuração (q para sair):")
for k, (nome, _) in configs.items():
    print(f"  {k} - {nome}")

while True:
    op = input("> ").strip()
    if op == 'q':
        posiciona(np.zeros(6))
        break
    if op in configs:
        nome, q = configs[op]
        posiciona(q)
        w, kappa, smin = medidas(jacobiana(np.array(q)))
        print(f"{nome}: sigma_min = {smin:.3e}   w = {w:.3e}")