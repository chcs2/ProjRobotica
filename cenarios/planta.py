import time
import numpy as np
from cinematica.ur5 import fkine

class PlantaIdeal:
    """Modelo cinemático com um pequeno atraso de 1ª ordem (só para testar o código sem o simulador)."""
    def __init__(self, q0, dt=0.01, tau=0.02):
        self.q = np.array(q0, float); self.qd = np.zeros(6); self.cmd = np.zeros(6)
        self.t = 0.0; self.dt = dt; self.tau = tau
    def ler(self):
        return self.t, self.q.copy(), self.qd.copy(), fkine(self.q)
    def comanda(self, qdot): self.cmd = np.array(qdot, float)
    def passo(self):
        self.qd += (self.cmd - self.qd) * self.dt / self.tau
        self.q += self.qd * self.dt; self.t += self.dt
    def fim(self): pass

class PlantaSim:
    """Juntas do UR5 no CoppeliaSim, em MODO DE VELOCIDADE, com tempo simulado em passos (stepping).
    tempo_real=True faz cada passo durar dt segundos de relógio (bom para ver e gravar o movimento);
    com False o script roda o mais rápido possível."""
    def __init__(self, q0, dt=0.01, tempo_real=True):
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        self.client = RemoteAPIClient(); self.sim = self.client.require('sim')
        s = self.sim
        self.base = s.getObject('/UR5')
        self.joints = [s.getObject('/UR5/joint', {'index': i}) for i in range(6)]
        self.tip = next(h for h in s.getObjectsInTree(self.base) if s.getObjectAlias(h) == 'connection')
        for h, qi in zip(self.joints, q0):          # posiciona com a simulação parada
            s.setJointPosition(h, float(qi))
        s.setFloatParam(s.floatparam_simulation_time_step, dt)
        self.client.setStepping(True)
        s.startSimulation()
        self.dt = s.getSimulationTimeStep()
        self.tempo_real = tempo_real
        print(f"passo de simulação = {self.dt} s (pedido: {dt} s)")
    def ler(self):
        s = self.sim
        q = np.array([s.getJointPosition(h) for h in self.joints])
        qd = np.array([s.getJointVelocity(h) for h in self.joints])
        M = np.array(s.getObjectMatrix(self.tip, self.base)).reshape(3, 4)
        return s.getSimulationTime(), q, qd, np.vstack([M, [0, 0, 0, 1]])
    def comanda(self, qdot):
        for h, v in zip(self.joints, qdot):
            self.sim.setJointTargetVelocity(h, float(v))
    def passo(self):
        self.client.step()
        if self.tempo_real:
            time.sleep(self.dt)
    def fim(self):
        self.comanda(np.zeros(6)); self.sim.stopSimulation()
        for _ in range(100):                        # espera a simulação parar de fato (máx. ~5 s)
            if self.sim.getSimulationState() == self.sim.simulation_stopped:
                break
            time.sleep(0.05)