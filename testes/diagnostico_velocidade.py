from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')
client.setStepping(True)

j0 = sim.getObject('/UR5/joint', {'index': 0})

sim.startSimulation()
sim.setJointTargetVelocity(j0, 0.2)   # rad/s

for k in range(40):
    client.step()
    if k % 10 == 0:
        print(f"t={sim.getSimulationTime():.2f}s  "
              f"q={sim.getJointPosition(j0):.4f} rad  "
              f"v={sim.getJointVelocity(j0):.4f} rad/s")

sim.setJointTargetVelocity(j0, 0.0)
sim.stopSimulation()