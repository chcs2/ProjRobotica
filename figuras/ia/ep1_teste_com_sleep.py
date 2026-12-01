from coppeliasim_zmqremoteapi_client import RemoteAPIClient
import time

client = RemoteAPIClient()
sim = client.require('sim')

joints = [sim.getObject('/UR5/joint', {'index': i}) for i in range(6)]
print([sim.getObjectAlias(j) for j in joints])

sim.startSimulation()
sim.setJointTargetVelocity(joints[0], 0.2)   # rad/s
time.sleep(2)
print(sim.getJointPosition(joints[0]))
sim.setJointTargetVelocity(joints[0], 0.0)
sim.stopSimulation()