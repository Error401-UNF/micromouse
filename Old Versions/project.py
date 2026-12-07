import coppeliasim_zmqremoteapi_client as zmq
import matplotlib.pyplot as plt
import numpy as np
import math


client = zmq.RemoteAPIClient()
sim = client.getObject('sim')

robot_obj = sim.getObject('/Pure_Robot')
left  = sim.getObject('/Pure_Robot/Left_wheel')
right = sim.getObject('/Pure_Robot/Right_wheel')
dummy = sim.getObject('/Pure_Robot/Dummy')
script = sim.getScript(sim.scripttype_childscript, robot_obj)

R = 0.030
L = 0.112 

plt.ion()
fig,ax=plt.subplots()
line,=ax.plot([],[])
xl,yl=[],[]
count=0

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def update_odometry(pos,q_prev,q_now):
    x,y,th=pos
    dqL=wrap(q_now[0]-q_prev[0])
    dqR = wrap(q_now[1] - q_prev[1])

    dsL, dsR = R * dqL, R * dqR
    ds  = (dsR + dsL) / 2
    dth = (dsR - dsL) / L

    x  += ds * math.cos(th + dth / 2)
    y  += ds * math.sin(th + dth / 2)
    th = wrap(th + dth)

    return (x, y, th)

client.setStepping(True)
sim.startSimulation()
client.step()

p = sim.getObjectPosition(dummy, sim.handle_world)
o = sim.getObjectOrientation(dummy, sim.handle_world)
pos=(p[0],p[1],o[2])
q_prev=(sim.getJointPosition(left),sim.getJointPosition(right))

try:
    while sim.getSimulationState() != sim.simulation_stopped:

        q_now=(sim.getJointPosition(left),sim.getJointPosition(right))
        pos=update_odometry(pos,q_prev,q_now)
        q_prev=q_now

        print(pos)
        xl.append(pos[0])
        yl.append(pos[1])
        count+=1

        if count%10 ==0:
            line.set_data(xl,yl)
            ax.relim()
            ax.autoscale_view()

            plt.pause(0.001)

            
        client.step()
except Exception as e:
    print("Loop ended:", e)
finally:
    client.setStepping(False)



plt.show()