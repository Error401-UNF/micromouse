

import coppeliasim_zmqremoteapi_client as zmq
import matplotlib.pyplot as plt
import numpy as np


client = zmq.RemoteAPIClient()
sim = client.getObject('sim')


current_estimated_block = (0,0)
current_estimation_block_position_ = ()
# gets location in the block



robot_position = sim.getObjectHandle("/Pure_Robot/Dummy")
goal = sim.getObjectHandle("/goal_point")
robot_scripthandle = sim.getObject('/Pure_Robot/robot_script')



while True:
