import pybullet as p
import pybullet_data
import time

def create_wall(position, size):
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=size)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=size, rgbaColor=[0.6, 0.6, 0.6, 1])
    wall = p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=col,
        baseVisualShapeIndex=vis,
        basePosition=position
    )
    return wall

def create_room():
    thickness = 0.1
    height = 1.0
    half = 3.0

    create_wall([ +half, 0, height/2 ], [thickness, half, height/2])
    create_wall([ -half, 0, height/2 ], [thickness, half, height/2])
    create_wall([ 0, +half, height/2 ], [half, thickness, height/2])
    create_wall([ 0, -half, height/2 ], [half, thickness, height/2])

def create_box(position, size, color=[0.7, 0.3, 0.3, 1]):
    col = p.createCollisionShape(p.GEOM_BOX, halfExtents=size)
    vis = p.createVisualShape(p.GEOM_BOX, halfExtents=size, rgbaColor=color)
    box = p.createMultiBody(
        baseMass=0,
        baseCollisionShapeIndex=col,
        baseVisualShapeIndex=vis,
        basePosition=position
    )
    return box

class World:
    def __init__(self, gui=True):
        p.connect(p.GUI if gui else p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.8)

        # criar chão
        p.loadURDF("plane.urdf")

        # criar sala + obstáculos
        create_room()
        create_box([1, 1, 0.3], [0.3, 0.3, 0.3])
        create_box([-1, -1, 0.25], [0.2, 0.2, 0.25])
        create_box([0, 2, 0.2], [0.2, 1.0, 0.2])

    def step(self):
        p.stepSimulation()

    def shutdown(self):
        p.disconnect()
