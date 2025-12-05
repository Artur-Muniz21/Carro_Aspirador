# sim/robot.py
import pybullet as p
import numpy as np

class DifferentialRobot:

    def __init__(self):
        self.robot = p.loadURDF("husky/husky.urdf", [0,0,0.05])

        # Joints reais de roda do Husky
        self.wheels = [2, 3, 4, 5]  # FL, FR, RL, RR

        # 5 sensores em ângulos corretos
        self.sensor_angles = np.radians([-60, -15, 0, 15, 60])
        self.sensor_max_range = 2.5

    # -----------------------------------------------------------
    def drive(self, v_l, v_r):
        p.setJointMotorControl2(self.robot, 2, p.VELOCITY_CONTROL, targetVelocity=v_l)
        p.setJointMotorControl2(self.robot, 4, p.VELOCITY_CONTROL, targetVelocity=v_l)

        p.setJointMotorControl2(self.robot, 3, p.VELOCITY_CONTROL, targetVelocity=v_r)
        p.setJointMotorControl2(self.robot, 5, p.VELOCITY_CONTROL, targetVelocity=v_r)

    # -----------------------------------------------------------
    def get_pose(self):
        pos, orn = p.getBasePositionAndOrientation(self.robot)
        yaw = p.getEulerFromQuaternion(orn)[2]
        return np.array(pos), yaw

    # -----------------------------------------------------------
    def read_sensors(self):
        pos, yaw = self.get_pose()
        readings = []

        for ang in self.sensor_angles:
            ray_dir = np.array([
                np.cos(yaw + ang),
                np.sin(yaw + ang),
                0
            ])

            start = pos + np.array([0,0,0.05])  # A posição do robô
            end = start + ray_dir * self.sensor_max_range  # Direção do sensor

            hit = p.rayTest(start, end)[0]  # Realiza o raycast

            if hit[0] == -1:
                readings.append(self.sensor_max_range)  # Sem colisão
            else:
                dist = np.linalg.norm(np.array(hit[3]) - start)  # Distância até o obstáculo
                readings.append(dist)

        return readings, pos, yaw  # Retornar as leituras, posição e yaw