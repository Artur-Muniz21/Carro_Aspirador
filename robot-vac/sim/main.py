from sim.world import World
from sim.robot import DifferentialRobot
from sim.logger import SimpleLogger
import matplotlib.pyplot as plt
from sim.mapper import OccupancyGrid
import pybullet as p
import numpy as np
import time

# Defina constantes para controle
FORWARD = 8.0
BACKWARD = -6.5
TURN_SPEED = 18.0

COLLISION_FRONT = 0.25
COLLISION_SIDE  = 0.15

MQTT_CONFIG = {
    "host": "bdffc9a5bf6e4bf28591393206fc27e0.s1.eu.hivemq.cloud",
    "port": 8883,
    "username": "sentinela",
    "password": "Sentinela123",
    "topic": "robot/cycle_summary"
}


def run():
    world = World(gui=True)
    robot = DifferentialRobot()
    logger = SimpleLogger(csvfile="sim/data/traj.csv")
    mapper = OccupancyGrid()
    logger = SimpleLogger(csvfile="sim/data/traj.csv", mqtt_cfg=MQTT_CONFIG)


    for _ in range(60):
        time.sleep(1/240)

    print(">>> INICIANDO SIMULAÇÃO DO ASPIRADOR!")

    # -------------------------------
    # Controle do tempo de execução
    # -------------------------------
    start_time = time.time()
    RUN_TIME = 20  # segundos
    # -------------------------------

    state = "forward"
    state_timer = 0

    def exploration_heuristic(mapper, pos, yaw):
        angles = [-1.2, -0.4, 0, 0.4, 1.2]
        weights = [10.0, 5.0, 0.3, 5.0, 10.0]  # penaliza menos a frente  

        scores = []
        for a, w in zip(angles, weights):
            tx = pos[0] + 3.5 * mapper.res * np.cos(yaw + a)
            ty = pos[1] + 3.5 * mapper.res * np.sin(yaw + a)
            ix, iy = mapper.world_to_cell(tx, ty)   

            if not mapper.in_bounds(ix, iy) or mapper.grid[iy, ix] == 1:
                score = 99999
            else:
                score = mapper.visit_map[iy, ix] * w  # aplica peso 

            scores.append(score)    

        return scores.index(min(scores))




    while True:
        now = time.time()

        # ENCERRA O LOOP DEPOIS DE 20s
        if now - start_time >= RUN_TIME:
            print(">>> Tempo de simulação concluído.")
            break

        # LÓGICA DO ROBÔ
        readings, pos, yaw = robot.read_sensors()
        mapper.update_from_rays(pos, yaw, readings, robot.sensor_angles, robot.sensor_max_range)
        mapper.mark_visit(pos[0], pos[1])
        logger.log_step(pos, yaw, FORWARD, FORWARD, 1/240)

        Lfar, Lnear, Front, Rnear, Rfar = readings
        Lmin = min(Lfar, Lnear)
        Rmin = min(Rnear, Rfar)

        # ---------------------------
        # DETECÇÃO DE COLISÃO PRIORITÁRIA
        # ---------------------------
        collided = (
            Front < COLLISION_FRONT or
            Lmin < COLLISION_SIDE or
            Rmin < COLLISION_SIDE
        )

        if collided:
            if Front < COLLISION_FRONT:
                if Lmin > Rmin:
                    state = "turnLeft"
                else:
                    state = "turnRight"
                state_timer = now + 1.2
            elif Lmin < COLLISION_SIDE:
                state = "turnRight"
                state_timer = now + 1.2
            elif Rmin < COLLISION_SIDE:
                state = "turnLeft"
                state_timer = now + 0.8
            # opcional: parar antes de girar
            vl = vr = 0
            robot.drive(v_l=vl, v_r=vr)
            world.step()
            time.sleep(1/240)
            continue  # ignora heurística enquanto desvia

        # ---------------------------
        # HEURÍSTICA DE EXPLORAÇÃO
        # ---------------------------
        choice = exploration_heuristic(mapper, pos, yaw)

        if choice == 0:      # esquerda forte
            vl = -TURN_SPEED
            vr = TURN_SPEED
        elif choice == 1:    # esquerda leve
            vl = FORWARD
            vr = FORWARD
        elif choice == 2:    # frente
            vl = vr = FORWARD
        elif choice == 3:    # direita leve
            vl = FORWARD
            vr = FORWARD
        elif choice == 4:    # direita forte
            vl = TURN_SPEED
            vr = -TURN_SPEED

        # ---------------------------
        # ESTADOS DE GIRO (se houver)
        # ---------------------------
        if state == "turnLeft":
            vl = -TURN_SPEED
            vr = TURN_SPEED
            if now >= state_timer:
                state = "forward"

        elif state == "turnRight":
            vl = TURN_SPEED
            vr = -TURN_SPEED
            if now >= state_timer:
                state = "forward"

        elif state == "back":
            vl = vr = BACKWARD
            if now >= state_timer:
                state = "forward"

        # COMANDO DE MOVIMENTO FINAL
        robot.drive(v_l=vl, v_r=vr)
        world.step()
        time.sleep(1/240)


    # ------------------------------------------------
    # ESSA PARTE AGORA É EXECUTADA APÓS O LOOP
    # ------------------------------------------------
    print(">>> Salvando mapa final...")

    mapper.save()
    coverage = np.count_nonzero(mapper.visit_map) / mapper.visit_map.size * 100
    logger.send_cycle_summary(1, coverage, mapper.visit_map)

    plt.figure(figsize=(8, 8))
    plt.imshow(mapper.grid, cmap='gray', origin='lower', extent=[-4, 4, -4, 4])
    plt.title("Mapa de Ocupação do Robô")
    plt.xlabel("X (metros)")
    plt.ylabel("Y (metros)")
    plt.colorbar(label='Estado da Célula')
    plt.show()

if __name__ == "__main__":
    run()
