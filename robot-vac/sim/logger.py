import csv, os, time, json
import ssl
try:
    import paho.mqtt.client as mqtt
    HAS_MQTT = True
except:
    HAS_MQTT = False

class SimpleLogger:
    def __init__(self, csvfile="sim/data/traj.csv", mqtt_cfg=None):
        os.makedirs(os.path.dirname(csvfile), exist_ok=True)
        self.csvfile = csvfile
        self._init_csv()
        self.mqtt_cfg = mqtt_cfg
        self.mqtt_client = None
        if mqtt_cfg and HAS_MQTT:
            self._setup_mqtt(mqtt_cfg)
        self.start_time = time.time()
        self.energy = 0.0
        self.positions = []  # armazena trajetória

    def _init_csv(self):
        if not os.path.exists(self.csvfile):
            with open(self.csvfile, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["timestamp", "t", "x", "y", "yaw", "v_left", "v_right", "energy"])

    def _setup_mqtt(self, cfg):
        self.mqtt_client = mqtt.Client()
        if cfg.get("username"):
            self.mqtt_client.username_pw_set(cfg["username"], cfg.get("password"))
        self.mqtt_client.tls_set_context(ssl.create_default_context())
        self.mqtt_client.connect(cfg["host"], cfg.get("port", 8883))
        self.mqtt_client.loop_start()

    def log_step(self, pos, yaw, v_left, v_right, dt):
        t = time.time() - self.start_time
        self.energy += (abs(v_left) + abs(v_right)) * dt
        self.positions.append([pos[0], pos[1]])

        with open(self.csvfile, "a", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([time.time(), round(t,3), round(pos[0],3), round(pos[1],3), round(yaw,3), v_left, v_right, round(self.energy,4)])

    def send_cycle_summary(self, cycle_number, coverage, mapper_grid):
        if not self.mqtt_client:
            return
        payload = json.dumps({
            "cycle": cycle_number,
            "coverage": coverage,
            "efficiency": coverage / self.energy if self.energy > 0 else 0,
            "energy": self.energy,
        })
        self.mqtt_client.publish(self.mqtt_cfg.get("topic", "robot/cycle_summary"), payload)
