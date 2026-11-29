#!/usr/bin/env python3
"""Outils communs aux tests de vol du Sfika 7" (a lancer dans le conteneur, simulation deja lancee)."""
import json
import math
import os
import subprocess
import threading
import time
import xml.etree.ElementTree as ET

from pymavlink import mavutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = os.path.join(ROOT, "tests", "resultats")
PORTS = {"sfika7_reco": 14555, "sfika7_olpha": 14565}
SYSID = {"sfika7_reco": 1, "sfika7_olpha": 2}


def donnees(nom):
    return json.load(open(os.path.join(ROOT, "donnees", nom), encoding="utf-8"))


def sauver(nom, d):
    os.makedirs(RES, exist_ok=True)
    with open(os.path.join(RES, nom), "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1, ensure_ascii=False)


# ------------------------------------------------------------------ Gazebo (gz-transport)
class Gz:
    """Abonnements Gazebo : etats des articulations, poses, telemetre, image, facteur temps reel."""

    def __init__(self):
        from gz.transport13 import Node
        self.node = Node(); self.lock = threading.Lock()
        self.joints = {}; self.poses = {}; self.scan = {}; self.image = {}; self.rtf = []; self.sim_time = 0.0
        self.trace = {}          # modele -> [(temps simule, angle du servo)] quand un enregistrement est demande

    def suivre(self, model):
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.image_pb2 import Image

        def on_joint(msg, model=model):
            with self.lock:
                self.joints[model] = dict((j.name, (j.axis1.position, j.axis1.velocity)) for j in msg.joint)
                tr = self.trace.get(model)
                if tr is not None and "cam_tilt_joint" in self.joints[model]:
                    tr.append((msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, self.joints[model]["cam_tilt_joint"][0]))

        def on_scan(msg, model=model):
            with self.lock:
                self.scan[model] = (time.time(), list(msg.ranges))

        def on_image(msg, model=model):
            with self.lock:
                self.image[model] = (msg.width, msg.height, bytes(msg.data))
        self.node.subscribe(Model, "/%s/joint_state" % model, on_joint)
        self.node.subscribe(LaserScan, "/%s/tof/scan" % model, on_scan)
        self.node.subscribe(Image, "/%s/camera/image" % model, on_image)

    def suivre_monde(self):
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.world_stats_pb2 import WorldStatistics

        def on_pose(msg):
            with self.lock:
                for p in msg.pose:
                    if p.name.startswith("sfika7_"):
                        q = p.orientation
                        self.poses[p.name] = ((p.position.x, p.position.y, p.position.z), (q.w, q.x, q.y, q.z))

        def on_stats(msg):
            with self.lock:
                self.rtf.append(msg.real_time_factor); self.rtf = self.rtf[-2000:]
                self.sim_time = msg.sim_time.sec + msg.sim_time.nsec * 1e-9
        self.node.subscribe(Pose_V, "/world/sfika7/dynamic_pose/info", on_pose)
        self.node.subscribe(WorldStatistics, "/world/sfika7/stats", on_stats)

    def joint(self, model, name):
        with self.lock:
            return self.joints.get(model, {}).get(name)

    def rotors_rad_s(self, model):
        with self.lock:
            j = self.joints.get(model, {})
            return [abs(j["rotor_%d_joint" % i][1]) for i in range(4)] if len(j) >= 4 else None

    def pose(self, model):
        with self.lock:
            return self.poses.get(model)

    def rtf_moyen(self, n=200):
        with self.lock:
            v = self.rtf[-n:]
        return sum(v) / len(v) if v else None


def q_rot(q, v):
    """Tourne le vecteur v par le quaternion q = (w, x, y, z)."""
    w, x, y, z = q
    t = (2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0]))
    return (v[0] + w * t[0] + (y * t[2] - z * t[1]), v[1] + w * t[1] + (z * t[0] - x * t[2]), v[2] + w * t[2] + (x * t[1] - y * t[0]))


def tete_monde(pose, tilt, point, cfg="reco"):
    """Position monde d'un point de la tete (repere de la tete) et axe de visee, pour une inclinaison tilt (rad)."""
    F = donnees("liens_%s.json" % cfg)["frames"]; piv = F["pivot"]
    c, s = math.cos(tilt), math.sin(tilt)
    p_base = (piv[0] + c * point[0] + s * point[2], piv[1] + point[1], piv[2] - s * point[0] + c * point[2])
    pos, q = pose
    pw = q_rot(q, p_base); axe = q_rot(q, (c, 0.0, -s))
    return (pos[0] + pw[0], pos[1] + pw[1], pos[2] + pw[2]), axe


def objets_du_monde(mode="reco"):
    """Boites statiques du monde : (nom, centre, taille, lacet)."""
    out = []
    w = ET.parse(os.path.join(ROOT, "worlds", "sfika7_%s.sdf" % mode)).getroot().find("world")
    for m in w.findall("model"):
        box = m.find("link/collision/geometry/box/size")
        if box is None:
            continue
        p = [float(x) for x in m.find("pose").text.split()]
        out.append((m.get("name"), p[:3], [float(x) for x in box.text.split()], p[5]))
    return out


def distance_attendue(origine, axe, objets, portee=(0.05, 50.0)):
    """Premier obstacle le long du rayon : sol (z = 0) ou boite. Retourne (distance ou inf, nom)."""
    best = (math.inf, "rien")
    if axe[2] < -1e-9:
        t = -origine[2] / axe[2]
        if t > 0:
            best = (t, "sol")
    for nom, c, size, yaw in objets:
        cy, sy = math.cos(-yaw), math.sin(-yaw)
        o = (origine[0] - c[0], origine[1] - c[1], origine[2] - c[2])
        o = (cy * o[0] - sy * o[1], sy * o[0] + cy * o[1], o[2]); d = (cy * axe[0] - sy * axe[1], sy * axe[0] + cy * axe[1], axe[2])
        t0, t1 = -math.inf, math.inf
        for k in range(3):
            h = size[k] / 2.0
            if abs(d[k]) < 1e-12:
                if abs(o[k]) > h:
                    t0, t1 = 1.0, 0.0
                continue
            a, b = (-h - o[k]) / d[k], (h - o[k]) / d[k]
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
        if t0 <= t1 and t0 > 0 and t0 < best[0]:
            best = (t0, nom)
    if not (portee[0] <= best[0] <= portee[1]):
        return math.inf, "hors portee"
    return best


# ------------------------------------------------------------------ MAVLink
class Drone:
    def __init__(self, model="sfika7_reco", attente=120):
        self.model = model
        self.m = mavutil.mavlink_connection("udpin:0.0.0.0:%d" % PORTS[model], source_system=250)
        hb = self.m.wait_heartbeat(timeout=attente)
        if hb is None:
            raise RuntimeError("%s : pas de battement MAVLink sur le port %d" % (model, PORTS[model]))
        self.sysid = self.m.target_system
        for _ in range(3):
            self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
            time.sleep(0.2)
        self.textes = []

    def recv(self, types, timeout=1.0):
        msg = self.m.recv_match(type=types, blocking=True, timeout=timeout)
        return msg

    def vider(self, duree=0.2):
        t = time.time()
        while time.time() - t < duree:
            msg = self.m.recv_match(blocking=False)
            if msg is None:
                time.sleep(0.01)
            elif msg.get_type() == "STATUSTEXT":
                self.textes.append(msg.text)

    def mode(self, nom):
        mid = self.m.mode_mapping()[nom]
        t = time.time()
        while time.time() - t < 15:
            self.m.set_mode(mid)
            hb = self.recv("HEARTBEAT", 1.0)
            if hb and hb.get_srcSystem() == self.sysid and hb.custom_mode == mid:
                return True
        return False

    def armer(self, attente=180):
        """Attend que l'EKF et le GPS soient prets, puis arme."""
        t = time.time()
        while time.time() - t < attente:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            t1 = time.time()
            while time.time() - t1 < 3:
                msg = self.recv(["HEARTBEAT", "STATUSTEXT"], 1.0)
                if msg is None:
                    continue
                if msg.get_type() == "STATUSTEXT":
                    self.textes.append(msg.text)
                elif msg.get_srcSystem() == self.sysid and msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
                    return True
        return False

    def etat(self):
        """(arme, mode) lus dans le prochain battement du drone."""
        hb = None
        for _ in range(5):
            hb = self.recv("HEARTBEAT", 2.0)
            if hb and hb.get_srcSystem() == self.sysid:
                break
        if hb is None:
            return False, None
        return bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED), hb.custom_mode

    def est_arme(self):
        return self.etat()[0]

    def decoller(self, alt, attente=90):
        """Decollage en GUIDED : renvoie l'ordre tant qu'il n'est pas accepte.

        Deux pieges juste apres le demarrage de SITL : l'EKF n'a pas encore de position (une quarantaine de secondes), et
        ArduPilot repasse en STABILIZE quand il lit pour la premiere fois l'interrupteur de mode de la radio simulee.
        On verifie donc le mode avant chaque tentative."""
        guided = self.m.mode_mapping()["GUIDED"]
        t = time.time(); accepte = False
        while time.time() - t < 150 and not accepte:
            arme, mode = self.etat()
            if mode != guided:
                self.textes.append("mode %s au lieu de GUIDED : on le redemande" % mode)
                if arme:                                    # arme dans un autre mode : on desarme avant de changer
                    self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0)
                    time.sleep(1.0)
                self.mode("GUIDED")
                continue
            if not arme and not self.armer():
                break
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, alt)
            t1 = time.time()
            while time.time() - t1 < 3:
                msg = self.recv(["COMMAND_ACK", "STATUSTEXT"], 1.0)
                if msg is None:
                    continue
                if msg.get_type() == "STATUSTEXT":
                    self.textes.append(msg.text)
                elif msg.command == mavutil.mavlink.MAV_CMD_NAV_TAKEOFF:
                    accepte = msg.result == mavutil.mavlink.MAV_RESULT_ACCEPTED
                    self.textes.append("accuse decollage : resultat %d" % msg.result)
                    break
        if not accepte:
            hb = self.recv("HEARTBEAT", 2.0); p = self.position()
            self.textes.append("mode %s, altitude relative %s m" % (hb.custom_mode if hb else None, p.relative_alt / 1000.0 if p else None))
            return None
        return self.attendre_alt(alt, 0.3, attente)

    def position(self, timeout=2.0):
        return self.recv("GLOBAL_POSITION_INT", timeout)

    def local(self, timeout=2.0):
        return self.recv("LOCAL_POSITION_NED", timeout)

    def attendre_alt(self, alt, tol=0.3, attente=90):
        t = time.time(); a = None
        while time.time() - t < attente:
            p = self.position()
            if p:
                a = p.relative_alt / 1000.0
                if abs(a - alt) < tol:
                    return a
        return a

    def aller(self, nord, est, alt, tol=0.4, attente=120, lacet=None):
        """Point de consigne en GUIDED, repere local NED (origine = point de depart). Retourne l'ecart final (m)."""
        masque = 0b0000111111111000 if lacet is None else 0b0000101111111000
        t = time.time(); e = None; stable = 0
        while time.time() - t < attente:
            self.m.mav.set_position_target_local_ned_send(0, self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                                                           masque, nord, est, -alt, 0, 0, 0, 0, 0, 0, lacet or 0.0, 0)
            p = self.local(1.0)
            if p:
                e = math.sqrt((p.x - nord) ** 2 + (p.y - est) ** 2 + (p.z + alt) ** 2)
                v = math.sqrt(p.vx ** 2 + p.vy ** 2 + p.vz ** 2)
                stable = stable + 1 if (e < tol and v < 0.15) else 0
                if stable >= 10:
                    return e
        return e

    def nacelle(self, tangage_deg):
        """Inclinaison de la camera : 0 = horizontale, -90 = verticale vers le bas (MAV_CMD_DO_MOUNT_CONTROL)."""
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL, 0,
                                     tangage_deg, 0, 0, 0, 0, 0, mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING)

    def mesurer(self, duree, gz=None):
        """Releve assiette, altitude, PWM des moteurs et regime des rotors pendant 'duree' secondes."""
        roll, pitch, yawrate, alt, pwm, rot = [], [], [], [], [], []
        t = time.time()
        while time.time() - t < duree:
            msg = self.recv(["ATTITUDE", "GLOBAL_POSITION_INT", "SERVO_OUTPUT_RAW"], 0.5)
            if msg is None:
                continue
            k = msg.get_type()
            if k == "ATTITUDE":
                roll.append(math.degrees(msg.roll)); pitch.append(math.degrees(msg.pitch)); yawrate.append(math.degrees(msg.yawspeed))
                if gz is not None:
                    r = gz.rotors_rad_s(self.model)
                    if r:
                        rot.append(r)
            elif k == "GLOBAL_POSITION_INT":
                alt.append(msg.relative_alt / 1000.0)
            else:
                pwm.append([msg.servo1_raw, msg.servo2_raw, msg.servo3_raw, msg.servo4_raw])

        def stat(v):
            if not v:
                return None
            m = sum(v) / len(v)
            return dict(moyenne=round(m, 3), ecart_type=round(math.sqrt(sum((x - m) ** 2 for x in v) / len(v)), 3), mini=round(min(v), 3), maxi=round(max(v), 3))
        out = dict(roulis_deg=stat(roll), tangage_deg=stat(pitch), vitesse_lacet_deg_s=stat(yawrate), altitude_m=stat(alt))
        if pwm:
            out["pwm_moteurs"] = [round(sum(p[i] for p in pwm) / len(pwm)) for i in range(4)]
        if rot:
            moy = [sum(r[i] for r in rot) / len(rot) for i in range(4)]
            out["regime_rotors_rad_s"] = [round(x, 1) for x in moy]
            out["regime_moyen_tr_min"] = round(sum(moy) / 4.0 * 60 / (2 * math.pi))
        return out

    def mission(self, points, alt):
        """Charge une mission : points = [(nord, est)] en metres depuis le point de depart."""
        home = None
        t = time.time()
        while home is None and time.time() - t < 20:
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0, mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION, 0, 0, 0, 0, 0, 0)
            home = self.recv("HOME_POSITION", 2.0)
        if home is None:
            raise RuntimeError("position de depart inconnue")
        lat0, lon0 = home.latitude / 1e7, home.longitude / 1e7
        items = [(lat0, lon0, 0.0)]
        for n, e in points:
            items.append((lat0 + math.degrees(n / 6378137.0), lon0 + math.degrees(e / (6378137.0 * math.cos(math.radians(lat0)))), alt))
        self.m.mav.mission_clear_all_send(self.m.target_system, self.m.target_component)
        self.recv("MISSION_ACK", 3.0)                      # accuse de reception de l'effacement
        self.m.mav.mission_count_send(self.m.target_system, self.m.target_component, len(items))
        t = time.time(); fini = False; envoye = -1
        while time.time() - t < 30 and not fini:
            msg = self.recv(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], 2.0)
            if msg is None:
                continue
            if msg.get_type() == "MISSION_ACK":
                if envoye < len(items) - 1:
                    continue                               # accuse en retard d'une commande precedente
                fini = msg.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
                break
            i = msg.seq; lat, lon, a = items[i]; envoye = max(envoye, i)
            self.m.mav.mission_item_int_send(self.m.target_system, self.m.target_component, i, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT if i else mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
                                             mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 1, 0, 0, 0, 0, int(lat * 1e7), int(lon * 1e7), a)
        return fini, len(items) - 1

    def suivre_mission(self, dernier, attente=300):
        """Attend le dernier point ; retourne les points atteints et l'ecart maximal d'altitude."""
        atteints = []; alts = []
        t = time.time()
        while time.time() - t < attente:
            msg = self.recv(["MISSION_ITEM_REACHED", "GLOBAL_POSITION_INT"], 1.0)
            if msg is None:
                continue
            if msg.get_type() == "MISSION_ITEM_REACHED":
                if msg.seq not in atteints:
                    atteints.append(msg.seq)
                if msg.seq >= dernier:
                    break
            else:
                alts.append(msg.relative_alt / 1000.0)
        return atteints, alts

    def attendre_desarme(self, attente=240):
        t = time.time()
        while time.time() - t < attente:
            hb = self.recv("HEARTBEAT", 2.0)
            if hb and hb.get_srcSystem() == self.sysid and not (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED):
                return True
        return False

    def param(self, nom, attente=5):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, nom.encode(), -1)
        t = time.time()
        while time.time() - t < attente:
            msg = self.recv("PARAM_VALUE", 1.0)
            if msg and msg.param_id.strip("\x00") == nom:
                return msg.param_value
        return None


def ros(cmd, timeout=40):
    """Lance une commande ROS 2 et retourne sa sortie."""
    full = "source /opt/ros/humble/setup.bash && " + cmd
    try:
        r = subprocess.run(["bash", "-c", full], capture_output=True, text=True, timeout=timeout)
        return r.stdout + r.stderr
    except subprocess.TimeoutExpired as e:
        return (e.stdout or b"").decode(errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
