# -*- coding: utf-8 -*-
"""03_generer_sdf.py - ecrit les modeles Gazebo, les mondes, les parametres ArduPilot et la configuration du pont ROS 2.

Entrees : donnees/liens_reco.json, donnees/liens_olpha.json (01_export_freecad.py), donnees/rotor.json (02_calage_rotors.py).
Sorties : models/sfika7_reco, models/sfika7_olpha (model.sdf, model.config), worlds/*.sdf, params/sfika7.parm, config/bridge_*.yaml.

Python standard seulement.
"""
import os, json, math

GZ = os.environ.get("SFIKA7_GAZEBO_DIR") or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(GZ, "donnees")

# ------------------------------------------------------------------ drones (instance SITL, ports, identifiants)
DRONES = dict(
    reco=dict(model="sfika7_reco", instance=0, sysid=1, fdm_port=9002, pose=(0.0, 0.0), desc="Reco : camera sur servo + telemetre TOFSense F2P"),
    olpha=dict(model="sfika7_olpha", instance=1, sysid=2, fdm_port=9012, pose=(3.0, 0.0), desc="Olpha : camera sur servo, module BME688 (non simule)"),
)
MONDES = dict(reco=("reco",), olpha=("olpha",), duo=("reco", "olpha"))
LACET_DEPART = math.pi / 2          # nez vers le nord (le monde Gazebo est x = est, y = nord)
GARDE_SOL = 0.002                   # m : le drone est pose 2 mm au-dessus du sol au chargement

# ------------------------------------------------------------------ capteurs et servo (fiches, voir README)
CAM = dict(hfov=0.9338, w=640, h=480, hz=30, near=0.05, far=300.0)       # OV5647 officielle : 53,5 deg ; simulee en 640 x 480
SERVO = dict(lower=0.0, upper=1.5708, vitesse=math.radians(60.0) / 0.1,   # SG90 : 0,1 s pour 60 deg (valeur typique de fiche)
             couple=1.8 * 9.80665e-2,                                   # SG90 : 1,8 kgf.cm (valeur typique de fiche), en N.m
             p=1.0, i=10.0, i_max=0.02)                                 # asservissement de position de la simulation (reglage, pas une donnee)
SERVO_PWM = (1000, 2000)            # SERVO5_MIN / SERVO5_MAX : convention de la simulation, a regler sur le vrai servo
TOF = dict(min=0.05, max=50.0, hz=50, sigma=0.01)                         # TOFSense F2P ; +/- 3 cm pris comme 3 sigma (hypothese)
# Biais du lidar simule (gz-sim 8.15, moteur ogre2) : avec un seul rayon, la distance est lue au centre d'un pixel d'une texture
# interne de 128 pixels par face, soit atan(1/128) = 0,448 deg sous l'axe et a droite. Mesure dans un monde d'essai fixe :
# -1,3 % a 30 deg, -2,1 % a 20 deg. On tourne le repere du capteur de cet angle pour que ce pixel soit exactement sur l'axe.
# tests/03_tete_telemetre.py echoue si une autre version de Gazebo change ce comportement.
_T = 1.0 / 128.0
TOF_CORRECTION = (0.0, -math.atan(_T), math.atan(_T / math.sqrt(1.0 + _T * _T)))    # roulis, tangage, lacet du capteur (rad)
LIEU = dict(lat=-35.363262, lon=149.165237, alt=584.0)                    # origine par defaut d'ArduPilot SITL (CMAC)

# objets du monde de test : nom, taille (m), position (x est, y nord), lacet, couleur
OBJETS = [("valise", (0.55, 0.38, 0.22), (4.0, 12.0), 0.3, (0.10, 0.20, 0.55)),
          ("sac_rouge", (0.50, 0.30, 0.30), (-6.0, 9.0), 1.0, (0.70, 0.10, 0.10)),
          ("sac_noir", (0.45, 0.30, 0.50), (9.0, 20.0), 0.0, (0.08, 0.08, 0.08))]


def f(x, n=6):
    s = ("%%.%df" % n) % x
    s = s.rstrip("0").rstrip(".") if "." in s else s
    return "0" if s in ("-0", "") else s


def pose(p):
    return " ".join(f(x) for x in p)


def inertial(link):
    I = link["inertia"]
    return ("      <inertial>\n        <pose>%s 0 0 0</pose>\n        <mass>%s</mass>\n        <inertia><ixx>%.6e</ixx><ixy>%.6e</ixy><ixz>%.6e</ixz><iyy>%.6e</iyy><iyz>%.6e</iyz><izz>%.6e</izz></inertia>\n      </inertial>\n"
            % (pose(link["cg"]), f(link["mass"], 7), I["ixx"], I["ixy"], I["ixz"], I["iyy"], I["iyz"], I["izz"]))


def visuals(model, link):
    out = ""
    for v in link["visuals"]:
        c = " ".join(f(x, 3) for x in v["couleur"])
        out += ("      <visual name=\"%s\">\n        <geometry><mesh><uri>model://%s/meshes/%s</uri></mesh></geometry>\n"
                "        <material><ambient>%s 1</ambient><diffuse>%s 1</diffuse><specular>0.1 0.1 0.1 1</specular></material>\n      </visual>\n"
                % (v["file"][:-4], model, v["file"], c, c))
    return out


def boxes(lst):
    return "".join("      <collision name=\"%s\"><pose>%s</pose><geometry><box><size>%s</size></box></geometry></collision>\n"
                   % (b["name"], pose(b["pose"]), pose(b["size"])) for b in lst)


def liftdrag(link, spin, R):
    ld = R["liftdrag"]; out = ""
    for k in range(3):
        a = 2 * math.pi * k / 3.0
        cp = (ld["r_cp"] * math.cos(a), ld["r_cp"] * math.sin(a), 0.0)
        fw = (-spin * math.sin(a), spin * math.cos(a), 0.0)          # sens de deplacement de la pale
        out += ("    <plugin filename=\"gz-sim-lift-drag-system\" name=\"gz::sim::systems::LiftDrag\">\n"
                "      <a0>%s</a0><alpha_stall>%s</alpha_stall><cla>%s</cla><cda>%s</cda><cma>%s</cma>\n"
                "      <cla_stall>%s</cla_stall><cda_stall>%s</cda_stall><cma_stall>0</cma_stall>\n"
                "      <area>%s</area><air_density>%s</air_density>\n"
                "      <cp>%s</cp><forward>%s</forward><upward>0 0 1</upward>\n"
                "      <link_name>%s</link_name>\n    </plugin>\n"
                % (f(ld["a0"]), f(ld["alpha_stall"]), f(ld["cla"]), f(ld["cda"]), f(ld["cma"]), f(ld["cla_stall"]), f(ld["cda_stall"]),
                   f(ld["area"], 7), f(ld["air_density"]), pose(cp), pose(fw), link))
    return out


def model_sdf(cfg, L, R):
    D = DRONES[cfg]; m = D["model"]; K = L["links"]; F = L["frames"]; C = R["commande"]; H = L["helice"]
    s = "<?xml version=\"1.0\"?>\n<!-- Genere par scripts/03_generer_sdf.py : ne pas modifier a la main (relancer regenerer.ps1). -->\n<sdf version=\"1.9\">\n"
    s += "  <model name=\"%s\">\n" % m
    s += "    <!-- Sfika 7 pouces (SfikAI) - %s. Repere : x avant, y gauche, z haut ; origine = centre des 4 vis du stack, dessus de la plaque inferieure. -->\n" % D["desc"]
    # ---- corps
    s += "    <link name=\"base_link\">\n" + inertial(K["base_link"]) + visuals(m, K["base_link"]) + boxes(L["collisions"]["base_link"])
    s += "      <sensor name=\"imu_sensor\" type=\"imu\">\n        <pose degrees=\"true\">%s 180 0 0</pose>\n        <always_on>1</always_on>\n        <update_rate>1000</update_rate>\n      </sensor>\n" % pose(F["imu"])
    s += "    </link>\n"
    # ---- rotors
    for i in range(4):
        k = K["rotor_%d" % i]
        s += "    <link name=\"rotor_%d\">\n      <pose>%s 0 0 0</pose>\n" % (i, pose(k["origin"])) + inertial(k) + visuals(m, k)
        s += "      <collision name=\"disque\"><geometry><cylinder><radius>%s</radius><length>0.0067</length></cylinder></geometry></collision>\n    </link>\n" % f(H["rayon"])
        s += ("    <joint name=\"rotor_%d_joint\" type=\"revolute\">\n      <parent>base_link</parent><child>rotor_%d</child>\n"
              "      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>%s</damping></dynamics></axis>\n    </joint>\n" % (i, i, f(C["damping"])))
    # ---- tete camera
    k = K["cam_head"]
    s += "    <link name=\"cam_head\">\n      <pose>%s 0 0 0</pose>\n" % pose(k["origin"]) + inertial(k) + visuals(m, k) + boxes(L["collisions"]["cam_head"])
    s += ("      <sensor name=\"camera\" type=\"camera\">\n        <pose>%s 0 0 0</pose>\n        <topic>%s/camera/image</topic>\n        <gz_frame_id>%s/camera</gz_frame_id>\n"
          "        <camera>\n          <horizontal_fov>%s</horizontal_fov>\n          <image><width>%d</width><height>%d</height><format>R8G8B8</format></image>\n"
          "          <clip><near>%s</near><far>%s</far></clip>\n        </camera>\n        <always_on>1</always_on>\n        <update_rate>%d</update_rate>\n      </sensor>\n"
          % (pose(F["camera"]), m, m, f(CAM["hfov"]), CAM["w"], CAM["h"], f(CAM["near"]), f(CAM["far"]), CAM["hz"]))
    if "tof" in F:
        s += ("      <sensor name=\"tof\" type=\"gpu_lidar\">\n        <!-- la petite rotation corrige le biais d'un demi-pixel du lidar simule (voir TOF_CORRECTION dans 03_generer_sdf.py) -->\n"
              "        <pose>%s %s</pose>\n        <topic>%s/tof/scan</topic>\n        <gz_frame_id>%s/tof</gz_frame_id>\n"
              "        <lidar>\n          <scan>\n            <horizontal><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></horizontal>\n"
              "            <vertical><samples>1</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>0</max_angle></vertical>\n          </scan>\n"
              "          <range><min>%s</min><max>%s</max><resolution>0.001</resolution></range>\n"
              "          <noise><type>gaussian</type><mean>0</mean><stddev>%s</stddev></noise>\n        </lidar>\n"
              "        <always_on>1</always_on>\n        <update_rate>%d</update_rate>\n      </sensor>\n"
              % (pose(F["tof"]), " ".join(f(x, 7) for x in TOF_CORRECTION), m, m, f(TOF["min"]), f(TOF["max"]), f(TOF["sigma"]), TOF["hz"]))
    s += "    </link>\n"
    s += ("    <joint name=\"cam_tilt_joint\" type=\"revolute\">\n      <!-- 0 = camera horizontale vers l'avant, +1,5708 = verticale vers le bas -->\n"
          "      <parent>base_link</parent><child>cam_head</child>\n"
          "      <!-- amortissement = couple / vitesse du servo : a couple maximal, l'articulation tourne a la vitesse du SG90 -->\n"
          "      <axis><xyz>0 1 0</xyz><limit><lower>%s</lower><upper>%s</upper><effort>%s</effort><velocity>%s</velocity></limit>\n"
          "        <dynamics><damping>%s</damping></dynamics></axis>\n    </joint>\n"
          % (f(SERVO["lower"]), f(SERVO["upper"]), f(SERVO["couple"], 4), f(SERVO["vitesse"], 4), f(SERVO["couple"] / SERVO["vitesse"], 5)))
    # ---- aerodynamique des rotors
    for i in range(4):
        s += liftdrag("rotor_%d" % i, K["rotor_%d" % i]["spin"], R)
    # ---- servo de la camera : position commandee par le canal 4 du plugin ArduPilot (sortie S5)
    cmd = "/model/%s/joint/cam_tilt_joint/0/cmd_pos" % m
    s += ("    <plugin filename=\"gz-sim-joint-position-controller-system\" name=\"gz::sim::systems::JointPositionController\">\n"
          "      <joint_name>cam_tilt_joint</joint_name>\n      <topic>%s</topic>\n"
          "      <!-- asservissement en couple, borne au couple du SG90 ; le terme integral compense le poids de la tete -->\n"
          "      <p_gain>%s</p_gain>\n      <i_gain>%s</i_gain>\n      <d_gain>0</d_gain>\n      <i_max>%s</i_max>\n      <i_min>-%s</i_min>\n"
          "      <cmd_max>%s</cmd_max>\n      <cmd_min>-%s</cmd_min>\n      <initial_position>0</initial_position>\n    </plugin>\n"
          % (cmd, f(SERVO["p"]), f(SERVO["i"]), f(SERVO["i_max"]), f(SERVO["i_max"]), f(SERVO["couple"], 4), f(SERVO["couple"], 4)))
    s += ("    <plugin filename=\"gz-sim-joint-state-publisher-system\" name=\"gz::sim::systems::JointStatePublisher\">\n"
          "      <topic>%s/joint_state</topic>\n    </plugin>\n" % m)
    # ---- ArduPilot
    s += ("    <plugin name=\"ArduPilotPlugin\" filename=\"ArduPilotPlugin\">\n"
          "      <fdm_addr>127.0.0.1</fdm_addr>\n      <fdm_port_in>%d</fdm_port_in>\n      <connectionTimeoutMaxCount>5</connectionTimeoutMaxCount>\n"
          "      <lock_step>1</lock_step>\n      <no_time_sync>1</no_time_sync>\n      <have_32_channels>0</have_32_channels>\n"
          "      <modelXYZToAirplaneXForwardZDown degrees=\"true\">0 0 0 180 0 0</modelXYZToAirplaneXForwardZDown>\n"
          "      <gazeboXYZToNED degrees=\"true\">0 0 0 180 0 90</gazeboXYZToNED>\n"
          "      <imuName>base_link::imu_sensor</imuName>\n" % D["fdm_port"])
    for i in range(4):
        sp = K["rotor_%d" % i]["spin"]
        s += ("      <!-- sortie %d = moteur %d, %s vu de dessus -->\n"
              "      <control channel=\"%d\">\n        <jointName>rotor_%d_joint</jointName>\n        <useForce>1</useForce>\n        <multiplier>%s</multiplier>\n        <offset>%s</offset>\n"
              "        <servo_min>%d</servo_min>\n        <servo_max>%d</servo_max>\n        <type>VELOCITY</type>\n"
              "        <p_gain>%s</p_gain>\n        <i_gain>0</i_gain>\n        <d_gain>0</d_gain>\n        <i_max>0</i_max>\n        <i_min>0</i_min>\n"
              "        <cmd_max>%s</cmd_max>\n        <cmd_min>%s</cmd_min>\n        <controlVelocitySlowdownSim>1</controlVelocitySlowdownSim>\n      </control>\n"
              % (i + 1, i + 1, "antihoraire" if sp > 0 else "horaire", i, i, f(sp * C["multiplier"], 1), f(C["offset"]), C["servo_min"], C["servo_max"],
                 f(C["p_gain"]), f(C["cmd_max"], 4), f(C["cmd_min"], 4)))
    s += ("      <!-- sortie 5 = servo de la camera : PWM %d = verticale (1,5708 rad), PWM %d = horizontale (0 rad) -->\n"
          "      <control channel=\"4\">\n        <jointName>cam_tilt_joint</jointName>\n        <multiplier>%s</multiplier>\n        <offset>-1</offset>\n"
          "        <servo_min>%d</servo_min>\n        <servo_max>%d</servo_max>\n        <type>COMMAND</type>\n        <cmd_topic>%s</cmd_topic>\n      </control>\n"
          % (SERVO_PWM[0], SERVO_PWM[1], f(-SERVO["upper"]), SERVO_PWM[0], SERVO_PWM[1], cmd))
    s += "    </plugin>\n  </model>\n</sdf>\n"
    return s


def model_config(cfg, L):
    D = DRONES[cfg]
    return ("<?xml version=\"1.0\"?>\n<model>\n  <name>%s</name>\n  <version>0.9</version>\n  <sdf version=\"1.9\">model.sdf</sdf>\n"
            "  <author><name>SfikAI</name></author>\n  <description>Sfika 7 pouces v0.9 - %s. Masse %s g. Genere depuis le modele FreeCAD (%s).</description>\n</model>\n"
            % (D["model"], D["desc"], f(L["controle"]["masse_g"], 1), L["source"]["sha256"]))


def world_sdf(nom, cfgs, LL):
    s = "<?xml version=\"1.0\"?>\n<!-- Genere par scripts/03_generer_sdf.py -->\n<sdf version=\"1.9\">\n  <world name=\"sfika7\">\n"
    s += ("    <physics name=\"1ms\" type=\"ignore\"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>\n"
          "    <plugin filename=\"gz-sim-physics-system\" name=\"gz::sim::systems::Physics\"/>\n"
          "    <plugin filename=\"gz-sim-sensors-system\" name=\"gz::sim::systems::Sensors\"><render_engine>ogre2</render_engine></plugin>\n"
          "    <plugin filename=\"gz-sim-user-commands-system\" name=\"gz::sim::systems::UserCommands\"/>\n"
          "    <plugin filename=\"gz-sim-scene-broadcaster-system\" name=\"gz::sim::systems::SceneBroadcaster\"/>\n"
          "    <plugin filename=\"gz-sim-imu-system\" name=\"gz::sim::systems::Imu\"/>\n"
          "    <plugin filename=\"gz-sim-navsat-system\" name=\"gz::sim::systems::NavSat\"/>\n"
          "    <scene><ambient>0.8 0.8 0.8 1</ambient><background>0.62 0.78 0.92 1</background><shadows>false</shadows></scene>\n"
          "    <spherical_coordinates>\n      <latitude_deg>%s</latitude_deg><longitude_deg>%s</longitude_deg><elevation>%s</elevation><heading_deg>0</heading_deg>\n"
          "      <surface_model>EARTH_WGS84</surface_model>\n    </spherical_coordinates>\n"
          "    <light type=\"directional\" name=\"soleil\">\n      <cast_shadows>false</cast_shadows><pose>0 0 100 0 0 0</pose>\n"
          "      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.4 0.2 -0.9</direction>\n    </light>\n"
          "    <model name=\"sol\">\n      <static>true</static>\n      <link name=\"link\">\n"
          "        <collision name=\"collision\"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry></collision>\n"
          "        <visual name=\"visual\"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>\n"
          "          <material><ambient>0.36 0.48 0.30 1</ambient><diffuse>0.36 0.48 0.30 1</diffuse><specular>0 0 0 1</specular></material></visual>\n"
          "      </link>\n    </model>\n" % (f(LIEU["lat"]), f(LIEU["lon"]), f(LIEU["alt"])))
    # reperes au sol : aire de depart (pour la video)
    for cfg in cfgs:
        x, y = DRONES[cfg]["pose"]
        s += ("    <model name=\"aire_%s\">\n      <static>true</static><pose>%s %s 0.001 0 0 0</pose>\n      <link name=\"link\">\n"
              "        <visual name=\"visual\"><geometry><box><size>1 1 0.002</size></box></geometry>\n"
              "          <material><ambient>0.85 0.85 0.85 1</ambient><diffuse>0.85 0.85 0.85 1</diffuse></material></visual>\n      </link>\n    </model>\n" % (cfg, f(x), f(y)))
    for nm, (a, b, c), (x, y), yaw, col in OBJETS:
        cs = " ".join(f(v, 3) for v in col)
        s += ("    <model name=\"%s\">\n      <static>true</static><pose>%s %s %s 0 0 %s</pose>\n      <link name=\"link\">\n"
              "        <collision name=\"collision\"><geometry><box><size>%s %s %s</size></box></geometry></collision>\n"
              "        <visual name=\"visual\"><geometry><box><size>%s %s %s</size></box></geometry>\n"
              "          <material><ambient>%s 1</ambient><diffuse>%s 1</diffuse><specular>0.1 0.1 0.1 1</specular></material></visual>\n      </link>\n    </model>\n"
              % (nm, f(x), f(y), f(c / 2.0), f(yaw), f(a), f(b), f(c), f(a), f(b), f(c), cs, cs))
    for cfg in cfgs:
        D = DRONES[cfg]; z = -LL[cfg]["frames"]["sol_z"] + GARDE_SOL
        s += "    <include>\n      <uri>model://%s</uri>\n      <name>%s</name>\n      <pose>%s %s %s 0 0 %s</pose>\n    </include>\n" % (D["model"], D["model"], f(D["pose"][0]), f(D["pose"][1]), f(z), f(LACET_DEPART))
    s += "  </world>\n</sdf>\n"
    return s


def params(R, LL):
    A = R["ardupilot"]
    p = ["# Sfika 7 pouces - parametres ArduPilot pour la simulation (genere par scripts/03_generer_sdf.py).",
         "# A charger APRES copter.parm (defauts SITL). Ce ne sont pas les reglages du vrai drone.",
         "# --- cadre : quad X, ordre des moteurs ArduPilot",
         "FRAME_CLASS 1", "FRAME_TYPE 1",
         "# --- moteurs : valeurs issues du calage sur le banc (donnees/calage_rotors.md)",
         "MOT_PWM_MIN %d" % A["MOT_PWM_MIN"], "MOT_PWM_MAX %d" % A["MOT_PWM_MAX"],
         "MOT_SPIN_ARM %s" % f(A["MOT_SPIN_ARM"]), "MOT_SPIN_MIN %s" % f(A["MOT_SPIN_MIN"]),
         "# plafond de regime = limite de courant de 40 A (SITL ne recoit pas le courant de Gazebo)",
         "MOT_SPIN_MAX %s" % f(A["MOT_SPIN_MAX"]),
         "MOT_THST_EXPO %s" % f(A["MOT_THST_EXPO"]), "MOT_THST_HOVER %s" % f(A["MOT_THST_HOVER"]),
         "# --- batterie : pack 6S1P 4000 mAh, 10C",
         "BATT_MONITOR 4", "BATT_CAPACITY %d" % A["BATT_CAPACITY"], "MOT_BAT_CURR_MAX %s" % f(A["MOT_BAT_CURR_MAX"]),
         "SIM_BATT_VOLTAGE %s" % f(A["SIM_BATT_VOLTAGE"]), "SIM_BATT_CAP_AH %s" % f(A["BATT_CAPACITY"] / 1000.0),
         "# compensation de tension desactivee : le rotor simule ne depend pas de la tension (copter.parm la regle pour un pack 3S)",
         "MOT_BAT_VOLT_MAX 0", "MOT_BAT_VOLT_MIN 0",
         "# --- servo de la camera sur la sortie 5 : inclinaison de nacelle, 0 = horizontale, -90 = verticale vers le bas",
         "# MNT1_DEFLT_MODE 2 = pilotage par MAVLink (le Pi ou la station sol) ; au demarrage la camera est horizontale",
         "MNT1_TYPE 1", "MNT1_DEFLT_MODE 2", "MNT1_PITCH_MIN -90", "MNT1_PITCH_MAX 0", "MNT1_ROLL_MIN 0", "MNT1_ROLL_MAX 0", "MNT1_YAW_MIN 0", "MNT1_YAW_MAX 0",
         "SERVO5_FUNCTION 7", "SERVO5_MIN %d" % SERVO_PWM[0], "SERVO5_MAX %d" % SERVO_PWM[1], "SERVO5_TRIM %d" % SERVO_PWM[1], "SERVO5_REVERSED 0"]
    return "\n".join(p) + "\n"


def bridge(cfgs, LL):
    def item(topic, rt, gt):
        return ("- ros_topic_name: \"/%s\"\n  gz_topic_name: \"/%s\"\n  ros_type_name: \"%s\"\n  gz_type_name: \"%s\"\n  direction: GZ_TO_ROS\n  lazy: true\n" % (topic, topic, rt, gt))
    s = "# Pont Gazebo -> ROS 2 (genere par scripts/03_generer_sdf.py). lazy : un topic n'est relaye que s'il a un abonne ROS.\n"
    s += "- ros_topic_name: \"/clock\"\n  gz_topic_name: \"/clock\"\n  ros_type_name: \"rosgraph_msgs/msg/Clock\"\n  gz_type_name: \"gz.msgs.Clock\"\n  direction: GZ_TO_ROS\n"
    for cfg in cfgs:
        m = DRONES[cfg]["model"]
        s += item(m + "/camera/image", "sensor_msgs/msg/Image", "gz.msgs.Image")
        s += item(m + "/camera/camera_info", "sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo")
        s += item(m + "/joint_state", "sensor_msgs/msg/JointState", "gz.msgs.Model")
        if "tof" in LL[cfg]["frames"]:
            s += item(m + "/tof/scan", "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan")
    return s


def write(path, txt):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(txt)


def main():
    R = json.load(open(os.path.join(DATA, "rotor.json"), encoding="utf-8"))
    LL = dict((c, json.load(open(os.path.join(DATA, "liens_%s.json" % c), encoding="utf-8"))) for c in DRONES)
    for cfg, L in LL.items():
        d = os.path.join(GZ, "models", DRONES[cfg]["model"])
        write(os.path.join(d, "model.sdf"), model_sdf(cfg, L, R)); write(os.path.join(d, "model.config"), model_config(cfg, L))
    for nom, cfgs in MONDES.items():
        write(os.path.join(GZ, "worlds", "sfika7_%s.sdf" % nom), world_sdf(nom, cfgs, LL))
        write(os.path.join(GZ, "config", "bridge_%s.yaml" % nom), bridge(cfgs, LL))
    write(os.path.join(GZ, "params", "sfika7.parm"), params(R, LL))
    # resume lu par le script de lancement et les tests
    env = ["# genere par scripts/03_generer_sdf.py : lu par launch/sfika7.sh"]
    for cfg, D in DRONES.items():
        u = cfg.upper()
        env += ["%s_MODEL=%s" % (u, D["model"]), "%s_INSTANCE=%d" % (u, D["instance"]), "%s_SYSID=%d" % (u, D["sysid"])]
    env += ["HOME_LAT=%s" % f(LIEU["lat"]), "HOME_LON=%s" % f(LIEU["lon"]), "HOME_ALT=%s" % f(LIEU["alt"])]
    write(os.path.join(GZ, "config", "drones.env"), "\n".join(env) + "\n")
    print("SDF_OK :", ", ".join(DRONES[c]["model"] for c in DRONES), "| mondes :", ", ".join(MONDES))


if __name__ == "__main__":
    main()
