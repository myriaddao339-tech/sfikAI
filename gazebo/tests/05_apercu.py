#!/usr/bin/env python3
"""Apercu du modele (dans le conteneur, aucune simulation lancee) : rend le drone pose au sol sous 3 angles.

Sert a comparer l'aspect avec les captures du modele 3D (v0.9/vues). Images : tests/resultats/apercu_<drone>_<vue>.png

  python3 /workspace/tests/05_apercu.py [reco|olpha]
"""
import math
import os
import subprocess
import sys
import time

import numpy as np

from outils import RES, ROOT

cfg = sys.argv[1] if len(sys.argv) > 1 else "reco"
model = "sfika7_" + cfg
os.makedirs(RES, exist_ok=True)
CIBLE = (0.0, 0.0, 0.09)
VUES = dict(iso_avant_droit=(0.55, -0.50, 0.42), cote_droit=(0.0, -0.75, 0.10), dessous_avant=(0.50, -0.25, 0.02))


def cam(nom, p):
    dx, dy, dz = CIBLE[0] - p[0], CIBLE[1] - p[1], CIBLE[2] - p[2]
    yaw = math.atan2(dy, dx); pitch = -math.atan2(dz, math.hypot(dx, dy))
    return """
    <model name="vue_%s"><static>true</static><pose>%f %f %f 0 %f %f</pose><link name="link">
      <sensor name="cam" type="camera"><topic>apercu/%s</topic><update_rate>2</update_rate><always_on>1</always_on>
        <camera><horizontal_fov>0.75</horizontal_fov><image><width>1280</width><height>960</height><format>R8G8B8</format></image>
        <clip><near>0.05</near><far>100</far></clip></camera></sensor></link></model>""" % (nom, p[0], p[1], p[2], pitch, yaw, nom)


world = """<?xml version="1.0"?><sdf version="1.9"><world name="apercu">
  <physics name="1ms" type="ignore"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.93 0.94 0.96 1</background><shadows>false</shadows></scene>
  <light type="directional" name="soleil"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.5 0.4 -0.8</direction></light>
  <light type="directional" name="appoint"><cast_shadows>false</cast_shadows><pose>0 0 10 0 0 0</pose>
    <diffuse>0.4 0.4 0.4 1</diffuse><specular>0 0 0 1</specular><direction>0.3 0.6 0.3</direction></light>
  <model name="sol"><static>true</static><link name="link">
    <collision name="c"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry></collision>
    <visual name="v"><geometry><plane><normal>0 0 1</normal><size>50 50</size></plane></geometry>
      <material><ambient>0.85 0.86 0.88 1</ambient><diffuse>0.85 0.86 0.88 1</diffuse><specular>0 0 0 1</specular></material></visual></link></model>
  <include><uri>model://%s</uri><name>%s</name><pose>0 0 0.087 0 0 0</pose></include>%s
</world></sdf>""" % (model, model, "".join(cam(n, p) for n, p in VUES.items()))
open("/tmp/apercu.sdf", "w").write(world)

env = dict(os.environ)
env["GZ_SIM_RESOURCE_PATH"] = "%s/models:%s" % (ROOT, env.get("GZ_SIM_RESOURCE_PATH", ""))
env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = "/opt/ardupilot_gazebo/build:" + env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
subprocess.run("pkill -f 'gz sim'; sleep 1", shell=True)
proc = subprocess.Popen("cd /tmp && exec gz sim -s -r /tmp/apercu.sdf > /tmp/apercu.log 2>&1", shell=True, env=env)

from gz.transport13 import Node
from gz.msgs10.double_pb2 import Double
from gz.msgs10.image_pb2 import Image

node = Node(); images = {}


def mk(nom):
    def cb(msg):
        images[nom] = (msg.width, msg.height, bytes(msg.data))
    return cb


for n in VUES:
    node.subscribe(Image, "/apercu/" + n, mk(n))
pub = node.advertise("/model/%s/joint/cam_tilt_joint/0/cmd_pos" % model, Double)
t = time.time()
while time.time() - t < 45:
    m = Double(); m.data = math.radians(30.0); pub.publish(m)      # tete a 30 deg, comme sur les captures du modele 3D
    time.sleep(0.5)
    if len(images) == len(VUES) and time.time() - t > 20:
        break
proc.terminate(); subprocess.run("pkill -f 'gz sim'", shell=True)

import cv2
for n, (w, h, data) in images.items():
    im = np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)[:, :, ::-1]
    p = os.path.join(RES, "apercu_%s_%s.png" % (cfg, n)); cv2.imwrite(p, im); print("ecrit", p)
print("APERCU_OK" if len(images) == len(VUES) else "APERCU_ECHEC")
