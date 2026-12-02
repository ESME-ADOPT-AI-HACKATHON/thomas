#!/usr/bin/env python3
"""Génère models/g1_dex1.xml (MJCF) à partir de l'URDF officiel Unitree G1-D + Dex1-1.

Source : src/unitree_ros/robots/g1_d_description/g1_d_with_dex1_1.urdf (non modifié).
- Base roulante, roues, colonne de levage, inclinaison et rotation du buste : FIGÉS
  (articulations converties en 'fixed' aux valeurs ci-dessous).
- 2 bras 7 DDL : actionneurs en position (PD), limites de couple de l'URDF.
- 2 pinces Dex1-1 : 2 doigts couplés par une égalité -> 1 seul DDL, 1 actionneur
  en position dont la force max (forcerange) = force de serrage (5-120 N).
  Commande pince (left_gripper / right_gripper) : q = écart_entre_mors / 2,
  0 = fermée, 0.041 = ouverte (82 mm). Pour SERRER un objet : consigne -0.03,
  la force est alors limitée par actuator_forcerange (à régler 5-120 N par objet).
Relancer :  python3 models/build_g1_dex1.py
"""
import os
import shutil
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

WS = os.path.expanduser('~/tars_med_ws')
SRC_DIR = os.path.join(WS, 'src/unitree_ros/robots/g1_d_description')
SRC_URDF = os.path.join(SRC_DIR, 'g1_d_with_dex1_1.urdf')
OUT_DIR = os.path.join(WS, 'models')
OUT_XML = os.path.join(OUT_DIR, 'g1_dex1.xml')
OUT_MESH = os.path.join(OUT_DIR, 'meshes')

# ---- Valeurs des articulations figées (unités : m / rad) ----
LOCKED = {
    'LZ_mt_Joint': 0.0,      # colonne de levage, étage 1 [0, 0.21]
    'LZ_it_Joint': 0.0,      # colonne de levage, étage 2 [0, 0.21]
    'Yaw_Joint': 0.0,        # inclinaison avant du buste (axe y) [-0.04, 2.36]
    'torso_Joint': 0.0,      # rotation du buste (axe z)
}
LOCK_PREFIXES = ('Left_Wheel', 'Right_Wheel', 'Caster_')  # figées à 0

ARM_JOINTS = ['shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
              'wrist_roll', 'wrist_pitch', 'wrist_yaw']
# Gains PD (kp en N.m/rad, kv en N.m.s/rad)
ARM_KP = {'shoulder_pitch': 150, 'shoulder_roll': 150, 'shoulder_yaw': 100, 'elbow': 100,
          'wrist_roll': 40, 'wrist_pitch': 40, 'wrist_yaw': 40}
ARM_KV = {'shoulder_pitch': 6, 'shoulder_roll': 6, 'shoulder_yaw': 4, 'elbow': 4,
          'wrist_roll': 1.5, 'wrist_pitch': 1.5, 'wrist_yaw': 1.5}
GRIP_KP = 5000.0          # N/m
GRIP_KV = 60.0
GRIP_FORCE_MAX = 120.0    # N, borne haute Dex1-1 ; réglable à l'exécution (actuator_forcerange)
# Consigne "fermer" = -0.03 (au-delà de la butée) : sur un objet, l'erreur de position
# sature l'actionneur -> force de serrage = forcerange (pilotage en force de fait).
GRIP_CLOSE_CMD = -0.03


def fmt(v):
    return ' '.join('%.6g' % x for x in v)


def prepare_urdf():
    tree = ET.parse(SRC_URDF)
    r = tree.getroot()
    for j in r.findall('joint'):
        name = j.get('name')
        if name in LOCKED or name.startswith(LOCK_PREFIXES):
            val = LOCKED.get(name, 0.0)
            o = j.find('origin')
            xyz = np.array([float(x) for x in o.get('xyz', '0 0 0').split()])
            axis = np.array([float(x) for x in j.find('axis').get('xyz').split()])
            if j.get('type') == 'prismatic':
                o.set('xyz', fmt(xyz + val * axis))
            elif val != 0.0:
                raise NotImplementedError('figer une rotation non nulle : %s' % name)
            j.set('type', 'fixed')
            for tag in ('axis', 'limit', 'dynamics'):
                e = j.find(tag)
                if e is not None:
                    j.remove(e)
    # nomme visuels / collisions pour les retrouver dans le MJCF
    for l in r.findall('link'):
        for k, v in enumerate(l.findall('visual')):
            v.set('name', 'v_%s_%d' % (l.get('name'), k))
        for k, c in enumerate(l.findall('collision')):
            c.set('name', 'c_%s_%d' % (l.get('name'), k))
    mj = r.find('mujoco')
    comp = mj.find('compiler')
    comp.set('meshdir', os.path.join(SRC_DIR, 'meshes'))
    comp.set('discardvisual', 'false')
    comp.set('fusestatic', 'false')
    comp.set('balanceinertia', 'true')
    comp.set('strippath', 'true')
    return ET.tostring(r, encoding='unicode')


def urdf_to_mjcf(urdf_txt):
    m = mujoco.MjModel.from_xml_string(urdf_txt)
    with tempfile.NamedTemporaryFile('w', suffix='.xml', delete=False) as f:
        tmp = f.name
    mujoco.mj_saveLastXML(tmp, m)
    root = ET.parse(tmp).getroot()
    os.remove(tmp)
    return m, root


def min_z_world(m):
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    zmin = np.inf
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[g]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[a:a + n] @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        zmin = min(zmin, v[:, 2].min())
    return zmin


# ---- Collision des doigts Dex1-1 ----
# Le maillage d'un doigt est en "L" (chariot + mors) : son enveloppe convexe (utilisée
# par MuJoCo pour les contacts) remplirait l'espace entre les mors. On le remplace par
# une boîte sur le mors, mesurée sur Dex1_finger_link_1.STL (repère doigt) :
# mors x[0.014, 0.080], y[-0.040, -0.0249] (face interne), z[-0.0252, 0.0038].
# Doigt 2 = symétrique (y et z opposés). Face interne en y=-0.0249 -> à q=0 les deux
# faces se touchent (y=0 du repère base) : écart entre mors = 2*q (0 à 82 mm).
PAD = {1: dict(pos='0.047 -0.03245 -0.0107', size='0.033 0.00755 0.0145'),
       2: dict(pos='0.047 0.03245 0.0107', size='0.033 0.00755 0.0145')}
# Point outil (TCP) = centre des mors, dans le repère dex1_base_link
TCP_POS = '0.110 0 0'


def build():
    urdf_txt = prepare_urdf()
    m0, root = urdf_to_mjcf(urdf_txt)
    z_off = -min_z_world(m0)

    # --- compiler / options / défauts
    comp = root.find('compiler')
    comp.attrib = {'angle': 'radian', 'meshdir': 'meshes', 'autolimits': 'true'}
    root.set('model', 'g1_dex1')
    opt = ET.Element('option', timestep='0.002', integrator='implicitfast',
                     cone='elliptic', impratio='10')
    root.insert(1, opt)
    default = root.find('default')
    if default is None:
        default = ET.Element('default')
        root.insert(2, default)
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'visual'}), 'geom',
                  contype='0', conaffinity='0', group='2', density='0')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'collision'}), 'geom',
                  group='3', rgba='0.8 0.3 0.3 0.4')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'finger_pad'}), 'geom',
                  group='3', friction='1.5 0.02 0.002', condim='4', solref='0.004 1',
                  rgba='0.3 0.3 0.8 0.4')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'arm'}), 'joint',
                  damping='0.5', armature='0.01', frictionloss='0.2')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'wrist'}), 'joint',
                  damping='0.2', armature='0.01', frictionloss='0.1')
    ET.SubElement(ET.SubElement(default, 'default', {'class': 'finger'}), 'joint',
                  damping='2', armature='0.005', frictionloss='0.5')

    # --- assets : chemins relatifs + textures sol
    asset = root.find('asset')
    used = set()
    for mesh in asset.findall('mesh'):
        f = os.path.basename(mesh.get('file'))
        mesh.set('file', f)
        used.add(f)
    ET.SubElement(asset, 'texture', type='skybox', builtin='gradient', rgb1='0.3 0.5 0.7',
                  rgb2='0 0 0', width='512', height='3072')
    ET.SubElement(asset, 'texture', type='2d', name='groundplane', builtin='checker', mark='edge',
                  rgb1='0.2 0.3 0.4', rgb2='0.1 0.2 0.3', markrgb='0.8 0.8 0.8',
                  width='300', height='300')
    ET.SubElement(asset, 'material', name='groundplane', texture='groundplane',
                  texuniform='true', texrepeat='5 5', reflectance='0.2')

    # --- géométries du robot : classe visuel / collision, mors des doigts en boîtes
    wb = root.find('worldbody')
    for body in wb.iter('body'):
        for g in list(body.findall('geom')):
            n = g.get('name', '')
            for a in ('contype', 'conaffinity', 'group', 'density'):
                g.attrib.pop(a, None)
            if n.startswith('v_'):
                g.set('class', 'visual')
            elif n.startswith('c_') and 'dex1_finger_link' in n:
                k = int(n.split('_finger_link_')[1][0])
                body.remove(g)
                body.append(ET.Element('geom', {'name': n.replace('c_', 'pad_', 1), 'type': 'box',
                                                'class': 'finger_pad', **PAD[k]}))
            elif n.startswith('c_'):
                g.set('class', 'collision')
                g.attrib.pop('rgba', None)

    # --- worldbody : sol, lumière, caméras, robot surélevé
    robot_root = wb.find('body')
    robot_root.set('pos', fmt([0, 0, z_off]))
    wb.insert(0, ET.Element('light', pos='0 0 3.5', dir='0 0 -1', directional='true'))
    wb.insert(1, ET.Element('geom', name='floor', size='0 0 0.05', type='plane',
                            material='groundplane', contype='1', conaffinity='1'))
    wb.insert(2, ET.Element('camera', name='front', pos='2.2 0 1.3',
                            xyaxes='0 1 0 -0.42 0 0.91', fovy='45'))
    wb.insert(3, ET.Element('camera', name='side', pos='0.6 -2.2 1.2',
                            xyaxes='1 0 0 0 0.35 0.94', fovy='45'))

    # --- classes de joints + sites TCP
    for b in root.iter('body'):
        bn = b.get('name', '')
        # compensation de gravité des bras/pinces (comme le contrôleur du robot réel) :
        # sans elle, le PD seul laisse le bras s'affaisser de ~2-3 cm
        if any(k in bn for k in ('shoulder', 'elbow', 'wrist', 'dex1')):
            b.set('gravcomp', '1')
        for j in b.findall('joint'):
            jn = j.get('name')
            if 'dex1_finger' in jn:
                j.set('class', 'finger')
            elif 'wrist' in jn:
                j.set('class', 'wrist')
            elif any(k in jn for k in ARM_JOINTS):
                j.set('class', 'arm')
            for a in ('damping', 'armature', 'frictionloss'):
                j.attrib.pop(a, None)
        for s in ('left', 'right'):
            if bn == '%s_dex1_base_link' % s:
                ET.SubElement(b, 'site', name='%s_tcp' % s, pos=TCP_POS, size='0.008',
                              rgba='1 0.8 0 1', group='4')

    # --- exclusions de contact (voisins non directs qui se touchent au repos)
    contact = ET.SubElement(root, 'contact')
    for s in ('left', 'right'):
        ET.SubElement(contact, 'exclude', body1='torso_link', body2='%s_shoulder_roll_link' % s)
        ET.SubElement(contact, 'exclude', body1='%s_wrist_yaw_link' % s, body2='%s_dex1_finger_link_1' % s)
        ET.SubElement(contact, 'exclude', body1='%s_wrist_yaw_link' % s, body2='%s_dex1_finger_link_2' % s)
        ET.SubElement(contact, 'exclude', body1='%s_wrist_pitch_link' % s, body2='%s_dex1_base_link' % s)

    # --- pince 1 DDL : doigt 2 = doigt 1
    eq = ET.SubElement(root, 'equality')
    for s in ('left', 'right'):
        ET.SubElement(eq, 'joint', name='%s_gripper_coupling' % s,
                      joint1='%s_dex1_finger_joint_2' % s, joint2='%s_dex1_finger_joint_1' % s,
                      polycoef='0 1 0 0 0', solref='0.005 1')

    # --- actionneurs
    act = ET.SubElement(root, 'actuator')
    lim = {j.get('name'): j for j in root.iter('joint')}
    for s in ('left', 'right'):
        for k in ARM_JOINTS:
            jn = '%s_%s_joint' % (s, k)
            jid = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_JOINT, jn)
            lo, hi = m0.jnt_range[jid]
            eff = 5.0 if k in ('wrist_pitch', 'wrist_yaw') else 25.0
            ET.SubElement(act, 'position', name='%s_%s' % (s, k), joint=jn,
                          kp=str(ARM_KP[k]), kv=str(ARM_KV[k]),
                          ctrlrange=fmt([lo, hi]), forcerange=fmt([-eff, eff]))
        jn = '%s_dex1_finger_joint_1' % s
        jid = mujoco.mj_name2id(m0, mujoco.mjtObj.mjOBJ_JOINT, jn)
        lo, hi = m0.jnt_range[jid]
        ET.SubElement(act, 'position', name='%s_gripper' % s, joint=jn,
                      kp=str(GRIP_KP), kv=str(GRIP_KV), ctrlrange=fmt([GRIP_CLOSE_CMD, hi]),
                      forcerange=fmt([-GRIP_FORCE_MAX, GRIP_FORCE_MAX]))

    # --- copie des maillages utilisés
    os.makedirs(OUT_MESH, exist_ok=True)
    for f in sorted(used):
        shutil.copy2(os.path.join(SRC_DIR, 'meshes', f), os.path.join(OUT_MESH, f))

    ET.indent(root, space='  ')
    header = ('<!-- GÉNÉRÉ par models/build_g1_dex1.py depuis\n'
              '     src/unitree_ros/robots/g1_d_description/g1_d_with_dex1_1.urdf.\n'
              '     Ne pas éditer à la main : modifier le script et le relancer. -->\n')
    with open(OUT_XML, 'w') as f:
        f.write(header + ET.tostring(root, encoding='unicode') + '\n')
    print('écrit', OUT_XML, '| maillages copiés :', len(used), '| robot surélevé de %.4f m' % z_off)


if __name__ == '__main__':
    build()
