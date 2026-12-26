"""MuJoCo alone, a scene's first steps: one set of bits on every machine (test_platform)."""
import hashlib

import numpy as np

from platform_laid import STEPS

#: A leg of the scene: a thigh, a shank and a foot on limited hinges, the sole a box laid on the floor.
LEG = ('<body name="thigh{k}" pos="0 {y} -0.15">'
       '<joint name="hip{k}" axis="0 1 0" range="-60 60" frictionloss="0.2" stiffness="2"/>'
       '<geom type="capsule" size="0.04" fromto="0 0 0 0.02 0 -0.2" mass="2"/>'
       '<body name="shank{k}" pos="0.02 0 -0.2">'
       '<joint name="knee{k}" axis="0 1 0" range="0 120"/>'
       '<geom type="cylinder" size="0.03 0.1" pos="0 0 -0.1" mass="1"/>'
       '<body name="foot{k}" pos="0 0 -0.2">'
       '<joint name="ankle{k}" axis="1 0 0" range="-30 30" frictionloss="0.1"/>'
       '<geom type="box" size="0.09 0.04 0.0125" pos="0.03 0 -0.0375" condim="4" mass="0.5"/>'
       '</body></body></body>')
#: A scene of the robot's world's kinds, fixed here: its options (the implicit-fast integrator, Newton's solver, an
#: elliptic cone at impratio 10), a free trunk on two legs of limited hinges with armature, damping, friction loss
#: and a spring, a tendon across the hips, motors, and a plane, boxes, capsules, cylinders and a sphere touching at
#: condim 3 and 4 - the soles and the ball laid on the floor to the last bit, as the robot's soles are laid, where a
#: product fused into a sum decides a contact.
SCENE = ('<mujoco><option timestep="0.001" integrator="implicitfast" solver="Newton" iterations="100" cone="elliptic" '
         'impratio="10"/>'
         '<default><geom condim="3" friction="1 0.005 0.0001"/>'
         '<joint type="hinge" limited="true" armature="0.01" damping="0.5"/></default>'
         '<worldbody><geom type="plane" size="0 0 1"/>'
         '<body name="trunk" pos="0 0 0.6"><freejoint/><geom type="box" size="0.1 0.06 0.15" mass="6"/>'
         + LEG.format(k=0, y='0.05') + LEG.format(k=1, y='-0.05') + '</body>'
         '<body name="ball" pos="0.4 0 0.05"><freejoint/><geom type="sphere" size="0.05" mass="0.2"/></body>'
         '</worldbody>'
         '<tendon><fixed name="hips"><joint joint="hip0" coef="1"/><joint joint="hip1" coef="-1"/></fixed></tendon>'
         '<actuator><motor joint="hip0"/><motor joint="knee0"/><motor joint="ankle0"/><motor joint="hip1"/>'
         '<motor joint="knee1"/><motor joint="ankle1"/><motor tendon="hips"/></actuator></mujoco>')
#: The scene's motors' torques over its steps, each exact in binary; and the steps taken.
CTRL, TAKEN = (0.5, -0.25, 0.125, -0.5, 0.25, -0.125, 0.0625), 30


def test_mujoco_alone_steps_alike(report):
    """MuJoCo alone, no law between its steps: SCENE, a fixed one of the robot's world's kinds, its soles and a ball laid on
    the floor to the last bit, and every step's state, acceleration and contacts held to the digest every machine has. A
    library that fuses products into sums made 4 sole contacts of a lay the others make none of (`tools.setup.physics`)."""
    from machine import libm_bound
    mj = libm_bound.mujoco()
    m = mj.MjModel.from_xml_string(SCENE)
    d = mj.MjData(m)
    d.ctrl[:] = CTRL
    h, contacts = hashlib.blake2b(digest_size=8), []
    for _ in range(TAKEN):
        mj.mj_step(m, d)
        h.update(np.concatenate((d.qpos, d.qvel, d.qacc)).tobytes())
        contacts.append(d.ncon)
    report.check("MuJoCo alone: a scene's %d steps, the digest every machine has" % TAKEN, h.hexdigest() == STEPS,
                 '%s, laid %s; contacts %d to %d' % (h.hexdigest(), STEPS, min(contacts), max(contacts)))
