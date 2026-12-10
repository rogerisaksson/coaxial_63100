"""The suite's nodes as the robot's modes, its legs' among them, and its envelopes and buses' words.

    acts_nodes.NODES[':tibiofemoral']     # the modes a node's stiffness or gate moves

Split from `machine.texts.acts`, which says them again.
"""
#: The robot's modes by the suite's nodes: what a node's stiffness or gate moves; its head has none.
NODES = {':calcaneus': ('mode_foot_rock',), ':talocrural': ('mode_foot_rock',),
         ':tibiofemoral': ('mode_axial_compression', 'mode_limb_lift'),
         ':coxofemoral': ('mode_sagittal_shift', 'mode_lateral_shift', 'mode_stance_width', 'mode_pelvis_list',
                          'mode_pelvis_turn', 'mode_sagittal_drive'),
         ':l4-l5-lumbar': ('mode_pitch_attitude',), ':c7-t12-thoracic': ('mode_pitch_attitude',),
         ':glenohumeral': ('mode_arm_swing',), ':c1-c2-atlas': (), ':craniofacial': ()}
#: The robot's legs' nodes: a furniture's post-contact gain moves these.
LEGS = (':calcaneus', ':talocrural', ':tibiofemoral', ':coxofemoral')
#: The robot's centre of mass in its sagittal unit off where it stands, its ankles under its hips
#: (`figure.stand`, `seated.com`): over its heels' back edge, over its soles. Sat on a seat at the robot's
#: heels its hips are 0.27 m behind its ankles, its knees over its toes (its ankle 0.3 rad): at its heels'
#: edge its trunk is 40 deg forward, over its ankles 69 (its manifest's masses: legs 11.9 kg, pelvis 4.7,
#: trunk 14.6 kg 0.40 m up); the suite's eccentric hand-over, 0.68 rad, puts it at its heels' edge. An
#: envelope by its mode: its stage, where the robot's centre of mass goes.
ENVELOPES = {':eccentric-feathered-zero': 'descent', ':eccentric-damping': 'descent', ':eccentric-arc-glide': 'descent',
             ':momentum-preload': 'preload', ':concentric-drive': 'drive'}
#: A cross-fade onto these buses is the robot's soles taking it again: its ZMP engaged, no furniture's gain.
PLANTAR = (':plantar-bilateral',)
