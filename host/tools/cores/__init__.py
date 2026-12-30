"""Host-built C cores: the gcc build and the ctypes harnesses that drive them."""

#: The environment's variable the robot's build is named by (`machine.body.mechatronics` reads it): a tool that writes
#: checked-in rows lets go of it before the body is read, the rows being the stock build's.
ROBOT_VAR = 'COAXIAL_ROBOT'
#: The robot's build with hands that grip, by its file's name (machine/humanoids).
HANDED = 'gynoid_mesomorph_medium_hands'


def written(path, text):
    """`text` written as a laid file is: UTF-8, its lines ended LF."""
    with open(path, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
