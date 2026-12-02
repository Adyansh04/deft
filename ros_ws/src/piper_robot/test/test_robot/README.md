# Test robot

Not a real robot: the second robot the core is checked against, so nothing in it can assume the
Piper. Seven joints named unlike the Piper's (two of them continuous, as on a Kinova Gen3), a
gripper driven by one revolute joint whose opening shrinks non-linearly as it closes (as a
Robotiq 2F-85), its profile, SRDF and controllers. Mock only: used by `piper_robot`'s tests.
