"""deft's shared Isaac Lab helpers; each robot's tasks live in its folder (<robot>_lab).

A robot's tasks register through ``--external_callback <robot>_lab.register`` with ``/deft/lab``
and the robot's folder on ``PYTHONPATH`` (e.g. ``piper_lab`` on robot/piper). Python because
Isaac Lab is Python.
"""
