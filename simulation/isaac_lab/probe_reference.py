"""Probe-aligned demonstrator for the probe contact-and-return task."""
import math
from return_reference import reference as return_reference

def reference(e,approach_speed=.08,push_speed=.035):
    action=return_reference(e,approach_speed,push_speed)
    # Align the exported probe axis with body forward (joint target -22.5 deg).
    action[:,4]=-math.pi/4
    return action
