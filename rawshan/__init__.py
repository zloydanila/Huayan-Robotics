"""Rawshan: software of the finishing robot (Elfin arm + Ferret camera).

Layers -- each one imports only the layers ABOVE it in this list, never below:
    core       paths, plane fit, small math -- no hardware, no process
    hw         camera, arm, tool changer -- knows nothing about the job
    calib      calibration of camera and arm (hand-eye, colour intrinsics, wall axes)
    scan       capture a surface from the arm and stitch it, its heightmap (today: surfaces close to a plane)
    motion     moving the arm safely: standoff, look-ahead guard, route check through IK, known-free space
    processes  the jobs: plaster (walls), milling, paint (car parts) -- never import each other;
               processes/base.py = what a process is to the station, processes/registry.py = the list
    station    the robot service the panel talks to: owns the hardware, runs the process picked on the website

apps/ (web panel) sits on top of all of it; experiments/ are bench programs that may import
anything here, but nothing here ever imports them. tests/test_layers.py checks these rules.
"""
