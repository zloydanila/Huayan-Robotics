"""The jobs the robot does, picked on the website: plaster (walls), milling, paint (car parts).

Each process is its own package (rawshan/processes/<name>/, a Process subclass in process.py) and never
imports another one. base.py says what a process is to the station; registry.py lists them.
"""
