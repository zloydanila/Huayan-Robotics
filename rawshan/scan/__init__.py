"""Scanning a surface from the arm: grid planning, capture, stitching, heightmap, relocalisation.

Today everything here assumes a surface close to a plane (a wall). When curved parts (car panels)
come, the plane-specific pieces (scan_region grid, heightmap, patch_merge, seam_adjust) get a
sibling, the generic ones (capture, pose graph, relocalize) are shared.
"""
