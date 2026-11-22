"""Render helper: the owner's reference mesh for the D405 wrap (research/d405_mount), as it comes."""
from build123d import Color, Compound, import_stl

ref = import_stl("research/d405_mount/rebotD405_camera.001.stl")
ref.label, ref.color = "d405_wrap_reference", Color("SteelBlue")
assembly = Compound(children=[ref])
assembly.label = "d405_wrap_reference_mesh"
