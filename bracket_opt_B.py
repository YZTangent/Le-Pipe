from build123d import Color, Compound
import bracket_options
b = bracket_options.build("B")
b.label, b.color = "option_B", Color("DarkOrange")
assembly = Compound(children=[b])
assembly.label = "bracket_option_B"
