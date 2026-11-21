from build123d import Color, Compound
import bracket_options
b = bracket_options.build("A")
b.label, b.color = "option_A", Color("DarkOrange")
assembly = Compound(children=[b])
assembly.label = "bracket_option_A"
