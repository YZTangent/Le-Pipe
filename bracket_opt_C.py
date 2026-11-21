from build123d import Color, Compound
import bracket_options
b = bracket_options.build("C")
b.label, b.color = "option_C", Color("DarkOrange")
assembly = Compound(children=[b])
assembly.label = "bracket_option_C"
