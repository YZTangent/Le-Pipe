"""Render helper: clean view of the arm, home pose, jaws fully open."""
from views.clean_view import build

assembly = build("home", jaws_open=True)
