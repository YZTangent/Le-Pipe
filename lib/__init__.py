"""Extend package search path so project lib/ and shared FluentCAD lib/ coexist."""

import pkgutil

__path__ = pkgutil.extend_path(__path__, __name__)
