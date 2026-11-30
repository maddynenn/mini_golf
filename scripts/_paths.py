"""Make the mini_golf package (in src/) importable. Every script imports this first.

Python puts a script's own folder on sys.path, so `import _paths` works from
any working directory.
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'src'))
