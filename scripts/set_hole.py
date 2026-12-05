#!/usr/bin/env python3
"""Old name of set_target.py (the target used to be called the hole). Same
arguments:

    python3 ~/mini_golf/scripts/set_hole.py [--once]
"""
import _paths  # noqa: F401  (makes mini_golf importable)

from set_target import main

if __name__ == '__main__':
    main()
