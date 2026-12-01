#!/usr/bin/env python
# Wrapper around ESP-IDF's idf.py, required when invoking builds from
# Git Bash on Windows.
#
# Why this exists: Git Bash injects MSYSTEM into the environment of every
# native child process - the MSYS runtime re-adds it even after `unset`,
# so no shell-level trick can hide it. And idf.py's MSys/Mingw guard sits
# in an if/elif/else chain:
#
#     if 'MSYSTEM' in os.environ:  print_warning(...)   # and fall through
#     elif os.name == 'posix' ...: ...
#     else: main()                                      # <- never reached
#
# ...so with MSYSTEM present idf.py prints "continue at your own risk"
# and then silently exits 0 without building anything. Popping the var
# HERE - inside the python process itself - is the only reliable removal
# point: os.environ.pop changes what idf.py's own check sees.
import os
import runpy
import sys

os.environ.pop('MSYSTEM', None)

IDF_PATH = os.environ.get('IDF_PATH', '')
IDF_PY = os.path.join(IDF_PATH, 'tools', 'idf.py')
if not os.path.isfile(IDF_PY):
    sys.exit('idf_run: IDF_PATH not set or idf.py missing: %r' % IDF_PY)

# idf.py parses sys.argv with click; argv[0] is only used as the prog name.
sys.argv[0] = IDF_PY

# idf.py imports sibling modules (python_version_checker, idf_py_actions...)
# from its own directory. The interpreter only puts a script's dir on
# sys.path when the script is the entry point - runpy doesn't, so add it.
sys.path.insert(0, os.path.dirname(os.path.abspath(IDF_PY)))

runpy.run_path(IDF_PY, run_name='__main__')