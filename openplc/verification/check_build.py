# -*- coding: utf-8 -*-
"""Headless compile check with the classic OpenPLC Editor's own toolchain.
usage: python check_build.py <editor_dir> <project_dir> <out_dir>
Step 1: PLCControler.GenerateProgram (PLCGenerator, LD -> ST)
Step 2: matiec iec2c (ST -> C)
"""
import os, sys, subprocess
editor, project, out = [os.path.abspath(a) for a in sys.argv[1:4]]
sys.path.insert(0, editor)
os.chdir(editor)
import gettext, __builtin__
__builtin__.__dict__['_'] = lambda s: s
import wx
app = wx.App(False)
import controls
from PLCControler import PLCControler

if not os.path.isdir(out):
    os.makedirs(out)
ctrl = PLCControler()
err = ctrl.OpenXMLFile(os.path.join(project, 'plc.xml'))
print('OPEN: %s' % (err or 'ok'))
st_path = os.path.join(out, 'generated_plc.st')
_prog, errors, warnings = ctrl.GenerateProgram(st_path)
for w in warnings:
    print('GEN WARNING: %s' % w)
for e in errors:
    print('GEN ERROR: %s' % e)
if errors:
    sys.exit(2)
print('GEN: ok -> %s' % st_path)

base = os.path.dirname(editor)
iec2c = os.path.join(base, 'matiec', 'iec2c.exe')
lib = os.path.join(base, 'matiec', 'lib')
cmd = [iec2c, '-f', '-l', '-p', '-I', lib, '-T', out, st_path]
p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
o, e = p.communicate()
print('IEC2C exit=%d' % p.returncode)
if o.strip():
    print(o.strip())
if e.strip():
    print(e.strip())
sys.exit(p.returncode)
