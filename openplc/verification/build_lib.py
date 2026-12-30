import os, sys
from ldgen2 import project_xml
from design_lib import POUS, PROGRAM
OUT = sys.argv[1]
os.makedirs(OUT, exist_ok=True)
open(os.path.join(OUT, 'plc.xml'), 'w', encoding='utf-8').write(project_xml(POUS, PROGRAM))
open(os.path.join(OUT, 'beremiz.xml'), 'w', encoding='utf-8').write(
    "<?xml version='1.0' encoding='utf-8'?>\n<BeremizRoot xmlns:xsd=\"http://www.w3.org/2001/XMLSchema\" URI_location=\"LOCAL://\">\n  <TargetType/>\n</BeremizRoot>\n")
print('written', OUT)
