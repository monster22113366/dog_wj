from run import *
import os
api=B/'api'
with (E/'api.log').open('w') as log:
 for cmd in [['cmake','-S',A/'arm/evidence/api-src','-B',api,'-G','Ninja','-DCOMPONENT='+str(P('USER/Component').resolve())],['cmake','--build',api],['ctest','--test-dir',api,'--output-on-failure']]:
  sp.run(cmd,check=True,stdout=log,stderr=sp.STDOUT)
fixture='o01_wire_control_corrected.c'
shutil.copy2(A/'arm/evidence'/fixture,E/fixture)
source=P('tools/tests/r2_o01.py')
code=source.read_text().replace('G01_A_R2','G02_BATCH01_A_R1').replace('build/r2-o01','build/g02r1/o01')
exec(compile(code,str(source),'exec'),{'__file__':str(source)})
