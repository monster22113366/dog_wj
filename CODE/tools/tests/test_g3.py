#!/usr/bin/env python3
"""Production G3 host fixtures, independent of connected hardware."""
from pathlib import Path
import subprocess
import sys
import tempfile

from test_g2 import compile_run, ROOT, TESTS, O01

def main():
    with tempfile.TemporaryDirectory() as work:
        out=Path(work)
        u=ROOT/'USER'
        stubs=TESTS/'g3_stubs'
        bmi=u/'BSP/bmi088'
        sbus=u/'Component/sbus'
        uart=u/'BSP/sbus_uart'
        remote=u/'APP/remote'
        dwt=u/'BSP/dwt'
        compile_run(out/'bmi',[TESTS/'g3_bmi088.c',bmi/'bmi088.c'],[stubs,bmi,dwt])
        compile_run(out/'sbus',[TESTS/'g3_sbus.c',uart/'sbus_uart.c',sbus/'sbus.c'],
                    [stubs,uart,sbus,remote])
        motor,im,pd,periodic=(u/p for p in ('APP/motor','Component/im6014','Component/pd','Component/periodic'))
        compile_run(out/'app',[TESTS/'g3_motor_app.c',
                                im/'im6014.c',pd/'pd.c',periodic/'app_periodic.c'],
                    [stubs,motor,im,pd,periodic,dwt,u/'Tests/g2',u/'Component/transport'])
        attitude,eskf=(u/p for p in ('APP/attitude','Component/eskf'))
        compile_run(out/'init',[TESTS/'r_app_init.c'],
                    [stubs,u/'APP',u/'APP/thread',u/'APP/observer',motor,attitude,remote,im,eskf,
                     bmi,uart,sbus,dwt,u/'BSP/rs485',u/'BSP/rtthread',
                     u/'Component/transport',u/'Component/telemetry'])
        compile_run(out/'attitude',[TESTS/'g3_attitude_app.c',eskf/'eskf.c'],
                    [stubs,attitude,eskf,motor,im,bmi,dwt,u/'Component/transport'],
                    defines=('-ffunction-sections','-Wl,--gc-sections'))
        core=u/"Component/control_core"
        compile_run(out/"system",[TESTS/"hw_r01_motor.c",im/"im6014.c",periodic/"app_periodic.c",u/"APP/control/app_control.c",*sorted((core/"src").rglob("*.c"))],
                    [stubs,motor,im,periodic,dwt,u/"Tests/g2",u/"Component/transport",attitude,eskf,remote,bmi,sbus,uart,u/"APP/control",core/"include"])
        generated=out/'telemetry'
        subprocess.run([sys.executable,'-B',O01/'generate.py','--out',generated],check=True)
        telemetry=u/'Component/telemetry'
        compile_run(out/'time',[TESTS/'g3_time.c'],[telemetry,generated,dwt],
                    defines=('-D_sdata=g3_data_start','-D_edata=g3_data_end',
                             '-ffunction-sections','-Wl,--gc-sections'))

if __name__=='__main__':
    main()
