#!/usr/bin/env python3
from pathlib import Path
import shutil, subprocess, tempfile
here=Path(__file__).resolve().parent
root=here.parents[2]
src=root/'app_program/subsystem2'
with tempfile.TemporaryDirectory() as tmp:
    tmp=Path(tmp)
    shutil.copy2(src/'motion_control.c',tmp/'motion_control.c')
    for mode,test in [(0,'test_motion_legacy.c'),(1,'test_motion_pid.c')]:
        exe=tmp/('test_'+str(mode))
        subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
            '-fsanitize=undefined','-fno-sanitize-recover=all',
            '-DS2_PID_ENABLED='+str(mode),
            '-I'+str(here/'include'),'-I'+str(src),str(tmp/'motion_control.c'),
            str(here/test),'-lm','-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
