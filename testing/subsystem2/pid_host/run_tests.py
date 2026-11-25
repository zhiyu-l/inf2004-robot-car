#!/usr/bin/env python3
from pathlib import Path
import shutil, subprocess, tempfile
here=Path(__file__).resolve().parent
root=here.parents[2]
src=root/'app_program/subsystem2'
with tempfile.TemporaryDirectory() as tmp:
    tmp=Path(tmp)
    shutil.copy2(src/'motion_control.c',tmp/'motion_control.c')
    exe=tmp/'test_motion_pid'
    subprocess.run(['gcc','-std=c99','-Wall','-Wextra','-Werror',
        '-fsanitize=undefined','-fno-sanitize-recover=all',
        '-I'+str(here/'include'),'-I'+str(src),str(tmp/'motion_control.c'),
        str(here/'test_motion_pid.c'),'-lm','-o',str(exe)],check=True)
    subprocess.run([str(exe)],check=True)
