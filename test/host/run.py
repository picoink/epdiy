#!/usr/bin/env python3
"""Run the production LCD pipeline/LUT/queues with pthread workers and a fake LCD."""
from pathlib import Path
import os, subprocess, tempfile
here=Path(__file__).resolve().parent
src=here.parents[1]/'src'
with tempfile.TemporaryDirectory(prefix='epd-pipeline-') as tmp:
    for target in ([], ['-DCONFIG_IDF_TARGET_ESP32S31=1']):
        exe=Path(tmp)/'line-layout'
        subprocess.run([os.environ.get('CC','cc'),'-std=c11','-O2','-fsanitize=undefined',
            '-fno-sanitize-recover=all','-Wall','-Wextra',*target,'-I'+str(src),
            str(here/'line_layout.c'),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True,timeout=10)
    # Host reference for the Xtensa assembly functions. Compile independently
    # of the emulated target so that the S3 test can use its vector oracle.
    vectors=Path(tmp)/'vectors.o'
    subprocess.run([os.environ.get('CC','cc'),'-std=gnu11','-O2','-fsanitize=undefined',
        '-fno-sanitize-recover=all','-I'+str(here/'stubs'),'-I'+str(src),
        '-c',str(src/'output_common/riscv_ve.c'),'-o',str(vectors)],check=True)
    for full, psram, direct in ((0,0,0),(0,1,0),(1,0,0),(1,1,0),(1,1,1),(1,1,2)):
        exe=Path(tmp)/'pipeline'
        subprocess.run([os.environ.get('CC','cc'),'-std=gnu11','-O2','-pthread','-g','-fsanitize=undefined','-fno-sanitize-recover=all',
            '-Wall','-Wextra','-Wno-unknown-attributes','-Wno-unused-parameter',f'-DEPD_LINE_QUEUE_PSRAM={psram}',f'-DEPD_LCD_FULL_PHASE={full}',
            *(['-DEPD_S3_PHASE_DMA=1','-DCONFIG_IDF_TARGET_ESP32S3=1'] if direct==1 else ['-DEPD_S31_PRODUCER_PHASE_DMA=1'] if direct==2 else []),
            *(['-DFREEINK_E0470_PICKER=1'] if direct==2 else []),
            '-I'+str(here/'stubs'),'-I'+str(src),str(here/'pipeline.c'),
            *(str(src/p) for p in ('output_lcd/render_lcd.c','output_common/render_context.c','output_common/line_queue.c','output_common/lut.c','epd_metrics.c')),
            str(vectors),'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True,timeout=30)
