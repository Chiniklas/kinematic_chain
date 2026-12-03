#!/usr/bin/env python3
"""Visualize the extracted upperbody MJCF directly; no asset conversion."""
import os
from pathlib import Path
import sys
if '--render' in sys.argv:
    os.environ.setdefault('MUJOCO_GL','egl')
os.environ.setdefault('MPLCONFIGDIR','/tmp/kinematic-chain-matplotlib')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/analysis'))
from tiangong_models import main
if __name__=='__main__':main('upperbody')
