#!/usr/bin/env python3
"""Manipulate Mecha1 with an angle slider and draggable joints; AB stays fixed."""
from pathlib import Path
import argparse
import os
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/analysis'))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--check',action='store_true',help='check loop closure and manipulation without opening a window')
    modes.add_argument('--render',action='store_true',help='save PNG, GIF and a standalone interactive HTML viewer')
    modes.add_argument('--html',action='store_true',help='save a standalone interactive HTML viewer')
    parser.add_argument('--definition',type=Path,default=ROOT/'designs/mechanism_1/mechanism.yaml')
    parser.add_argument('--output-dir',type=Path,default=ROOT/'designs/mechanism_1/analysis')
    parser.add_argument('--min-angle',type=float,default=-90.)
    parser.add_argument('--max-angle',type=float,default=90.)
    parser.add_argument('--step',type=float,default=.25)
    parser.add_argument('--browser',action='store_true',help='use the standalone browser manipulator')
    parser.add_argument('--smoke-seconds',type=float,default=0.)
    args=parser.parse_args()
    if args.min_angle>=0 or args.max_angle<=0 or args.step<=0:parser.error('angles must straddle zero and step must be positive')
    if args.check or args.render or args.html:os.environ.setdefault('MPLBACKEND','Agg')
    os.environ.setdefault('MPLCONFIGDIR','/tmp/kinematic-chain-matplotlib')
    import numpy as np
    import matplotlib.pyplot as plt
    import yaml
    from mechanism1_viewer import Mechanism1Viewer
    from mechanism_schema import load_abstraction
    document=load_abstraction(args.definition)
    viewer=Mechanism1Viewer(document,args.min_angle,args.max_angle,args.step)
    if args.check:
        viewer.slider.set_val(float(viewer.q[0]));assert viewer.index==0
        viewer.drag_to('h',viewer.points[-1,7]);assert viewer.index==len(viewer.q)-1
        viewer.reset();assert viewer.index==viewer.zero
        viewer.toggle();assert viewer.running
        viewer._tick();viewer.pause();assert viewer.index!=viewer.zero
        np.testing.assert_allclose(viewer.points[:,:2],np.broadcast_to(viewer.points[0,:2],viewer.points[:,:2].shape),atol=1e-10)
        print(yaml.safe_dump(viewer.report,sort_keys=False));plt.close(viewer.figure);return
    if args.render:
        viewer.export(args.output_dir);print(f'Rendered interactive viewer and GIF to {args.output_dir}');plt.close(viewer.figure);return
    if args.html:
        path=args.output_dir/'interactive.html';viewer.export_html(path);print(path);plt.close(viewer.figure);return
    if args.browser or plt.get_backend().lower() in ('agg','pdf','svg','ps','pgf','template','cairo'):
        from functools import partial
        from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
        from threading import Timer
        import webbrowser
        output=args.output_dir.resolve()
        viewer.export_html(output/'interactive.html');plt.close(viewer.figure)
        handler=partial(SimpleHTTPRequestHandler,directory=str(output))
        server=ThreadingHTTPServer(('127.0.0.1',0),handler)
        address=f'http://127.0.0.1:{server.server_port}/interactive.html'
        print(f'Mecha1 manipulator: {address}',flush=True)
        print('Drag a moving joint or use the slider. Ctrl+C stops the local viewer.',flush=True)
        if args.smoke_seconds>0:
            timer=Timer(args.smoke_seconds,server.shutdown);timer.daemon=True;timer.start()
        else:webbrowser.open(address)
        try:server.serve_forever()
        except KeyboardInterrupt:pass
        finally:server.server_close()
        return
    if args.smoke_seconds>0:
        timer=viewer.figure.canvas.new_timer(interval=int(args.smoke_seconds*1000))
        timer.single_shot=True;timer.add_callback(lambda:plt.close(viewer.figure));timer.start()
    plt.show()


if __name__=='__main__':main()
