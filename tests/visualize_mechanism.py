#!/usr/bin/env python3
"""Manipulate Mecha1/2/3 with a selector, input slider and draggable joints."""
from pathlib import Path
import argparse
import os
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/analysis'))


def definition_for(mechanism,finger,profile='finger'):
    if mechanism=='mechanism1':
        import yaml
        candidates=ROOT/'designs/mechanism_1/candidates'
        versions=sorted((p for p in candidates.glob('V*') if p.name[1:].isdigit()),key=lambda p:int(p.name[1:]),reverse=True)
        if profile=='finger':
            for version in versions:
                candidate=version/finger/'mechanism.yaml'
                manifest=version/'manifest.yaml'
                if candidate.exists() and manifest.exists() and yaml.safe_load(manifest.read_text()).get('candidates',{}).get(finger,{}).get('accepted'):
                    return candidate
        return ROOT/'designs/mechanism_1/mechanism.yaml'
    if mechanism=='mechanism2':return ROOT/'designs/mechanism_2/candidates/V8'/finger/'mechanism.yaml'
    return ROOT/'designs/mechanism_3/mechanism.yaml'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mechanism','--design',choices=['mecha1','mecha2','mecha3','mechanism1','mechanism2','mechanism3'],default='mecha1')
    parser.add_argument('--finger',choices=['index','middle','ring','little'],default='index')
    parser.add_argument('--profile',choices=['finger','original'],default='finger',help='Mecha1 human-curl result or original reference')
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--check',action='store_true');modes.add_argument('--render',action='store_true');modes.add_argument('--html',action='store_true')
    parser.add_argument('--definition',type=Path);parser.add_argument('--output-dir',type=Path)
    parser.add_argument('--min-angle',type=float);parser.add_argument('--max-angle',type=float)
    parser.add_argument('--step',type=float,default=.25);parser.add_argument('--browser',action='store_true')
    parser.add_argument('--smoke-seconds',type=float,default=0.)
    args=parser.parse_args()
    mechanism=args.mechanism.replace('mecha','mechanism') if args.mechanism.startswith('mecha') and not args.mechanism.startswith('mechanism') else args.mechanism
    if args.step<=0 or (args.min_angle is not None and args.min_angle>0) or (args.max_angle is not None and args.max_angle<=0):parser.error('range must include zero and step must be positive')
    if args.check or args.render or args.html:os.environ.setdefault('MPLBACKEND','Agg')
    os.environ.setdefault('MPLCONFIGDIR','/tmp/kinematic-chain-matplotlib')
    import numpy as np
    import matplotlib.pyplot as plt
    import yaml
    from mechanism_viewer import MechanismViewer,viewer_payload
    from mechanism_schema import load_abstraction
    definition=args.definition or definition_for(mechanism,args.finger,args.profile)
    document=load_abstraction(definition)
    viewer=MechanismViewer(document,args.min_angle,args.max_angle,args.step)
    output=(args.output_dir or ROOT/'designs'/f'mechanism_{mechanism[-1]}'/'interactive').resolve()
    paths=[definition]+[definition_for('mechanism1',name) for name in ('index','middle','ring','little')]+[definition_for('mechanism1',args.finger,'original'),definition_for('mechanism2',args.finger),definition_for('mechanism3',args.finger)]
    catalog=[]
    if not args.check:
        for path in dict.fromkeys(paths):
            if path.exists():catalog.append(viewer_payload(load_abstraction(path)))
    if args.check:
        viewer.slider.set_val(float(viewer.q[0]));assert viewer.index==0
        viewer.drag_to('h',viewer.points[-1,7]);assert viewer.index==len(viewer.q)-1
        viewer.reset();assert viewer.index==viewer.zero
        viewer.toggle();viewer._tick();viewer.pause();assert viewer.index!=viewer.zero
        fixed=viewer.fixed_nodes
        np.testing.assert_allclose(viewer.points[:,fixed],np.broadcast_to(viewer.points[0,fixed],viewer.points[:,fixed].shape),atol=1e-9)
        print(yaml.safe_dump(viewer.report,sort_keys=False));plt.close(viewer.figure);return
    if args.render:
        viewer.export(output,catalog);print(output);plt.close(viewer.figure);return
    path=output/'interactive.html';viewer.export_html(path,catalog)
    if args.html:print(path);plt.close(viewer.figure);return
    if args.browser or plt.get_backend().lower() in ('agg','pdf','svg','ps','pgf','template','cairo'):
        from functools import partial
        from http.server import ThreadingHTTPServer,SimpleHTTPRequestHandler
        from threading import Timer
        import webbrowser
        plt.close(viewer.figure)
        server=ThreadingHTTPServer(('127.0.0.1',0),partial(SimpleHTTPRequestHandler,directory=str(output)))
        address=f'http://127.0.0.1:{server.server_port}/interactive.html';print(address,flush=True)
        if args.smoke_seconds>0:
            timer=Timer(args.smoke_seconds,server.shutdown);timer.daemon=True;timer.start()
        else:webbrowser.open(address)
        try:server.serve_forever()
        except KeyboardInterrupt:pass
        finally:server.server_close()
        return
    if args.smoke_seconds>0:
        timer=viewer.figure.canvas.new_timer(interval=int(args.smoke_seconds*1000));timer.single_shot=True
        timer.add_callback(lambda:plt.close(viewer.figure));timer.start()
    plt.show()


if __name__=='__main__':main()
