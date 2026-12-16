#!/usr/bin/env python3
"""Reproduce repeated ROS-adapter shutdown with fake processes, then test the fix."""
import argparse,json,os,signal,subprocess,sys
from pathlib import Path
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir')
parser.add_argument('--worker',choices=('legacy','fixed'))
parser.add_argument('--record')
args=parser.parse_args()
if args.worker:
    from launch import LaunchDescription,LaunchService
    from launch.actions import ExecuteProcess,RegisterEventHandler,OpaqueFunction,EmitEvent
    from launch.event_handlers import OnProcessExit,OnShutdown
    from launch.events import Shutdown
    from launch_ros.ros_adapters import get_ros_adapter
    from racecar_bringup.launching import make_required_process_exit_handler
    record={'case':args.worker,'shutdown_events':0,'physical_devices':False}
    def start_adapter(context):
        get_ros_adapter(context)
        return []
    def count_shutdown(event,context):
        record['shutdown_events']+=1
        return []
    actor="import signal,sys,time; signal.signal(signal.SIGINT,lambda *a:sys.exit(0)); signal.signal(signal.SIGTERM,lambda *a:sys.exit(0)); time.sleep(.2 if sys.argv[1]=='fail' else 5); sys.exit(1 if sys.argv[1]=='fail' else 0)"
    processes=[ExecuteProcess(cmd=[sys.executable,'-c',actor,kind],name='fake_'+str(i))
               for i,kind in enumerate(('fail','fail','wait','wait'))]
    shared=make_required_process_exit_handler()
    handlers=[RegisterEventHandler(OnProcessExit(target_action=p,on_exit=
              shared if args.worker=='fixed' else [EmitEvent(event=Shutdown(reason='legacy child exit'))]))
              for p in processes]
    description=LaunchDescription([
        OpaqueFunction(function=start_adapter),
        RegisterEventHandler(OnShutdown(on_shutdown=count_shutdown)),*handlers,*processes])
    service=LaunchService(noninteractive=True)
    service.include_launch_description(description)
    record['exit']=service.run()
    Path(args.record).write_text(json.dumps(record,indent=2)+'\n')
    print(json.dumps(record),flush=True)
    raise SystemExit(record['exit'])
if not args.output_dir:parser.error('--output-dir is required')
output=Path(args.output_dir).resolve();output.mkdir(parents=True,exist_ok=False)
env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='123')
results=[]
for case in ('legacy','fixed'):
    record=output/(case+'.json');logpath=output/(case+'.log')
    timed_out=False
    with logpath.open('w') as log:
        p=subprocess.Popen([sys.executable,__file__,'--worker',case,'--record',str(record)],
                           stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,
                           env=dict(env,ROS_LOG_DIR=str(output/(case+'_ros_logs'))),start_new_session=True)
        try:p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            timed_out=True;os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
    text=logpath.read_text(errors='replace')
    result=json.loads(record.read_text()) if record.exists() else {'case':case}
    result.update(timed_out=timed_out,process_exit=p.returncode,
                  adapter_shutdown_error='Cannot shutdown a ROS adapter that is not running' in text)
    if case=='legacy':assert result['adapter_shutdown_error'],text
    else:
        assert not timed_out and p.returncode==0,result
        assert result['shutdown_events']==1 and not result['adapter_shutdown_error'],(result,text)
    results.append(result)
(output/'results.json').write_text(json.dumps({'results':results,'physical_devices':False},indent=2)+'\n')
print('PASS: legacy adapter-shutdown error reproduced; fixed launch emitted exactly one shutdown.')
