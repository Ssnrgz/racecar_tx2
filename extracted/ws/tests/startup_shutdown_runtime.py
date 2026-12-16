#!/usr/bin/env python3
"""Exercise real ROS executable entrypoints with localhost DDS and fake UART only."""
import argparse,json,os,select,signal,subprocess,time
from pathlib import Path
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--prefix-root',required=True)
parser.add_argument('--output-dir',required=True)
args=parser.parse_args()
prefix=Path(args.prefix_root).resolve();output=Path(args.output_dir).resolve()
output.mkdir(parents=True,exist_ok=False)
env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='125',ROS_LOG_DIR=str(output/'ros_logs'),RCUTILS_COLORIZED_OUTPUT='0',RCUTILS_LOGGING_BUFFERED_STREAM='0')
children=[];files=[];passed=[]
def spawn(package,executable,label,parameters=()):
    path=output/(label+'.log');log=path.open('w');files.append(log)
    cmd=[str(prefix/package/'lib'/package/executable),'--ros-args','-r','__ns:=/tx2_entrypoint_test']
    for name,value in parameters:cmd+=['-p',name+':='+str(value)]
    process=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,env=env,start_new_session=True)
    children.append(process)
    return process,path

def wait_log(process,path,needle):
    end=time.monotonic()+6
    while time.monotonic()<end:
        if needle in path.read_text(errors='replace'):return
        assert process.poll() is None,(process.returncode,path.read_text())
        time.sleep(.01)
    raise AssertionError('Startup was not observed: '+str(path))

def finish(process,expected,label,path):
    code=process.wait(timeout=8)
    text=path.read_text(errors='replace')
    assert code in expected,(label,code,text)
    assert 'terminate called' not in text and 'core dumped' not in text,(label,text)
    passed.append(label)

try:
    for sig,label in ((signal.SIGINT,'sigint'),(signal.SIGTERM,'sigterm')):
        p,path=spawn('racecar_control','command_gate','gate_ready_'+label)
        wait_log(p,path,'Native gate:');p.send_signal(sig);finish(p,{0},'gate_ready_'+label,path)
        p,path=spawn('racecar_sensors','static_frames','frames_ready_'+label)
        time.sleep(.8);assert p.poll() is None,path.read_text()
        p.send_signal(sig);finish(p,{0},'frames_ready_'+label,path)
    p,path=spawn('racecar_control','command_gate','invalid_steering',[('max_steering',2.0)])
    finish(p,{1},'invalid_steering_is_error',path)
    p,path=spawn('racecar_sensors','static_frames','invalid_mount',[('laser_pose','[0.0,0.0]')])
    finish(p,{1},'invalid_mount_is_error',path)
    for sig,label in ((None,'timeout'),(signal.SIGINT,'sigint'),(signal.SIGTERM,'sigterm')):
        master,slave=os.openpty()
        try:
            port=os.ttyname(slave)
            p,path=spawn('racecar_sensors','bno055_uart','imu_startup_'+label,
                         [('port',port),('startup_timeout_ms',100 if sig is None else 500)])
            if sig is not None:
                data=bytearray();end=time.monotonic()+6
                while bytes([0xAA,1,0,1]) not in data and time.monotonic()<end:
                    if select.select([master],[],[],.05)[0]:data.extend(os.read(master,128))
                assert bytes([0xAA,1,0,1]) in data,bytes(data)
                # A real UART request proves init completed and the constructor is waiting.
                p.send_signal(sig)
            finish(p,{1 if sig is None else 0},'imu_startup_'+label,path)
            if sig is None:
                text=path.read_text()
                assert '0xff' in text and 'timeout' in text and 'stop other users' not in text,text
        finally:os.close(master);os.close(slave)
    for sig,label in ((signal.SIGINT,'sigint'),(signal.SIGTERM,'sigterm')):
        for delay in (.005,.015,.03,.06,.12,.24):
            case='gate_startup_'+label+'_'+str(delay)
            p,path=spawn('racecar_control','command_gate',case)
            time.sleep(delay)
            if p.poll() is None:p.send_signal(sig)
            # Before ROS installs its handler the OS may deliver the signal directly.
            finish(p,{0,-int(sig)},case,path)
    record={'passed':passed,'count':len(passed),'physical_devices':False,'localhost_only':True,'ros_domain_id':125}
    (output/'results.json').write_text(json.dumps(record,indent=2)+'\n')
    print('PASS startup/shutdown regression:',len(passed),'checks')
finally:
    for p in children:
        if p.poll() is None:
            p.kill();p.wait(timeout=3)
    for file in files:file.close()
