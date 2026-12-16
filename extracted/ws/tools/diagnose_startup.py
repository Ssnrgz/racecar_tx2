#!/usr/bin/env python3
"""Collect startup facts; optional UART open checks send no sensor commands."""
import argparse,datetime,hashlib,json,os,re,stat,subprocess
from pathlib import Path
import yaml

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe-serial',action='store_true',help='Open/close IMU and LiDAR only if unused; no UART commands sent')
    args=parser.parse_args()
    workspace=Path(__file__).resolve().parents[1]
    marker=workspace/'UNDERLAY.path'
    underlay=Path(marker.read_text().strip()) if marker.exists() else Path('/home/jetson/ros2_ws')
    profile=workspace/'src/racecar_bringup/config/vehicle.yaml'
    vehicle=yaml.safe_load(profile.read_text())
    report={'time_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),'workspace':str(workspace),
            'profile':str(profile),'device_checks':{},'usb_devices':[],'uart_users':[],
            'serial_probe_requested':args.probe_serial,'vehicle_launch_started':False,
            'camera':{'DISPLAY':os.environ.get('DISPLAY'),'x11_sockets':[str(p) for p in Path('/tmp/.X11-unix').glob('X*')]}}
    binary=workspace/'install/racecar_sensors/lib/racecar_sensors/bno055_uart'
    sources=[workspace/'src/racecar_sensors/src/bno055.cpp',workspace/'src/racecar_sensors/src/bno055_node.cpp',
             workspace/'src/racecar_sensors/include/racecar_sensors/bno055.hpp']
    report['native_build']={'binary_exists':binary.is_file()}
    if binary.is_file():
        report['native_build']['binary_sha256']=hashlib.sha256(binary.read_bytes()).hexdigest()
        report['native_build']['source_newer_than_binary']=[str(p) for p in sources if p.is_file() and p.stat().st_mtime>binary.stat().st_mtime]
    targets={str(Path(vehicle[k]['port']).resolve()) for k in ('vesc','imu','lidar')}
    for p in Path('/proc').glob('[0-9]*'):
        try:
            for fd in (p/'fd').iterdir():
                try:target=os.readlink(fd)
                except OSError:continue
                if target in targets:
                    process=(p/'comm').read_text(errors='replace').strip()
                    report['uart_users'].append({'pid':p.name,'device':target,'process':process})
        except OSError:continue
    for kind in ('vesc','imu','lidar'):
        path=Path(vehicle[kind]['port']);row={'path':str(path),'target':str(path.resolve()),'exists':path.exists()}
        try:
            info=path.stat();row.update(mode=stat.filemode(info.st_mode),uid=info.st_uid,gid=info.st_gid,
                character_device=stat.S_ISCHR(info.st_mode),readable=os.access(path,os.R_OK),writable=os.access(path,os.W_OK))
        except OSError as error:row['stat_error']=str(error)
        row['baudrate']=vehicle[kind].get('baudrate')
        tty_device=(Path('/sys/class/tty')/path.resolve().name/'device').resolve()
        for parent in (tty_device,)+tuple(tty_device.parents):
            if (parent/'idVendor').is_file() and (parent/'idProduct').is_file():
                row['usb_id']=(parent/'idVendor').read_text().strip()+':'+(parent/'idProduct').read_text().strip()
                row['usb_path']=parent.name
                break
        if kind=='imu':row.update(startup_timeout_ms=vehicle[kind].get('startup_timeout_ms',100),runtime_timeout_ms=vehicle[kind]['timeout_ms'])
        if args.probe_serial and kind in ('imu','lidar'):
            busy=any(u['device']==str(path.resolve()) for u in report['uart_users'])
            if busy:row['open_probe']='SKIPPED: another process uses this UART'
            elif not row.get('character_device'):row['open_probe']='SKIPPED: character device missing'
            else:
                try:
                    fd=os.open(path,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK|os.O_CLOEXEC)
                    os.close(fd);row['open_probe']='OK: open/close only, no bytes written'
                except OSError as error:row.update(open_probe='FAILED',open_errno=error.errno,open_error=str(error))
        report['device_checks'][kind]=row
    for d in Path('/sys/bus/usb/devices').iterdir():
        try:
            vid=(d/'idVendor').read_text().strip();pid=(d/'idProduct').read_text().strip()
            if (vid,pid) not in (('0403','6001'),('10c4','ea60'),('0483','5740'),('2b03','f580')):continue
            row={'path':d.name,'vid_pid':vid+':'+pid}
            for name in ('product','serial','power/control','power/runtime_status'):
                p=d/name
                if p.exists():row[name]=p.read_text().strip()
            report['usb_devices'].append(row)
        except OSError:continue
    sdk=underlay/'src/sllidar_ros2/sdk/src/sl_async_transceiver.cpp'
    if (workspace/'STANDALONE.json').is_file():
        plan=json.loads((workspace/'STANDALONE.json').read_text())
        lidar_source=plan['local_source_paths'].get('sllidar_ros2')
        if lidar_source:
            sdk=workspace/lidar_source/'sdk/src/sl_async_transceiver.cpp'
    if sdk.exists():
        text=sdk.read_text(errors='replace');start=text.find('u_result AsyncTransceiver::openChannelAndBind')
        snippet=text[start:start+1500] if start>=0 else ''
        report['lidar_sdk']={'path':str(sdk),'sha256':hashlib.sha256(sdk.read_bytes()).hexdigest(),
            'shadowed_result_candidate':bool(re.search(r'\bu_result\s+ans\s*=',snippet) and re.search(r'Result\s*<\s*nullptr_t\s*>\s+ans\s*=',snippet)),
            'channel_open_function_excerpt':snippet}
    report['lidar_sdk_code_note']='In the inspected SDK, 0x80008004 is OPERATION_NOT_SUPPORT; it is not a Linux errno or proof of a baud/permission fault.'
    try:
        p=subprocess.run(['dmesg'],capture_output=True,text=True,timeout=5)
        report['recent_usb_kernel_messages']=[x for x in p.stdout.splitlines() if any(k in x.lower() for k in ('usb ','cp210','ftdi','ttyusb','ttyacm'))][-20:]
        if p.returncode:report['kernel_log_error']=p.stderr.strip()
    except (OSError,subprocess.TimeoutExpired) as error:report['kernel_log_error']=str(error)
    print(json.dumps(report,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
