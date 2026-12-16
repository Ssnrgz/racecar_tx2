#!/usr/bin/env python3
"""Local ROS action/service emulation; no device or motor publisher is used."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '124'
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.task import Future
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import SetBool

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir', required=True)
args = parser.parse_args()
output = Path(args.output_dir).resolve()
output.mkdir(parents=True, exist_ok=True)
os.environ['ROS_LOG_DIR'] = str(output/'ros_logs')
project = Path(__file__).resolve().parents[1]
rclpy.init()
node = rclpy.create_node('fake_navigation', namespace='/tx2_route_sim')
state = dict(stops=0, cancels=0, accepted=False, pending=None, handle=None, complete=False)

def stop(request, response):
    state['stops'] += int(request.data)
    response.success = True
    return response

def cancel(handle):
    state['cancels'] += 1
    return CancelResponse.ACCEPT

async def execute(handle):
    state['accepted'], state['handle'] = True, handle
    state['pending'] = Future()
    await state['pending']
    if handle.is_cancel_requested:
        handle.canceled()
    else:
        handle.succeed()
    state['pending'] = None
    return NavigateToPose.Result()

def tick():
    pending, handle = state['pending'], state['handle']
    if pending is not None and not pending.done() and (handle.is_cancel_requested or state['complete']):
        pending.set_result(True)

service = node.create_service(SetBool, 'racecar/stop', stop)
server = ActionServer(node, NavigateToPose, 'navigate_to_pose', execute, cancel_callback=cancel)
timer = node.create_timer(.02, tick)
points = output/'simulated_goals.yaml'
points.write_text('frame: map\nwaypoints:\n  - {x: 1.0, y: 0.0, yaw: 0.0}\n')
results = []
try:
    for label, interruption in [('ctrl_c', signal.SIGINT), ('sigterm', signal.SIGTERM), ('timeout', None), ('success', None)]:
        state.update(stops=0,cancels=0,accepted=False,pending=None,handle=None,complete=False)
        env = dict(os.environ)
        env['PYTHONPATH'] = str(project/'src/racecar_bringup')+os.pathsep+env.get('PYTHONPATH','')
        timeout = '.3' if label == 'timeout' else '10'
        with (output/(label+'.log')).open('w') as log:
            process = subprocess.Popen(['/usr/bin/python3','-c',
                'from racecar_bringup.waypoints import main; main()', str(points), '--timeout',timeout,
                '--ros-args','-r','__ns:=/tx2_route_sim'],env=env,stdout=log,stderr=subprocess.STDOUT)
            try:
                end = time.monotonic()+15
                signaled = False
                while process.poll() is None and time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.02)
                    if state['accepted'] and not signaled:
                        # Give the client time to receive the accepted handle before interruption.
                        accepted_at = time.monotonic()
                        while time.monotonic()-accepted_at < .15:
                            rclpy.spin_once(node,timeout_sec=.01)
                        if interruption is not None: process.send_signal(interruption)
                        if label == 'success': state['complete'] = True
                        signaled = True
                assert process.poll() is not None, label+' did not exit'
                if label == 'success':
                    assert process.returncode == 0 and state['stops'] == 0, state
                else:
                    assert process.returncode == 1 and state['stops'] >= 1 and state['cancels'] >= 1, (label,process.returncode,state)
                results.append('waypoints_'+label)
            finally:
                if process.poll() is None: process.kill();process.wait()
    (output/'results.json').write_text(json.dumps(dict(passed=results,physical_devices=False),indent=2))
    print('PASS local ROS operator integration:',len(results),'checks')
finally:
    server.destroy();node.destroy_node();rclpy.shutdown()
