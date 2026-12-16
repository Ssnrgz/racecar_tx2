#!/usr/bin/env python3
"""Local-only ROS/PTY integration: publishes simulated commands; opens no physical device."""
import argparse
import json
import math
import os
from pathlib import Path
import select
import signal
import struct
import subprocess
import threading
import time

# Set before importing ROS. Each simulated actuator stream also has its own namespace.
os.environ['ROS_LOCALHOST_ONLY'] = '1'
os.environ['ROS_DOMAIN_ID'] = '123'
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from std_srvs.srv import SetBool
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--prefix-root', required=True)
parser.add_argument('--output-dir', required=True)
args = parser.parse_args()
prefix = Path(args.prefix_root).resolve()
output = Path(args.output_dir).resolve()
output.mkdir(parents=True, exist_ok=True)
os.environ['ROS_LOG_DIR'] = str(output/'ros_logs')
processes, logs = [], []
results = []


def spawn(package, executable, namespace, parameters=()):
    log = (output/(namespace.strip('/')+'_'+executable+'.log')).open('w')
    command = [str(prefix/package/'lib'/package/executable), '--ros-args', '-r', '__ns:='+namespace]
    for key, value in parameters:
        command += ['-p', key+':='+str(value)]
    process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
    processes.append(process); logs.append(log)
    return process


def terminate(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait(timeout=3)


class FakeSensors:
    def __init__(self):
        self.node = rclpy.create_node('simulated_sensors', namespace='/tx2_control_sim')
        self.nav = self.node.create_publisher(Twist, 'cmd_vel', 1)
        self.imu = self.node.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.scan = self.node.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.odom = self.node.create_publisher(Odometry, 'odometry/filtered', 1)
        self.samples = []
        self.node.create_subscription(AckermannDriveStamped, 'ackermann_cmd',
            lambda msg: self.samples.append((time.monotonic(), msg.drive.speed, msg.drive.steering_angle)), 1)
        self.tf = StaticTransformBroadcaster(self.node)
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id, transform.child_frame_id = 'base_link', 'laser'
        transform.transform.rotation.w = 1.0
        self.tf.sendTransform(transform)

    def pump(self, duration, command=True, imu=True, obstacle=False, scan_frame='laser'):
        end, next_send = time.monotonic()+duration, 0
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                next_send = time.monotonic()+.04
                stamp = self.node.get_clock().now().to_msg()
                if command:
                    msg = Twist(); msg.linear.x, msg.angular.z = .1, .02
                    self.nav.publish(msg)
                if imu:
                    msg = Imu(); msg.header.stamp = stamp; msg.header.frame_id = 'imu_link'
                    msg.orientation.w = 1.0; self.imu.publish(msg)
                msg = LaserScan(); msg.header.stamp = stamp; msg.header.frame_id = scan_frame
                msg.angle_min, msg.angle_max, msg.angle_increment = 0., .1, .1
                msg.range_min, msg.range_max = .1, 10.
                msg.ranges = [.5 if obstacle else math.inf]; self.scan.publish(msg)
                msg = Odometry(); msg.header.stamp = stamp; msg.header.frame_id = 'odom'
                msg.child_frame_id = 'base_link'; msg.pose.pose.orientation.w = 1.
                self.odom.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=.005)

    def stopped(self):
        assert self.samples and abs(self.samples[-1][1]) < 1e-6, self.samples[-5:]


def control_test():
    process = spawn('racecar_control', 'command_gate', '/tx2_control_sim',
                    [('enable_motors','true'), ('allow_autonomous','true')])
    fake = FakeSensors()
    try:
        fake.pump(2)
        assert process.poll() is None
        assert .09 < fake.samples[-1][1] < .101, fake.samples[-5:]
        assert abs(fake.samples[-1][2]-math.atan(.33*.02/.1)) < .003
        results.append('control_real_ros_units_and_speed')
        fake.pump(.6, command=False); fake.stopped(); results.append('control_command_timeout')
        fake.pump(.5)
        fake.pump(.9, imu=False); fake.stopped(); results.append('control_sensor_timeout')
        fake.pump(.5)
        fake.pump(.9, scan_frame='unavailable_laser'); fake.stopped()
        results.append('control_missing_tf_stops_without_waiting')
        fake.pump(.5)
        assert .09 < fake.samples[-1][1] < .101, fake.samples[-5:]
        results.append('control_tf_recovery')
        fake.pump(.5, obstacle=True); fake.stopped(); results.append('control_lidar_stop')
        fake.pump(.5)
        client = fake.node.create_client(SetBool,'racecar/stop')
        assert client.wait_for_service(timeout_sec=2)
        future = client.call_async(SetBool.Request(data=True))
        fake.pump(.4); assert future.done() and future.result().success
        fake.stopped(); results.append('control_stop_service')
        future = client.call_async(SetBool.Request(data=False))
        fake.pump(.4,command=False); assert future.done() and future.result().success
        fake.stopped(); results.append('control_release_no_replay')
        fake.pump(.5)
        duplicate = fake.node.create_publisher(AckermannDriveStamped,'ackermann_cmd',1)
        fake.pump(.6); fake.stopped(); results.append('control_duplicate_publisher')
        fake.node.destroy_publisher(duplicate)
        intervals = [b[0]-a[0] for a,b in zip(fake.samples,fake.samples[1:])]
        import statistics
        (output/'control_timing.json').write_text(json.dumps(dict(
            samples=len(fake.samples), median_period_ms=statistics.median(intervals)*1000,
            scope='Local x86_64 ROS simulation, not a TX2 real-time guarantee'),indent=2))
    finally:
        terminate(process); fake.node.destroy_node()
    text = Path(logs[0].name).read_text(errors='replace')
    assert 'Do not call canTransform or lookupTransform with a timeout' not in text, text
    results.append('control_no_tf_thread_warning')


class Emulator:
    def __init__(self, bno=False):
        self.master,self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        self.bno,self.running = bno,True
        self.commands = []
        self.unit = None
        self.thread = threading.Thread(target=self.run,daemon=True); self.thread.start()
    def close(self):
        self.running=False; self.thread.join(timeout=1)
        os.close(self.master); os.close(self.slave)
    def crc(self,data):
        crc=0
        for byte in data:
            crc ^= byte<<8
            for _ in range(8):
                crc=((crc<<1)^0x1021 if crc&0x8000 else crc<<1)&65535
        return crc
    def vesc_frame(self,payload):
        return bytes([2,len(payload)])+payload+self.crc(payload).to_bytes(2,'big')+b'\x03'
    def run(self):
        pending=bytearray()
        while self.running:
            if not select.select([self.master],[],[],.02)[0]:continue
            try:pending.extend(os.read(self.master,4096))
            except OSError:continue
            while pending:
                if self.bno:
                    if pending[0]!=0xAA:pending.pop(0);continue
                    if len(pending)<4:break
                    _,operation,address,count=pending[:4]
                    size=4+count if operation==0 else 4
                    if len(pending)<size:break
                    request=bytes(pending[:size]);del pending[:size]
                    if operation==0:
                        if address==0x3B:self.unit=request[4]
                        response=b'\xee\x01'
                    elif address==0:
                        response=b'\xbb\x01\xa0'
                    else:
                        data=bytearray(46)
                        struct.pack_into('<h',data,4,981);struct.pack_into('<h',data,16,900)
                        struct.pack_into('<h',data,24,16384);data[45]=0x30
                        response=bytes([0xBB,count])+bytes(data[:count])
                else:
                    if pending[0]!=2:pending.pop(0);continue
                    if len(pending)<2:break
                    size=5+pending[1]
                    if len(pending)<size:break
                    request=bytes(pending[:size]);del pending[:size]
                    payload=request[2:-3]
                    if self.crc(payload)!=int.from_bytes(request[-3:-1],'big'):continue
                    identifier=payload[0]
                    if identifier==0:response=self.vesc_frame(bytes([0,6,5]))
                    elif identifier==4:response=self.vesc_frame(bytes([4])+bytes(72))
                    else:
                        if identifier==8:self.commands.append((time.monotonic(),int.from_bytes(payload[1:5],'big',signed=True)))
                        continue
                try:os.write(self.master,response)
                except OSError:pass


def imu_test():
    emulator = Emulator(bno=True)
    node = rclpy.create_node('imu_observer',namespace='/tx2_imu_sim')
    samples=[]
    node.create_subscription(Imu,'imu',lambda msg:samples.append(msg),qos_profile_sensor_data)
    process=spawn('racecar_sensors','bno055_uart','/tx2_imu_sim',[('port',emulator.path)])
    try:
        end=time.monotonic()+2
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
        assert process.poll() is None
        assert len(samples)>=20,len(samples)
        assert emulator.unit==0x82
        assert abs(samples[-1].angular_velocity.z-1)<1e-9
        assert abs(samples[-1].linear_acceleration.z-9.81)<1e-9
        assert samples[-1].header.frame_id=='imu_link'
        results.append('bno_real_ros_si_sample_stream')
    finally:
        terminate(process);node.destroy_node();emulator.close()


def vesc_test():
    emulator=Emulator()
    node=rclpy.create_node('vesc_command_source',namespace='/tx2_vesc_sim')
    pub=node.create_publisher(AckermannDriveStamped,'ackermann_cmd',1)
    driver=spawn('vesc_driver','vesc_driver_node','/tx2_vesc_sim',[
        ('port',emulator.path),('speed_min',-2000.0),('speed_max',2000.0),
        ('servo_min',0.0),('servo_max',1.0),('command_timeout',.15),('publish_vesc_imu','false')])
    converter=spawn('vesc_ackermann','ackermann_to_vesc_node','/tx2_vesc_sim',[
        ('speed_to_erpm_gain',3850.0),('speed_to_erpm_offset',300.0),
        ('steering_angle_to_servo_gain',-1.0),('steering_angle_to_servo_offset',.57)])
    def pump(duration,speed=None,stale=False):
        end=time.monotonic()+duration
        while time.monotonic()<end:
            if speed is not None:
                msg=AckermannDriveStamped();msg.header.stamp=node.get_clock().now().to_msg()
                if stale:msg.header.stamp.sec-=10
                msg.drive.speed=float(speed);msg.drive.steering_angle=.05;pub.publish(msg)
            rclpy.spin_once(node,timeout_sec=.02)
    try:
        pump(1.5,.1)
        assert driver.poll() is None and converter.poll() is None
        assert any(abs(value-685)<=1 for _,value in emulator.commands),emulator.commands[-10:]
        results.append('vesc_real_ros_uart_speed')
        pump(.4)
        assert emulator.commands[-1][1]==0
        results.append('vesc_driver_independent_watchdog')
        pump(.3,0)
        assert emulator.commands[-1][1]==0
        results.append('vesc_zero_speed_ignores_calibration_offset')
        pump(.3,.1,stale=True)
        assert emulator.commands[-1][1]==0
        results.append('vesc_stale_ackermann_rejected')
        pump(.3,.1)
        assert abs(emulator.commands[-1][1]-685)<=1
        terminate(driver)
        assert emulator.commands[-1][1]==0
        results.append('vesc_shutdown_zero_uart_command')
    finally:
        terminate(driver);terminate(converter);node.destroy_node();emulator.close()


try:
    rclpy.init()
    control_test();imu_test();vesc_test()
    (output/'integration_results.json').write_text(json.dumps(dict(passed=results,physical_devices=False),indent=2))
    print('PASS local-only ROS/PTY integration:',len(results),'checks')
finally:
    for process in reversed(processes):terminate(process)
    for log in logs:log.close()
    if rclpy.ok():rclpy.shutdown()
