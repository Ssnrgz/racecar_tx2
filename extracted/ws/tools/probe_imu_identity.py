#!/usr/bin/env python3
"""One BNO055 CHIP_ID read via pySerial; capture the whole reply without configuring/resetting the sensor."""
import json
import os
from pathlib import Path
import stat
import termios

import serial
import yaml


def main():
    workspace = Path(__file__).resolve().parents[1]
    if not (workspace / 'STANDALONE.json').is_file():
        raise ValueError('This probe requires the prepared standalone workspace')
    profile = workspace / 'src/racecar_bringup/config/vehicle.yaml'
    port = Path(yaml.safe_load(profile.read_text())['imu']['port'])
    target = port.resolve()
    device = port.stat()
    if not stat.S_ISCHR(device.st_mode):
        raise ValueError('IMU path is not a character device')
    usb = None
    sys_device = (Path('/sys/class/tty') / target.name / 'device').resolve()
    for parent in (sys_device,) + tuple(sys_device.parents):
        if (parent / 'idVendor').is_file() and (parent / 'idProduct').is_file():
            usb = ((parent / 'idVendor').read_text().strip() + ':' +
                   (parent / 'idProduct').read_text().strip())
            break
    if usb != '0403:6001':
        raise ValueError('Refusing query: expected the identified FTDI IMU bridge, found ' + str(usb))
    users = []
    for process in Path('/proc').glob('[0-9]*'):
        try:
            for fd in (process / 'fd').iterdir():
                try:
                    info = fd.stat()
                except OSError:
                    continue
                if stat.S_ISCHR(info.st_mode) and info.st_rdev == device.st_rdev:
                    users.append({'pid':process.name,
                                  'process':(process / 'comm').read_text().strip()})
                    break
        except OSError:
            continue
    if users:
        raise ValueError('Close IMU UART users first: ' + json.dumps(users))
    request = bytes.fromhex('aa 01 00 01')
    expected = bytes.fromhex('bb 01 a0')
    report = {'port':str(port), 'target':str(target), 'usb_id':usb,
              'backend':'pySerial', 'pyserial_version':serial.__version__,
              'baudrate':115200, 'format':'8N1', 'uart_users_before_open':users,
              'request_hex':request.hex(' '), 'expected_identity_hex':expected.hex(' '),
              'query_count':1, 'sensor_configuration_writes':False,
              'sensor_reset_sent':False, 'vehicle_launch_started':False,
              'note':'Opening the UART may change DTR/RTS; no sensor register writes are sent.'}
    with serial.Serial(str(port), baudrate=115200, bytesize=serial.EIGHTBITS,
                       parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                       timeout=0.1, write_timeout=0.2, exclusive=True,
                       xonxoff=False, rtscts=False, dsrdtr=False) as connection:
        settings = termios.tcgetattr(connection.fileno())
        report['tty_echo_enabled'] = bool(settings[3] & termios.ECHO)
        report['tty_canonical_enabled'] = bool(settings[3] & termios.ICANON)
        report['requested_dtr'] = connection.dtr
        report['requested_rts'] = connection.rts
        report['idle_bytes_before_query'] = connection.read(32).hex(' ')
        connection.reset_input_buffer()
        connection.timeout = 0.3
        if connection.write(request) != len(request):
            raise ValueError('CHIP_ID query was not fully transmitted')
        response = connection.read(64)
        report.update(response_window_ms=300, response_hex=response.hex(' '),
                      response_bytes=len(response),
                      exact_expected_identity=response == expected,
                      starts_with_sent_request=response.startswith(request),
                      contains_expected_identity_sequence=expected in response)
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, serial.SerialException) as error:
        raise SystemExit('ERROR: ' + str(error))
