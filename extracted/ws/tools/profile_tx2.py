#!/usr/bin/env python3
"""Read process CPU/RSS and thermal state; optionally capture tegrastats, without tuning hardware."""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import platform
import shutil
import subprocess
import time


def processes():
    names = ('command_gate','bno055_uart','vesc_driver','ackermann_to','vesc_to_odom',
             'ekf_node','sllidar','async_slam','component_conta','controller_serv',
             'planner_server','amcl','rviz2')
    result = {}
    for directory in Path('/proc').glob('[0-9]*'):
        try:
            name = (directory/'comm').read_text().strip()
            if not name.startswith(names):
                continue
            # stat comm may contain spaces; parse fields only after its closing parenthesis.
            stat = (directory/'stat').read_text().rsplit(')',1)[1].split()
            ticks = int(stat[11])+int(stat[12])
            rss = int((directory/'statm').read_text().split()[1])*os.sysconf('SC_PAGE_SIZE')
            result[int(directory.name)] = (name,ticks,rss)
        except (OSError,ValueError,IndexError):
            continue
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds',type=int,default=60)
    parser.add_argument('--output',default=None,help='New output directory; never overwrites a run')
    args = parser.parse_args()
    if not 1 <= args.seconds <= 3600:
        raise SystemExit('seconds must be in 1..3600')
    root = Path(__file__).resolve().parents[1]
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    target = Path(args.output) if args.output else root/'data/runs'/stamp
    target.mkdir(parents=True,exist_ok=False)
    metadata = dict(machine=platform.machine(),kernel=platform.release(),duration_seconds=args.seconds,
                    cpu_percent='100 percent means one fully used CPU core; values can exceed 100',
                    configuration_changed=False)
    if shutil.which('nvpmodel'):
        try:
            result = subprocess.run(['nvpmodel','-q'],text=True,capture_output=True,timeout=5)
            metadata['nvpmodel_query'] = (result.stdout+result.stderr).strip()
        except (OSError,subprocess.TimeoutExpired) as error:
            metadata['nvpmodel_query_error'] = str(error)
    (target/'metadata.json').write_text(json.dumps(metadata,indent=2))
    tegra = None
    tegra_file = None
    if shutil.which('tegrastats'):
        tegra_file = (target/'tegrastats.log').open('w')
        try:
            tegra = subprocess.Popen(['tegrastats','--interval','1000'],stdout=tegra_file,stderr=subprocess.STDOUT)
        except OSError as error:
            metadata['tegrastats_error'] = str(error)
    (target/'metadata.json').write_text(json.dumps(metadata,indent=2))
    tick_rate = os.sysconf('SC_CLK_TCK')
    previous, previous_time = processes(),time.monotonic()
    try:
        thermal_file = (target/'thermal.csv').open('w',newline='')
        thermal_writer = csv.writer(thermal_file)
        thermal_writer.writerow(['elapsed_s','zone','temperature_c'])
        rows = 0
        with (target/'processes.csv').open('w',newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['elapsed_s','pid','process','cpu_one_core_percent','rss_mib'])
            start = previous_time
            for _ in range(args.seconds):
                time.sleep(1)
                now,current = time.monotonic(),processes()
                for zone in Path('/sys/class/thermal').glob('thermal_zone*'):
                    try:
                        thermal_writer.writerow([round(now-start,3),(zone/'type').read_text().strip(),int((zone/'temp').read_text())/1000])
                    except (OSError,ValueError):
                        pass
                thermal_file.flush()
                for pid,(name,ticks,rss) in current.items():
                    rows += 1
                    old = previous.get(pid)
                    cpu = 100*(ticks-old[1])/tick_rate/(now-previous_time) if old else ''
                    writer.writerow([round(now-start,3),pid,name,cpu,round(rss/1048576,3)])
                file.flush()
                previous,previous_time = current,now
        if rows == 0:
            print('No matching ROS process was running; process CPU/RSS data is empty.')
        print('Performance run saved: '+str(target))
    finally:
        if 'thermal_file' in locals():thermal_file.close()
        if tegra is not None:
            tegra.terminate()
            try:tegra.wait(timeout=3)
            except subprocess.TimeoutExpired:tegra.kill();tegra.wait()
        if tegra_file is not None:tegra_file.close()


if __name__ == '__main__':
    main()
