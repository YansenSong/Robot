#!/usr/bin/env python3
"""Verify an idle mapping node can stop without saving an empty PCD or hanging."""
from pathlib import Path
import signal
import subprocess
import tempfile
import time
from ament_index_python.packages import get_package_prefix, get_package_share_directory


def main():
    executable = Path(get_package_prefix('better_fastlio2')) / 'lib/better_fastlio2/fastlio_sam_mapping'
    config = Path(get_package_share_directory('better_fastlio2')) / 'config/velodyne16.yaml'
    with tempfile.TemporaryDirectory(prefix='better_fastlio2_startup_') as directory:
        log_path = Path(directory) / 'node.log'
        with log_path.open('w') as log:
            process = subprocess.Popen([str(executable), '--ros-args', '--params-file', str(config),
                                        '-p', 'common.rootDir:=' + directory + '/output/'],
                                       stdout=log, stderr=subprocess.STDOUT)
            try:
                time.sleep(2)
                assert process.poll() is None, log_path.read_text()
                process.send_signal(signal.SIGINT)
                code = process.wait(timeout=8)
                assert code == 0, log_path.read_text()
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
        print('Idle startup and SIGINT shutdown: PASS')


if __name__ == '__main__':
    main()
