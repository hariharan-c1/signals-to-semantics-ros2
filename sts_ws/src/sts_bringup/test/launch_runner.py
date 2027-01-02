# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Run the installed commands like a user and check what they leave behind."""

import os
from pathlib import Path
import random
import signal
import subprocess
import sys
import time

from test_window_manager_node_integration import environment

# Calling Python directly keeps the library path that macOS removes from system shells.
ROS2 = [sys.executable, '-c', 'import sys; from ros2cli.cli import main; sys.exit(main())']


def children(parent):
    """List all processes below a process with their commands."""
    # Linux cuts long commands without "ww".
    rows = [line.split(None, 2) for line in subprocess.check_output(
        ['ps', '-axwwo', 'pid=,ppid=,command='], text=True).splitlines()]
    found, parents = {}, {str(parent)}
    while parents:
        level = {pid: command for pid, ppid, command in rows if ppid in parents}
        found.update({int(pid): command for pid, command in level.items()})
        parents = set(level)
    return found


def alive(pid):
    """Report whether a process still runs."""
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


class Run:
    """Hold the result of one launch command."""

    def __init__(self, directory, launch, *arguments, during=None, domain=None):
        """Run a launch file to its end and require that no process is left."""
        directory.mkdir(parents=True, exist_ok=True)
        self.directory = directory
        domain = domain or random.SystemRandom().randrange(1, 100)
        output = directory / 'launch.txt'
        seen = {}
        with output.open('w') as stream:
            process = subprocess.Popen(
                [*ROS2, 'launch', *launch, *arguments], stdout=stream, stderr=subprocess.STDOUT,
                env=environment(domain, directory), cwd=directory)
        try:
            deadline = time.monotonic() + 60
            while process.poll() is None:
                assert time.monotonic() < deadline, output.read_text()
                seen.update(children(process.pid))
                if during:
                    during(process, seen, output.read_text())
                time.sleep(.1)
        finally:
            if process.poll() is None:
                process.kill()
            left = {pid: seen[pid] for pid in seen if alive(pid)}
            for pid in left:
                os.kill(pid, signal.SIGKILL)
        self.code, self.text = process.returncode, output.read_text()
        assert not left, left

    def node_log(self, executable):
        """Read the complete log of one node."""
        log, = self.directory.glob(f'{executable}_*.log')
        return log.read_text()


def scene(directory, name, *arguments, **options):
    """Play one scene."""
    return Run(directory, ['sts_bringup', 'scene.launch.py'], f'scene:={name}', *arguments,
               **options)


def replay(directory, recording, *arguments, **options):
    """Replay one recording."""
    return Run(directory, ['sts_bringup', 'replay.launch.py'], f'recording:={recording}',
               *arguments, **options)


def view(directory, *arguments, **options):
    """Show something without opening a window."""
    return Run(directory, ['sts_bringup', 'view.launch.py'], 'rviz:=false', *arguments,
               **options)


def compare(first, second):
    """Compare two recordings with the installed command."""
    return subprocess.run([*ROS2, 'run', 'sts_bringup', 'compare_recordings', first, second],
                          text=True, capture_output=True, timeout=60,
                          env=environment(0, Path(first).parent))
