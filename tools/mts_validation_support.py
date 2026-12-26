"""Bounded shutdown for isolated validation launch processes."""
import os
from pathlib import Path
import re
import signal
import subprocess
import time


def live_group_members(pgid):
    members=[]
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():continue
        try:
            raw=(entry/'stat').read_text();parts=raw[raw.rfind(')')+2:].split()
            if int(parts[2])==pgid and parts[0]!='Z':
                members.append(dict(pid=int(entry.name),name=raw[raw.index('(')+1:raw.rfind(')')]))
        except (OSError,ValueError,IndexError):pass
    return members


def start_launch(command, **kwargs):
    # Interactive launch assumes a terminal SIGINT reached the whole group.
    # The harness signals its launch parent, so explicitly request forwarding.
    if command[:2] == ['ros2', 'launch']:
        command = command[:2]+['--noninteractive']+command[2:]
    return subprocess.Popen(command, start_new_session=True, **kwargs)


def stop_launches(entries, timeout=15.):
    """entries: (label, Popen, log path); preserve every exit and escalation."""
    for _,process,_ in entries:
        if process.poll() is None:
            try: process.send_signal(signal.SIGINT)
            except ProcessLookupError: pass
    results=[]
    for name,process,log_path in entries:
        started=time.monotonic();forced=False
        try: process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            forced=True
            try: os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError: pass
            process.wait()
        # A launch parent may exit while an orphan still owns a publisher.
        deadline=time.monotonic()+2.
        members=live_group_members(process.pid)
        while members and time.monotonic()<deadline:
            time.sleep(.02);members=live_group_members(process.pid)
        if members:
            forced=True
            try: os.killpg(process.pid,signal.SIGKILL)
            except ProcessLookupError: pass
        log=Path(log_path).read_text(errors='replace')
        errors=[line for line in log.splitlines() if re.search(
            r'Traceback|process has died|failed to terminate|terminate called after|context is invalid',line)]
        results.append(dict(name=name,returncode=process.returncode,forced_kill=forced,
                            remaining_members=members,wait_s=time.monotonic()-started,errors=errors))
    return dict(clean=all(r['returncode']==0 and not r['forced_kill'] and not r['errors'] for r in results),
                processes=results)
