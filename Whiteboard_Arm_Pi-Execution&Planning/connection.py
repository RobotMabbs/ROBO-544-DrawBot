"""Only SSH transport. The Pi has no graphical app or config installation.
Uploaded files are self-contained and run as python3 scripts on the Pi.
"""
import json
import queue
from pathlib import Path
import uuid

HERE=Path(__file__).resolve().parent
REMOTE='/tmp/whiteboard_arm_rebuilt'


def connect(host,user,password):
    try:import paramiko
    except ImportError as exc:
        raise RuntimeError('Missing paramiko: install requirements-windows.txt') from exc
    client=paramiko.SSHClient()
    client.load_system_host_keys()
    # Existing user workflow uses mDNS Raspberry Pi name on private LAN.
    # This accepts previously unknown Pi host keys; verify on trusted LAN.
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(hostname=host,username=user,password=password,
                   timeout=8,auth_timeout=8,banner_timeout=8)
    return client


def deploy(ssh,include_worker=True):
    _,stdout,stderr=ssh.exec_command('mkdir -p '+REMOTE,timeout=10)
    if stdout.channel.recv_exit_status()!=0:
        raise RuntimeError(stderr.read().decode(errors='replace'))
    names=['direction_check.py']
    if include_worker:names += ['pi_worker.py','motion_plan.py']
    with ssh.open_sftp() as sftp:
        for name in names:sftp.put(str(HERE/name),f'{REMOTE}/{name}')


def direction_test(host,user,password,port,high,microsteps):
    ssh=connect(host,user,password)
    try:
        deploy(ssh,include_worker=False)
        command=(f'python3 {REMOTE}/direction_check.py --port {int(port)} '
                 f'--cw-high {int(bool(high))} --microsteps {int(microsteps)}')
        _,stdout,stderr=ssh.exec_command(command,timeout=15)
        code=stdout.channel.recv_exit_status()
        if code:
            raise RuntimeError(stderr.read().decode(errors='replace') or
                               f'Pi direction test failed: exit {code}')
        return stdout.read().decode(errors='replace')
    finally:ssh.close()


class RemoteJob:
    def __init__(self,ssh,stdin,stdout,stop_path,remote_dir):
        self.ssh=ssh;self.stdin=stdin;self.stdout=stdout
        self.stop_path=stop_path;self.remote_dir=remote_dir
    def stop(self):
        try:self.stdin.write('STOP\n');self.stdin.flush()
        except Exception:pass
        try:self.ssh.exec_command('touch '+self.stop_path,timeout=3)
        except Exception:pass
    def close(self):
        try:self.ssh.close()
        except Exception:pass


def execute(host,user,password,job,on_message,on_ready):
    ssh=connect(host,user,password)
    remote=None
    try:
        deploy(ssh)
        with ssh.open_sftp() as sftp:
            ident='job_'+uuid.uuid4().hex[:10]
            job_file=f'{REMOTE}/{ident}.json'
            stop_file=f'{REMOTE}/{ident}.stop'
            with sftp.file(job_file,'w') as f:
                f.write(json.dumps(job))
        cmd=f'python3 -u {REMOTE}/pi_worker.py --job {job_file} --stop {stop_file}'
        stdin,stdout,stderr=ssh.exec_command(cmd,get_pty=False)
        remote=RemoteJob(ssh,stdin,stdout,stop_file,REMOTE)
        on_ready(remote)
        for line in iter(stdout.readline,''):
            if not line:break
            try:on_message(json.loads(line))
            except json.JSONDecodeError:on_message({'type':'log','message':line.rstrip()})
        code=stdout.channel.recv_exit_status()
        if code:
            raise RuntimeError('Pi worker failed: '+stderr.read().decode(errors='replace')[-1800:])
    finally:
        if remote:remote.close()
        else:ssh.close()
