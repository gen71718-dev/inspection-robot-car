import os
import sys
import paramiko

HOST = os.environ.get("PI_HOST", "192.168.137.50")
USER = os.environ.get("PI_USER", "orangepi")
PASS = os.environ.get("PI_PASS", "orangepi")

cmd = " ".join(sys.argv[1:])
if not cmd:
    print("usage: pi_ssh.py <remote command>")
    sys.exit(2)

c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(HOST, username=USER, password=PASS, timeout=8, banner_timeout=8, auth_timeout=8)
stdin, stdout, stderr = c.exec_command(cmd, timeout=180)
out = stdout.read().decode("utf-8", "ignore")
err = stderr.read().decode("utf-8", "ignore")
sys.stdout.buffer.write(out.encode("utf-8", "replace"))
if err:
    sys.stdout.buffer.write(("[stderr] " + err).encode("utf-8", "replace"))
sys.stdout.buffer.flush()
rc = stdout.channel.recv_exit_status()
c.close()
sys.exit(rc)
