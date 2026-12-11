"""Tests for scripts/rover/inventory.sh.

Runs the script on whatever host runs the tests (the CI Linux runner, or a
developer's Mac). Off a Jetson every probe must degrade to "not found" and
the script must still exit 0 with every section header in order.

Read-only evidence: privilege-escalation and tty-configuration commands are
shadowed on PATH by shims that record any call, and a static scan rejects
redirections or tee into /dev other than /dev/null.

Run: python3 -B scripts/rover/test_inventory.py
"""
from __future__ import annotations

import os
import re
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().with_name("inventory.sh")
BASH = shutil.which("bash") or "/bin/bash"

SECTIONS = [
    "Host",
    "Jetson module and JetPack",
    "Storage",
    "Serial ports",
    "USB and cameras",
    "Waveshare software",
    "Docker",
    "udev rules",
    "Network",
    "Network baseline",
    "Summary",
]

SUMMARY_KEYS = [
    "module:",
    "module RAM:",
    "L4T release:",
    "ESP32 serial candidates:",
    "dialout member:",
    "LiDAR serial candidates:",
    "OAK-D Lite (USB 03e7):",
    "OAK udev rule",
    "camera (/dev/video*):",
    "app.py autostart:",
    "app.py running now:",
    "network:",
    "URL hosts in Waveshare's code:",
]

# Commands a read-only, sudo-free inventory must never run.
FORBIDDEN = ["sudo", "su", "doas", "pkexec", "stty", "setserial", "picocom", "minicom"]

CRONTAB_ACTIVE = """\
@reboot ~/rover/venv/bin/python ~/rover/app.py >> ~/rover.log 2>&1
@reboot /bin/bash ~/rover/start_jupyter.sh --ServerApp.token=abc123notreal
"""

CRONTAB_DISABLED = """\
# @reboot ~/rover/venv/bin/python ~/rover/app.py >> ~/rover.log 2>&1
@reboot /bin/bash ~/rover/start_jupyter.sh --ServerApp.token=
"""

# (crontab line, expected report line, synthetic secret or None). Every
# value is synthetic: it starts with zq and uses no hex digits or words, so
# any 4-character run of it is distinctive. No real credential is read.
CREDENTIAL_FORMS = [
    ("@reboot jupyter lab --ServerApp.token zqAgkr --port 8888",
     "@reboot jupyter lab --ServerApp.token <set, not shown> <rest not shown>",
     "zqAgkr"),
    ("@reboot jupyter lab --ServerApp.password='zqBhmt zqBjnv zqBkpw'",
     "@reboot jupyter lab --ServerApp.password=<set, not shown> <rest not shown>",
     "zqBhmt zqBjnv zqBkpw"),
    ('@reboot jupyter lab --NotebookApp.password="zqCgst zqCrvx" --no-browser',
     "@reboot jupyter lab --NotebookApp.password=<set, not shown> <rest not shown>",
     "zqCgst zqCrvx"),
    ("@reboot jupyter lab --IdentityProvider.token=zqDhkm --port 8888",
     "@reboot jupyter lab --IdentityProvider.token=<set, not shown> <rest not shown>",
     "zqDhkm"),
    ("@reboot JUPYTER_TOKEN=zqEjnp jupyter lab",
     "@reboot JUPYTER_TOKEN=<set, not shown> <rest not shown>",
     "zqEjnp"),
    ("@reboot jupyter lab --ServerApp.token= --ServerApp.password=zqFkrt",
     "@reboot jupyter lab --ServerApp.token=<empty> <rest not shown>",
     "zqFkrt"),
    ("@reboot curl -s http://localhost:8888/api/status?token=zqGmsv",
     "@reboot curl -s http://localhost:8888/<path not shown><set, not shown>",
     "zqGmsv"),
    ("@reboot jupyter lab --PasswordIdentityProvider.hashed_password=argon2:zqHnpx:zqHrtw",
     "@reboot jupyter lab --PasswordIdentityProvider.hashed_password=<set, not shown>",
     "argon2:zqHnpx:zqHrtw"),
    ("@reboot jupyter lab --SERVERAPP.TOKEN zqIgwy",
     "@reboot jupyter lab --SERVERAPP.TOKEN <set, not shown>",
     "zqIgwy"),
    ("@reboot jupyter lab --ServerApp.cookie_secret zqJhxz",
     "@reboot jupyter lab --ServerApp.cookie_secret <set, not shown>",
     "zqJhxz"),
    ("@reboot jupyter lab --GatewayClient.http_pwd=zqKmnr",
     "@reboot jupyter lab --GatewayClient.http_pwd=<set, not shown>",
     "zqKmnr"),
    ("""@reboot bash -c 'jupyter lab --ServerApp.token="$1"' sh zqLgkv""",
     "@reboot bash -c 'jupyter lab --ServerApp.token=<set, not shown> <rest not shown>",
     "zqLgkv"),
    ("@reboot jupyter lab --ServerApp.token ''",
     "@reboot jupyter lab --ServerApp.token <empty>",
     None),
    ('@reboot jupyter lab --ServerApp.token=""',
     "@reboot jupyter lab --ServerApp.token=<empty>",
     None),
    # An empty value ends at a shell operator, so an open Jupyter never
    # reads as protected.
    ("@reboot (jupyter lab --NotebookApp.token=''&)",
     "@reboot (jupyter lab --NotebookApp.token=<empty> <rest not shown>",
     None),
    ('@reboot jupyter lab --ServerApp.token="";sleep 1',
     "@reboot jupyter lab --ServerApp.token=<empty> <rest not shown>",
     None),
    ("@reboot jupyter lab --NotebookApp.token=''>>/home/jetson/jupyter.log 2>&1",
     "@reboot jupyter lab --NotebookApp.token=<empty> <rest not shown>",
     None),
    ("@reboot ~/token_tools/jupyter.sh --port 8888",
     "@reboot ~/token_tools/jupyter.sh --port 8888",
     None),
    ('@reboot cd "$PWD" && jupyter lab --NotebookApp.token=\'\'',
     '@reboot cd "$PWD" && jupyter lab --NotebookApp.token=<empty>',
     None),
    # A URL's user and password are hidden wherever the report prints a
    # line.
    ("@reboot curl -s https://zqMgkx:zqMhvw@backup.example.test/up",
     "@reboot curl -s https://<userinfo not shown>@backup.example.test/<path not shown>",
     "zqMgkx:zqMhvw"),
    # Credentials in a URL's query, userinfo, path or proxy, in curl -u and
    # -H, sshpass -p and an environment assignment, and after a cron %.
    ("@reboot curl -s https://ops.example.test/?token=zqNgkm@zqNhnr",
     "@reboot curl -s https://<not shown: an @ after the host>",
     "zqNgkm zqNhnr"),
    ("@reboot curl https://zqOgkm:'zqOh&nr'@nas.example.test/up",
     "@reboot curl https://<userinfo not shown>@nas.example.test/<path not shown>",
     "zqOgkm zqOh&nr"),
    ("@reboot curl -fsS https://hc.example.test/zqPgkm-zqPhnr",
     "@reboot curl -fsS https://hc.example.test/<path not shown>",
     "zqPgkm-zqPhnr"),
    ("@reboot curl -x zqQgkm:zqQhnr@proxy.example.test:3128 https://h.example.test",
     "@reboot curl -x <userinfo not shown>@proxy.example.test:3128 https://h.example.test",
     "zqQgkm:zqQhnr"),
    ("@reboot curl -u zqRgkm:zqRhnr https://h.example.test",
     "@reboot curl -u <set, not shown> https://h.example.test",
     "zqRgkm:zqRhnr"),
    ("@reboot curl -uzqSgkm:zqShnr https://h.example.test",
     "@reboot curl -u <set, not shown> https://h.example.test",
     "zqSgkm:zqShnr"),
    ("@reboot API_KEY=zqTgkm python3 run.py",
     "@reboot API_KEY=<set, not shown> <rest not shown>",
     "zqTgkm"),
    ("@reboot curl -H 'Authorization: Bearer zqUgkm' https://h.example.test",
     "@reboot curl -H 'Authorization <set, not shown> <rest not shown>",
     "zqUgkm"),
    ("@reboot curl -H 'X-Api-Key: zqVgkm' https://h.example.test",
     "@reboot curl -H 'X-Api-Key <set, not shown> <rest not shown>",
     "zqVgkm"),
    ("@reboot sshpass -p zqWgkm ssh jetson@h.example.test",
     "@reboot sshpass <set, not shown> <rest not shown>",
     "zqWgkm"),
    ("@reboot openssl enc -k x -in a %zqXgkm%more",
     "@reboot openssl enc -k x -in a %<stdin not shown>",
     "zqXgkm"),
    ("@reboot echo 100\\%done && curl -u zqYgkm:zqYhnr h.example.test",
     "@reboot echo 100\\%done && curl -u <set, not shown> h.example.test",
     "zqYgkm:zqYhnr"),
    # A name in a URL's query still withholds the rest of the line ...
    ('@reboot curl -s "https://h.example.test/x?password=zqDgkm zqDhnr"',
     '@reboot curl -s "https://h.example.test/<path not shown><set, not shown> <rest not shown>',
     "zqDgkm zqDhnr"),
    ('@reboot wget "https://h.example.test/?token=zqEgkm zqEhnr"',
     '@reboot wget "https://h.example.test/<path not shown><set, not shown> <rest not shown>',
     "zqEgkm zqEhnr"),
    # ... a password holding an @, combined short flags ...
    ("@reboot curl -u zqFgkm:p@zqFhnr https://h.example.test",
     "@reboot curl -u <set, not shown> https://h.example.test",
     "zqFgkm zqFhnr"),
    ("@reboot curl -uzqGgkm:p@zqGhnr https://h.example.test",
     "@reboot curl -u <set, not shown> https://h.example.test",
     "zqGgkm zqGhnr"),
    ("@reboot curl -fsSu zqHgkm:zqHhnr https://h.example.test",
     "@reboot curl -fsSu <set, not shown> https://h.example.test",
     "zqHgkm:zqHhnr"),
    ("@reboot curl -x 'zqIgkm:zqIhnr@proxy.example.test:3128' https://h.example.test",
     "@reboot curl -x '<userinfo not shown>@proxy.example.test:3128' https://h.example.test",
     "zqIgkm:zqIhnr"),
    # ... and one line per name stem.
    ("@reboot DB_PASS=zqJgkm run", "@reboot DB_PASS=<set, not shown> <rest not shown>", "zqJgkm"),
    ("@reboot run --credential zqKgkm", "@reboot run --credential <set, not shown>", "zqKgkm"),
    ("@reboot run --aws_sig=zqLgkm", "@reboot run --aws_sig=<set, not shown>", "zqLgkm"),
    ("@reboot run --sig-v4 zqMgkr", "@reboot run --sig-v4 <set, not shown>", "zqMgkr"),
    ("@reboot run --key_file zqNgkr", "@reboot run --key_file <set, not shown>", "zqNgkr"),
    ("@reboot curl --proxy-user zqOgkr h.example.test",
     "@reboot curl --proxy-user <set, not shown> <rest not shown>", "zqOgkr"),
    ("@reboot rsync --user zqPgkr h.example.test",
     "@reboot rsync --user <set, not shown> <rest not shown>", "zqPgkr"),
    ("@reboot curl -H 'Cookie: sid=zqQgkr' h.example.test",
     "@reboot curl -H 'Cookie <set, not shown> <rest not shown>", "zqQgkr"),
    ("@reboot run --session zqRgkr", "@reboot run --session <set, not shown>", "zqRgkr"),
    # Quoted -u values (also holding an @ or a blank), smbclient's
    # user%pass, and stems that no other stem in the line matches.
    ('@reboot curl -u "zqAgkr:p@zqAhmt" https://h.example.test',
     "@reboot curl -u <set, not shown> https://h.example.test", "zqAgkr zqAhmt"),
    ("@reboot curl -u 'zqBgkr:p@zqBhmt' https://h.example.test",
     "@reboot curl -u <set, not shown> https://h.example.test", "zqBgkr zqBhmt"),
    ('@reboot curl -su "zqCgkr:p@zqChmt" https://h.example.test',
     "@reboot curl -su <set, not shown> https://h.example.test", "zqCgkr zqChmt"),
    ("@reboot curl -u 'zqDgkr:pa zqDhmt' https://h.example.test",
     "@reboot curl -u <set, not shown> https://h.example.test", "zqDgkr zqDhmt"),
    ("@reboot smbclient //nas/share -U zqEgkr\\%zqEhmt -c ls",
     "@reboot smbclient //nas/share -U <set, not shown> -c ls", "zqEgkr zqEhmt"),
    ("@reboot python3 -u run.py", "@reboot python3 -u run.py", None),
    # A double-quoted value holding a blank, and date formats,
    # which are not users.
    ('@reboot curl -u "zqJgkr:pa zqJhmt" https://h.example.test',
     "@reboot curl -u <set, not shown> https://h.example.test", "zqJgkr zqJhmt"),
    ("@reboot TZ=UTC date -u +%s > /x", "@reboot TZ=UTC date -u +%<stdin not shown>", None),
    ("@reboot smbclient //nas/s -U zqKgkr%zqKhmt -c ls",
     "@reboot smbclient //nas/s -U <set, not shown><stdin not shown>", "zqKgkr zqKhmt"),
    (r"@reboot tar czf /l/$(date -u +\%F).tgz x", r"@reboot tar czf /l/$(date -u +\%F).tgz x", None),
    ("@reboot BEARER=zqFgkr run", "@reboot BEARER=<set, not shown> <rest not shown>", "zqFgkr"),
    ("@reboot APIKEY=zqGgkr run", "@reboot APIKEY=<set, not shown> <rest not shown>", "zqGgkr"),
    ("@reboot KEY_ID=zqHgkr run", "@reboot KEY_ID=<set, not shown> <rest not shown>", "zqHgkr"),
    ("@reboot SIG_V4=zqIgkr run", "@reboot SIG_V4=<set, not shown> <rest not shown>", "zqIgkr"),
]

SLEEP = "import time; time.sleep(120)"

# (argv, secrets, expected end of the report line with /proc/PID/cmdline,
# expected end without it). Each process carries synthetic credentials
# and the word jupyter, so pgrep -f finds it.
CREDENTIAL_PROCESSES = [
    # Separate, space-containing, empty and multi-line values.
    ([sys.executable, "-c", SLEEP, "jupyter-lab", "--ServerApp.token", "zqPgkm",
      "--ServerApp.password=zqQhnr zqQjst", "--NotebookApp.token=",
      "--ServerApp.cookie_secret=zqRkvw\nzqRmxy", "--port=8888"],
     ["zqPgkm", "zqQhnr zqQjst", "zqRkvw\nzqRmxy"],
     "jupyter-lab --ServerApp.token <set, not shown> <rest not shown>",
     "jupyter-lab --ServerApp.token <set, not shown> <rest not shown>"),
    # An empty separate value: only the argument boundaries show it is
    # empty; ps joins it into two blanks.
    ([sys.executable, "-c", SLEEP, "jupyter-lab", "--ServerApp.token", "",
      "--ServerApp.password=zqSgrv"],
     ["zqSgrv"],
     "jupyter-lab --ServerApp.token <empty> <rest not shown>",
     "jupyter-lab --ServerApp.token <set, not shown>"),
    # sh -c passes the value as a later argument.
    (["/bin/sh", "-c", 'sleep 120; echo jupyter --ServerApp.token="$1"', "sh", "zqThkx"],
     ["zqThkx"],
     '--ServerApp.token=<set, not shown> <rest not shown>',
     '--ServerApp.token=<set, not shown> <rest not shown>'),
    # An unquoted value split into two arguments.
    ([sys.executable, "-c", SLEEP, "jupyter", "lab", "--ServerApp.password='zqUjmw",
      "zqUkpz'", "--port", "1"],
     ["zqUjmw zqUkpz"],
     "jupyter lab --ServerApp.password=<set, not shown> <rest not shown>",
     "jupyter lab --ServerApp.password=<set, not shown> <rest not shown>"),
    # Exact argument values are empty only when they are: a value that
    # starts with ; or a blank is set. Joined by ps, the shell
    # text rules still read them as empty.
    ([sys.executable, "-c", SLEEP, "jupyter-lab", "--ServerApp.token=;zqVgkm", "--port=8888"],
     ["zqVgkm"],
     "jupyter-lab --ServerApp.token=<set, not shown> <rest not shown>",
     "jupyter-lab --ServerApp.token=<empty> <rest not shown>"),
    ([sys.executable, "-c", SLEEP, "jupyter-lab", "--ServerApp.token= zqWhkm", "--port=8888"],
     ["zqWhkm"],
     "jupyter-lab --ServerApp.token=<set, not shown> <rest not shown>",
     "jupyter-lab --ServerApp.token=<empty> <rest not shown>"),
    # A script that starts with an empty assignment keeps the shell rules
    # on both paths.
    (["/bin/sh", "-c", "JUPYTER_TOKEN='' sleep 120; echo jupyter"],
     [],
     "JUPYTER_TOKEN=<empty> <rest not shown>",
     "JUPYTER_TOKEN=<empty> <rest not shown>"),
    # traitlets strips one pair of quotes, so a literal '' is an empty token.
    ([sys.executable, "-c", SLEEP, "jupyter-lab", "--ServerApp.token=''", "--port=8888"],
     [],
     "jupyter-lab --ServerApp.token=<empty> <rest not shown>",
     "jupyter-lab --ServerApp.token=<empty> <rest not shown>"),
    # A URL's user, password and path, in an argument of its own.
    ([sys.executable, "-c", SLEEP, "jupyter-lab", "--hub=https://zqOgkr:zqOhmt@hub.example.test/x"],
     ["zqOgkr:zqOhmt"],
     "jupyter-lab --hub=https://<userinfo not shown>@hub.example.test/<path not shown>",
     "jupyter-lab --hub=https://<userinfo not shown>@hub.example.test/<path not shown>"),
    # curl -u user:pass and sshpass -p, as separate arguments.
    ([sys.executable, "-c", SLEEP, "jupyter", "curl", "-u", "zqPgkr:zqPhmt", "https://h.example.test"],
     ["zqPgkr:zqPhmt"],
     "jupyter curl -u <set, not shown> https://h.example.test",
     "jupyter curl -u <set, not shown> https://h.example.test"),
    ([sys.executable, "-c", SLEEP, "jupyter", "sshpass", "-p", "zqQgkr", "ssh", "h.example.test"],
     ["zqQgkr"],
     "jupyter sshpass <set, not shown> <rest not shown>",
     "jupyter sshpass <set, not shown> <rest not shown>"),
    # Attached, combined and @-holding -u values, and -u inside an sh -c
    # script.
    ([sys.executable, "-c", SLEEP, "jupyter", "curl", "-uzqRgkr:zqRhmt", "https://h.example.test"],
     ["zqRgkr:zqRhmt"],
     "jupyter curl -u <set, not shown> https://h.example.test",
     "jupyter curl -u <set, not shown> https://h.example.test"),
    ([sys.executable, "-c", SLEEP, "jupyter", "curl", "-su", "zqSgkr:zqShmt", "https://h.example.test"],
     ["zqSgkr:zqShmt"],
     "jupyter curl -su <set, not shown> https://h.example.test",
     "jupyter curl -su <set, not shown> https://h.example.test"),
    ([sys.executable, "-c", SLEEP, "jupyter", "curl", "-u", "zqUgkr:p@zqUhmt", "https://h.example.test"],
     ["zqUgkr zqUhmt"],
     "jupyter curl -u <set, not shown> https://h.example.test",
     "jupyter curl -u <set, not shown> https://h.example.test"),
    (["/bin/sh", "-c", "sleep 120; echo jupyter curl -u zqTgkr:zqThmt https://h.example.test"],
     ["zqTgkr:zqThmt"],
     "jupyter curl -u <set, not shown> https://h.example.test",
     "jupyter curl -u <set, not shown> https://h.example.test"),
]

# The redactor in inventory.sh, run directly in argv mode.
REDACT_AWK = re.search(r"^REDACT_AWK='\n(.*?)^'$", SCRIPT.read_text(), re.S | re.M).group(1)

# (arguments of one command line, expected redacted line). A script
# argument that starts with an assignment keeps the shell text rules; only
# an option argument is judged by its exact bytes.
ARGV_CASES = [
    (["/bin/sh", "-c", "JUPYTER_TOKEN='' jupyter lab; wait"],
     "/bin/sh -c JUPYTER_TOKEN=<empty> <rest not shown>"),
    (["/bin/sh", "-c", "JUPYTER_TOKEN=\"\" jupyter lab"],
     "/bin/sh -c JUPYTER_TOKEN=<empty> <rest not shown>"),
    (["/bin/sh", "-c", "JUPYTER_TOKEN= jupyter lab"],
     "/bin/sh -c JUPYTER_TOKEN=<empty> <rest not shown>"),
    (["/bin/sh", "-c", "JUPYTER_TOKEN=zqYbnm jupyter lab"],
     "/bin/sh -c JUPYTER_TOKEN=<set, not shown> <rest not shown>"),
    (["jupyter-lab", "--ServerApp.token=;zqZcpq", "--port=8888"],
     "jupyter-lab --ServerApp.token=<set, not shown> <rest not shown>"),
    (["jupyter-lab", "--ServerApp.token= zqZdrs"],
     "jupyter-lab --ServerApp.token=<set, not shown>"),
    (["jupyter-lab", "--ServerApp.token=''"],
     "jupyter-lab --ServerApp.token=<empty>"),
    (["jupyter-lab", "--ServerApp.token="],
     "jupyter-lab --ServerApp.token=<empty>"),
    # -u after other flags, a % value, -u attached,
    # and -u inside one sh -c argument.
    (["curl", "-su", "zqXgkm:zqXhnr", "h"], "curl -su <set, not shown> h"),
    (["smbclient", "-U", "zqWgkm%zqWhnr"], "smbclient -U <set, not shown>"),
    (["curl", "-UzqVgkm%zqVhnr", "h"], "curl -U <set, not shown> h"),
    (["/bin/sh", "-c", "curl -u zqYgkm:zqYhnr h"], "/bin/sh -c curl -u <set, not shown> h"),
    # A date format after -u, and a quoted user the URL rule hid.
    (["date", "-u", "+%F"], "date -u +%F"),
    (["date", "-u+%F"], "date -u+%F"),
    (["curl", "-uzqAgkm:pa<zqAhnr"], "curl -u <set, not shown>"),
    (["curl", "-u", '"<userinfo not shown>@zqUhnr"'], "curl -u <set, not shown>"),
]

# (line, expected line) for hide_url_parts.
URL_PART_CASES = [
    ("curl https://zqPuser:zqPpass@b.example.test/x",
     "curl https://<userinfo not shown>@b.example.test/<path not shown>"),
    ("x https://zqQuser:zqQpa/zqQss@h.example.test",
     "x https://<not shown: an @ after the host>"),
    ("x https://zqRuser:zqRp@zqRss@h.example.test/q",
     "x https://<userinfo not shown>@h.example.test/<path not shown>"),
    ("ftp://zqSuser@one.example.test and sftp://zqTuser:zqTpass@two.example.test/",
     "ftp://<userinfo not shown>@one.example.test and sftp://<userinfo not shown>@two.example.test/"),
    ("'https://zqUuser:zqUpass@q.example.test' \"https://zqVuser@r.example.test\"",
     "'https://<userinfo not shown>@q.example.test' \"https://<userinfo not shown>@r.example.test\""),
    ("x https://api.example.test/v1?token=zqWa@zqWb&x=1",
     "x https://<not shown: an @ after the host>"),
    ("x https://h.example.test/bot123:zqXtok/send?chat=1",
     "x https://h.example.test/<path not shown>"),
    ("x https://h.example.test?key=zqYkey#frag",
     "x https://h.example.test/<path not shown>"),
    ("x http_proxy=zqZuser:zqZpass@proxy.example.test:3128",
     "x http_proxy=<userinfo not shown>@proxy.example.test:3128"),
    ("x -x zqAgkm:p@zqAhnr@proxy.example.test:3128",
     "x -x <userinfo not shown>@proxy.example.test:3128"),
    ("x -x 'zqBgkm:zqBhnr@proxy.example.test:3128'",
     "x -x '<userinfo not shown>@proxy.example.test:3128'"),
    ('x http_proxy="zqCgkm:zqChnr@h.example.test"',
     'x http_proxy="<userinfo not shown>@h.example.test"'),
    ("keep http://localhost:8888/ and https://h.example.test:8443 and mail me@example.test",
     "keep http://localhost:8888/ and https://h.example.test:8443 and mail me@example.test"),
    ("keep ssh jetson@h.example.test and git@github.com:o/r.git",
     "keep ssh jetson@h.example.test and git@github.com:o/r.git"),
    # grep -n's line number before @reboot is not a user.
    ("1:@reboot sleep 3", "1:@reboot sleep 3"),
    # A user ending in - is still a user ...
    ("x https_proxy=svc-:zqEhnr@proxy.example.test:3128",
     "x https_proxy=<userinfo not shown>@proxy.example.test:3128"),
    ("x -x bkp-:zqFhnr@proxy.example.test:3128", "x -x <userinfo not shown>@proxy.example.test:3128"),
    ("keep dbus-<colon>//@ as it is", "keep dbus-<colon>//@ as it is"),
    # A raw \x01 in the text reads as a blank, so it cannot pose as the
    # D-Bus marker on a second pass.
    ("x dbus-\x01:1.4-a@0.service", "x dbus- :1.4-a@0.service"),
    ("x http_proxy=dbus-:zqGhnr@proxy.example.test", "x http_proxy=<userinfo not shown>@proxy.example.test"),
    # ... but a D-Bus user unit is not user:pass@.
    ("dbus-:1.4-org.gnome.Shell.CalendarServer@0.service loaded active running x",
     "dbus-:1.4-org.gnome.Shell.CalendarServer@0.service loaded active running x"),
    # The one shape that changed on a second pass in 40,000 fuzzed lines.
    (':https://<userinfo not shown>@"/:<x:y@',
     ':https://<userinfo not shown>@"/<path not shown><x:y@'),
]

# A shim for ss with canned output per argument list. __A__
# and __B__ are live processes the test starts, __C__ one that has ended.
SS_SHIM = """#!/bin/sh
case "$*" in
  "-tulpn")
    echo 'Netid State  Recv-Q Send-Q Local Address:Port Peer Address:Port Process'
    echo 'tcp   LISTEN 0      128    0.0.0.0:5000       0.0.0.0:*         users:(("python3",pid=__A__,fd=3))'
    echo 'tcp   LISTEN 0      128    0.0.0.0:2323       0.0.0.0:*         users:(("x",pid=__C__,fd=3))'
    echo 'tcp   LISTEN 0      128    0.0.0.0:22         0.0.0.0:*'
    echo 'udp   UNCONN 0      0      0.0.0.0:5353       0.0.0.0:*'
    echo 'tcp   ESTAB  0      0      0.0.0.0:8888       10.0.0.9:40000' ;;
  "-tunp state established")
    echo 'Netid Recv-Q Send-Q Local Address:Port Peer Address:Port Process'
    echo 'tcp   0      0      192.168.50.5:5000  192.168.50.10:50000 users:(("python3",pid=__B__,fd=7))' ;;
  *) exit 1 ;;
esac
"""

# Waveshare-like code under $HOME/ugv_jetson. The Python
# environment, .git, node_modules, a file of 1 MiB and a symlink out of the
# tree must not be read.
CODE_FILES = {
    "app.py": (
        'API = "https://zqWgkm:zqWhnr@api.example.test:8443/v1?key=zqWjst"\n'
        "SOCK = 'ws://192.168.50.5:5000/socket'\n"
        'BUILT = "http://" + ip + ":5000"\n'
        'HOOK = "https://hooks.example.test/zqXkvw@x"\n'
        'AGAIN = "https://API.Example.test:8443/v2"\n'
        'CAM = "rtsp://zqMgkm:2024,zqMhnr@cam.example.test:554/"\n'
        'BADPW = "https://zqNgkm:1234/zqNhnr@evil.example.test/p"\n'
        "QUOTED = 'https://quoted.example.test'\n"
        "# see https://www.waveshare.example.test.\n"
        'LOCAL = "file:///etc/zqOgkm"\n'
        'LONG = "https://' + "a" * 64 + '.example.test"\n'
        'V6 = "http://[fe80::1]:8080/x"\n'
        'CUT = "https://zqPgkm:12/zqPhnr;zqPjst@evil2.example.test/p"\n'
        'TICK = "https://zqQgkm:1234\'x@cam2.example.test/"\n'
        'TOK = "https://Zm9vYmFy/zqRgkm@api2.example.test/"\n'
        'PORT = "https://zqSgkm:99999"\n'
        'SPLIT = "rtsp://zqTgkm:888888" + "@192.168.1.64:554/s"\n'
        'CAT1 = "rtsp://zqVgkm:12345" + "@192.168.1.65:554/s"\n'
        'CAT2 = "rtsp://zqWgkm:1234" "@cam3.example.test"\n'
        'NAME = "https://' + ("a" * 63 + ".") * 3 + "a" * 62 + '"\n'),
    "crlf.yaml": "url: https://crlf.example.test\r\n",
    "static/index.html": '<script src="https://cdn.example.test/npm/lib@5.3.0/x.js"></script>\n',
    "m1.py": "U = 'https://many.example.test'\n",
    "m2.py": "U = 'https://many.example.test'\n",
    "m3.py": "U = 'https://many.example.test'\n",
    "m4.py": "U = 'https://many.example.test'\n",
    "we\nird\tname.py": "U = 'https://weird.example.test'\n",
    "ugv-env/lib/site.py": 'INDEX = "https://pypi.example.test/simple"\n',
    ".git/config": "url = https://git.example.test/zqYmxy\n",
    "node_modules/x.js": 'U = "https://npm.example.test"\n',
    "big.js": 'U = "https://big.example.test"\n' + "x" * (1 << 20),
}

CODE_EXPECTED = [
    "    1  file://<no host>  (app.py)",
    "    1  http://<not a literal host>  (app.py)",
    "    1  http://[fe80::1]:8080  (app.py)",
    "    3  https://<not a literal host>  (app.py)",
    "    4  https://<not shown: an @ after the host>  (app.py)",
    "    2  https://api.example.test:8443  (app.py)",
    "    1  https://cdn.example.test  (static/index.html)",
    "    1  https://crlf.example.test  (crlf.yaml)",
    "    1  https://hooks.example.test  (app.py)",
    "    4  https://many.example.test  (m1.py, m2.py, m3.py, +1 more)",
    "    1  https://quoted.example.test  (app.py)",
    "    1  https://weird.example.test  (we?ird?name.py)",
    "    1  https://www.waveshare.example.test  (app.py)",
    "    4  rtsp://<not shown: an @ after the host>  (app.py)",
    "    1  ws://192.168.50.5:5000  (app.py)",
]

# The rest of the static checks read this text.
URL_READ_PERL = re.search(r"^URL_READ_PERL='\n(.*?)^'$", SCRIPT.read_text(), re.S | re.M).group(1)

CRONTAB_BASELINE = """\
# zqZgkm https://zqZhnr:zqZjst@old.example.test
   # zqKgkm an indented comment
MAILTO=zqHgkm@example.test
*/5 * * * * curl -s https://zqAgkx:zqAhmw@backup.example.test/up --password zqAjnp

0 3 * * * openssl enc -k x %zqJgkm
@reboot curl -s https://zqBgkr:zqBhmt@boot.example.test/ping
"""

CRONTAB_BASELINE_EXPECTED = """\
$ crontab -l (entries only, redacted)
MAILTO=<set, not shown>
*/5 * * * * curl -s https://<userinfo not shown>@backup.example.test/<path not shown> --password <set, not shown>
0 3 * * * openssl enc -k x %<stdin not shown>
@reboot curl -s https://<userinfo not shown>@boot.example.test/<path not shown>
"""

# The -o report writer in inventory.sh.
WRITE_NEW_FILE = re.search(r"^WRITE_NEW_FILE='\n(.*?)^'$", SCRIPT.read_text(), re.S | re.M).group(1)

# The perl fallback in bounded(), as the script runs it with its limit.
PERL_FALLBACK = re.search(
    r"perl -e '(.*?)' 10 \"\$@\"", SCRIPT.read_text(), re.S).group(1)


def fragments(secret: str) -> set[str]:
    """The whole secret, each part of it, and every 4-character run of a part."""
    parts = [p for p in re.split(r"[\s:']+", secret) if p.startswith("zq")]
    runs = {p[i:i + 4] for p in parts for i in range(len(p) - 3)}
    return {secret, *parts, *runs}


class InventoryTest(unittest.TestCase):

    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        tmp = Path(self._tmp.name).resolve()
        self.home = tmp / "home"
        self.work = tmp / "work"
        self.outside = tmp / "outside"
        self.shims = tmp / "shims"
        self.marker = tmp / "forbidden-calls.log"
        for d in (self.home, self.work, self.outside, self.shims):
            d.mkdir()
        for name in FORBIDDEN:
            self._shim(name, '#!/bin/sh\necho "$0 $*" >> "$INVENTORY_TEST_MARKER"\nexit 1\n')

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def _shim(self, name: str, body: str) -> None:
        path = self.shims / name
        path.write_text(body)
        path.chmod(0o755)

    def _fake_crontab(self, content: str) -> None:
        data = self.shims / "crontab.txt"
        data.write_text(content)
        self._shim("crontab", f'#!/bin/sh\n[ "$1" = "-l" ] || exit 1\ncat "{data}"\n')

    def _run(self, *args: str, timeout: int = 180, extra_env: dict | None = None,
             ignore_sigpipe: bool = False, on_stdin: bool = False,
             script: str | None = None, cwd: Path | None = None) -> subprocess.CompletedProcess:
        env = dict(os.environ)
        env["HOME"] = str(self.home)
        env["PATH"] = f"{self.shims}{os.pathsep}{env.get('PATH', '')}"
        env["INVENTORY_TEST_MARKER"] = str(self.marker)
        env.update(extra_env or {})
        # on_stdin feeds the script as `bash -s -- ARGS < inventory.sh`,
        # as `ssh rover 'bash -s' < inventory.sh` does, so $0 is plain "bash".
        argv = ["bash", "-s", "--", *args] if on_stdin else [BASH, script or str(SCRIPT), *args]
        # Python ignores SIGPIPE itself; without restoring signals the
        # script starts with it ignored, as under systemd.
        result = subprocess.run(
            argv, executable=BASH, cwd=cwd or self.work, env=env,
            input=SCRIPT.read_text() if on_stdin else None,
            capture_output=True, text=True, timeout=timeout, check=False,
            restore_signals=not ignore_sigpipe)
        self.assertFalse(
            self.marker.exists(),
            f"forbidden command called: {self.marker.read_text() if self.marker.exists() else ''}")
        return result

    def _assert_report(self, text: str) -> None:
        self.assertTrue(text.startswith("# robotics-stack rover inventory"), text[:200])
        self.assertRegex(text, r"(?m)^generated: \d{4}-\d\d-\d\dT\d\d:\d\d:\d\dZ$")
        headers = re.findall(r"(?m)^=== (.+) ===$", text)
        self.assertEqual(headers, SECTIONS)
        summary = text.split("=== Summary ===", 1)[1]
        for key in SUMMARY_KEYS:
            self.assertRegex(summary, rf"(?m)^{re.escape(key)}", f"summary lacks {key!r}")

    def _tree(self, root: Path) -> list[str]:
        return sorted(str(p.relative_to(root)) for p in root.rglob("*"))

    # -- stdout mode ---------------------------------------------------------

    def test_stdout_report_exits_0_with_every_section(self) -> None:
        result = self._run()
        self.assertEqual(result.returncode, 0, result.stderr)
        self._assert_report(result.stdout)
        self.assertEqual(self._tree(self.home), [])
        self.assertEqual(self._tree(self.work), [])

    def test_off_jetson_probes_degrade_to_not_found(self) -> None:
        if Path("/proc/device-tree/model").exists() or Path("/etc/nv_tegra_release").exists():
            self.skipTest("running on a Jetson")
        out = self._run().stdout
        self.assertIn("not found: /etc/nv_tegra_release", out)
        self.assertRegex(out, r"(?m)^L4T release: not found")
        self.assertRegex(out, r"(?m)^  none found \(/dev/ttyTHS\*\)$")

    # -- app.py autostart detection ------------------------------------------

    def test_active_app_py_crontab_line_is_flagged_and_token_hidden(self) -> None:
        self._fake_crontab(CRONTAB_ACTIVE)
        out = self._run().stdout
        self.assertRegex(out, r"(?m)^app\.py autostart: YES")
        self.assertNotIn("abc123notreal", out)
        self.assertIn("token=<set, not shown>", out)

    def test_commented_app_py_line_reads_as_disabled(self) -> None:
        self._fake_crontab(CRONTAB_DISABLED)
        out = self._run().stdout
        self.assertRegex(out, r"(?m)^app\.py autostart: no, the app\.py crontab line is commented out")
        self.assertIn("token=<empty>", out)

    # -- credential redaction ------------------------------------------------

    def _assert_no_secret(self, out: str, secrets: list[str]) -> None:
        self.assertNotRegex(out, r"zq[A-Z]")
        for secret in secrets:
            for fragment in sorted(fragments(secret)):
                self.assertNotIn(fragment, out)

    def test_crontab_credential_forms_never_reach_the_report(self) -> None:
        self._fake_crontab("".join(f"{line}\n" for line, _, _ in CREDENTIAL_FORMS))
        out = self._run().stdout
        for number, (_, expected, _) in enumerate(CREDENTIAL_FORMS, 1):
            self.assertIn(f"\n{number}:{expected}\n", out)
        self._assert_no_secret(out, [s for _, _, s in CREDENTIAL_FORMS if s])

    def test_live_process_credentials_never_reach_the_report(self) -> None:
        procs = []
        try:
            for argv, _, _, _ in CREDENTIAL_PROCESSES:
                procs.append(subprocess.Popen(argv, start_new_session=True))
            exact = [Path(f"/proc/{p.pid}/cmdline").exists() for p in procs]
            out = self._run().stdout
        finally:
            for p in procs:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        self._assert_no_secret(out, [s for _, secrets, _, _ in CREDENTIAL_PROCESSES
                                     for s in secrets])
        for p, has_proc, (_, _, with_proc, with_ps) in zip(procs, exact, CREDENTIAL_PROCESSES):
            line = next((ln for ln in out.splitlines() if re.match(rf"\s*{p.pid}\s", ln)), None)
            self.assertIsNotNone(line, f"process {p.args} is not in the report")
            self.assertTrue(line.endswith(with_proc if has_proc else with_ps), line)

    def test_argv_redactor_keeps_shell_rules_for_scripts(self) -> None:
        for args, expected in ARGV_CASES:
            with self.subTest(args=args):
                out = subprocess.run(
                    ["awk", "-v", "args=1", "-v", "q='", REDACT_AWK],
                    input="".join(a + "\n" for a in args),
                    capture_output=True, text=True, check=True).stdout
                self.assertEqual(out.rstrip("\n"), expected)
                self.assertNotIn("zq", out)

    def test_url_parts_rule(self) -> None:
        # A URL keeps only its scheme, host and port; running the rule
        # twice changes nothing more.
        funcs = "".join(
            re.search(rf"^{name}\(\) \{{\n.*?^\}}\n|^{name}\(\) \{{[^\n]*\}}\n", SCRIPT.read_text(),
                      re.S | re.M).group(0)
            for name in ("hide_url_users", "hide_url_paths", "hide_url_parts"))
        for text, expected in URL_PART_CASES:
            with self.subTest(text=text):
                once = subprocess.run([BASH, "-c", funcs + "hide_url_parts"],
                                      input=text + "\n", capture_output=True, text=True,
                                      check=True).stdout
                twice = subprocess.run([BASH, "-c", funcs + "hide_url_parts | hide_url_parts"],
                                       input=text + "\n", capture_output=True, text=True,
                                       check=True).stdout
                self.assertEqual(once.rstrip("\n"), expected)
                self.assertEqual(twice, once)
                self.assertNotRegex(once, r"zq[A-Z]")

    def test_root_is_refused(self) -> None:
        # As root, ss would name every process and crontab -l would show
        # root's crontab.
        self._shim("id", '#!/bin/sh\n[ "$1" = "-u" ] && { echo 0; exit 0; }\nexec /usr/bin/id "$@"\n')
        result = self._run()
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("not as root", result.stderr)
        self.assertEqual(result.stdout, "")

    def test_whole_report_hides_url_parts(self) -> None:
        # Output that never goes through redact, such as systemctl's,
        # still has URL parts withheld.
        self._shim("systemctl", (
            "#!/bin/sh\n"
            'case "$*" in *list-units*) echo "m.service loaded active running Mirror'
            ' https://zqGgkm:zqGhnr@m.example.test/zqGpth" ;; *) echo inactive ;; esac\n'))
        out = self._run().stdout
        self.assertIn("Mirror https://<userinfo not shown>@m.example.test/<path not shown>", out)
        self._assert_no_secret(out, ["zqGgkm:zqGhnr", "zqGpth"])

    def test_lidar_adapters_are_flagged_and_tagged(self) -> None:
        self._shim("lsusb", (
            "#!/bin/sh\n"
            'echo "Bus 001 Device 008: ID 1a86:55d3 QinHeng Electronics USB Single Serial"\n'))
        out = self._run().stdout
        self.assertIn("[flag] QinHeng USB serial (1a86:55d3): Bus 001 Device 008: ID 1a86:55d3", out)
        self.assertIn("[flag] CP210x USB-UART (10c4:ea60): not found", out)
        # summary_lidar itself, with its node and udev lookups stubbed: the
        # rover's /dev/ttyACM0 and udev database do not exist off-Jetson.
        func = re.search(r"^summary_lidar\(\) \{\n.*?^\}\n", SCRIPT.read_text(), re.S | re.M).group(0)
        stubs = (
            "usb_serial_nodes() { printf '%s\\n' /dev/ttyACM0 /dev/ttyUSB0 /dev/ttyUSB1; }\n"
            "udev_prop() { case $1:$2 in\n"
            "  /dev/ttyACM0:ID_VENDOR_ID) echo 1a86;; /dev/ttyACM0:ID_MODEL_ID) echo 55d3;;\n"
            "  /dev/ttyUSB0:ID_VENDOR_ID) echo 10c4;; /dev/ttyUSB0:ID_MODEL_ID) echo ea60;;\n"
            "  /dev/ttyUSB1:ID_VENDOR_ID) echo 0403;; /dev/ttyUSB1:ID_MODEL_ID) echo 6001;;\n"
            "esac; }\n"
            "describe_holders() { echo 'no visible holder'; }\n")
        lines = subprocess.run([BASH, "-c", stubs + func + "summary_lidar"],
                               capture_output=True, text=True, check=True).stdout.splitlines()
        self.assertEqual(lines, [
            "  /dev/ttyACM0  usb 1a86:55d3 QinHeng, a USB adapter seen on a D500 LiDAR"
            " (2026-11-05); no visible holder",
            "  /dev/ttyUSB0  usb 10c4:ea60 CP210x, a possible D500 LiDAR adapter;"
            " no visible holder",
            "  /dev/ttyUSB1  usb 0403:6001; no visible holder",
        ])

    # -- network baseline ----------------------------------------------------

    @staticmethod
    def _baseline(out: str) -> str:
        return out.split("=== Network baseline ===", 1)[1].split("=== Summary ===", 1)[0]

    def test_baseline_names_the_processes_behind_sockets(self) -> None:
        gone = subprocess.Popen([sys.executable, "-c", "pass"])
        gone.wait()
        procs = [subprocess.Popen(
            [sys.executable, "-c", SLEEP, "app.py",
             "--server=https://zqCgkm:zqChnr@cloud.example.test/v1",
             "--ServerApp.token", "zqDjst"], start_new_session=True),
            subprocess.Popen([sys.executable, "-c", SLEEP, "peer.py"], start_new_session=True)]
        try:
            self._shim("ss", SS_SHIM.replace("__A__", str(procs[0].pid))
                       .replace("__B__", str(procs[1].pid)).replace("__C__", str(gone.pid)))
            out = self._run().stdout
        finally:
            for p in procs:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
        base = self._baseline(out)
        self.assertIn("0.0.0.0:5000", base)
        self.assertIn("192.168.50.10:50000", base)
        lines = [ln for ln in base.splitlines() if re.match(rf"\s*{procs[0].pid}\s", ln)]
        self.assertEqual(len(lines), 1, base)
        self.assertIn("--server=https://<userinfo not shown>@cloud.example.test/<path not shown>",
                      lines[0])
        self.assertTrue(lines[0].endswith("--ServerApp.token <set, not shown>"), lines[0])
        self.assertRegex(base, rf"(?m)^\s*{procs[1].pid}\s.*peer\.py$")
        self.assertIn(f"\npid {gone.pid} (gone)\n", base)
        # One ss snapshot each: the section no longer runs ss -ltn, and the
        # summary counts the same output. 2323 is not port 23.
        self.assertRegex(out, r"(?m)^network: 5 TCP/UDP sockets listening or bound, 1 established; "
                              r"TCP 23 \(container SSH\) no, 5000 \(app\.py\) yes, "
                              r"5100 \(ROS web tool\) no, 8888 \(JupyterLab\) no$")
        self._assert_no_secret(out, ["zqCgkm:zqChnr", "zqDjst"])

    def test_baseline_crontab_drops_comments_and_hides_url_credentials(self) -> None:
        self._fake_crontab(CRONTAB_BASELINE)
        out = self._run().stdout
        base = self._baseline(out)
        self.assertIn(CRONTAB_BASELINE_EXPECTED, base)
        self.assertNotIn("old.example.test", base)
        self._assert_no_secret(out, ["zqZgkm", "zqZhnr:zqZjst", "zqKgkm", "zqHgkm", "zqAgkx:zqAhmw",
                                     "zqAjnp", "zqJgkm", "zqBgkr:zqBhmt"])

    def test_baseline_lists_url_hosts_in_waveshare_code_only(self) -> None:
        code = self.home / "ugv_jetson"
        for rel, text in CODE_FILES.items():
            path = code / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text)
        (self.outside / "secret.py").write_text('S = "https://zqEgrv.example.test"\n')
        (code / "link.py").symlink_to(self.outside / "secret.py")
        out = self._run().stdout
        block = self._baseline(out).split("--- URL hosts in Waveshare's code", 1)[1]
        lines = [ln for ln in block.splitlines() if "://" in ln and not ln.startswith("$")]
        self.assertEqual(lines, CODE_EXPECTED)
        self.assertRegex(out, r"(?m)^URL hosts in Waveshare's code: 10 literal, 5 hidden or not literal$")
        for gone in ("pypi.", "git.example", "npm.", "big.", "/v1", "/socket", "lib.js", "evil.",
                     "cam.example", "/etc/", "evil2.", "cam2.", "api2.", "888888", "99999", "12345",
                     "1234", "cam3."):
            self.assertNotIn(gone, block)
        self.assertNotIn("zm9vymfy", block.lower())
        self._assert_no_secret(out, ["zqWgkm:zqWhnr", "zqWjst", "zqXkvw", "zqYmxy", "zqEgrv",
                                     "zqMgkm", "zqMhnr", "zqNgkm", "zqNhnr", "zqOgkm"])
        self.assertEqual(self._tree(self.outside), ["secret.py"])

    def test_baseline_notes_unreadable_files_and_keeps_the_rest(self) -> None:
        # One unreadable file once made awk drop the rest of its batch.
        if os.geteuid() == 0:
            self.skipTest("root reads every file")
        code = self.home / "ugv_jetson"
        (code / "locked").mkdir(parents=True)
        for i in range(30):
            (code / f"f{i:02}.py").write_text(f"U = 'https://h{i:02}.example.test'\n")
        (code / "a-locked.py").write_text("U = 'https://zqFgkm.example.test'\n")
        (code / "a-locked.py").chmod(0)
        (code / "locked" / "x.py").write_text("U = 'https://zqFhnr.example.test'\n")
        (code / "locked").chmod(0)
        try:
            out = self._run().stdout
        finally:
            (code / "locked").chmod(0o755)
        block = self._baseline(out).split("--- URL hosts in Waveshare's code", 1)[1]
        self.assertEqual(len([ln for ln in block.splitlines() if ".example.test" in ln]), 30)
        self.assertIn("[note] not read (unreadable, not a regular file, or 1 MiB or more when opened):"
                      " a-locked.py", block)
        self.assertRegex(block, r"(?m)^\[note\] .*locked.*Permission denied")
        self.assertRegex(out, r"(?m)^URL hosts in Waveshare's code: 30 literal, 0 hidden or not "
                              r"literal; 1 file not read; 1 find error$")
        lines = block.splitlines()
        last_host = max(i for i, ln in enumerate(lines) if ".example.test" in ln)
        first_note = min(i for i, ln in enumerate(lines) if ln.startswith("[note] not read"))
        self.assertLess(last_host, first_note)
        self._assert_no_secret(out, ["zqFgkm", "zqFhnr"])

    def test_baseline_does_not_follow_a_symlinked_code_root(self) -> None:
        (self.outside / "code").mkdir()
        (self.outside / "code" / "app.py").write_text("U = 'https://zqGhkm.example.test'\n")
        (self.home / "ugv_jetson").symlink_to(self.outside / "code")
        out = self._run().stdout
        self.assertIn(f"a symlink to {self.outside / 'code'}; not scanned", self._baseline(out))
        self.assertRegex(out, r"(?m)^URL hosts in Waveshare's code: not scanned ")
        self._assert_no_secret(out, ["zqGhkm"])

    def test_baseline_scan_is_bounded(self) -> None:
        (self.home / "ugv_jetson").mkdir()
        for name, shim in (("stops on TERM", "#!/bin/sh\nexec sleep 60\n"),
                           ("ignores TERM", "#!/bin/sh\ntrap '' TERM\nwhile :; do sleep 1; done\n")):
            with self.subTest(find=name):
                self._shim("find", shim)
                started = time.monotonic()
                out = self._run(timeout=90).stdout
                self.assertLess(time.monotonic() - started, 60)
                self.assertIn("[note] the scan stopped at the 10 s limit; the list is incomplete", out)
                self.assertRegex(out, r"(?m)^URL hosts in Waveshare's code: 0 literal, 0 hidden or not "
                                      r"literal; incomplete \(10 s limit\)$")

    def test_failed_ss_reads_unknown(self) -> None:
        self._shim("ss", "#!/bin/sh\necho 'Cannot open netlink socket' >&2\nexit 1\n")
        out = self._run().stdout
        self.assertRegex(out, r"(?m)^network: unknown \(ss failed\)$")
        self.assertIn("(exit 1)", self._baseline(out))

    def test_file_reader_reads_only_small_regular_files(self) -> None:
        # URL_READ_PERL on its own: a FIFO, a symlink, a 1 MiB file and a
        # device are not read; \001 and CR in a file read as blanks, and a
        # last line without a newline gets one.
        root = self.home / "r"
        root.mkdir()
        (root / "a.py").write_text("\x01fake\nhttps://a.example.test")
        (root / "b.py").write_bytes(b"x\r\n")
        os.mkfifo(root / "fifo.py")
        (self.outside / "t.py").write_text("S\n")
        (root / "link.py").symlink_to(self.outside / "t.py")
        (root / "big.py").write_bytes(b"x" * (1 << 20))
        args = [str(root / n) for n in ("a.py", "b.py", "fifo.py", "link.py", "big.py")] + ["/dev/null"]
        out = subprocess.run(["perl", "-e", URL_READ_PERL, str(root), *args],
                             capture_output=True, text=True, timeout=10, check=True).stdout
        self.assertEqual(out, "\x01a.py\n fake\nhttps://a.example.test\n\x01b.py\nx \n\x01!fifo.py\n"
                              "\x01!link.py\n\x01!big.py\n\x01!/dev/null\n")

    def test_no_home_still_reports(self) -> None:
        env = {"PATH": f"{self.shims}{os.pathsep}/usr/bin:/bin",
               "INVENTORY_TEST_MARKER": str(self.marker)}
        result = subprocess.run([BASH, str(SCRIPT)], cwd=self.work, env=env, capture_output=True,
                                text=True, timeout=180, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertRegex(result.stdout, r"(?m)^URL hosts in Waveshare's code: not found \(HOME is not set\)$")
        self.assertIn("$ scan ~/ugv_jetson for scheme://host", result.stdout)
        with_o = subprocess.run([BASH, str(SCRIPT), "-o", str(self.work)], cwd=self.work, env=env,
                                capture_output=True, text=True, timeout=60, check=False)
        self.assertEqual(with_o.returncode, 2)
        self.assertIn("cannot resolve $HOME", with_o.stderr)
        self.assertNotIn("unbound variable", with_o.stderr)
        # A relative HOME would put "under $HOME" in the current directory.
        (self.work / "sub").mkdir()
        relative = subprocess.run([BASH, str(SCRIPT), "-o", "sub/"], cwd=self.work,
                                  env=dict(env, HOME="."), capture_output=True, text=True,
                                  timeout=60, check=False)
        self.assertEqual(relative.returncode, 2)
        self.assertIn("not set to an absolute path", relative.stderr)
        self.assertEqual(self._tree(self.work), ["sub"])
        self.assertFalse(self.marker.exists(), "forbidden command called")

    def _service_shims(self, docker_service: str, ps_rc: int = 0) -> Path:
        calls = Path(self._tmp.name) / "calls.log"
        self._shim("systemctl", (
            "#!/bin/sh\n"
            f'case "$*" in "is-active docker.service") echo {docker_service} ;;\n'
            f'  "is-active systemd-resolved.service") echo {docker_service} ;;\n'
            "  *) echo inactive ;; esac\n"))
        self._shim("docker", (
            "#!/bin/sh\n"
            '[ "$1 $2" = "--host unix:///var/run/docker.sock" ] || { echo "not the local socket: $*" >&2; exit 9; }\n'
            "shift 2\n"
            f'echo "docker $1 $*" >> "{calls}"\n'
            'case "$1" in\n'
            f'  ps) [ {ps_rc} -eq 0 ] || {{ echo "permission denied"; exit {ps_rc}; }}\n'
            "      echo 'WARNING: Error loading config file: /h/.docker/config.json: permission denied' >&2\n"
            "      printf 'web\\tnginx\\tUp 2 hours\\tbridge\\t0.0.0.0:8080->80/tcp\\n' ;;\n"
            '  inspect) echo "/$(eval echo \\${$#}) restart=always privileged=false devices=[]" ;;\n'
            "esac\n"))
        self._shim("resolvectl", f'#!/bin/sh\necho "resolvectl $1" >> "{calls}"\necho "Global: 10.0.0.1"\n')
        return calls

    def test_docker_ps_runs_once_for_both_sections(self) -> None:
        calls = self._service_shims("active")
        out = self._run().stdout
        log = calls.read_text().splitlines()
        self.assertEqual(len([ln for ln in log if ln.startswith("docker ps")]), 1, log)
        self.assertEqual(len([ln for ln in log if ln.startswith("docker inspect")]), 1, log)
        docker = out.split("=== Docker ===", 1)[1].split("=== udev rules ===", 1)[0]
        self.assertIn("\nweb\tnginx\tUp 2 hours\n", docker)
        self.assertIn("/web restart=always", docker)
        self.assertIn("[note] docker ps also said: WARNING: Error loading config file", docker)
        self.assertNotIn("not the local socket", out)
        self.assertIn("\nweb\tbridge\t0.0.0.0:8080->80/tcp\n", self._baseline(out))
        self.assertNotIn("WARNING", self._baseline(out))
        self.assertIn("resolvectl dns", log)

    def test_stopped_services_are_not_started(self) -> None:
        # docker ps and resolvectl could start a socket-activated service.
        calls = self._service_shims("inactive")
        out = self._run().stdout
        self.assertFalse(calls.exists() and calls.read_text(), calls.read_text() if calls.exists() else "")
        self.assertIn("docker.service is not running; docker ps skipped", out)
        self.assertIn("docker ps was skipped or failed; see the Docker section", self._baseline(out))
        self.assertIn("systemd-resolved is not running; resolvectl skipped", self._baseline(out))

    def test_docker_ps_failure_is_noted_in_both_sections(self) -> None:
        self._service_shims("active", ps_rc=1)
        out = self._run().stdout
        self.assertIn("docker ps is not permitted for this user", out)
        self.assertIn("docker ps was skipped or failed; see the Docker section", self._baseline(out))

    def test_file_reader_text_has_no_find_placeholder(self) -> None:
        # GNU find refuses an -exec ... + argument holding {}; macOS find
        # accepts it, so only this check catches it before Linux CI.
        self.assertNotIn("{}", URL_READ_PERL)

    def test_baseline_without_waveshare_code_says_so(self) -> None:
        out = self._run().stdout
        self.assertIn(f"not found: {self.home}/ugv_jetson", self._baseline(out))
        self.assertIn("$ systemctl --user list-units --type=service --state=running", out)
        self.assertRegex(out, r"(?m)^URL hosts in Waveshare's code: not found ")

    # -- -o handling ---------------------------------------------------------

    def test_output_directory_under_home_gets_a_new_private_file(self) -> None:
        result = self._run("-o", str(self.home))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, "")
        files = list(self.home.glob("rover-inventory-*.txt"))
        self.assertEqual(len(files), 1, self._tree(self.home))
        self.assertEqual(stat.S_IMODE(files[0].stat().st_mode) & 0o077, 0)
        self._assert_report(files[0].read_text())
        self.assertEqual(self._tree(self.work), [])

    def test_output_outside_home_is_refused(self) -> None:
        target = self.outside / "report.txt"
        result = self._run("-o", str(target))
        self.assertEqual(result.returncode, 2)
        self.assertFalse(target.exists())

    def test_output_through_a_symlink_out_of_home_is_refused(self) -> None:
        (self.home / "escape").symlink_to(self.outside)
        result = self._run("-o", str(self.home / "escape" / "report.txt"))
        self.assertEqual(result.returncode, 2)
        self.assertEqual(self._tree(self.outside), [])

    def test_existing_file_is_never_overwritten(self) -> None:
        target = self.home / "report.txt"
        target.write_text("keep\n")
        result = self._run("-o", str(target))
        self.assertEqual(result.returncode, 2)
        self.assertEqual(target.read_text(), "keep\n")

    def test_a_node_placed_at_the_target_fails_before_any_probe(self) -> None:
        # A fake perl places a FIFO at the report path just before the real
        # create, as another process could after the existence check. The
        # script runs with SIGPIPE ignored (systemd's default), so a report
        # started alongside the create would run every probe.
        real_perl = shutil.which("perl")
        if real_perl is None:
            self.skipTest("perl not installed")
        probes = Path(self._tmp.name) / "probes.log"
        self._shim("uname", f'#!/bin/sh\necho uname >> "{probes}"\n')
        self._shim("perl", (
            "#!/bin/sh\n"
            'case "$2" in *O_EXCL*) mkfifo "$INVENTORY_TEST_PLANT" ;; esac\n'
            f'exec "{real_perl}" "$@"\n'))
        target = self.home / "report.txt"
        result = self._run("-o", str(target), timeout=60, ignore_sigpipe=True,
                           extra_env={"INVENTORY_TEST_PLANT": str(target)})
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("cannot create", result.stderr)
        self.assertTrue(stat.S_ISFIFO(target.lstat().st_mode))
        self.assertFalse(probes.exists(), "a probe ran before the report file existed")

    def test_output_needs_the_script_as_a_file_not_on_stdin(self) -> None:
        # Fed on stdin, $0 is the shell's own name. A file called bash in
        # the working directory must not be run as the report.
        decoy_out = Path(self._tmp.name) / "decoy-ran"
        decoy = self.work / "bash"
        decoy.write_text(f'#!/bin/sh\necho DECOY\ntouch "{decoy_out}"\n')
        decoy.chmod(0o755)
        target = self.home / "report.txt"
        result = self._run("-o", str(target), on_stdin=True, timeout=60)
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertIn("needs the script as a file", result.stderr)
        self.assertFalse(target.exists() or target.is_symlink())
        self.assertFalse(decoy_out.exists(), "the decoy bash ran")

    def test_stdout_report_still_works_on_stdin(self) -> None:
        result = self._run(on_stdin=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self._assert_report(result.stdout)

    def test_cdpath_does_not_break_a_relative_script_path(self) -> None:
        # cd prints the directory it found through CDPATH; that must not
        # end up in the path of the script to re-run.
        (self.outside / "rover").mkdir()
        result = self._run("-o", str(self.home), timeout=60, cwd=SCRIPT.parent.parent,
                           script="rover/inventory.sh",
                           extra_env={"CDPATH": str(self.outside)})
        self.assertEqual(result.returncode, 0, result.stderr)
        files = list(self.home.glob("rover-inventory-*.txt"))
        self.assertEqual(len(files), 1, self._tree(self.home))
        self._assert_report(files[0].read_text())

    def test_report_is_created_by_one_exclusive_nofollow_open(self) -> None:
        # The report file is opened once, by perl's sysopen with O_EXCL and
        # O_NOFOLLOW, and never by a shell redirection to $out_file.
        code = [line.split(" #", 1)[0] for line in SCRIPT.read_text().splitlines()
                if not line.lstrip().startswith("#")]
        self.assertEqual([ln for ln in code if re.search(r'>{1,2}\s*"\$out_file"', ln)], [])
        self.assertRegex(WRITE_NEW_FILE,
                         r"sysopen\(my \$fh, \$base, O_WRONLY \| O_CREAT \| O_EXCL \| O_NOFOLLOW, 0600\)")

    def _write_new_file(self, target: Path, text: str = "report\n", command: str = "cat") -> int:
        # The writer creates target, then runs the command with stdout on
        # it: here cat, copying stdin, stands in for the report.
        return subprocess.run(
            ["perl", "-e", WRITE_NEW_FILE, str(target.parent), target.name, str(self.home),
             command],
            input=text, capture_output=True, text=True, timeout=10).returncode

    def test_report_writer_load_failure_counts_as_nothing_created(self) -> None:
        # A Cwd that dies on load stands in for a missing perl module.
        broken = Path(self._tmp.name) / "broken-lib"
        broken.mkdir()
        (broken / "Cwd.pm").write_text('die "Cwd is broken\\n";\n1;\n')
        target = self.home / "never.txt"
        done = subprocess.run(
            ["perl", "-e", WRITE_NEW_FILE, str(target.parent), target.name, str(self.home), "cat"],
            input="", capture_output=True, text=True, timeout=10,
            env=dict(os.environ, PERL5LIB=str(broken)))
        self.assertEqual(done.returncode, 3, done.stderr)
        self.assertIn("Cwd is broken", done.stderr)
        self.assertFalse(target.exists())

    def test_report_writer_exit_codes_say_whether_the_file_was_made(self) -> None:
        # 3: nothing created. 4: the file exists but the report never ran.
        existing = self.home / "existing.txt"
        existing.write_text("keep\n")
        self.assertEqual(self._write_new_file(existing), 3)
        made = self.home / "made.txt"
        self.assertEqual(self._write_new_file(made, command=str(self.outside / "no-such-cmd")), 4)
        self.assertTrue(made.exists())

    def test_report_writer_creates_only_a_new_private_file(self) -> None:
        target = self.home / "new.txt"
        self.assertEqual(self._write_new_file(target), 0)
        self.assertEqual(target.read_text(), "report\n")
        self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o600)

    def test_report_writer_never_opens_an_existing_node(self) -> None:
        # Each of these could be swapped in after the existence check.
        regular = self.home / "regular.txt"
        regular.write_text("keep\n")
        to_null = self.home / "to-null"
        to_null.symlink_to("/dev/null")
        dangling = self.home / "dangling"
        dangling.symlink_to(self.outside / "made-by-follow.txt")
        fifo = self.home / "fifo"
        os.mkfifo(fifo)
        for node in (regular, to_null, dangling, fifo):
            with self.subTest(node=node.name):
                # A FIFO opened for writing would block without a reader,
                # so a hang here is a failure too (timeout).
                self.assertNotEqual(self._write_new_file(node), 0)
        self.assertEqual(regular.read_text(), "keep\n")
        self.assertTrue(to_null.is_symlink())
        self.assertEqual(self._tree(self.outside), [])

    def test_report_writer_refuses_a_directory_that_left_home(self) -> None:
        # The directory passed the $HOME check, then was swapped for a
        # symlink to a place outside it.
        swapped = self.home / "swapped"
        swapped.symlink_to(self.outside)
        self.assertNotEqual(self._write_new_file(swapped / "report.txt"), 0)
        self.assertEqual(self._tree(self.outside), [])

    # -- timeouts ------------------------------------------------------------

    def test_perl_fallback_stops_descendants_holding_the_output(self) -> None:
        # The child leaves a background descendant on the output pipe and
        # waits. At the limit the whole process group must go, or reading
        # the output blocks until the descendant ends by itself.
        perl = shutil.which("perl")
        if perl is None:
            self.skipTest("perl not installed")
        pidfile = Path(self._tmp.name) / "descendant.pid"
        child = f'sleep 120 & echo $! > "{pidfile}"; sleep 120'
        try:
            result = subprocess.run(
                [perl, "-e", PERL_FALLBACK, "1", "/bin/sh", "-c", child],
                capture_output=True, text=True, timeout=30, check=False)
        except subprocess.TimeoutExpired:
            self.fail("a descendant kept the output open past the limit")
        finally:
            descendant = int(pidfile.read_text()) if pidfile.exists() else None
            alive = descendant is not None and self._wait_gone(descendant)
            if alive:
                os.kill(descendant, signal.SIGKILL)
        self.assertEqual(result.returncode, 124)
        self.assertIsNotNone(descendant, "the child never started its descendant")
        self.assertFalse(alive, "the descendant outlived the limit")

    @staticmethod
    def _wait_gone(pid: int) -> bool:
        """True if pid still runs after 5 s. A zombie counts as gone: in a
        container whose init does not reap, a killed orphan stays one."""
        for _ in range(50):
            state = subprocess.run(["ps", "-o", "stat=", "-p", str(pid)],
                                   capture_output=True, text=True, check=False).stdout.strip()
            if not state or state.startswith("Z"):
                return False
            time.sleep(0.1)
        return True

    def test_a_hanging_systemctl_is_bounded(self) -> None:
        started = Path(self._tmp.name) / "systemctl.pid"
        self._shim("systemctl", (
            "#!/bin/sh\n"
            'if [ "$1 $2" = "is-active nvgetty.service" ]; then\n'
            f'  echo $$ > "{started}"; exec sleep 600\n'
            "fi\n"
            "echo inactive\n"))
        try:
            result = self._run(timeout=90)
        except subprocess.TimeoutExpired:
            self.fail("the report waited on a systemctl that never answers")
        finally:
            if started.exists():
                try:
                    os.kill(int(started.read_text()), signal.SIGKILL)
                except ProcessLookupError:
                    pass
        self.assertTrue(started.exists(), "the hanging systemctl query never ran")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("nvgetty.service: enabled=inactive active=no answer", result.stdout)

    # -- usage ---------------------------------------------------------------

    def test_help_and_bad_arguments(self) -> None:
        self.assertEqual(self._run("-h").returncode, 0)
        self.assertEqual(self._run("-x").returncode, 2)
        self.assertEqual(self._run("-o").returncode, 2)
        self.assertEqual(self._run("extra").returncode, 2)

    # -- static read-only checks ---------------------------------------------

    def test_source_never_writes_a_device_or_escalates(self) -> None:
        code = [line.split(" #", 1)[0] for line in SCRIPT.read_text().splitlines()
                if not line.lstrip().startswith("#")]
        for number, line in enumerate(code, 1):
            self.assertIsNone(
                re.search(r"[0-9&]?>>?\|?\s*/dev/(?!null\b)", line), f"device write: {line}")
            self.assertIsNone(re.search(r"\btee\b[^|]*/dev/", line), f"tee to device: {line}")
            for name in FORBIDDEN:
                self.assertIsNone(
                    re.search(rf"(^|[;&|(`]|\$\()\s*{re.escape(name)}\b", line.strip()),
                    f"{name} invoked on line {number}: {line}")


if __name__ == "__main__":
    unittest.main(verbosity=2)
