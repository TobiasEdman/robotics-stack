#!/usr/bin/env bash
# inventory.sh: read-only hardware and software inventory of the UGV rover's
# Jetson (Waveshare UGV Rover PT Jetson Orin ROS2 Kit, SKU 29225), with a
# network baseline: listeners, connections, services, timers, crontabs,
# Docker ports, the resolver and the URL hosts in Waveshare's code.
#
# Run it on the Jetson as the normal login user, without sudo:
#     bash inventory.sh               report on stdout
#     bash inventory.sh -o ~/         report in ~/rover-inventory-<UTC time>.txt
#     bash inventory.sh -o ~/inv.txt  report in a new file under $HOME
#
# What it never does:
#   - open, configure or write a serial port. Serial nodes are only listed,
#     looked up in the udev database and checked for holders through /proc;
#   - call sudo, or change any file, service, container, crontab or setting;
#   - run as root: it refuses, since as root the report would hold every
#     user's command lines and root's crontab;
#   - start a service: docker ps and resolvectl run only while docker.service
#     or systemd-resolved.service already runs, since a call could start it;
#   - write anything except the report named with -o, which must be a new
#     file under $HOME (created with mode 0600).
# The only device nodes it opens are video nodes, for v4l2-ctl's read-only
# capability query. Anything that needs root is skipped with a note. On a host
# that is not a Jetson (other Linux, macOS) the missing parts read
# "not found" and the script still exits 0.
#
# Credential values the script recognises are withheld, but other secrets
# are not: read the report before sharing it.

set -u
umask 077
export LC_ALL=C

PROG=${0##*/}
VERSION=2
LAUNCH_DEFAULT_PORT=/dev/ttyTHS1   # src/ugv_bringup/launch/hardware.launch.py
WAVESHARE_CODE=${HOME:+$HOME/ugv_jetson}   # Waveshare's code checkout; empty without HOME
URL_MARK=$(printf '\001')          # starts URL_READ_PERL's file lines
# Snapshots taken once and reused, so the sections and the summary agree.
SS_LISTEN="" SS_LISTEN_RC=127      # ss -tulpn, in section_network_baseline
SS_EST="" SS_EST_RC=127            # ss -tunp state established, likewise
DOCKER_PS="" DOCKER_RC=127         # docker ps --all, in section_docker
DOCKER_SOCK=unix:///var/run/docker.sock   # the local daemon only
URL_HOSTS=unknown                  # the URL scan's summary line
STAMP=$(date -u +%Y-%m-%dT%H:%M:%SZ)
STAMP_FILE=$(date -u +%Y%m%dT%H%M%SZ)

usage() {
  cat <<EOF
Usage: $PROG [-o PATH] [-h]

Read-only inventory of the rover's Jetson. Prints the report on stdout.

  -o PATH  write the report to a new file instead. PATH must be under \$HOME.
           If PATH is a directory, the file is rover-inventory-<UTC time>.txt.
           An existing file is never overwritten.
  -h       show this help.
EOF
}

OUT_ARG=""
while getopts ":o:h" opt; do
  case $opt in
    o) OUT_ARG=$OPTARG ;;
    h) usage; exit 0 ;;
    :) echo "$PROG: -$OPTARG needs a path" >&2; usage >&2; exit 2 ;;
    *) echo "$PROG: unknown option -$OPTARG" >&2; usage >&2; exit 2 ;;
  esac
done
shift $((OPTIND - 1))
if [ $# -gt 0 ]; then
  echo "$PROG: unexpected argument: $1" >&2
  usage >&2
  exit 2
fi
if [ "$(id -u)" -eq 0 ]; then
  echo "$PROG: run it as the login user, not as root: as root the report would hold every user's command lines and root's crontab" >&2
  exit 2
fi

# ---------------------------------------------------------------- helpers ---

have() { command -v "$1" >/dev/null 2>&1; }

# bounded CMD ARGS...: run an external command with a 10 s limit where a
# limiter exists. macOS has no timeout(1), so perl stands in. Like
# timeout(1), it runs the command in its own process group and at the limit
# sends TERM and then KILL to the whole group: Go programs such as docker
# ignore SIGALRM, and a descendant left holding the output open would
# otherwise keep the caller waiting.
bounded() {
  if have timeout; then
    timeout -k 2 10 "$@"
  elif have perl; then
    # The single-quoted $ names below are perl variables.
    # shellcheck disable=SC2016
    perl -e '
      my $limit = shift;
      my $pid = fork;
      exit 127 unless defined $pid;
      if ($pid == 0) { setpgrp(0, 0); exec @ARGV or exit 127; }
      setpgrp($pid, $pid);
      my $expired = 0;
      local $SIG{ALRM} = sub {
        $expired = 1; kill "TERM", -$pid; sleep 2; kill "KILL", -$pid;
      };
      alarm $limit;
      waitpid $pid, 0;
      alarm 0;
      exit(($expired || $? & 127) ? 124 : $? >> 8);
    ' 10 "$@"
  else
    "$@"
  fi
}

section() { printf '\n=== %s ===\n' "$1"; }
note() { printf '[note] %s\n' "$*"; }

# run CMD ARGS...: print the command, then its output, or "not found".
run() {
  printf '$ %s\n' "$*"
  if ! have "$1"; then
    echo "not found: $1"
    return 0
  fi
  local rc=0
  bounded "$@" 2>&1 || rc=$?
  [ "$rc" -eq 0 ] || echo "(exit $rc)"
  return 0
}

# show_file PATH: print a readable file, or say why not.
show_file() {
  printf '$ cat %s\n' "$1"
  if [ -r "$1" ] && [ -f "$1" ]; then
    cat "$1"
  elif [ -e "$1" ]; then
    echo "not readable without root: $1 (skipped)"
  else
    echo "not found: $1"
  fi
}

# Jupyter can carry a token or password on its command line, as
# --ServerApp.token=VALUE or as --ServerApp.token VALUE, and a value may
# contain spaces. A credential name is any word containing token, pass,
# secret, auth, bearer, credential, cookie, session or apikey; pwd after
# _ . or -; sig or key after or before one of them (API_KEY, key_id); or
# --user or --proxy-user, in any case (--ServerApp.token,
# --GatewayClient.http_pwd, JUPYTER_TOKEN, DB_PASS, X-Api-Key:, Cookie:,
# Authorization:, sshpass); a word followed by / is a path, not a name. So
# http_pwd counts but $PWD does not, and harmless words such as author or
# gnome-keyring count too, which errs on the safe side. Nothing after the
# first credential name on a line or command line is printed: its value becomes
# <empty> or <set, not shown>, and any text after that <rest not shown>.
# Even separate arguments are no safe boundary, since an unquoted value
# splits into several and sh -c passes its values as later arguments. A
# value ends at a blank or at one of ;&|<>(), so --x.token=''& reads empty.
# The value of -u or -U is withheld too when it holds a colon or a % (curl
# -u user:pass, -uuser:pass, -su user:pass, smbclient -U user%pass), when it
# is a user the URL rule below has hidden, quoted or not, and when it is a
# quoted value holding either, blanks included; also inside one argument
# such as an sh -c script. A value that starts with + is a date format
# (date -u +%F), not a user. A quoted value holding an escaped quote, or
# quoted in parts, keeps its tail after a blank. The rule copies the line
# once per -u value, so a command line of many thousands of them is slow,
# never unbounded. A URL's user is hidden before this
# rule and its path after it (hide_url_users, hide_url_paths, below), so a
# name in a URL's query still withholds the rest of the line. Other secrets
# are not recognised: a name without these stems (GH_PAT), other short
# options (mysql -pX, redis-cli -a X, mosquitto_pub -P X) and positional
# arguments.
# The single-quoted $0 below is awk's record, not a shell expansion.
# shellcheck disable=SC2016
REDACT_AWK='
function more(t) { return t ~ /[^ \t]/ ? " <rest not shown>" : "" }
function label(r,   sep, v) {
  if (substr(r, 1, 1) == "=") { sep = "="; v = substr(r, 2) }
  else if (r ~ /^[ \t]/) {
    sep = " "; v = r; sub(/^[ \t]+/, "", v)
    if (v == "") { pending = 1; return "" }
  } else if (r ~ /^[;&|<>()]/) return " <rest not shown>"
  else { sep = " "; v = r }
  if ((substr(v, 1, 2) == q q || substr(v, 1, 2) == "\"\"") &&
      (length(v) == 2 || substr(v, 3, 1) ~ /[ \t;&|<>()]/))
    return sep "<empty>" more(substr(v, 3))
  if (sep == "=" && (v == "" || v ~ /^[ \t;&|<>()]/)) return sep "<empty>" more(v)
  return sep "<set, not shown>" (v ~ /[ \t;&|<>()]/ ? " <rest not shown>" : "")
}
function cut(s,   lower, off, k, r) {
  pending = 0
  hit = 0
  lower = tolower(s)
  off = 0
  while (match(substr(lower, off + 1), /[a-z0-9_.-]*(token|pass|[_.-]pwd|secret|auth|bearer|credential|cookie|session|apikey|[_.-]key|key[_.-]|[_.-]sig|sig[_.-]|--user|--proxy-user)[a-z0-9_.-]*/)) {
    k = off + RSTART + RLENGTH - 1
    r = substr(s, k + 1)
    hit = 1
    if (r == "") { pending = 1; return s }
    if (args && off + RSTART == 1 && substr(s, 1, 1) == "-" && substr(r, 1, 1) == "=")
      return substr(s, 1, k) "=" value(substr(r, 2))
    if (substr(r, 1, 1) != "/") return substr(s, 1, k) label(r)
    hit = 0
    off = k
  }
  return s
}
function value(a) { return (a == "" || a == q q || a == "\"\"") ? "<empty>" : "<set, not shown>" }
function opts(s,   head, m) {
  head = ""
  while (match(s, "(^|[ \t])-[A-Za-z]*[uU][ \t=]*([\"" q "]?<userinfo not shown>@[^ \t]*|\"[^\"]*[:%][^\"]*\"|" q "[^" q "]*[:%][^" q "]*" q "|[^+ \t:%<][^ \t:%<]*[:%][^ \t<]*)")) {
    m = substr(s, RSTART, RLENGTH)
    head = head substr(s, 1, RSTART - 1)
    s = substr(s, RSTART + RLENGTH)
    match(m, /^[ \t]*-[A-TV-Za-tv-z]*[uU]/)
    head = head substr(m, 1, RLENGTH) " <set, not shown>"
  }
  return head s
}
!args { print cut(opts($0)); next }
withheld { more_args = 1; next }
{
  if (value_next) {
    w = value($0)
    value_next = 0
    withheld = 1
  } else if (prev ~ /^-[A-Za-z]*[uU]$/ && ((substr($0, 1, 1) != "+" && (index($0, ":") > 0 || index($0, "%") > 0)) ||
                                          $0 ~ ("^[\"" q "]?<userinfo not shown>@"))) {
    w = "<set, not shown>"
  } else if ($0 ~ /^-[A-Za-z]*[uU][^+ \t:%][^ \t:%]*[:%]/) {
    # opts() stops a value at <, a redirection in shell text; one argument
    # holds none, so the whole attached value is withheld.
    match($0, /^-[A-TV-Za-tv-z]*[uU]/)
    w = substr($0, 1, RLENGTH) " <set, not shown>"
  } else {
    w = cut(opts($0))
    value_next = pending
    withheld = hit && !pending
  }
  prev = $0
  line = line (NR > 1 ? " " : "") w
}
END {
  if (args && NR > 0) {
    if (more_args && line !~ /<rest not shown>$/) line = line " <rest not shown>"
    print line
  }
}
'

# hide_url_users: a URL's user and password.
#   - A URL with an @ after a / ? or # (a password holding one, or a token
#     before an @ in a query) is withheld whole.
#   - A user and password (scheme://user:pass@host), up to the last @
#     before a blank, become <userinfo not shown>.
#   - So does user:pass@ without a scheme (curl -x, http_proxy=), up to the
#     last @, after a blank, = or quote. The user never starts with a - and
#     never holds < or >, so the -u rule above still sees its option and a
#     second pass changes nothing; pass must not be empty, so grep -n's
#     1:@reboot stays. A D-Bus unit's dbus-:N.N- prefix
#     (dbus-:1.4-x@0.service) is set aside around this rule behind a \001,
#     so the unit keeps its name and a proxy user called dbus- is still
#     hidden; a \001 in the text itself reads as a blank first.
# A blank ends a URL, so a quoted password holding a blank is not caught.
hide_url_users() {
  local m
  m=$(printf '\001')
  sed -E \
    -e "s/$m/ /g" \
    -e "s|([A-Za-z][A-Za-z0-9+.-]*://)[^[:space:]]*[/?#][^[:space:]]*@[^[:space:]]*|\\1<not shown: an @ after the host>|g" \
    -e "s|([A-Za-z][A-Za-z0-9+.-]*://)([^[:space:]@]*@)+|\\1<userinfo not shown>@|g" \
    -e "s#(^|[[:space:]=\"'])dbus-:([0-9]+\\.[0-9]+-)#\\1dbus-$m\\2#g" \
    -e "s#(^|[[:space:]=\"'])[^-[:space:]:@/=\"'<>][^[:space:]:@/=\"'<>]*:[^[:space:]@]+@([^[:space:]@]*@)*#\\1<userinfo not shown>@#g" \
    -e "s#dbus-$m#dbus-:#g"
}

# hide_url_paths: a URL's path, query and fragment become /<path not
# shown>, up to a blank or a <, so the name rule's <set, not shown> after a
# query name stays. The rest of a path from its first < (a template) stays
# too.
hide_url_paths() {
  sed -E "s|([A-Za-z][A-Za-z0-9+.-]*://(<userinfo not shown>@)?[^/?#[:space:]]*)[/?#][^<[:space:]][^<[:space:]]*|\\1/<path not shown>|g"
}

# hide_url_parts: both, for text the name rule does not read. Running it
# twice gives the same text. The whole report passes through it once more.
hide_url_parts() { hide_url_users | hide_url_paths; }

# cron_rules: in crontab lines, a command's text after its first unescaped
# % is its standard input, and a MAILTO line names an address; both are
# withheld.
cron_rules() {
  sed -E -e 's/^(([^%\\]|\\.)*)%.*/\1%<stdin not shown>/' \
    -e 's/^([[:space:]]*MAILTO[[:space:]]*=).*/\1<set, not shown>/'
}

# redact: each input line is one unit (crontab text, ps output).
redact() { hide_url_users | awk -v args=0 -v q="'" "$REDACT_AWK" | hide_url_paths; }

# redact_args: each input line is one argument of one command line. The
# exact boundaries only decide whether a value is empty. A value given as
# its own argument, or after the = of an option argument (one that starts
# with - and then the name), is empty only when it has no bytes or is a
# bare '' or "" (traitlets strips one pair of quotes): --x.token '' reads
# <empty>, which ps would show as two blanks, and --x.token=;abc reads
# <set, not shown>. Any other argument, such as an sh -c script, keeps the
# shell text rules, even when it starts with the name: sh -c
# "JUPYTER_TOKEN='' jupyter lab" reads <empty>.
redact_args() { hide_url_users | awk -v args=1 -v q="'" "$REDACT_AWK" | hide_url_paths; }

# cmdline_args FILE: the NUL-separated arguments in a /proc/PID/cmdline,
# one per line. A newline inside an argument becomes a space, so the
# argument stays one unit for redact_args.
cmdline_args() {
  local arg
  while IFS= read -r -d '' arg || [ -n "$arg" ]; do
    arg=${arg//$'\n'/ }
    printf '%s\n' "${arg//$'\r'/ }"
  done <"$1"
}

# proc_cmd PID: PID's command line with credential values withheld. Linux
# keeps the argument boundaries in /proc/PID/cmdline; without it (macOS),
# ps joins the arguments with spaces and redact reads the joined line.
proc_cmd() {
  local args=""
  if [ -r "/proc/$1/cmdline" ]; then
    args=$(cmdline_args "/proc/$1/cmdline" 2>/dev/null | redact_args)
  fi
  [ -n "$args" ] || args=$(ps -o args= -p "$1" 2>/dev/null | redact)
  printf '%s\n' "$args"
}

# proc_line PID: "PID USER COMMAND" with credential values withheld, or
# nothing if the process is gone.
proc_line() {
  local head
  head=$(ps -o pid=,user= -p "$1" 2>/dev/null)
  [ -n "$head" ] || return 0
  printf '%s %s\n' "$head" "$(proc_cmd "$1")"
}

# tty_nodes / esp32_nodes / usb_serial_nodes: existing serial nodes, one per
# line. Unmatched globs stay literal, so [ -e ] filters them out.
esp32_nodes() {
  local n
  for n in /dev/ttyTHS*; do [ -e "$n" ] && echo "$n"; done
  return 0
}
usb_serial_nodes() {
  local n
  for n in /dev/ttyUSB* /dev/ttyACM*; do [ -e "$n" ] && echo "$n"; done
  return 0
}
tty_nodes() { esp32_nodes; usb_serial_nodes; }

# udev_prop NODE KEY: one property from the udev database (no device open).
udev_prop() {
  have udevadm || return 0
  bounded udevadm info --query=property --name="$1" 2>/dev/null |
    sed -n "s/^$2=//p" | head -n 1
}

# holder_pids NODE: PIDs that have NODE open, one per line, as far as this
# user can see. fuser and lsof scan /proc; neither opens the node.
holder_pids() {
  if have fuser; then
    bounded fuser "$1" 2>/dev/null | tr -s ' \t' '\n' | grep -E '^[0-9]+$'
  elif have lsof; then
    bounded lsof -t "$1" 2>/dev/null
  fi
  return 0
}

# holders NODE: one line per visible holder, or a note.
holders() {
  local pid line any=0
  if ! have fuser && ! have lsof; then
    echo "held by: unknown (neither fuser nor lsof is installed)"
    return 0
  fi
  while IFS= read -r pid <&4; do
    [ -n "$pid" ] || continue
    any=1
    line=$(proc_line "$pid")
    echo "held by: ${line:-pid $pid}"
  done 4< <(holder_pids "$1")
  [ "$any" -eq 1 ] ||
    echo "held by: no process visible to this user (root and Docker processes are not visible without root)"
}

mem_total_kib() {
  [ -r /proc/meminfo ] || return 0
  awk '/^MemTotal:/ { print $2; exit }' /proc/meminfo
}

jetson_model() {
  if [ -r /proc/device-tree/model ]; then
    tr -d '\000' </proc/device-tree/model
  fi
}

l4t_release() {
  [ -r /etc/nv_tegra_release ] || return 0
  sed -n 's/^# R\([0-9][0-9]*\) (release), REVISION: \([0-9.]*\),.*/R\1.\2/p' /etc/nv_tegra_release |
    head -n 1
}

user_crontab() {
  have crontab || return 0
  bounded crontab -l 2>/dev/null
  return 0
}

# proc_pids REGEX: PIDs whose full command line matches REGEX, one per line.
proc_pids() {
  have pgrep || return 0
  pgrep -f "$1" 2>/dev/null
  return 0
}

# show_procs REGEX: one ps line per matching process, secrets redacted.
show_procs() {
  local pid any=0
  if ! have pgrep; then
    echo "not found: pgrep"
    return 0
  fi
  while IFS= read -r pid <&4; do
    [ -n "$pid" ] || continue
    any=1
    proc_line "$pid"
  done 4< <(proc_pids "$1")
  [ "$any" -eq 1 ] || echo "none running"
}

# unit_state VERB UNIT: systemctl's answer for UNIT (enabled, inactive...),
# or a note if it gives none within the limit.
unit_state() {
  local s rc=0
  s=$(bounded systemctl "$1" "$2" 2>/dev/null) || rc=$?
  case $rc in
    124 | 137) echo "no answer within 10 s" ;;
    *) echo "$s" ;;
  esac
}

# URL_READ_PERL: for each path after its first argument (the scan's root),
# a line holding \001 and the path relative to the root, then the file's
# lines; a path that does not open as a regular file of under 1 MiB gets
# \001! and no lines. The open never follows a symlink in the last path
# component and never waits (O_NOFOLLOW, O_NONBLOCK), and -f and the size
# are checked on the open handle, so a FIFO, device, symlink or grown file
# swapped in after find's check is never read; at most 1 MiB is read. A CR
# reads as a blank, so a CRLF file's URLs end at the line. In a path, any
# character but letters, digits and ._/+- prints as ?, so a file name can
# neither start a report line nor carry a tab. This text is an argument of
# find -exec ... +, and GNU find refuses one that holds "{}".
# shellcheck disable=SC2016
URL_READ_PERL='
use Fcntl qw(O_RDONLY O_NOFOLLOW O_NONBLOCK);
my $root = shift @ARGV;
for my $f (@ARGV) {
  my $rel = index($f, "$root/") == 0 ? substr($f, length($root) + 1) : $f;
  $rel =~ s/[^A-Za-z0-9._\/+-]/?/g;
  my $h;
  unless (sysopen($h, $f, O_RDONLY | O_NOFOLLOW | O_NONBLOCK) && -f $h && -s _ < 1048576) {
    print "\001!$rel\n";
    next;
  }
  my $buf = "";
  read($h, $buf, 1048576);
  close $h;
  $buf =~ tr/\001\r/  /;
  $buf .= "\n" if length($buf) && $buf !~ /\n\z/;
  print "\001$rel\n", $buf;
}
'

# URL_AWK reads URL_READ_PERL's output and prints, for every URL in it,
# "scheme://host[:port]<TAB>file", or "!<TAB>file" for a file that was not
# read. Only the host and port are printed: a URL's user, password, path
# and query can each carry a key. The host reads:
#   <not a literal host> when it is built at run time ("http://" + ip), or
#     is not a DNS name or IP literal (a label over 63 characters, a name
#     over 253);
#   <no host> for a local URL such as file:///etc/x;
#   <not shown: an @ after the host> when an @ after the first / follows a
#     colon or a host without a dot (a password or token holding a /), or
#     when the URL ends at a ; , ' or similar just before an @
#     ("admin:123456;x@cam"), or at a quote that a concatenation joins to
#     an @ ("rtsp://admin:12345" + "@cam").
# An @ later in a path after a dotted host with no colon, as in a CDN's
# bootstrap@5.3.0, keeps the host. A port reads as a number up to 65535.
# So a user and a password of up to five digits whose @ is joined on
# another line, or elsewhere ("rtsp://admin:12345" then + "@" + ip), print
# as host and port; a scan cannot tell them from http://jetson:5000. A
# full stop ending a sentence after a URL is dropped. A quote ends a URL;
# it becomes a backtick, which does too but lets the look-ahead read on. q
# holds the single quote, which cannot appear in this single-quoted text.
# shellcheck disable=SC2016
URL_AWK='
substr($0, 1, 1) == m {
  file = substr($0, 2)
  if (substr(file, 1, 1) == "!") print "!\t" substr(file, 2)
  next
}
{
  line = $0
  gsub(q, "`", line)
  while (match(line, /[A-Za-z][A-Za-z0-9+.-]*:\/\/[^ \t"<>(){,;|}`\\]*/)) {
    url = substr(line, RSTART, RLENGTH)
    line = substr(line, RSTART + RLENGTH)
    sub(/\.$/, "", url)
    p = index(url, "://")
    scheme = tolower(substr(url, 1, p - 1))
    rest = substr(url, p + 3)
    auth = rest
    if (match(rest, /[\/?#]/)) auth = substr(rest, 1, RSTART - 1)
    after = substr(rest, length(auth) + 1)
    host = auth
    sub(/^.*@/, "", host)
    if (rest == "") host = "<not a literal host>"
    else if (auth == "") host = "<no host>"
    else if (index(after, "@") > 0 && (index(auth, ":") > 0 || index(host, ".") == 0)) host = "<not shown: an @ after the host>"
    else if ((after == "" || index(auth, ":") > 0) &&
             (line ~ /^[^ \t"<>]*@/ || line ~ /^[`"][ \t]*[+.]?[ \t]*[`"]@/)) host = "<not shown: an @ after the host>"
    else if (!literal(host)) host = "<not a literal host>"
    else host = tolower(host)
    print scheme "://" host "\t" file
  }
}
function literal(h,   n, i, lab, port) {
  if (match(h, /:[0-9]+$/)) {
    port = substr(h, RSTART + 1)
    if (port + 0 > 65535) return 0
    h = substr(h, 1, RSTART - 1)
  }
  if (h ~ /^\[[0-9A-Fa-f:.]+\]$/) return 1
  if (h == "" || length(h) > 253 || h !~ /^[A-Za-z0-9.-]+$/) return 0
  n = split(h, lab, ".")
  for (i = 1; i <= n; i++)
    if (length(lab[i]) > 63 || lab[i] !~ /^[A-Za-z0-9]([A-Za-z0-9-]*[A-Za-z0-9])?$/) return 0
  return 1
}
'

# URL_COUNT_AWK: from URL_AWK's sorted lines, one line per host with its
# count and up to three of its files, sorted by host, then a note for each
# file that was not read.
# shellcheck disable=SC2016
URL_COUNT_AWK='
$1 == "!" { bad[++nbad] = $2; next }
{
  n[$1]++
  if (!seen[$1 SUBSEP $2]++) {
    c[$1]++
    if (c[$1] <= 3) f[$1] = f[$1] (c[$1] > 1 ? ", " : "") $2
  }
}
END {
  for (h in n) printf "%5d  %s  (%s%s)\n", n[h], h, f[h], (c[h] > 3 ? ", +" (c[h] - 3) " more" : "") | "sort -k 2"
  close("sort -k 2")
  for (i = 1; i <= nbad; i++) print "[note] not read (unreadable, not a regular file, or 1 MiB or more when opened): " bad[i]
}
'

# URL_SUMMARY_AWK: the summary line from code_url_hosts's output.
# shellcheck disable=SC2016
URL_SUMMARY_AWK='
$2 ~ /:\/\// { if ($2 ~ /:\/\/</) other++; else lit++ }
/^\[note\] not read/ { unread++ }
/^\[note\] the scan stopped/ { cut = 1 }
/^\[note\] find:/ { errs++ }
END {
  printf "%d literal, %d hidden or not literal", lit, other
  if (unread) printf "; %d file%s not read", unread, (unread > 1 ? "s" : "")
  if (errs) printf "; %d find error%s", errs, (errs > 1 ? "s" : "")
  if (cut) printf "; incomplete (10 s limit)"
  printf "\n"
}
'

# crontab_entries: the lines of a crontab that are neither blank nor
# comments, with credential values withheld.
crontab_entries() { grep -vE '^[[:space:]]*(#|$)' | cron_rules | redact; }

# service_active UNIT: true when systemctl answers that UNIT is active;
# any other answer, or none within the limit, counts as not running.
# Without systemctl (macOS) nothing is socket-activated, so it is true.
service_active() {
  have systemctl || return 0
  [ "$(unit_state is-active "$1")" = active ]
}

# code_url_hosts DIR: URL_COUNT_AWK's list for DIR, then a note for each
# error and for a scan stopped at the limit. Only files under 1 MiB with a
# code or configuration extension are read; ugv-env (the Python
# environment), .git, node_modules and __pycache__ are skipped, and
# symlinks are not followed.
code_url_hosts() {
  local errs
  # fd 5 carries the list out of the command substitution, which keeps
  # only stderr: find's and perl's errors, printed below as notes.
  { errs=$( {
      bounded find "$1" \( -name ugv-env -o -name .git -o -name node_modules -o -name __pycache__ \) -prune -o \
        -type f -size -1048576c \( -name '*.py' -o -name '*.sh' -o -name '*.js' -o -name '*.html' \
        -o -name '*.htm' -o -name '*.json' -o -name '*.yaml' -o -name '*.yml' -o -name '*.cfg' \
        -o -name '*.conf' -o -name '*.ini' -o -name '*.toml' -o -name '*.txt' -o -name '*.service' \) \
        -exec perl -e "$URL_READ_PERL" "$1" {} + |
        awk -v q="'" -v m="$URL_MARK" "$URL_AWK" | sort | awk -F '\t' "$URL_COUNT_AWK" >&5
      status=${PIPESTATUS[0]}
      if [ "$status" -eq 124 ] || [ "$status" -eq 137 ]; then
        note "the scan stopped at the 10 s limit; the list is incomplete" >&5
      fi
    } 2>&1 ); } 5>&1
  [ -z "$errs" ] || printf '%s\n' "$errs" | sed 's/^/[note] /'
}

# --------------------------------------------------------------- sections ---

section_host() {
  section "Host"
  echo "hostname: $(hostname 2>/dev/null || echo 'not found')"
  run uname -a
  if [ -r /etc/os-release ]; then
    grep -E '^(PRETTY_NAME|VERSION_ID)=' /etc/os-release
  else
    echo "not found: /etc/os-release"
  fi
  echo "user: $(id -un) (uid $(id -u))"
  echo "groups (this login): $(id -nG)"
  echo "groups (account database): $(id -nG "$(id -un)")"
}

section_jetson() {
  local model
  section "Jetson module and JetPack"
  printf '$ cat /proc/device-tree/model\n'
  model=$(jetson_model)
  echo "${model:-not found: /proc/device-tree/model}"
  run free -h
  show_file /etc/nv_tegra_release
  show_file /etc/nv_boot_control.conf
  printf '$ dpkg-query nvidia-jetpack version\n'
  if have dpkg-query; then
    # ${Version} is a dpkg-query field, not a shell expansion.
    # shellcheck disable=SC2016
    bounded dpkg-query -W -f='${Version}\n' nvidia-jetpack 2>/dev/null ||
      echo "not installed: nvidia-jetpack"
  else
    echo "not found: dpkg-query"
  fi
  printf '$ nvpmodel -q\n'
  if have nvpmodel; then
    local rc=0
    bounded nvpmodel -q 2>&1 || rc=$?
    if [ "$rc" -ne 0 ]; then
      note "nvpmodel -q failed without root (exit $rc); skipped. 'sudo nvpmodel -q' shows the current mode."
    fi
  else
    echo "not found: nvpmodel"
  fi
  printf '$ grep power models /etc/nvpmodel.conf\n'
  if [ -r /etc/nvpmodel.conf ]; then
    grep -E '^< *(POWER_MODEL|PM_CONFIG)' /etc/nvpmodel.conf || echo "no POWER_MODEL lines"
  else
    echo "not found: /etc/nvpmodel.conf"
  fi
}

section_storage() {
  section "Storage"
  run lsblk -o NAME,SIZE,TYPE,TRAN,MODEL,MOUNTPOINT
  run df -h
}

section_serial() {
  local n found=0 dm rc
  section "Serial ports"
  echo "Nodes (ttyTHS* = Jetson UART, ttyUSB*/ttyACM* = USB serial):"
  while IFS= read -r n <&3; do
    found=1
    echo "--- $n"
    ls -l "$n"
    if have udevadm; then
      bounded udevadm info --query=property --name="$n" 2>/dev/null |
        grep -E '^(DEVPATH|DEVLINKS|ID_BUS|ID_VENDOR_ID|ID_MODEL_ID|ID_VENDOR|ID_MODEL|ID_SERIAL|ID_USB_DRIVER|ID_PATH)=' ||
        echo "udevadm: no properties"
    else
      echo "not found: udevadm"
    fi
    holders "$n"
  done 3< <(tty_nodes)
  [ "$found" -eq 1 ] || echo "not found: /dev/ttyTHS* /dev/ttyUSB* /dev/ttyACM*"
  echo "--- /dev/serial*"
  found=0
  for n in /dev/serial*; do
    [ -e "$n" ] || continue
    found=1
    if [ -d "$n" ]; then ls -lR "$n"; else ls -l "$n"; fi
  done
  [ "$found" -eq 1 ] || echo "not found: /dev/serial*"
  echo "--- serial console and access"
  if have systemctl; then
    echo "nvgetty.service: enabled=$(unit_state is-enabled nvgetty.service) active=$(unit_state is-active nvgetty.service)"
  else
    echo "not found: systemctl"
  fi
  echo "dialout (this login): $(in_group_now dialout)"
  echo "dialout (account database): $(in_group_db dialout)"
  printf '$ dmesg | grep tty/cp210x\n'
  if have dmesg; then
    rc=0
    dm=$(bounded dmesg 2>/dev/null) || rc=$?
    if [ "$rc" -eq 0 ]; then
      printf '%s\n' "$dm" | grep -iE 'ttyTHS|ttyUSB|ttyACM|cp210x' | tail -n 40
    else
      note "dmesg needs root on this host (kernel.dmesg_restrict); skipped"
    fi
  else
    echo "not found: dmesg"
  fi
}

section_usb() {
  local usb v name
  section "USB and cameras"
  run lsusb
  usb=""
  have lsusb && usb=$(bounded lsusb 2>/dev/null)
  echo "[flag] OAK-D Lite (vendor 03e7): $(printf '%s\n' "$usb" | grep -i 'ID 03e7:' || echo 'not found')"
  echo "[flag] CP210x USB-UART (10c4:ea60): $(printf '%s\n' "$usb" | grep -i 'ID 10c4:ea60' || echo 'not found')"
  echo "[flag] QinHeng USB serial (1a86:55d3): $(printf '%s\n' "$usb" | grep -i 'ID 1a86:55d3' || echo 'not found')"
  run lsusb -t
  echo "--- /dev/video*"
  local found=0
  for v in /dev/video*; do
    [ -e "$v" ] || continue
    found=1
    name=$(cat "/sys/class/video4linux/${v#/dev/}/name" 2>/dev/null)
    ls -l "$v"
    echo "  name: ${name:-unknown}"
  done
  [ "$found" -eq 1 ] || echo "not found: /dev/video*"
  run v4l2-ctl --list-devices
}

section_waveshare() {
  local ct lines u
  section "Waveshare software"
  printf '$ crontab -l (app.py, jupyter and @reboot lines)\n'
  if have crontab; then
    ct=$(user_crontab)
    if [ -n "$ct" ]; then
      lines=$(printf '%s\n' "$ct" | grep -nE 'app\.py|jupyter|@reboot' | cron_rules | redact)
      echo "${lines:-no app.py, jupyter or @reboot lines}"
    else
      echo "no crontab for $(id -un)"
    fi
  else
    echo "not found: crontab"
  fi
  note "root's crontab needs root; skipped"
  printf '$ grep -l app.py /etc/crontab /etc/cron.d/*\n'
  grep -l 'app\.py' /etc/crontab /etc/cron.d/* 2>/dev/null || echo "none"
  printf '$ pgrep -f app.py/jupyter (credential values withheld; read before sharing)\n'
  show_procs 'app\.py|jupyter'
  echo "--- services"
  if have systemctl; then
    for u in nvgetty.service jtop.service docker.service AccessPopup.service AccessPopup.timer; do
      echo "$u: enabled=$(unit_state is-enabled "$u") active=$(unit_state is-active "$u")"
    done
  else
    echo "not found: systemctl"
  fi
}

section_docker() {
  local name out errs
  section "Docker"
  printf '$ docker ps --all\n'
  if ! have docker; then
    echo "not found: docker"
    return 0
  fi
  if ! service_active docker.service; then
    DOCKER_RC=3
    note "docker.service is not running; docker ps skipped, since it could start the daemon through docker.socket"
    return 0
  fi
  # The local daemon only: DOCKER_HOST or a docker context could point at
  # another machine. Rows hold tabs; any other line is docker's stderr.
  DOCKER_RC=0
  out=$(bounded docker --host "$DOCKER_SOCK" ps --all \
    --format '{{.Names}}\t{{.Image}}\t{{.Status}}\t{{.Networks}}\t{{.Ports}}' 2>&1) || DOCKER_RC=$?
  DOCKER_PS=$(printf '%s\n' "$out" | grep "$(printf '\t')")
  errs=$(printf '%s\n' "$out" | grep -v "$(printf '\t')" | grep .)
  if [ "$DOCKER_RC" -ne 0 ]; then
    [ -n "$out" ] && printf '%s\n' "$out" | head -n 3
    if [ "$DOCKER_RC" -eq 124 ]; then
      note "docker ps did not answer within 10 s; skipped"
    else
      note "docker ps is not permitted for this user (not in the docker group?) or the daemon is down; skipped"
    fi
    return 0
  fi
  [ -z "$errs" ] || note "docker ps also said: $(printf '%s' "$errs" | head -n 1)"
  if [ -z "$DOCKER_PS" ]; then
    echo "no containers"
    return 0
  fi
  printf '%s\n' "$DOCKER_PS" | cut -f 1-3
  echo "--- restart policy and devices per container"
  printf '%s\n' "$DOCKER_PS" | cut -f 1 | while IFS= read -r name; do
    bounded docker --host "$DOCKER_SOCK" inspect --format \
      '{{.Name}} restart={{.HostConfig.RestartPolicy.Name}} privileged={{.HostConfig.Privileged}} devices=[{{range .HostConfig.Devices}}{{.PathOnHost}} {{end}}]' \
      "$name" 2>&1
  done
}

section_udev() {
  local f found=0
  section "udev rules"
  printf '$ ls /etc/udev/rules.d\n'
  if [ -d /etc/udev/rules.d ]; then
    for f in /etc/udev/rules.d/*; do
      [ -e "$f" ] || continue
      found=1
      echo "${f##*/}"
    done
    [ "$found" -eq 1 ] || echo "(empty)"
    printf '$ grep -l 03e7 /etc/udev/rules.d/*\n'
    oak_rule_files || true
  else
    echo "not found: /etc/udev/rules.d"
  fi
}

section_network() {
  section "Network"
  run ip -brief address
  note "listening sockets and connections are in the Network baseline section"
}

# section_network_baseline: a snapshot of this host's own network namespace.
section_network_baseline() {
  local pid line any=0 ct f n names hosts
  section "Network baseline"
  note "a snapshot of this host's own network namespace. Without root, ss names the process only for this user's sockets"
  echo "--- listening and bound sockets"
  printf '$ ss -tulpn\n'
  if have ss; then
    SS_LISTEN_RC=0
    SS_LISTEN=$(bounded ss -tulpn 2>&1) || SS_LISTEN_RC=$?
    printf '%s\n' "$SS_LISTEN"
    [ "$SS_LISTEN_RC" -eq 0 ] || echo "(exit $SS_LISTEN_RC)"
  else
    echo "not found: ss"
  fi
  echo "--- established connections"
  printf '$ ss -tunp state established\n'
  if have ss; then
    SS_EST_RC=0
    SS_EST=$(bounded ss -tunp state established 2>&1) || SS_EST_RC=$?
    printf '%s\n' "$SS_EST"
    [ "$SS_EST_RC" -eq 0 ] || echo "(exit $SS_EST_RC)"
  else
    echo "not found: ss"
  fi
  echo "--- processes behind them (credential values and URL parts withheld; other secrets are not recognised, so read before sharing)"
  if have ss; then
    while IFS= read -r pid <&4; do
      [ -n "$pid" ] || continue
      any=1
      line=$(proc_line "$pid")
      echo "${line:-pid $pid (gone)}"
    done 4< <(printf '%s\n%s\n' "$SS_LISTEN" "$SS_EST" | grep -oE 'pid=[0-9]+' | cut -d = -f 2 | sort -un)
    [ "$any" -eq 1 ] || echo "none named (root's sockets need root)"
  else
    echo "not found: ss"
  fi
  echo "--- running services"
  run systemctl list-units --type=service --state=running --no-pager --no-legend --plain
  run systemctl --user list-units --type=service --state=running --no-pager --no-legend --plain
  echo "--- timers"
  run systemctl list-timers --all --no-pager
  run systemctl --user list-timers --all --no-pager
  echo "--- crontab entries (comments left out; credential values withheld as above)"
  printf '$ crontab -l (entries only, redacted)\n'
  if have crontab; then
    ct=$(user_crontab | crontab_entries)
    echo "${ct:-no entries for $(id -un)}"
  else
    echo "not found: crontab"
  fi
  note "root's crontab needs root; skipped"
  for f in /etc/crontab /etc/cron.d/*; do
    [ -e "$f" ] || continue
    printf '$ entries of %s (redacted)\n' "$f"
    if [ -r "$f" ] && [ -f "$f" ]; then
      ct=$(crontab_entries <"$f")
      echo "${ct:-no entries}"
    else
      echo "not readable without root: $f (skipped)"
    fi
  done
  for f in /etc/cron.hourly /etc/cron.daily /etc/cron.weekly /etc/cron.monthly; do
    [ -d "$f" ] || continue
    names=""
    for n in "$f"/*; do
      [ -e "$n" ] && names="$names${names:+ }${n##*/}"
    done
    echo "$f: ${names:-(empty)} (names only)"
  done
  echo "--- Docker networks and published ports (from the Docker section's docker ps)"
  case $DOCKER_RC in
    0)
      if [ -n "$DOCKER_PS" ]; then
        printf '%s\n' "$DOCKER_PS" | cut -f 1,4,5
      else
        echo "no containers"
      fi
      note "a stopped container shows no ports. One on the host network publishes none here; its listeners are in ss above. One on another network has sockets of its own, which ss here does not list" ;;
    127) echo "not found: docker" ;;
    *) note "docker ps was skipped or failed; see the Docker section" ;;
  esac
  echo "--- resolver"
  printf '$ readlink /etc/resolv.conf\n'
  readlink /etc/resolv.conf 2>/dev/null || echo "not a symlink"
  show_file /etc/resolv.conf
  if service_active systemd-resolved.service; then
    run resolvectl dns
    run resolvectl domain
  else
    note "systemd-resolved is not running; resolvectl skipped, since it could start it"
  fi
  echo "--- URL hosts in Waveshare's code (scheme, host and port only; count, then up to three files)"
  printf '$ scan %s for scheme://host\n' "${WAVESHARE_CODE:-~/ugv_jetson}"
  if [ -z "$WAVESHARE_CODE" ]; then
    echo "not found: ~/ugv_jetson (HOME is not set)"
    URL_HOSTS="not found (HOME is not set)"
  elif [ -L "$WAVESHARE_CODE" ]; then
    echo "a symlink to $(readlink "$WAVESHARE_CODE" 2>/dev/null); not scanned, so the scan stays inside \$HOME"
    URL_HOSTS="not scanned ($WAVESHARE_CODE is a symlink)"
  elif [ ! -d "$WAVESHARE_CODE" ]; then
    echo "not found: $WAVESHARE_CODE"
    URL_HOSTS="not found ($WAVESHARE_CODE)"
  elif ! have perl; then
    echo "not found: perl, which reads the files"
    URL_HOSTS="unknown (perl not found)"
  else
    hosts=$(code_url_hosts "$WAVESHARE_CODE")
    echo "${hosts:-no URLs found}"
    URL_HOSTS=$(printf '%s\n' "$hosts" | awk "$URL_SUMMARY_AWK")
  fi
  note "the code inside Docker containers is not scanned"
}

# ---------------------------------------------------------------- summary ---

in_group_now() {
  case " $(id -nG 2>/dev/null) " in *" $1 "*) echo yes ;; *) echo no ;; esac
}
in_group_db() {
  case " $(id -nG "$(id -un)" 2>/dev/null) " in *" $1 "*) echo yes ;; *) echo no ;; esac
}

oak_rule_files() {
  local hits
  [ -d /etc/udev/rules.d ] || { echo "not found: /etc/udev/rules.d"; return 0; }
  hits=$(grep -l '03e7' /etc/udev/rules.d/* 2>/dev/null | tr '\n' ' ')
  echo "${hits:-none}"
}

# describe_holders NODE: short holder text for the summary.
describe_holders() {
  local pid args out=""
  if ! have fuser && ! have lsof; then echo "holders unknown"; return 0; fi
  while IFS= read -r pid <&4; do
    [ -n "$pid" ] || continue
    args=$(proc_cmd "$pid")
    out="$out${out:+; }pid $pid ${args:-?}"
  done 4< <(holder_pids "$1")
  echo "${out:+held by }${out:-no visible holder}"
}

summary_ram() {
  local kib model
  kib=$(mem_total_kib)
  model=$(jetson_model)
  if [ -z "$kib" ]; then
    echo "not found (no /proc/meminfo)"
    return 0
  fi
  awk -v k="$kib" -v m="$model" 'BEGIN {
    g = k / 1048576
    if (m !~ /Orin/)      c = "not an Orin module, no classification"
    else if (g < 5)       c = "consistent with the 4GB module (3.5 GiB measured on a rover)"
    else if (g < 9)       c = "consistent with an 8GB module, not the ordered 4GB"
    else                  c = "unexpected for an Orin Nano"
    printf "%.1f GiB MemTotal; %s\n", g, c
  }'
}

summary_l4t() {
  local rel rev
  rel=$(l4t_release)
  if [ -z "$rel" ]; then
    echo "not found (/etc/nv_tegra_release)"
    return 0
  fi
  rev=${rel#R36.}
  case $rel in
    R36.*)
      case $rev in
        [5-9]*|[1-9][0-9]*) echo "$rel; WARNING: R36.5 or later, header UART regression reported" ;;
        *) echo "$rel (JetPack 6.x; do not upgrade to JetPack 6.2.2 / R36.5)" ;;
      esac ;;
    *) echo "$rel" ;;
  esac
}

summary_esp32() {
  local n any=0 devpath access
  while IFS= read -r n <&3; do
    any=1
    devpath=$(udev_prop "$n" DEVPATH)
    access="no read/write access for this user"
    [ -r "$n" ] && [ -w "$n" ] && access="read/write for this user"
    printf '  %s  %s; %s%s\n' "$n" "$access" "$(describe_holders "$n")" "${devpath:+; $devpath}"
  done 3< <(esp32_nodes)
  [ "$any" -eq 1 ] || echo "  none found (/dev/ttyTHS*)"
  echo "  hardware.launch.py default: $LAUNCH_DEFAULT_PORT. Waveshare's app.py uses /dev/ttyTHS0;"
  echo "  its ROS driver and NVIDIA (JetPack 6, pins 8/10) use /dev/ttyTHS1."
  echo "  A node held by app.py is the ESP32 link."
}

summary_lidar() {
  local n any=0 vid pid tag
  while IFS= read -r n <&3; do
    any=1
    vid=$(udev_prop "$n" ID_VENDOR_ID)
    pid=$(udev_prop "$n" ID_MODEL_ID)
    tag=""
    [ "$vid:$pid" = "10c4:ea60" ] && tag=" CP210x, a possible D500 LiDAR adapter"
    [ "$vid:$pid" = "1a86:55d3" ] && tag=" QinHeng, a USB adapter seen on a D500 LiDAR"
    printf '  %s  usb %s%s; %s\n' "$n" "${vid:-?}:${pid:-?}" "$tag" "$(describe_holders "$n")"
  done 3< <(usb_serial_nodes)
  [ "$any" -eq 1 ] || echo "  none found (/dev/ttyUSB* /dev/ttyACM*)"
}

summary_app_py() {
  local ct active commented
  if ! have crontab; then
    echo "unknown (crontab not found)"
  else
    ct=$(user_crontab)
    active=$(printf '%s\n' "$ct" | grep -E 'app\.py' | grep -cvE '^[[:space:]]*#')
    commented=$(printf '%s\n' "$ct" | grep -cE '^[[:space:]]*#.*app\.py')
    if [ "$active" -gt 0 ]; then
      echo "YES, an active app.py line in the user crontab; disable it before our driver runs"
    elif [ "$commented" -gt 0 ]; then
      echo "no, the app.py crontab line is commented out"
    else
      echo "no app.py line in the user crontab"
    fi
  fi
}

app_py_running() {
  local pids
  if ! have pgrep; then
    echo "unknown (pgrep not found)"
    return 0
  fi
  pids=$(proc_pids 'app\.py' | tr '\n' ' ')
  if [ -n "${pids// /}" ]; then echo "yes, pid ${pids% }"; else echo "no"; fi
}

# summary_network: counts from the Network baseline's ss snapshot, and
# whether something listens on the TCP ports of the vendor image's
# services. A listener is only a port: the baseline names its process.
summary_network() {
  local listen est ports p name state out=""
  if ! have ss; then
    echo "unknown (ss not found)"
    return 0
  fi
  if [ "$SS_LISTEN_RC" -ne 0 ] || [ "$SS_EST_RC" -ne 0 ]; then
    echo "unknown (ss failed)"
    return 0
  fi
  listen=$(printf '%s\n' "$SS_LISTEN" | awk '$1 == "tcp" || $1 == "udp"' | grep -c .)
  est=$(printf '%s\n' "$SS_EST" | awk '$1 == "tcp" || $1 == "udp"' | grep -c .)
  ports=$(printf '%s\n' "$SS_LISTEN" |
    awk '$1 == "tcp" && $2 == "LISTEN" { n = split($5, a, ":"); print a[n] }' | sort -un | tr '\n' ' ')
  for p in 23 5000 5100 8888; do
    case $p in
      23) name="container SSH" ;;
      5000) name="app.py" ;;
      5100) name="ROS web tool" ;;
      *) name="JupyterLab" ;;
    esac
    case " $ports " in
      *" $p "*) state=yes ;;
      *) state=no ;;
    esac
    out="$out${out:+, }$p ($name) $state"
  done
  echo "$listen TCP/UDP sockets listening or bound, $est established; TCP $out"
}

section_summary() {
  local oak usb_list video v found
  section "Summary"
  echo "generated: $STAMP"
  echo "module: $(jetson_model | grep . || echo 'not found')"
  echo "module RAM: $(summary_ram)"
  echo "L4T release: $(summary_l4t)"
  echo "ESP32 serial candidates:"
  summary_esp32
  echo "dialout member: this login $(in_group_now dialout); account $(in_group_db dialout)"
  echo "LiDAR serial candidates:"
  summary_lidar
  usb_list=""
  have lsusb && usb_list=$(bounded lsusb 2>/dev/null)
  oak=$(printf '%s\n' "$usb_list" | grep -i 'ID 03e7:' | head -n 1)
  if have lsusb; then
    echo "OAK-D Lite (USB 03e7): ${oak:-not found}"
  else
    echo "OAK-D Lite (USB 03e7): unknown (lsusb not found)"
  fi
  echo "OAK udev rule (/etc/udev/rules.d): $(oak_rule_files)"
  video=""
  found=0
  for v in /dev/video*; do
    [ -e "$v" ] || continue
    found=1
    video="$video${video:+, }$v ($(cat "/sys/class/video4linux/${v#/dev/}/name" 2>/dev/null || echo unknown))"
  done
  [ "$found" -eq 1 ] || video="not found"
  echo "camera (/dev/video*): $video"
  echo "app.py autostart: $(summary_app_py)"
  echo "app.py running now: $(app_py_running)"
  echo "network: $(summary_network)"
  echo "URL hosts in Waveshare's code: $URL_HOSTS"
  echo "report mode: read-only; no sudo; serial ports never opened"
}

report() {
  echo "# robotics-stack rover inventory (inventory.sh v$VERSION)"
  echo "generated: $STAMP"
  echo "read-only: no sudo, nothing written except the -o report, serial ports never opened; root-only items are skipped with a note"
  section_host
  section_jetson
  section_storage
  section_serial
  section_usb
  section_waveshare
  section_docker
  section_udev
  section_network
  section_network_baseline
  section_summary
  return 0
}

# ------------------------------------------------------------------ output ---

if [ -z "$OUT_ARG" ]; then
  report | hide_url_parts
  exit 0
fi

# An empty or relative HOME would put "under \$HOME" in the current
# directory.
case ${HOME:-} in
  /*) ;;
  *) echo "$PROG: cannot resolve \$HOME: it is not set to an absolute path" >&2; exit 2 ;;
esac
home_real=$(cd "$HOME" 2>/dev/null && pwd -P) || {
  echo "$PROG: cannot resolve \$HOME" >&2
  exit 2
}
if [ -d "$OUT_ARG" ]; then
  out_dir=$OUT_ARG
  out_base="rover-inventory-$STAMP_FILE.txt"
else
  case $OUT_ARG in
    */) echo "$PROG: directory does not exist: $OUT_ARG" >&2; exit 2 ;;
  esac
  out_dir=$(dirname "$OUT_ARG")
  out_base=$(basename "$OUT_ARG")
fi
out_dir_real=$(cd "$out_dir" 2>/dev/null && pwd -P) || {
  echo "$PROG: directory does not exist: $out_dir" >&2
  exit 2
}
case "$out_dir_real/" in
  "$home_real"/*) ;;
  *) echo "$PROG: -o must name a file under \$HOME ($home_real): $OUT_ARG" >&2; exit 2 ;;
esac
case $out_base in
  . | .. | "") echo "$PROG: not a file name: $OUT_ARG" >&2; exit 2 ;;
esac
out_file="$out_dir_real/$out_base"
if [ -e "$out_file" ] || [ -L "$out_file" ]; then
  echo "$PROG: refusing to overwrite $out_file" >&2
  exit 2
fi
# perl creates the report file before any probe runs. It moves into the
# report directory and checks that it still resolves under $HOME (a
# directory in the path could be swapped for a symlink after the checks
# above), creates the file with one sysopen(O_CREAT|O_EXCL|O_NOFOLLOW,
# 0600), points its stdout at it, and only then runs this script again
# without -o to write the report. O_EXCL never opens anything that exists,
# so a symlink to a serial device or a FIFO placed at the path is refused,
# not opened (bash noclobber only refuses an existing regular file).
# Nothing reopens the file by name. perl-base is part of every Ubuntu
# install.
if ! have perl; then
  echo "$PROG: -o needs perl to create the report safely; run without -o" >&2
  exit 2
fi
# The script to re-run is BASH_SOURCE, not $0: fed on stdin
# (ssh rover 'bash -s' < inventory.sh), $0 is the shell's own name and
# could resolve to a file called bash in the working directory. On stdin
# BASH_SOURCE is empty, and under bash <(...) it is a pipe, so -o refuses.
# CDPATH is cleared, or cd would print the directory it chose.
src=${BASH_SOURCE[0]:-}
if [ -z "$src" ] || [ ! -f "$src" ]; then
  echo "$PROG: -o needs the script as a file, not on stdin: bash inventory.sh -o PATH" >&2
  exit 2
fi
self="$(CDPATH='' cd -P -- "$(dirname -- "$src")" 2>/dev/null && pwd -P)/$(basename -- "$src")"
if [ ! -f "$self" ]; then
  echo "$PROG: cannot find this script at $self" >&2
  exit 2
fi
# The writer exits 3 when it created nothing, also when perl cannot load
# a module, and 4 when the file exists but the report could not be
# started in it.
# The single-quoted $ names below are perl's, not shell expansions.
# shellcheck disable=SC2016
WRITE_NEW_FILE='
BEGIN { $SIG{__DIE__} = sub { return if $^S; print STDERR $_[0]; exit 3 } }
use Cwd qw(abs_path);
use Fcntl qw(O_WRONLY O_CREAT O_EXCL O_NOFOLLOW);
sub fail { my ($code, $why) = @_; print STDERR "$why\n"; exit $code }
my ($dir, $base, $home, @report) = @ARGV;
chdir $dir or fail(3, "$dir: $!");
my $here = abs_path(".");
fail(3, "$dir no longer resolves under $home")
  unless defined $here && index("$here/", "$home/") == 0;
sysopen(my $fh, $base, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW, 0600)
  or fail(3, "$base: $!");
open(STDOUT, ">&", $fh) or fail(4, "$base: $!");
close($fh);
exec { $report[0] } @report or fail(4, "$report[0]: $!");
'
rc=0
perl -e "$WRITE_NEW_FILE" "$out_dir_real" "$out_base" "$home_real" "$BASH" "$self" || rc=$?
case $rc in
  0) echo "$PROG: wrote $out_file" >&2; exit 0 ;;
  3) echo "$PROG: cannot create $out_file" >&2 ;;
  *) echo "$PROG: report incomplete: $out_file (exit $rc)" >&2 ;;
esac
exit 2
