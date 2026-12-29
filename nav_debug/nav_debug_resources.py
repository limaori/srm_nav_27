"""Linux process samples for one dashboard launch. No ROS or extra dependencies."""
import os
import time
from pathlib import Path

PROC = Path('/proc')
HZ = os.sysconf('SC_CLK_TCK')
PAGE_MIB = os.sysconf('SC_PAGE_SIZE') / 1048576


def read_stat(pid):
    # comm may contain blanks and parentheses. The fields after the final ')' start at #3.
    data = (PROC / str(pid) / 'stat').read_bytes()
    name, rest = data.rsplit(b')', 1)
    values = rest.split()
    if values[0] in (b'Z', b'X'):
        raise ProcessLookupError()
    return (int(values[19]), int(values[11]) + int(values[12]), int(values[21]),
            int(values[17]), name.partition(b'(')[2].decode(errors='replace'))


def launch_identity(pid, started_at):
    """Identify the group leader by PID and kernel start time, including after collector restart."""
    try:
        return dict(generation=started_at, pgid=pid, start_ticks=read_stat(pid)[0])
    except (OSError, ValueError, IndexError):
        return dict(generation=started_at)


def parse_session(value):
    # Older servers wrote just the launch time. Never infer a group from a timestamp.
    obj = value if isinstance(value, dict) else {}
    gen = obj.get('generation', value)
    pgid, start = obj.get('pgid'), obj.get('start_ticks')
    if type(gen) not in (float, int) or not 0 < gen < float('inf'):
        return None, None
    if type(pgid) is int and 1 < pgid < 2**31 and type(start) is int and start > 0:
        return gen, (pgid, start)
    return gen, None


def process_name(pid, comm):
    # Keep just a program basename. Never record paths, arguments or environment variables.
    try:
        with (PROC / str(pid) / 'cmdline').open('rb') as source:
            argv = source.read(2048).split(b'\0')
        name = os.path.basename(argv[0]).decode(errors='replace')
        if comm.startswith('ruby') and (argv[0].startswith((b'ign gazebo ', b'gz sim ')) or
                                       name in ('ign', 'gz', 'ruby')):
            return 'Gazebo'
        if name.startswith('python') and len(argv) > 1 and not argv[1].startswith(b'-'):
            name = os.path.basename(argv[1]).decode(errors='replace')
        return (comm if not name or any(c.isspace() for c in name) else name)[:64]
    except OSError:
        return comm


def switches(pid):
    # Linux /proc/PID/status contains context switches of the thread group leader only.
    try:
        with (PROC / str(pid) / 'status').open('rb') as source:
            values = {k: int(v) for k, _, v in (line.partition(b':') for line in source)
                      if k in (b'voluntary_ctxt_switches', b'nonvoluntary_ctxt_switches')}
        return values[b'voluntary_ctxt_switches'], values[b'nonvoluntary_ctxt_switches']
    except (OSError, KeyError, ValueError):
        return None


def members(identity):
    if identity is None:
        return
    group, start = identity
    try:
        if os.getpgid(group) != group or read_stat(group)[0] != start:
            return
        with os.scandir(PROC) as entries:
            for entry in entries:
                if not entry.name.isdecimal():
                    continue
                pid = int(entry.name)
                try:
                    if os.getpgid(pid) == group:
                        yield pid
                except OSError:
                    continue
    except (OSError, ValueError, IndexError):
        return


class ProcessSampler:
    """Keep only one interval. CPU 100% means one fully occupied logical core."""
    def __init__(self, identity=None):
        self.identity = identity
        self.previous = {}
        self.last_time = None

    def sample(self):
        now = time.monotonic()
        interval = now - self.last_time if self.last_time is not None else 0.
        current, rows = {}, []
        pids = set(members(self.identity))
        pids.add(os.getpid())
        if os.getppid() > 1:
            pids.add(os.getppid())
        for pid in sorted(pids):
            try:
                start, ticks, rss, threads, comm = read_stat(pid)
            except (OSError, ValueError, IndexError):
                continue
            old = self.previous.get((pid, start))
            name = old[2] if old and old[3] == comm else process_name(pid, comm)
            counts = switches(pid)
            current[pid, start] = ticks, counts, name, comm
            cpu = voluntary = involuntary = None
            if old and 0 < interval <= 3. and ticks >= old[0]:
                cpu = round((ticks - old[0]) * 100. / (HZ * interval), 2)
                if counts and old[1] and all(a >= b for a, b in zip(counts, old[1])):
                    voluntary, involuntary = (a - b for a, b in zip(counts, old[1]))
            rows.append([pid, start, name, cpu, round(rss * PAGE_MIB, 2), threads,
                         voluntary, involuntary])
        self.previous = current
        self.last_time = now
        return [rows, round(interval * 1000, 2) if interval > 0 else None,
                round((time.monotonic() - now) * 1000, 3)]
