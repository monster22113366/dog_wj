"""Decode an archived experiment using its own schema and capture watermark."""
import argparse
from contextlib import ExitStack
import csv
import json
from pathlib import Path
import zipfile

from protocol import MASK, INVALID_TIME
from session import Session


class TimeSegments:
    """按已收到的 System 时间质量划分可用于统计的 MCU 时间段。"""

    def __init__(self):
        self.breaks = []
        self.uncertain_intervals = []
        self.segments = []
        self.samples = {}
        self.start = self.end = None
        self.confirmed = None
        self.pending = None

    def _save_segment(self, end, samples):
        if samples:
            self.segments.append((self.start, end, samples))

    def _interrupt(self, offset, known_break, missing):
        if self.pending is not None:
            if known_break and self.pending in self.uncertain_intervals:
                # 已经排除了这一窗口。新的质量信号确认窗口内确有断点。
                self.uncertain_intervals.remove(self.pending)
                self.pending['signal_offset'] = offset
                self.breaks.append(self.pending)
            return
        confirmed_offset = None
        # 丢失的 System 可能包含唯一断点标记，只留下上一次已确认的时基。
        if self.confirmed is not None:
            confirmed_offset, confirmed_samples = self.confirmed
            self._save_segment(confirmed_offset, confirmed_samples)
        self.pending = dict(last_confirmed_offset=confirmed_offset, signal_offset=offset,
                            resume_offset=None)
        if known_break:
            self.breaks.append(self.pending)
        else:
            self.pending['missing_system_frames'] = missing
            self.uncertain_intervals.append(self.pending)
        self.samples = {}
        self.start = self.end = self.confirmed = None

    def observe(self, frame):
        gid, _, stamp, fields, offset, delta = frame
        status = fields.get('dwt_status') if gid == 0 else None
        system_gap = gid == 0 and delta is not None and delta > 1
        known_break = stamp == INVALID_TIME or status == 6
        if known_break or system_gap:
            self._interrupt(offset, known_break, delta - 1 if system_gap else 0)
        if stamp == INVALID_TIME:
            return
        confirmed = gid == 0 and status in (None, 1, 6)
        if self.pending is not None:
            if not confirmed:
                return
            # 有限时间戳和状态 6 可以共存，表示本次时基已恢复但仍报告之前的断点。
            self.pending['resume_offset'] = offset
            self.pending = None
        if self.start is None:
            self.start = offset
        self.end = offset
        first, _, count = self.samples.get(gid, (stamp, stamp, 0))
        self.samples[gid] = (first, stamp, count + 1)
        if confirmed:
            self.confirmed = offset, self.samples.copy()

    def report(self, names):
        self._save_segment(self.end, self.samples)
        segments = []
        for start, end, samples in self.segments:
            groups = {}
            for gid, (first, last, count) in samples.items():
                hz = (count - 1) * 1e6 / (last - first) if last > first else None
                groups[names[gid]] = dict(first_us=first, last_us=last, timestamped_frames=count,
                                         timestamped_hz=hz)
            segments.append(dict(start_offset=start, end_offset=end, groups=groups))
        quality = ('unreliable' if self.breaks else
                   'continuity_unknown' if self.uncertain_intervals else 'no_break_observed')
        return dict(whole_capture_rate=quality, breaks=self.breaks,
                    uncertain_intervals=self.uncertain_intervals, segments=segments)


def save_json(path, data):
    tmp = path.with_suffix('.json.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def _export(directory):
    directory = Path(directory)
    meta = json.loads((directory/'metadata.json').read_text())
    schema = json.loads((directory/'schema.json').read_text())
    session = Session(schema, meta)
    groups = {g['id']: g for g in schema['groups']}
    data = directory/'data'
    data.mkdir(exist_ok=True)
    stats, systems = {}, []
    timing = TimeSegments()
    with ExitStack() as stack:
        writers = {}
        for gid, (cols, _) in session.formats.items():
            csvfile = stack.enter_context((data/(session.names[gid]+'.csv')).open('w', newline=''))
            writers[gid] = csv.writer(csvfile)
            writers[gid].writerow(['timestamp_us','sequence', *cols])
            stats[gid] = dict(frames=0, timestamped_frames=0, first_us=None, last_us=None, gaps=None,
                              first_timed_row=None, last_timed_row=None)
        raw = stack.enter_context((directory/'raw.bin').open('rb'))
        while True:
            block = raw.read(65536)
            for frame in session.feed(block, final=not block):
                gid, seq, stamp, values, _, delta = frame
                writers[gid].writerow([stamp, seq, *values.values()])
                timing.observe(frame)
                st = stats[gid]
                st['frames'] += 1
                if delta is not None:
                    st['gaps'] = (st['gaps'] or 0) + delta - 1
                if stamp != INVALID_TIME:
                    st['timestamped_frames'] += 1
                    st['last_timed_row'] = st['frames']
                    if st['first_us'] is None:
                        st['first_timed_row'] = st['frames']
                        st['first_us'] = stamp
                    st['last_us'] = stamp
                if gid == 0:
                    if len(systems) == 2:
                        systems.pop()
                    systems.append(values)
            if not block:
                break
    limits = [t for st in stats.values() for t in (st['first_us'],st['last_us']) if t is not None]
    counts = {**session.errors, **session.counts}
    mcu_time = timing.report(session.names)
    text = ['# Telemetry capture', '', f"Experiment: {meta['name']}. End: {meta.get('end_reason')}.",
            f"Identity: {session.identity}. Valid raw start offset: {session.start}.",
            f"MCU time range (µs): {min(limits) if limits else 'unknown'} … {max(limits) if limits else 'unknown'}.",
            '', '| Group | Frames | Configured Hz | Received Hz in timed span | Timestamped rows Hz | Interior missing sequences | Queue drops Δ | RTT drops Δ |',
            '|---|---:|---:|---:|---:|---:|---:|---:|']
    for gid, st in stats.items():
        span = (st['last_us'] or 0) - (st['first_us'] or 0)
        # Exclude the untimed edges; interior received rows still lie within the observed interval.
        rows = st['last_timed_row'] - st['first_timed_row'] if span > 0 else 0
        rate_available = span > 0 and mcu_time['whole_capture_rate'] == 'no_break_observed'
        st['observed_hz'] = rows * 1e6 / span if rate_available else None
        st['timestamped_hz'] = (st['timestamped_frames']-1) * 1e6 / span if rate_available else None
        for field in ('queue_drop','rtt_drop'):
            key = field+'.'+session.names[gid]
            st[field+'_delta'] = ((systems[-1][key]-systems[0][key]) & MASK
                                  if len(systems)==2 and key in systems[0] else None)
        def display(value):
            return 'unknown' if value is None else str(round(value, 3))
        text.append('| '+' | '.join([session.names[gid],str(st['frames']),str(groups[gid]['hz']),display(st['observed_hz']),
            display(st['timestamped_hz']),display(st['gaps']),display(st['queue_drop_delta']),display(st['rtt_drop_delta'])])+' |')
    health = {}
    if systems:
        latest = systems[-1]
        health = {name:latest[name] for name in ('dwt_status','clock_hz','isr_pending','main_pending','up_free','encode_drop')
                  if name in latest}
        health['sample_peak_cycles'] = ({name:latest['sample_max_cycles.'+name] for name in session.names.values()
                                         if 'sample_max_cycles.'+name in latest}
                                        if latest.get('dwt_status') == 1 else None)
    if timing.breaks:
        text += ['', 'Whole-capture frequency is unreliable across DWT discontinuities. The MCU time '
                     'range uses the accumulated timestamps and does not include all wall-clock time.']
    if timing.uncertain_intervals:
        text += ['', 'System sequence gaps leave MCU time continuity unknown. Whole-capture '
                     'frequency is unavailable because a missing System frame could report a DWT discontinuity.']
    if timing.breaks or timing.uncertain_intervals:
        text += ['Segment boundaries are accepted raw byte offsets. Samples between the last confirmed '
                 'time boundary and the re-established time base remain in CSV and are excluded from rates.',
                 '', '| Segment | Raw byte offsets | Group | Timed frames | Timestamped rows Hz |',
                 '|---:|---|---|---:|---:|']
        for number, segment in enumerate(mcu_time['segments'], 1):
            offsets = f"{segment['start_offset']}–{segment['end_offset']}"
            for group, info in segment['groups'].items():
                text.append(f"| {number} | {offsets} | {group} | {info['timestamped_frames']} | "
                            f"{display(info['timestamped_hz'])} |")
    text += ['', f"Latest System health: {json.dumps(health) if health else 'unknown'}.",
             f"CRC failures: {counts.get('crc',0)}. Header/layout errors: "
             f"{counts.get('invalid_header',0)}/{counts.get('layout',0)}.",
             f"Decoder and timestamp counters: {json.dumps(counts)}.",
             'When no break is observed, both rates use each group’s first and last valid MCU timestamp. '
             'These are MCU time estimates.',
             f"Session anomaly: {session.problem or 'none observed'}. Capture error: {meta.get('error') or 'none reported'}.",
             '', 'Missing first/last frames are unknown. Queue/RTT deltas cover only the interval between '
             'accepted System reports. Interior gaps can include those drops; do not add these counts. '
             'Groups have independent time axes. No interpolation. UINT64_MAX denotes unavailable MCU time.']
    (directory/'summary.md').write_text('\n'.join(text)+'\n')
    meta.update(analysis_status="complete", analysis_error=None, identity=session.identity, mcu_identity=session.reported, valid_start_offset=session.start,
                session_problem=session.problem, quality=counts, system_health=health,
                groups_observed={session.names[i]:v for i,v in stats.items()}, mcu_time=mcu_time)
    save_json(directory/'metadata.json',meta)
    archive = directory.parent/(directory.name+'.zip')
    tmp = archive.with_suffix('.zip.tmp')
    with zipfile.ZipFile(tmp,'w',zipfile.ZIP_DEFLATED) as z:
        for name in ('raw.bin','schema.json','metadata.json','summary.md','openocd.log'):
            z.write(directory/name, directory.name+'/'+name)
        for gid in stats:
            path = data/(session.names[gid]+'.csv')
            z.write(path, directory.name+'/data/'+path.name)
    tmp.replace(archive)
    return archive


def analyze(directory):
    directory = Path(directory)
    try:
        return _export(directory)
    except Exception as exc:
        # Preserve capture outcome and raw bytes even if validation, CSV or ZIP fails.
        path = directory/'metadata.json'
        try:
            meta = json.loads(path.read_text())
            meta.update(analysis_status='failed', analysis_error=str(exc))
            save_json(path,meta)
        except (OSError, ValueError):
            pass
        raise


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    print(analyze(parser.parse_args().directory))
