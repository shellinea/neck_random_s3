"""Read-only ESP-IDF UART/log decoder: plan, endpoint PWM readback, CSV for observations."""

import argparse
from contextlib import ExitStack
import csv
from datetime import datetime
from pathlib import Path
import re
import sys
import time


ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
CLOCK = re.compile(r'\b[DIWEV] \((\d+)\) NECK_')
ACTION = re.compile(r'(AUTO|MANUAL) action=(\d+) (\w+) speed=(\w+) from=(\d+),(\d+) yaw_span=\d+ hold_ms=(\d+)')
SEGMENT = re.compile(r'segment=(\d+) target=(\d+),(\d+) duration_ms=(\d+)')
CENTER = re.compile(r'CENTER from=(\d+),(\d+) target=(\d+),(\d+) duration_ms=(\d+) hold_ms=(\d+)')
PWM = re.compile(r'GPIO(13|14) pulse_us=(\d+) duty_set=(\d+) duty_read=(\d+) hz=(\d+)')
STATUS = re.compile(r'action=(\d+) (complete|replaced) at (\d+),(\d+)')
FIELDS = ('event', 'observed_at', 'board_ms', 'row', 'mode', 'action', 'name', 'grade', 'duration_ms', 'hold_ms',
          'start_yaw_us', 'start_pitch_us', 'target_yaw_us', 'target_pitch_us', 'axis', 'command_us',
          'duty_set', 'duty_read', 'pwm_equivalent_us', 'pwm_minus_target_us', 'status',
          'measured_pulse_us', 'observed_yaw_deg', 'observed_pitch_deg', 'observation_note')


class Decoder:
    def __init__(self, writer=None):
        self.writer = writer
        self.event = 0
        self.plan = {}
        self.rows = 0

    def begin(self, **fields):
        self.event += 1
        self.plan = fields

    def emit(self, row, board_ms, **fields):
        self.rows += 1
        if self.writer:
            self.writer.writerow(dict(event=self.event, row=row, board_ms=board_ms,
                                      observed_at=datetime.now().isoformat(timespec='milliseconds'),
                                      **(self.plan | fields)))

    def feed(self, line):
        line = ANSI.sub('', line)
        stamp = CLOCK.search(line)
        board_ms = int(stamp[1]) if stamp else ''
        if m := ACTION.search(line):
            mode, action, name, grade, y, p, hold = m.groups()
            self.begin(mode=mode, action=int(action), name=name, grade=grade, start_yaw_us=int(y),
                       start_pitch_us=int(p), hold_ms=int(hold))
        elif m := CENTER.search(line):
            y, p, ty, tp, ms, hold = map(int, m.groups())
            self.begin(mode='CENTER', name='center', start_yaw_us=y, start_pitch_us=p, hold_ms=hold)
            self.segment(board_ms, ty, tp, ms)
        elif m := SEGMENT.search(line):
            _, ty, tp, ms = map(int, m.groups())
            self.segment(board_ms, ty, tp, ms)
        elif m := PWM.search(line):
            pin, cmd, duty_set, duty_read, hz = map(int, m.groups())
            axis = 'yaw' if pin == 13 else 'pitch'
            if not hz:
                return
            actual = duty_read * 1_000_000 / (hz * (1 << 14))
            target = self.plan.get(f'target_{axis}_us', '')
            error = round(actual-target, 2) if isinstance(target, int) else ''
            detail = f' vs target {error:+.2f}us' if error != '' else ' (no target in log)'
            flag = ' SET/READ MISMATCH' if duty_set != duty_read else ''
            print(f'#{self.event} {axis:5} command={cmd}us duty={duty_set}/{duty_read} '
                  f'PWM-equivalent={actual:.2f}us{detail}{flag}', flush=True)
            self.emit('PWM', board_ms, axis=axis, command_us=cmd, duty_set=duty_set, duty_read=duty_read,
                      pwm_equivalent_us=round(actual, 2), pwm_minus_target_us=error)
            if axis == 'pitch' and self.plan.get('mode') == 'CENTER':
                self.plan = {}
        elif m := STATUS.search(line):
            action, status, y, p = m.groups()
            print(f'#{self.event} action {action} {status}; last command yaw={y}, pitch={p}us', flush=True)
            self.emit('STATUS', board_ms, status=status)
            self.plan = {}
        elif 'AUTO READY' in line or 'STANDBY: PWM stopped' in line or 'action mode stopped' in line:
            print(line.strip(), flush=True)
            if 'AUTO READY' in line or 'STANDBY: PWM stopped' in line:
                self.plan = {}

    def segment(self, board_ms, yaw, pitch, duration):
        if not self.plan:
            self.begin(mode='UNKNOWN')
        self.plan.update(target_yaw_us=yaw, target_pitch_us=pitch, duration_ms=duration)
        y, p = self.plan.get('start_yaw_us'), self.plan.get('start_pitch_us')
        delta = f' dYaw={yaw-y:+d} dPitch={pitch-p:+d}us' if y is not None and p is not None else ''
        print(f'#{self.event} {self.plan.get("mode", "")} {self.plan.get("name", "")} '
              f'plan ({y},{p})->({yaw},{pitch})us{delta} move={duration}ms '
              f'hold={self.plan.get("hold_ms", "?")}ms {self.plan.get("grade", "")}', flush=True)
        self.emit('PLAN', board_ms)


def lines_from_port(port, baud, seconds):
    import serial
    with serial.Serial(port=None, baudrate=baud, timeout=0.2, xonxoff=False, rtscts=False, dsrdtr=False) as device:
        device.dtr = False
        device.rts = False
        device.port = port
        device.open()
        deadline = time.monotonic()+seconds if seconds else float('inf')
        pending = bytearray()
        while time.monotonic() < deadline:
            pending.extend(device.read(max(1, min(device.in_waiting, 4096))))
            while (end := pending.find(b'\n')) >= 0:
                yield pending[:end+1].decode('utf-8', 'replace')
                del pending[:end+1]
            if len(pending) > 8192:
                pending.clear()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--port', help='Read an idle COM port without sending keystrokes')
    source.add_argument('--log', type=Path, help='Parse an exported ESP-IDF Monitor log without opening a port')
    p.add_argument('--baud', type=int, default=115200)
    p.add_argument('--seconds', type=float, default=0, help='Stop live capture after N seconds; 0 means until Ctrl+C')
    p.add_argument('--csv', type=Path, help='Create a CSV for comparison with video or external measurements')
    p.add_argument('--raw', type=Path, help='Save a plain-text copy of captured log lines')
    args = p.parse_args()
    if args.seconds < 0:
        p.error('--seconds must be non-negative')
    paths = [x.resolve() for x in (args.log, args.csv, args.raw) if x]
    if len(paths) != len(set(paths)):
        p.error('input, CSV and raw log must be different paths')
    try:
        with ExitStack() as fs:
            writer = None
            if args.csv:
                table = fs.enter_context(args.csv.open('x', newline='', encoding='utf-8-sig'))
                writer = csv.DictWriter(table, fieldnames=FIELDS)
                writer.writeheader()
            raw = fs.enter_context(args.raw.open('x', encoding='utf-8')) if args.raw else None
            decoder = Decoder(writer)
            if args.log:
                lines = fs.enter_context(args.log.open(encoding='utf-8-sig', errors='replace'))
            else:
                from contextlib import closing
                lines = fs.enter_context(closing(lines_from_port(args.port, args.baud, args.seconds)))
            print('PWM readback is a register value, NOT physical pulse or servo angle feedback.', flush=True)
            try:
                for line in lines:
                    if raw:
                        raw.write(line)
                        raw.flush()
                    decoder.feed(line)
                    if args.csv:
                        table.flush()
            except KeyboardInterrupt:
                print('Capture stopped.', flush=True)
            print(f'{decoder.rows} decoded rows.', flush=True)
    except (OSError, ImportError) as e:
        print(f'Cannot read/capture: {e}. If the port is busy, use --log or close the other Monitor first.', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    sys.exit(main())
