"""Deterministic source/trajectory model; does not run the ESP32 firmware."""
import argparse
import re
import statistics
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('source', type=Path)
parser.add_argument('--seed', type=lambda value: int(value, 0), required=True)
parser.add_argument('--moves', type=int, required=True)
args = parser.parse_args()
source = args.source.read_text(encoding='utf-8')
state = args.seed
assert 0 < state < 2**32 and args.moves > 0


def constant(name):
    return int(re.search(rf'^#define {name} (\d+)$', source, re.M)[1])


def rng(lo, hi):
    global state
    n = hi - lo + 1
    while True:
        state ^= (state << 13) & 0xffffffff
        state ^= state >> 17
        state ^= (state << 5) & 0xffffffff
        if state >= 2**32 % n:
            return lo + state % n


axes = ('YAW', 'PITCH')
center = tuple(constant(a + '_CENTER_US') for a in axes)
limits = [(constant(a + '_OLD_MIN_US') + constant('LIMIT_MARGIN_US'),
           constant(a + '_OLD_MAX_US') - constant('LIMIT_MARGIN_US')) for a in axes]
ratios = [(c - lo, hi - c) for (lo, hi), c in zip(limits, center)]
caps = tuple(constant(a + '_SPEED_US_S') for a in axes)
update = constant('UPDATE_MS')
assert 't*t*t*(10.0f+t*(-15.0f+6.0f*t))' in source
assert 'output(p,0);' in source and 'p=constrain(p);' in source
move_body = source.split('static bool move_to(', 1)[1].split('static void start_pwm(', 1)[0]
assert 'run_wait' not in move_body and move_body.count('vTaskDelay') == 1
assert 'vTaskDelayUntil(&wake,pdMS_TO_TICKS(UPDATE_MS))' in move_body


def span(axis, offset):
    return ratios[axis][int(offset >= 0)]


def load(position):
    return sum(abs(d) / span(a, d) for a, value in enumerate(position) if (d := value - center[a]))


def constrain(position):
    clipped = tuple(min(hi, max(lo, v)) for (lo, hi), v in zip(limits, position))
    total = load(clipped)
    return tuple(c + int((v - c) / total) for v, c in zip(clipped, center)) if total > 1 else clipped


trial = 'unsigned *hold_ms' in source
number_pair = r'(\d+),(\d+)'
if trial:
    assert 'running=run_wait(hold_ms);' in source and 'random_target(current,&hold_ms)' in source
    amp_band = (constant('STROKE_AMP_MIN'), constant('STROKE_AMP_MAX'))
    accent_band = (constant('ACCENT_MIN'), constant('ACCENT_MAX'))
    tempo_band = (constant('TEMPO_MIN_PCT'), constant('TEMPO_MAX_PCT'))
    target_body = source.split('static position_t random_target(', 1)[1].split('/* All motion writes', 1)[0]
    long_hold, ordinary_hold = [tuple(map(int, pair)) for pair in re.findall(
        r'\*hold_ms=(?:random_range\(0,1\)\?)?random_range\(' + number_pair + r'\)', target_body)]
    assert 'random_range(0,3)!=0' in source and 'abs(offset)*2>=span' in source
else:
    old_hold = tuple(map(int, re.search(r'running=run_wait\(random_range\(' + number_pair + r'\)\);', source).groups()))
    random_duration = tuple(map(int, re.search(r'int duration=random_range\(' + number_pair + r'\);', source).groups()))


def baseline(current):
    for _ in range(16):
        target = center
        if rng(0, 5) != 0:
            signs = ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, -1), (-1, 1), (1, 1))[rng(0, 7)]
            amplitudes = [rng(350, 1000) if s else 0 for s in signs]
            if all(signs):
                amplitudes = [rng(350, 650), rng(350, 650)]
                total = sum(amplitudes)
                if total > 1000:
                    amplitudes = [a * 1000 // total for a in amplitudes]
            target = constrain(tuple(c + s * (span(a, s) * amp // 1000)
                                     for a, (c, s, amp) in enumerate(zip(center, signs, amplitudes))))
        if abs(target[0] - current[0]) >= 40 or abs(target[1] - current[1]) >= 20:
            break
    else:
        target = (limits[0][0] if current[0] >= center[0] else limits[0][1], center[1])
    return target, rng(*random_duration), 100, rng(*old_hold)


def candidate(current):
    lead = 0 if rng(0, 3) != 0 else 1
    follow = 1 - lead
    offset = current[lead] - center[lead]
    sign = (1 if offset < 0 else -1) if abs(offset) * 2 >= span(lead, offset) else (1 if rng(0, 1) else -1)
    amp = rng(*amp_band)
    accent_sign = 1 if rng(0, 1) else -1
    accent = rng(*accent_band)
    p = list(center)
    p[lead] += sign * (span(lead, sign) * amp // 1000)
    p[follow] += accent_sign * (span(follow, accent_sign) * accent // 1000)
    if amp >= constant('LONG_HOLD_AMP') and rng(0, 3) == 0:
        hold = rng(*long_hold)
    else:
        hold = rng(*ordinary_hold) if rng(0, 1) else 0
    target = constrain(p)
    assert target == tuple(p) and load(target) <= 0.90 + 1e-9
    assert target != center and abs(target[lead] - current[lead]) >= 32
    return target, constant('MOVE_MIN_MS'), rng(*tempo_band), hold


positions = center
center_stops = crossings = 0
stops = []
peak_utilization = max_load = 0.0
for _ in range(args.moves):
    target, floor_ms, tempo, hold = (candidate if trial else baseline)(positions)
    distance = [abs(b - a) for a, b in zip(positions, target)]
    denominators = [v * tempo for v in caps]
    duration = max(floor_ms, *((d * 187500 + v - 1) // v for d, v in zip(distance, denominators)))
    for d, cap in zip(distance, caps):
        peak_utilization = max(peak_utilization, d * 1875 / duration / cap)
        assert d * 1875 / duration <= cap * tempo / 100 + 1e-9
    center_stops += target == center and hold > 0
    crossings += any((a-c) * (b-c) < 0 for a, b, c in zip(positions, target, center))
    # Sample every frame for a deterministic subset, plus every trajectory endpoint.
    for time_ms in (range(0, duration, update) if len(stops) < 1000 else ()):
        u = time_ms / duration
        e = u**3 * (10 + u * (-15 + 6 * u))
        p = constrain(tuple(a + int((1 if b >= a else -1) * (abs(b-a) * e + 0.5))
                            for a, b in zip(positions, target)))
        assert load(p) <= 1 + 1e-9
    max_load = max(max_load, load(target))
    assert max_load <= 1 + 1e-9
    stops.append(hold)
    positions = target

positive = [ms for ms in stops if ms]
long_count = sum(ms >= 450 for ms in stops)
assert crossings > 0
if trial:
    assert center_stops == 0 and len(positive) < len(stops) and any(ms >= 450 for ms in positive)
    assert all(80 <= ms <= 180 or 450 <= ms <= 900 for ms in positive)
else:
    assert center_stops > 0 and len(positive) == len(stops)
print(f'HOST MODEL moves={args.moves} seed={args.seed:#x} endpoint_holds={len(positive)} '
      f'center_holds={center_stops} axis_center_crossing_strokes={crossings} explicit_interior_holds=0')
print(f'hold_ms={min(stops)}..{max(stops)} median_ms={statistics.median(stops):g} '
      f'holds_ge_450ms={long_count} max_endpoint_load={max_load:.3f} max_theoretical_speed_ratio={peak_utilization:.3f}')
print('PASS source/host model + envelope and theoretical speed checks; not hardware or firmware execution')
