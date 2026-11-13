"""既知の世界時計と独立したセンサ遅延から、RAVENへ渡す比較入力を作る。

遅延は世界時間。PC受信時刻は既知の速度比から仮想的に作る。実機の遅延測定ではない。
"""
import argparse
import csv
from dataclasses import dataclass
from fractions import Fraction
import hashlib
import itertools
import json
import math
from pathlib import Path
import struct

RATES = ('0.85', '1.0', '1.2')
DELAYS_NS = (0, 20_000_000, 80_000_000)
WORLD_ORIGIN_NS = 20_000_000_000
PC_ORIGIN_NS = 100_000_000_000


@dataclass(frozen=True)
class Sample:
    sample_id: int
    start_world_ns: int
    end_world_ns: int
    body_twist: tuple
    wheels_m_s: tuple


def pc_at(world_ns, rate):
    return PC_ORIGIN_NS + round(Fraction(world_ns - WORLD_ORIGIN_NS) / Fraction(rate))


def pose(motion, time_sec):
    if motion == 'translation':
        return 500 * time_sec + 200 * time_sec ** 2, 0.0, 0.0
    if motion == 'rotation':
        return 0.0, 0.0, 0.8 * time_sec + 0.3 * time_sec ** 2
    if motion == 'combined':
        return (500 * time_sec + 200 * time_sec ** 2,
                -250 * time_sec + 100 * time_sec ** 2, 0.4 + 0.8 * time_sec + 0.3 * time_sec ** 2)
    raise ValueError(motion)


def generated_samples(motion, steps):
    samples, elapsed_ns = [], 0
    for sample_id in range(48):
        step_ns = steps[sample_id % len(steps)]
        start_ns, elapsed_ns = elapsed_ns, elapsed_ns + step_ns
        a, b = pose(motion, start_ns / 1e9), pose(motion, elapsed_ns / 1e9)
        dt = step_ns / 1e9
        wx, wy = (b[0] - a[0]) / dt, (b[1] - a[1]) / dt
        vx = wx * math.cos(b[2]) + wy * math.sin(b[2])
        vy = -wx * math.sin(b[2]) + wy * math.cos(b[2])
        omega = math.remainder(b[2] - a[2], 2 * math.pi) / dt
        wheels = []
        for angle in (60, 135, -135, -60):
            value = (math.sin(math.radians(angle)) * vx - math.cos(math.radians(angle)) * vy - 90 * omega) / 1000
            wheels.append(struct.unpack('<f', struct.pack('<f', value))[0])
        samples.append(Sample(sample_id, WORLD_ORIGIN_NS + start_ns, WORLD_ORIGIN_NS + elapsed_ns,
                              (vx, vy, omega), tuple(wheels)))
    return samples


def make_case(case_id, motion, step_kind, samples, camera, rate, camera_delay, wheel_delay):
    camera_receive = pc_at(camera.end_world_ns + camera_delay, rate)
    delivered = [(pc_at(sample.end_world_ns + wheel_delay, rate), sample) for sample in samples]
    eligible = [(received, sample) for received, sample in delivered if received <= camera_receive]
    if not eligible:
        raise ValueError('camera has no delivered wheel sample')
    wheel_receive, wheel = max(eligible, key=lambda item: (item[0], item[1].sample_id))
    # 比較対象の旧方式。真値はこの計算から作らず、sampleと対象の世界時刻差から求める。
    legacy_age = max(0, (camera_receive - wheel_receive) / 1e9 - camera_delay / 1e9 + wheel_delay / 1e9)
    row = dict(schema_version=1, case_id=case_id, motion=motion, step_kind=step_kind, rate=rate,
               camera_delay_world_ns=camera_delay, wheel_delay_world_ns=wheel_delay,
               camera_sample_id=camera.sample_id, wheel_sample_id=wheel.sample_id,
               camera_capture_world_ns=camera.end_world_ns,
               camera_sent_world_ns=camera.end_world_ns + camera_delay, camera_receive_pc_ns=camera_receive,
               wheel_measure_start_world_ns=wheel.start_world_ns, wheel_sample_world_ns=wheel.end_world_ns,
               wheel_receive_pc_ns=wheel_receive,
               truth_forward_age_world_ns=max(0, camera.end_world_ns - wheel.end_world_ns),
               future_sample=int(wheel.end_world_ns > camera.end_world_ns), legacy_forward_age_sec=legacy_age)
    row.update(zip(('raw_vx_mm_s', 'raw_vy_mm_s', 'raw_omega_rad_s'), wheel.body_twist))
    row.update(zip(('fl_m_s', 'bl_m_s', 'br_m_s', 'fr_m_s'), wheel.wheels_m_s))
    return row


def matrix():
    rows = []
    for motion, step_kind in itertools.product(('translation', 'rotation', 'combined'), ('fixed', 'variable')):
        steps = (16_666_667,) if step_kind == 'fixed' else (8_000_000, 21_000_000, 13_000_000)
        samples = generated_samples(motion, steps)
        for rate, camera_delay, wheel_delay in itertools.product(RATES, DELAYS_NS, DELAYS_NS):
            rows.append(make_case(len(rows), motion, step_kind, samples, samples[20], rate, camera_delay, wheel_delay))
    return rows


def from_trace(directory, robot_id):
    with (directory / 'encoder.csv').open(encoding='utf-8', newline='') as source:
        rows = [row for row in csv.DictReader(source) if int(row['robot_id']) == robot_id]
    if not rows or len({(row['stream_epoch_pc_ns'], row['yellow']) for row in rows}) != 1:
        raise ValueError('one nonempty encoder stream is required')
    frames = json.loads((directory / 'vision.json').read_text(encoding='utf-8'))
    samples = []
    for row in rows:
        if row['schema_version'] != '1' or row['send_succeeded'] != '1':
            raise ValueError('unsupported trace schema or failed sender sample')
        sample_id = int(row['sample_id'])
        end_ns = round(float(row['measurement_end_world_sec']) * 1e9)
        if str(sample_id) not in frames or abs(end_ns - round(frames[str(sample_id)] * 1e9)) > 1:
            raise ValueError('sample/vision association missing')
        samples.append(Sample(sample_id, round(float(row['measurement_start_world_sec']) * 1e9), end_ns,
                              tuple(float(row[key]) for key in ('derived_body_vx_mm_s', 'derived_body_vy_mm_s', 'derived_omega_rad_s')),
                              tuple(float(row[key]) for key in ('fl_m_s', 'bl_m_s', 'br_m_s', 'fr_m_s'))))
    samples.sort(key=lambda sample: sample.end_world_ns)
    return [make_case(i, 'recorded', 'recorded', samples, samples[len(samples) // 2], rate, camera, wheel)
            for i, (rate, camera, wheel) in enumerate(itertools.product(RATES, DELAYS_NS, DELAYS_NS))]


def csv_bytes(rows):
    import io
    output = io.StringIO(newline='')
    writer = csv.DictWriter(output, fieldnames=list(rows[0]), lineterminator='\n')
    writer.writeheader()
    writer.writerows(rows)
    return output.getvalue().encode('utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--trace-dir', type=Path)
    parser.add_argument('--robot-id', type=int, default=3)
    args = parser.parse_args()
    rows = from_trace(args.trace_dir, args.robot_id) if args.trace_dir else matrix()
    data = csv_bytes(rows)
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out / 'cases.csv').write_bytes(data)
    report = dict(schema_version=1, cases=len(rows), source='recorded_samples' if args.trace_dir else 'analytic_pose_fixture',
                  delivery_clock='synthetic_pc_from_known_world_rate', delay_unit='world_ns',
                  rate_unit='world_seconds_per_pc_second', camera_delay_kind='capture_to_sent',
                  wheel_delay_kind='sample_to_delivery',
                  generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                  csv_sha256=hashlib.sha256(data).hexdigest(),
                  legacy_max_forward_age_error_ms=max(abs(row['legacy_forward_age_sec'] - row['truth_forward_age_world_ns'] / 1e9) * 1000 for row in rows),
                  future_samples_selected=sum(row['future_sample'] for row in rows))
    if not args.trace_dir:
        report['geometry'] = dict(robot_radius_mm=90, wheel_angles_deg=[60, 135, -135, -60])
    if args.trace_dir:
        report['trace_encoder_sha256'] = hashlib.sha256((args.trace_dir / 'encoder.csv').read_bytes()).hexdigest()
        report['trace_vision_sha256'] = hashlib.sha256((args.trace_dir / 'vision.json').read_bytes()).hexdigest()
    (args.out / 'manifest.json').write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(report))


if __name__ == '__main__':
    main()
