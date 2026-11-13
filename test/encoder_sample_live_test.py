"""起動したsimの副ログを、独立にUDP受信したvisionの番号・物理時刻と照合する。"""
import argparse
import configparser
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import re
import selectors
import socket
import subprocess
import time


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def endpoint():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('127.0.0.1', 0))
    sock.setblocking(False)
    return sock


def configuration(repo, output, vision_port, feedback_port):
    config = configparser.ConfigParser(strict=False, interpolation=None)
    config.optionxform = str
    config.read(repo / 'config/config_v2.ini', encoding='utf-8')
    for section in ('Network', 'Encoder', 'Diag'):
        if not config.has_section(section):
            config.add_section(section)
    for key, value in {
        'visionMulticastAddress': '127.0.0.1', 'visionMulticastPort': str(vision_port),
    }.items():
        config.set('Network', key, value)
    # 普段のsimやRAVENと制御ポートを共有しない。
    reserved = [endpoint() for _ in range(3)]
    for key, sock in zip(('commandListenPort', 'blueTeamControlPort', 'yellowTeamControlPort'), reserved):
        config.set('Network', key, str(sock.getsockname()[1]))
    for key, value in {
        'Enabled': 'true', 'Team': 'blue', 'FeedbackAddress': '127.0.0.1',
        'FeedbackPort': str(feedback_port), 'NoiseSigmaMps': '0', 'BiasMps': '0', 'QuantizationMps': '0',
    }.items():
        config.set('Encoder', key, value)
    config.set('Diag', 'EncoderCsvPath', (output / 'encoder.csv').as_posix())
    config.set('Diag', 'RobotCsvPath', '')
    path = output / 'config.ini'
    with path.open('w', encoding='utf-8') as writer:
        config.write(writer, space_around_delimiters=False)
    for sock in reserved:
        sock.close()
    return path, config


def capture(exe, config_path, output, vision, feedback):
    env = dict(os.environ, QT_QPA_PLATFORM='offscreen', QSG_RENDER_LOOP='basic',
               QT_QUICK_CONTROLS_STYLE='Basic')
    packets, feedback_count = [], 0
    with selectors.DefaultSelector() as selector, (output / 'sim.log').open('w', encoding='utf-8') as log:
        selector.register(vision, selectors.EVENT_READ, 'vision')
        selector.register(feedback, selectors.EVENT_READ, 'feedback')
        process = subprocess.Popen([str(exe), '--config', str(config_path)], cwd=exe.parent.parent,
                                   env=env, stdout=log, stderr=subprocess.STDOUT,
                                   creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        try:
            deadline = time.monotonic() + 30
            while len(packets) < 24 or feedback_count < 24:
                check(process.poll() is None, 'sim exited; see sim.log')
                check(time.monotonic() < deadline, 'sim packets timed out; see sim.log')
                for key, _ in selector.select(0.1):
                    data = key.fileobj.recv(65535)
                    if key.data == 'vision':
                        packets.append(data)
                    else:
                        check(data[0] & 15 == 5, 'feedback framing changed')
                        feedback_count += 1
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=5)
    return packets, feedback_count


def decode_vision(protoc, repo, packets):
    frames = {}
    proto_dir = repo / 'proto/pb_src'
    for packet in packets:
        result = subprocess.run([str(protoc), f'-I{proto_dir}', '--decode=SSL_WrapperPacket',
                                 str(proto_dir / 'ssl_vision_wrapper.proto')],
                                input=packet, capture_output=True, check=True)
        text = result.stdout.decode('utf-8')
        frame = re.search(r'\bframe_number: (\d+)', text)
        capture_time = re.search(r'\bt_capture: ([^\s]+)', text)
        if frame and capture_time:
            frames[int(frame[1])] = float(capture_time[1])
    return frames


def audit(path, frames, config):
    with path.open(encoding='utf-8', newline='') as source:
        rows = list(csv.DictReader(source))
    check(bool(rows), 'no encoder sample rows')
    epoch = {row['stream_epoch_pc_ns'] for row in rows}
    check(len(epoch) == 1, 'sample stream changed epoch')
    previous, compared, max_time_error, max_wheel_error = {}, 0, 0.0, 0.0
    radius = config.getfloat('Encoder', 'RobotRadiusMm')
    angles = [config.getfloat('Encoder', f'WheelAngle{wheel}Deg') for wheel in ('Fl', 'Bl', 'Br', 'Fr')]
    for row in rows:
        check(row['schema_version'] == '1' and row['send_succeeded'] == '1', 'failed send or schema')
        sample, robot = int(row['sample_id']), int(row['robot_id'])
        check(sample > previous.get(robot, -1), 'duplicate or reordered local sample ID')
        previous[robot] = sample
        start, end = float(row['measurement_start_world_sec']), float(row['measurement_end_world_sec'])
        check(end > start, 'invalid measurement interval')
        check(int(row['send_completed_pc_ns']) >= int(row['send_started_pc_ns']), 'send PC time reversed')
        check(int(row['datagram_bytes']) > 1, 'datagram missing')
        vx, vy, omega = [float(row[key]) for key in
                         ('derived_body_vx_mm_s', 'derived_body_vy_mm_s', 'derived_omega_rad_s')]
        heading = float(row['end_theta_rad'])
        wx = (float(row['end_x_mm']) - float(row['start_x_mm'])) / (end - start)
        wy = (float(row['end_y_mm']) - float(row['start_y_mm'])) / (end - start)
        check(math.isclose(vx, wx * math.cos(heading) + wy * math.sin(heading), abs_tol=1e-5), 'body vx mismatch')
        check(math.isclose(vy, -wx * math.sin(heading) + wy * math.cos(heading), abs_tol=1e-5), 'body vy mismatch')
        angle_delta = math.remainder(heading - float(row['start_theta_rad']), 2 * math.pi)
        check(math.isclose(omega, angle_delta / (end - start), abs_tol=1e-5), 'body omega mismatch')
        for key, angle in zip(('fl_m_s', 'bl_m_s', 'br_m_s', 'fr_m_s'), angles):
            expected = (math.sin(math.radians(angle)) * vx - math.cos(math.radians(angle)) * vy - radius * omega) / 1000
            error = abs(float(row[key]) - expected)
            max_wheel_error = max(max_wheel_error, error)
            check(error <= max(1e-7, abs(expected) * 1e-6), 'wire wheel speed mismatch')
        if sample in frames:
            error = abs(end - frames[sample])
            max_time_error = max(max_time_error, error)
            check(error <= 1e-12, 'encoder and vision world clocks differ')
            compared += 1
    check(compared >= 10, 'not enough matching vision/sample rows')
    return dict(sample_rows=len(rows), matched_rows=compared, vision_frames=len(frames),
                max_world_time_error_sec=max_time_error, max_wheel_error_m_s=max_wheel_error)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, required=True)
    parser.add_argument('--protoc', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[1]
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=False)
    with endpoint() as vision, endpoint() as feedback:
        path, config = configuration(repo, output, vision.getsockname()[1], feedback.getsockname()[1])
        packets, count = capture(args.exe.resolve(), path, output, vision, feedback)
    frames = decode_vision(args.protoc.resolve(), repo, packets)
    (output / 'vision.json').write_text(json.dumps(frames, indent=2) + '\n', encoding='utf-8')
    result = audit(output / 'encoder.csv', frames, config)
    result['feedback_datagrams'] = count
    result['provenance'] = dict(platform=platform.platform(),
                                sim_sha256=hashlib.sha256(args.exe.read_bytes()).hexdigest(),
                                config_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    (output / 'result.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
