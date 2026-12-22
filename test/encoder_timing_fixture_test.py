import csv
import io
from pathlib import Path
import sys
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import encoder_timing_fixture as fixture


class EncoderTimingFixtureTest(unittest.TestCase):
    def test_independent_delays_and_rate_matrix(self):
        rows = fixture.matrix()
        self.assertEqual(162, len(rows))
        keys = {(row['motion'], row['step_kind'], row['rate'], row['camera_delay_world_ns'],
                 row['wheel_delay_world_ns']) for row in rows}
        self.assertEqual(len(rows), len(keys))
        for row in rows:
            self.assertLessEqual(row['wheel_receive_pc_ns'], row['camera_receive_pc_ns'])
            self.assertGreater(row['wheel_sample_world_ns'], row['wheel_measure_start_world_ns'])

    def test_delays_do_not_change_the_source_samples(self):
        samples = fixture.generated_samples('combined', (16_666_667,))
        a = fixture.make_case(0, 'combined', 'fixed', samples, samples[20], '1.0', 0, 0)
        b = fixture.make_case(1, 'combined', 'fixed', samples, samples[20], '1.0', 80_000_000, 0)
        self.assertEqual(a['camera_capture_world_ns'], b['camera_capture_world_ns'])
        self.assertEqual(80_000_000, b['camera_receive_pc_ns'] - a['camera_receive_pc_ns'])
        self.assertGreater(b['wheel_sample_world_ns'], a['wheel_sample_world_ns'])
        self.assertEqual(1, b['future_sample'])

    def test_known_clock_uses_separate_origins(self):
        expected_pc = fixture.PC_ORIGIN_NS + 1_000_000_000
        self.assertEqual(expected_pc,
                         fixture.pc_at(fixture.WORLD_ORIGIN_NS + 850_000_000, '0.85'))
        self.assertNotEqual(expected_pc, fixture.WORLD_ORIGIN_NS + 850_000_000)

    def test_position_difference_and_rotation_keep_their_units(self):
        step = 20_000_000
        translation = fixture.generated_samples('translation', (step,))[0]
        rotation = fixture.generated_samples('rotation', (step,))[0]
        self.assertAlmostEqual(504, translation.body_twist[0])
        self.assertEqual((0.0, 0.0), translation.body_twist[1:])
        self.assertAlmostEqual(0.806, rotation.body_twist[2])
        for wheel in rotation.wheels_m_s:
            self.assertAlmostEqual(-0.07254, wheel, places=7)

    def test_variable_intervals_and_csv_are_reproducible(self):
        samples = fixture.generated_samples('translation', (8_000_000, 21_000_000, 13_000_000))
        self.assertEqual([8_000_000, 21_000_000, 13_000_000],
                         [sample.end_world_ns - sample.start_world_ns for sample in samples[:3]])
        data = fixture.csv_bytes(fixture.matrix())
        self.assertEqual(data, fixture.csv_bytes(fixture.matrix()))
        self.assertEqual(162, len(list(csv.DictReader(io.StringIO(data.decode('utf-8'))))))

    def test_nominal_clock_agrees_but_future_samples_are_not_hidden(self):
        for row in fixture.matrix():
            if row['rate'] == '1.0':
                self.assertAlmostEqual(row['truth_forward_age_world_ns'] / 1e9, row['legacy_forward_age_sec'])
        self.assertTrue(any(row['future_sample'] for row in fixture.matrix()))


if __name__ == '__main__':
    unittest.main()
