"""Evidence rules: absence, gaps and disabled state must never imply readiness."""
import unittest

from verify_static_chain import Samples, overall, sample_check


class StaticEvidenceTests(unittest.TestCase):
    def test_missing_values_are_null_and_blocked(self):
        result = sample_check(Samples(), 10, .4, True)
        self.assertEqual(result['status'], 'BLOCKED')
        for key in ('hz', 'max_gap_s', 'max_age_s', 'trailing_silence_s'):
            self.assertIsNone(result['data'][key])

    def test_average_rate_does_not_hide_dropout(self):
        stats = Samples()
        for t in [i*.01 for i in range(50)]+[1.0+i*.01 for i in range(50)]:
            stats.add(t, .01)
        result = sample_check(stats, 1.5, .4, True)
        self.assertGreater(result['data']['hz'], 50)
        self.assertEqual(result['data']['gap_violations'], 1)
        self.assertEqual(result['status'], 'FAIL')

    def test_tail_dropout_is_counted(self):
        stats = Samples()
        stats.add(0, .01)
        stats.add(.05, .01)
        self.assertEqual(sample_check(stats, 1, .4, True)['status'], 'FAIL')

    def test_old_or_future_stamps_fail(self):
        for age in (.5, -.11):
            stats = Samples()
            stats.add(0, age)
            stats.add(.05, age)
            self.assertEqual(sample_check(stats, .1, .4, True)['status'], 'FAIL')

    def test_regressing_stamp_fails(self):
        stats = Samples()
        stats.add(0, .01, 100)
        stats.add(.05, .01, 99)
        self.assertEqual(sample_check(stats, .1, .4, True)['status'], 'FAIL')

    def test_nonzero_sample_cannot_be_overwritten_by_final_zero(self):
        stats = Samples()
        stats.add(0)
        stats.nonzero += 1
        stats.add(.05)
        self.assertEqual(sample_check(stats, .1)['status'], 'FAIL')

    def test_healthy_samples_pass(self):
        stats = Samples()
        for i in range(20):
            stats.add(i*.05, .01)
        self.assertEqual(sample_check(stats, 1, .4, True)['status'], 'PASS')

    def test_blocked_and_fail_propagate(self):
        self.assertEqual(overall({'a': {'status': 'PASS'}, 'b': {'status': 'BLOCKED'}}), 'BLOCKED')
        self.assertEqual(overall({'a': {'status': 'FAIL'}, 'b': {'status': 'BLOCKED'}}), 'FAIL')


if __name__ == '__main__':
    unittest.main()
