"""A batch can be incomplete. Do not quietly compare unmatched seeds or task sets."""
import csv
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from comparison import summarize_seeds
from reporting import overview, render


class Comparisons(unittest.TestCase):
    def test_complete_pairs_only(self):
        rows = []
        for seed in range(4):
            for method in ('euclid_nearest', 'oath'):
                group = 'different' if method == 'oath' and seed == 2 else str(seed)
                rows.append(dict(scenario='a', cohort='same', group=group, algorithm=method, seed=seed,
                                 verified=True, sim_s=10 + 2 * seed, ground_m=5., flight_s=3.))
        rows[-1] = dict(scenario='a', seed=3, verified=False, algorithm='oath')
        with TemporaryDirectory() as output:
            summary = summarize_seeds(rows, Path(output))
            self.assertEqual(len(summary), 2)
            for row in summary:
                self.assertEqual((row['n'], row['seeds'], row['requested_seeds']), (2, '0 1', 4))
                self.assertAlmostEqual(row['sim_s_mean'], 11.)
                self.assertAlmostEqual(row['sim_s_sd'], 1.4142)
            panel = overview(rows, summary)
            self.assertIn('配对种子 2 / 4', panel)
            self.assertIn('11.00 <small>± 1.41</small>', panel)
            self.assertIn('href="#run-1"', panel)
            self.assertNotIn('href="#run-2"', panel)
            self.assertNotIn('href="#run-3"', panel)
            with (Path(output) / 'by-method.csv').open() as stream:
                self.assertEqual(len(list(csv.DictReader(stream))), 2)

    def test_all_failed_html_escapes_program_message(self):
        with TemporaryDirectory() as output:
            folder = Path(output)
            rows = [dict(scenario='a', seed=0, algorithm='invalid', verified=False, error='<script>')]
            self.assertEqual(summarize_seeds(rows, folder), [])
            render(rows, [folder / 'failed-run'], folder)
            page = (folder / 'report.html').read_text()
            self.assertIn('未通过核验', page)
            self.assertIn('&lt;script&gt;', page)
            self.assertNotIn('<script>', page)
            self.assertNotIn('by-method.csv', page)
