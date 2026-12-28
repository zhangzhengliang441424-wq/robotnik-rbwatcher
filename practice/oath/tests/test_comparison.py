"""A batch can be incomplete. Do not quietly compare unmatched seeds or task sets."""
import csv
import json
import unittest
from pathlib import Path
from shutil import copytree
from tempfile import TemporaryDirectory
from xml.etree.ElementTree import fromstring

from check_live import audit
from comparison import measure, summarize_seeds
from outage_effect import oath_chart
from outage_effect import summarize as outage_summary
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

    def test_review_archive_and_separate_arrival_rules(self):
        # Keep old v2 archives readable, never write derived files into the repository.
        sample = Path(__file__).resolve().parents[3] / 'docs/results/gazebo-program'
        report = audit(sample, expected=['G08', 'L01', 'A08', 'R08'], write=False)
        self.assertEqual(report['completed'], 4)
        with TemporaryDirectory() as output:
            folder = Path(output)
            run = copytree(sample, folder / 'review')
            original = measure(run)
            self.assertIsNone(original['arrival_check'])
            self.assertEqual(original['aligned_samples'], 866)
            self.assertEqual(original['gazebo_ground_m'], 13.9834)
            self.assertEqual(original['worst_ground_p95_m'], .004)
            # Model the live input before packaging so we can vary one platform setting.
            (run / 'archive.json').unlink()
            config = json.loads((run / 'run.json').read_text())
            rows = []
            for arrival in ('position', 'pose'):
                config['platform']['arrival_check'] = arrival
                (run / 'run.json').write_text(json.dumps(config))
                rows.append(measure(run))
            self.assertNotEqual(rows[0]['group'], rows[1]['group'])
            self.assertNotEqual(rows[0]['cohort'], rows[1]['cohort'])
            render(rows, [run, run], folder)
            page = (folder / 'report.html').read_text()
            for text in ('只看位置', '位置及朝向', '真值定位', '定位 P95', '13.98'):
                self.assertIn(text, page)

    def test_outage_uses_paired_seeds_and_rejects_missing_or_mixed_runs(self):
        cases = ['always-online', 'air-ground']
        plan = dict(backend='model', seeds=[3, 5], methods=[dict(id='oath')], trials=4,
                    cases=[dict(name=name, max_batch=1) for name in cases], program_sha256=None)
        rows = [dict(scenario=case, seed=seed, algorithm='oath', verified='True', backend='model',
                     flight='model', completed='11', total='11', sorties='2', sim_s=t, ground_m=3.,
                     cohort=case, group=case + str(seed))
                for seed, pair in [(3, (2., 6.)), (5, (12., 10.))]
                for case, t in zip(cases, pair)]
        result, = outage_summary(plan, reversed(rows))
        self.assertEqual((result['slower'], result['faster'], result['mean_delta_s']), (1, 1, 1.))
        self.assertEqual(result['sd_delta_s'], 4.2426)
        for wrong in (rows[:-1], rows + [rows[0]], [dict(rows[0], cohort='other'), *rows[1:]],
                      [dict(rows[0], verified='False'), *rows[1:]]):
            with self.assertRaises(ValueError):
                list(outage_summary(plan, wrong))

    def test_outage_chart_matches_the_checked_in_summary(self):
        folder = Path(__file__).resolve().parents[3] / 'docs/results/outage'
        plan = json.loads((folder / 'batch.json').read_text())
        with (folder / 'summary.csv').open() as stream:
            rows = list(csv.DictReader(stream))
        results = list(outage_summary(plan, rows))
        changes = next(r for r in results if r['algorithm'] == 'oath')
        self.assertEqual((changes['pairs'], changes['slower'], changes['faster']), (20, 15, 5))
        chart = oath_chart(rows)
        self.assertEqual(chart, (folder / 'oath.svg').read_text())
        bars = fromstring(chart).findall('.//{*}rect/{*}title')
        self.assertEqual(len(bars), 20)
        self.assertIn('61 秒 → 99 秒', bars[0].text)
        self.assertIn('115 秒 → 91.5 秒', bars[4].text)
        with self.assertRaises(ValueError):
            oath_chart([])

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
