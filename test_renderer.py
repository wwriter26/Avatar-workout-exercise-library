"""Portable smoke tests for contributors. Run python3 -m unittest -v."""
import unittest

import numpy as np

from render import catalog, Motion, MUSCLES, targets, selected


class ExerciseLibrary(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = catalog()

    def test_catalog(self):
        rows = list(self.rows.values())
        self.assertEqual(len(set(s['key'] for s in rows)), len(rows))
        self.assertEqual(len(set(s['name'].casefold() for s in rows)), len(rows))
        for row in rows:
            with self.subTest(row=row['number']):
                primary, secondary = row['primary_muscles'], row['secondary_muscles']
                self.assertTrue(primary)
                self.assertFalse(set(primary) & set(secondary))
                self.assertTrue(set(primary + secondary) <= set(MUSCLES))
                self.assertGreater(row['camera'][-1], 0)
                self.assertAlmostEqual(row['frames']/row['fps'], row['duration'], delta=.006)
                self.assertEqual(row['review']['status'], 'pass')
                if row.get('sides'):
                    self.assertEqual(row['frames'] % 2, 0)

    def test_target_override_preserves_geometry(self):
        scene = Motion(1, self.rows[1])
        neutral, mask = scene.render(.5, 256, targets=targets('', ''))
        active, again = scene.render(.5, 256, targets=targets('quadriceps', ''))
        self.assertTrue(np.array_equal(mask, again))
        self.assertTrue(np.any(active != neutral))
        self.assertTrue(np.all((mask & 31) <= len(MUSCLES)))
        region = MUSCLES.index('quadriceps') + 1
        self.assertTrue(np.any(mask == region))
        self.assertTrue(np.any(mask == region + 32))

    def test_examples(self):
        for i in selected('1,95,106,911-913,1314,1344,1510', self.rows):
            scene = Motion(i, self.rows[i])
            a, _ = scene.render(0, 128, aa=1)
            b, _ = scene.render(.31, 128, aa=1)
            self.assertTrue(np.any(a != b), i)

    def test_invalid_selection(self):
        with self.assertRaises(ValueError):
            selected('0', self.rows)
        with self.assertRaises(ValueError):
            targets('invalid', '')
        with self.assertRaises(ValueError):
            targets('quadriceps', 'quadriceps')


if __name__ == '__main__':
    unittest.main()
