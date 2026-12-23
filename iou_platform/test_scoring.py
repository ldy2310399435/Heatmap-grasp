import unittest
from server import score_instances


class ScoringTests(unittest.TestCase):
    polygon = [[2, 2], [12, 2], [12, 12], [2, 12]]

    def gt(self, label='Mug'):
        return {'label': label, 'polygons': [self.polygon]}

    def pred(self, label='Mug'):
        return {'label': label, 'points': self.polygon, 'confidence': .9}

    def test_identical_masks_pass(self):
        rows, extra = score_instances([self.gt()], [self.pred()], 20, 20)
        self.assertEqual(rows[0]['iou'], 1.0)
        self.assertTrue(rows[0]['passed'])
        self.assertEqual(extra, [])

    def test_wrong_class_is_zero_despite_identical_geometry(self):
        rows, extra = score_instances([self.gt()], [self.pred('Bowl')], 20, 20)
        self.assertEqual(rows[0]['iou'], 0)
        self.assertEqual(extra, [0])

    def test_missing_prediction_is_zero(self):
        rows, _ = score_instances([self.gt()], [], 20, 20)
        self.assertEqual(rows[0]['iou'], 0)
        self.assertFalse(rows[0]['passed'])

    def test_one_prediction_cannot_satisfy_two_instances(self):
        rows, _ = score_instances([self.gt(), self.gt()], [self.pred()], 20, 20)
        self.assertEqual(sum(r['passed'] for r in rows), 1)

    def test_extra_predictions_are_reported(self):
        rows, extra = score_instances([self.gt()], [self.pred(), self.pred()], 20, 20)
        self.assertEqual(len(extra), 1)
        self.assertEqual(rows[0]['iou'], 1)

    def test_disjoint_same_class_is_zero(self):
        prediction = self.pred()
        prediction['points'] = [[15, 15], [18, 15], [18, 18], [15, 18]]
        rows, _ = score_instances([self.gt()], [prediction], 20, 20)
        self.assertEqual(rows[0]['iou'], 0)


if __name__ == '__main__':
    unittest.main()
