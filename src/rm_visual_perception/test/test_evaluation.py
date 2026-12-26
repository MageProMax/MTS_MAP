import unittest
from rm_visual_perception.evaluation import evaluate, match_frame, iou
from rm_visual_perception.detectors import allowed_detection, ALIASES


def obj(label='person', score=.9):
    return dict(label=label, score=score, bbox_xywh=[0., 0., 10., 20.])


class EvaluationTests(unittest.TestCase):
    def test_class_filter_preserves_raw_error_for_evaluation(self):
        predictions = [obj('airplane')]
        self.assertFalse(allowed_detection(predictions[0], ALIASES))
        self.assertTrue(allowed_detection(obj('dining table'), ALIASES))
        metrics = evaluate([dict(predictions=predictions, annotations=[obj('dining table')])])
        self.assertEqual(metrics['total']['fp'], 1)
        self.assertEqual(metrics['total']['fn'], 1)

    def test_iou_and_duplicate(self):
        self.assertEqual(iou(obj()['bbox_xywh'], obj()['bbox_xywh']), 1.)
        matches, fp, fn = match_frame([obj(score=.7), obj(score=.9)], [obj()])
        self.assertEqual(matches, [(1, 0, 1.)]); self.assertEqual(fp, [0]); self.assertEqual(fn, [])

    def test_wrong_class_is_fp_and_fn(self):
        metrics = evaluate([dict(predictions=[obj('chair')], annotations=[obj()])])
        self.assertEqual(metrics['total'], dict(tp=0, fp=1, fn=1, precision=0., recall=0.))

    def test_missing_3d_is_not_zero_error(self):
        metrics = evaluate([dict(predictions=[obj()], annotations=[obj()])])
        self.assertIsNone(metrics['surface_position_error_m']['mean'])
        self.assertEqual(metrics['surface_position_error_m']['samples'], 0)

    def test_surface_position_only(self):
        pred = dict(obj(), map_position=[1., 2., 3.])
        gt = dict(obj(), surface_map_position=[1., 2., 3.2])
        metrics = evaluate([dict(predictions=[pred], annotations=[gt], inference_ms=20.)])
        self.assertAlmostEqual(metrics['surface_position_error_m']['mean'], .2)
        self.assertEqual(metrics['inference_ms']['p95'], 20.)


if __name__ == '__main__': unittest.main()
