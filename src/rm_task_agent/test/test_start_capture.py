"""Regression for /tf arriving 26 ms before the corresponding /clock callback."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from rm_semantic_navigation.grounding import interior_margin


class Time:
    def __init__(self,nanoseconds=0):self.nanoseconds=nanoseconds


source=Path(__file__).parents[1]/'rm_task_agent/node.py'
tree=ast.parse(source.read_text())
node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='TaskAgent')
method=next(n for n in node.body if isinstance(n,ast.FunctionDef) and n.name=='capture_start')
namespace=dict(Time=Time,math=math,interior_margin=interior_margin)
exec(compile(ast.Module(body=[method],type_ignores=[]),str(source),'exec'),namespace)


def transform(sec,nanosec=0):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec,nanosec=nanosec)),
        transform=SimpleNamespace(translation=SimpleNamespace(x=0.,y=0.),
        rotation=SimpleNamespace(w=1.,x=0.,y=0.,z=0.)))


class StartCaptureTests(unittest.TestCase):
    def setUp(self):
        self.now=Time(10_000_000_000)
        self.receiver=SimpleNamespace(tf=SimpleNamespace(lookup_transform=Mock()),
            get_clock=lambda:SimpleNamespace(now=lambda:self.now))
        self.rows={'room':dict(kind='region',fact=dict(polygon=[[-2,-2],[2,-2],[2,2],[-2,2]]))}

    def capture(self):return namespace['capture_start'](self.receiver,self.rows,'session')

    def test_small_future_tf_uses_interpolation_at_current_clock(self):
        self.receiver.tf.lookup_transform.side_effect=[transform(10,26_000_000),transform(10)]
        result=self.capture()
        self.assertEqual(result['stamp'],10.)
        self.assertEqual(result['region_id'],'room')
        self.assertEqual(result['session_id'],'session')
        self.assertIs(self.receiver.tf.lookup_transform.call_args.args[2],self.now)

    def test_future_tf_without_current_time_interpolation_is_rejected(self):
        self.receiver.tf.lookup_transform.side_effect=[transform(10,26_000_000),RuntimeError('extrapolation')]
        self.assertIsNone(self.capture())

    def test_stale_or_excessively_future_tf_remains_rejected(self):
        for tf in (transform(8),transform(11)):
            with self.subTest(stamp=tf.header.stamp):
                self.receiver.tf.lookup_transform.side_effect=None
                self.receiver.tf.lookup_transform.return_value=tf
                self.assertIsNone(self.capture())

    def test_fresh_capture_requires_exactly_one_safe_region(self):
        self.receiver.tf.lookup_transform.return_value=transform(9,900_000_000)
        self.assertIsNotNone(self.capture())
        self.rows['overlap']=self.rows['room']
        self.assertIsNone(self.capture())
