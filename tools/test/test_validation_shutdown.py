import importlib.util
from pathlib import Path
import signal
import sys
import tempfile
import time
import unittest


spec=importlib.util.spec_from_file_location('mts_validation_support',Path('tools/mts_validation_support.py'))
support=importlib.util.module_from_spec(spec);spec.loader.exec_module(support)


class ShutdownTests(unittest.TestCase):
    def run_child(self, code, timeout=2.):
        with tempfile.TemporaryDirectory() as folder:
            ready=Path(folder)/'ready';log_path=Path(folder)/'child.log'
            with log_path.open('w') as log:
                child=support.start_launch([sys.executable,'-c',code,str(ready)],stdout=log,stderr=log)
                try:
                    end=time.monotonic()+3.
                    while not ready.exists() and time.monotonic()<end:
                        time.sleep(.01)
                    self.assertTrue(ready.exists(),'child did not initialize')
                    return support.stop_launches([('child',child,log_path)],timeout=timeout)
                finally:
                    if child.poll() is None:child.kill();child.wait()

    def test_sigint_reaches_child_and_clean_exit_is_recorded(self):
        result=self.run_child('import signal,sys,time;from pathlib import Path;'
            'signal.signal(signal.SIGINT,lambda *_:sys.exit(0));Path(sys.argv[1]).touch();time.sleep(30)')
        self.assertTrue(result['clean'],result)
        self.assertEqual(result['processes'][0]['returncode'],0)
        self.assertFalse(result['processes'][0]['forced_kill'])

    def test_unresponsive_process_is_killed_and_never_reported_clean(self):
        result=self.run_child('import signal,sys,time;from pathlib import Path;'
            'signal.signal(signal.SIGINT,signal.SIG_IGN);Path(sys.argv[1]).touch();time.sleep(30)',timeout=.1)
        self.assertFalse(result['clean'])
        self.assertTrue(result['processes'][0]['forced_kill'])
        self.assertEqual(result['processes'][0]['returncode'],-signal.SIGKILL)

    def test_traceback_with_zero_parent_exit_still_fails_cleanup(self):
        result=self.run_child('import signal,sys,time;from pathlib import Path;'
            'signal.signal(signal.SIGINT,lambda *_:sys.exit(0));'
            'print("Traceback (most recent call last):",flush=True);'
            'Path(sys.argv[1]).touch();time.sleep(30)')
        self.assertFalse(result['clean'])
        self.assertEqual(len(result['processes'][0]['errors']),1)
