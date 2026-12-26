import tempfile
import unittest
from pathlib import Path

from rm_task_agent.private_env import load_private_env


class PrivateEnvTests(unittest.TestCase):
    def test_missing_and_empty_key(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / '.env'
            self.assertEqual(load_private_env(path), {})
            path.write_text('DEEPSEEK_API_KEY=\n')
            path.chmod(0o600)
            self.assertEqual(load_private_env(path), {})

    def test_valid_key_is_only_loaded_field(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / '.env'
            path.write_text('# local key\nexport DEEPSEEK_API_KEY="test-only-key"\n')
            path.chmod(0o600)
            self.assertEqual(load_private_env(path), {'DEEPSEEK_API_KEY': 'test-only-key'})

    def test_public_permissions_and_symlink_are_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / '.env'
            path.write_text('DEEPSEEK_API_KEY=test-only-key\n')
            path.chmod(0o644)
            with self.assertRaisesRegex(ValueError, 'accessible only'):
                load_private_env(path)
            path.chmod(0o600)
            link = Path(folder) / 'linked.env'
            link.symlink_to(path)
            with self.assertRaisesRegex(ValueError, 'cannot be opened safely'):
                load_private_env(link)

    def test_invalid_or_duplicate_entry_never_appears_in_errors(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / '.env'
            for content in ('DEEPSEEK_API_KEY=secret with spaces\n',
                            'DEEPSEEK_API_KEY=secret\nDEEPSEEK_API_KEY=another\n',
                            'OTHER_SECRET=secret\n'):
                path.write_text(content)
                path.chmod(0o600)
                with self.assertRaises(ValueError) as caught:
                    load_private_env(path)
                self.assertNotIn('secret', str(caught.exception))


if __name__ == '__main__':
    unittest.main()
