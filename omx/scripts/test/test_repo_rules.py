"""Repository rules that a test can check (SPEC-000 4.5)."""
import os
import subprocess
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
PATTERN = (r'/home/|/Users/|\b[A-Z]:\\[A-Z]|\b100\.[0-9]+\.[0-9]+\.[0-9]+\b|\b192\.168\.[0-9]+\.[0-9]+\b'
           r'|usb-ROBOTIS_OpenRB-150_[0-9A-F]{6,}|/dev/v4l/by-id/usb-[^<]')


class PublicRepository(unittest.TestCase):

    def test_tc_sys_009_01_no_personal_environment(self):
        """TC-SYS-009-01: no host, address, home folder, board or camera serial in tracked or new files."""
        if not os.path.isdir(os.path.join(REPO, '.git')):
            self.skipTest('not a git work tree')
        result = subprocess.run(
            ['git', 'grep', '--untracked', '-nE', PATTERN, '--',
             ':!specs/SPEC-000-system.md', ':!scripts/test/test_repo_rules.py'],
            cwd=REPO, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1, result.stdout)


if __name__ == '__main__':
    unittest.main()
