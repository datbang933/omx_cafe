"""Unit tests and the test tables of the specs agree (SPEC-000 TC-SYS-008-01)."""
import glob
import os
import re
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TEST_FILES = ('scripts/test/*.py', 'omx_collision_guard/test/*.py')
ROW = re.compile(r'\|\s*(TC-[A-Z]{3}-\d{3}-\d{2})\s*\|\s*([UMR])\s*\|')
MENTION = re.compile(r'TC-[A-Z]{3}-\d{3}-\d{2}')
NAME = re.compile(r'test_tc_([a-z]{3})_(\d{3})_(\d{2})')

# U tests of the specs that are not written yet. Remove an entry when its test is added.
PENDING = set()


def spec_tests():
    """{TC ID: level} from section 8 of every spec."""
    found = {}
    for path in glob.glob(os.path.join(REPO, 'specs', 'SPEC-*.md')):
        with open(path, encoding='utf-8') as f:
            for line in f:
                match = ROW.match(line)
                if match:
                    found[match.group(1)] = match.group(2)
    return found


def ids_in_tests():
    """TC IDs named by test functions or mentioned in test files (this file aside)."""
    found = set()
    for pattern in TEST_FILES:
        for path in glob.glob(os.path.join(REPO, pattern)):
            if os.path.abspath(path) == os.path.abspath(__file__):
                continue
            with open(path, encoding='utf-8') as f:
                text = f.read()
            found |= set(MENTION.findall(text))
            found |= {f'TC-{a.upper()}-{b}-{c}' for a, b, c in NAME.findall(text)}
    return found


class Coverage(unittest.TestCase):

    def test_tc_sys_008_01_tests_and_specs_agree(self):
        """TC-SYS-008-01: every U test of the specs has a test; tests name only TC IDs the specs define."""
        if not os.path.isdir(os.path.join(REPO, 'specs')):
            self.skipTest('no specs folder (a copy without the specs)')
        specs = spec_tests()
        names = ids_in_tests() | {'TC-SYS-008-01'}
        self.assertEqual(sorted(names - set(specs)), [], 'TC IDs that no spec defines')
        unit = {tc for tc, level in specs.items() if level == 'U'}
        missing = unit - names
        self.assertEqual(sorted(missing - PENDING), [], 'U tests in the specs without a test')
        self.assertEqual(sorted(PENDING & names), [], 'tests that exist but are still listed as pending')
        self.assertEqual(sorted(PENDING - unit), [], 'pending entries that are not U tests of the specs')


if __name__ == '__main__':
    unittest.main()
