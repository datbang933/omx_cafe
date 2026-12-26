import pytest


@pytest.hookimpl(tryfirst=True)
def pytest_pycollect_makemodule(module_path, parent):
    """Collect as plain pytest does.

    With ROS 2 sourced, its launch_testing plugin imports every test file while the folder is being listed, so the skip in
    test_cafeos_ros.py (no shared package) skipped the whole folder, the tests without ROS too.
    """
    return pytest.Module.from_parent(parent, path=module_path)
