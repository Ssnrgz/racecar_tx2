import pytest


@pytest.fixture(autouse=True)
def local_ros_logs(monkeypatch, tmp_path):
    """Keep launch inspection logs inside the test's temporary directory."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path/'ros_logs'))
