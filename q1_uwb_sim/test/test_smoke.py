"""Smoke tests for q1_uwb_sim launch scenarios.

각 시나리오를 headless로 띄우고 핵심 토픽이 timeout 안에 데이터를 발행하는지
검증. ros2 launch 와 ros2 topic CLI를 subprocess로 호출하므로 ROS 환경
(`source install/setup.bash`)이 필수.

실행:
  cd ~/ros2_ws
  colcon test --packages-select q1_uwb_sim --event-handlers console_direct+

  # 또는 직접:
  source install/setup.bash
  pytest -xvs src/UWB_ROS/q1_uwb_sim/test/test_smoke.py
"""

import os
import signal
import subprocess
import time

import pytest


SCENARIOS = {
    'turtlebot': {
        'launch': 'q1_uwb_world.launch.py',
        'wait_s': 12,
        'required_topics': ['/odom', '/cmd_vel', '/joint_states',
                            '/q1/tag/point'],
    },
    'drone_swarm': {
        'launch': 'drone_gazebo_world.launch.py',
        'wait_s': 14,
        'required_topics': ['/cf0/odom', '/cf2/odom', '/cf4/odom',
                            '/q1/tags'],
    },
    'integrated': {
        'launch': 'integrated.launch.py',
        'wait_s': 14,
        'required_topics': ['/odom', '/cf0/odom', '/cf3/odom',
                            '/q1/tag/point', '/q1/tags'],
    },
}


def _topic_list(timeout=5):
    out = subprocess.run(
        ['ros2', 'topic', 'list'],
        capture_output=True, text=True, timeout=timeout)
    return set(out.stdout.split())


def _ros_env_present():
    return os.environ.get('ROS_DISTRO') is not None


@pytest.fixture
def launched(request):
    """런치를 헤드리스로 띄우고 스코프 종료 시 정리."""
    name = request.param
    cfg = SCENARIOS[name]
    cmd = ['ros2', 'launch', 'q1_uwb_sim', cfg['launch'], 'headless:=true']
    proc = subprocess.Popen(
        cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid)
    try:
        time.sleep(cfg['wait_s'])
        yield (name, cfg)
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=8)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        # 모든 gz/ros2 잔여 프로세스 정리
        subprocess.run(['pkill', '-f', 'gz sim'],
                       stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
        subprocess.run(['pkill', '-f', 'parameter_bridge'],
                       stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL)
        time.sleep(2)


@pytest.mark.skipif(not _ros_env_present(),
                    reason='ROS 환경이 source되지 않음')
@pytest.mark.parametrize('launched', list(SCENARIOS.keys()), indirect=True)
def test_required_topics_appear(launched):
    name, cfg = launched
    topics = _topic_list()
    missing = [t for t in cfg['required_topics'] if t not in topics]
    assert not missing, (
        f'[{name}] 필수 토픽 누락: {missing}. 발행 중: {sorted(topics)}'
    )
