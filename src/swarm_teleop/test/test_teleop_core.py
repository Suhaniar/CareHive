"""Behaviour of the joystick state machine (no ROS needed)."""

from swarm_teleop.teleop_core import ALL, apply_deadzone, Mapping, TeleopCore

M = Mapping()
ROBOTS = ['robot_1', 'robot_2', 'robot_3']


def joy(lb=0, rb=0, ly=0.0, lx=0.0, press=()):
    buttons = [0] * 15
    buttons[M.button_deadman] = lb
    buttons[M.button_turbo] = rb
    for b in press:
        buttons[b] = 1
    axes = [0.0] * 6
    axes[M.axis_linear] = ly
    axes[M.axis_angular] = lx
    return axes, buttons


def moving(cmds):
    return {c.robot: (c.linear, c.angular) for c in cmds if not c.is_zero}


def zeros(cmds):
    return {c.robot for c in cmds if c.is_zero}


def test_deadzone():
    assert apply_deadzone(0.05, 0.1) == 0.0
    assert apply_deadzone(1.0, 0.1) == 1.0
    assert apply_deadzone(-1.0, 0.1) == -1.0
    assert abs(apply_deadzone(0.55, 0.1) - 0.5) < 1e-9


def test_no_motion_without_deadman():
    core = TeleopCore(ROBOTS, M)
    core.on_joy(*joy(ly=1.0), now=0.0)
    assert core.on_tick(0.05) == []


def test_deadman_drives_selected_robot_normal_and_turbo():
    core = TeleopCore(ROBOTS, M)
    core.on_joy(*joy(lb=1, ly=1.0, lx=-1.0), now=0.0)
    assert moving(core.on_tick(0.05)) == {'robot_1': (M.normal_linear, -M.normal_angular)}
    core.on_joy(*joy(lb=1, rb=1, ly=1.0), now=0.1)
    assert moving(core.on_tick(0.15)) == {'robot_1': (M.turbo_linear, 0.0)}


def test_release_deadman_stops_immediately_then_goes_quiet():
    core = TeleopCore(ROBOTS, M)
    core.on_joy(*joy(lb=1, ly=1.0), now=0.0)
    core.on_tick(0.05)
    assert zeros(core.on_joy(*joy(lb=0, ly=1.0), now=0.1)) == {'robot_1'}
    burst = [core.on_tick(0.1 + 0.05 * i) for i in range(1, 6)]
    assert sum(len(b) for b in burst) == M.zero_burst - 1     # a few zeros, then silence
    assert burst[-1] == []


def test_select_buttons_and_lost_robot_gets_zero():
    core = TeleopCore(ROBOTS, M)
    cmds = core.on_joy(*joy(press=[M.button_select[1]]), now=0.0)    # B -> robot_2
    assert core.selection == 'robot_2'
    assert zeros(cmds) == {'robot_1'}
    core.on_joy(*joy(), now=0.05)
    core.on_joy(*joy(press=[M.button_select[2]]), now=0.1)           # X -> robot_3
    assert core.selection == 'robot_3'
    core.on_joy(*joy(), now=0.15)
    core.on_joy(*joy(press=[M.button_select[0]]), now=0.2)           # A -> robot_1
    assert core.selection == 'robot_1'


def test_all_mode_drives_every_robot():
    core = TeleopCore(ROBOTS, M)
    core.on_joy(*joy(press=[M.button_all]), now=0.0)
    assert core.selection == ALL
    core.on_joy(*joy(lb=1, ly=0.5), now=0.05)
    assert set(moving(core.on_tick(0.1))) == set(ROBOTS)
    cmds = core.on_joy(*joy(lb=1, ly=0.5, press=[M.button_select[1]]), now=0.15)
    assert zeros(cmds) == {'robot_1', 'robot_3'}


def test_dpad_cycles_through_robots_and_all():
    core = TeleopCore(ROBOTS, M)
    seen = []
    for i in range(4):
        core.on_joy(*joy(press=[M.button_cycle_next]), now=i * 0.1)
        core.on_joy(*joy(), now=i * 0.1 + 0.05)
        seen.append(core.selection)
    assert seen == ['robot_2', 'robot_3', ALL, 'robot_1']
    core.on_joy(*joy(press=[M.button_cycle_prev]), now=1.0)
    assert core.selection == ALL


def test_estop_latches_until_start_and_needs_deadman_repress():
    core = TeleopCore(ROBOTS, M)
    core.on_joy(*joy(lb=1, ly=1.0), now=0.0)
    cmds = core.on_joy(*joy(lb=1, ly=1.0, press=[M.button_estop]), now=0.05)
    assert zeros(cmds) == set(ROBOTS)
    assert moving(core.on_tick(0.1)) == {}
    core.on_joy(*joy(lb=1, ly=1.0, press=[M.button_estop_release]), now=0.15)
    assert not core.estop
    assert moving(core.on_tick(0.2)) == {}                     # LB still held from before
    core.on_joy(*joy(lb=0), now=0.25)
    core.on_joy(*joy(lb=1, ly=1.0), now=0.3)
    assert moving(core.on_tick(0.35)) == {'robot_1': (M.normal_linear, 0.0)}


def test_watchdog_stops_everyone_when_joy_goes_silent():
    core = TeleopCore(ROBOTS, M)
    core.on_joy(*joy(lb=1, ly=1.0), now=0.0)
    assert moving(core.on_tick(0.4))
    cmds = core.on_tick(0.6)
    assert zeros(cmds) == set(ROBOTS) and core.joy_lost
    assert moving(core.on_tick(0.65)) == {}


def test_works_for_any_number_of_robots():
    core = TeleopCore(['a'], M)
    core.on_joy(*joy(press=[M.button_select[2]]), now=0.0)     # no third robot: ignored
    assert core.selection == 'a'
    five = TeleopCore([f'r{i}' for i in range(5)], M)
    for _ in range(5):
        five.on_joy(*joy(press=[M.button_cycle_next]), now=0.0)
        five.on_joy(*joy(), now=0.0)
    assert five.selection == ALL
