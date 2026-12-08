"""Patch only a disposable cached Nav2 source copy for the OFFLINE experiment."""

from pathlib import Path
import hashlib
import shutil
import difflib

source = Path('/opt/scoped-native/src/nav2/nav2_regulated_pure_pursuit_controller')
target = Path('/build/src/nav2_regulated_pure_pursuit_controller')
shutil.copytree(source, target)


def replace(path, old, new):
    path = target / path
    text = path.read_text()
    assert text.count(old) == 1, (path, old)
    path.write_text(text.replace(old, new))


replace('include/nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp',
        '#include <mutex>', '#include <mutex>\n#include "preprojection.hpp"')
replace('include/nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp',
        '  bool finished_cancelling_ = false;',
        '  std::optional<patrolbot::ceiling::Caps> offline_goal_caps_;\n'
        '  bool finished_cancelling_ = false;')
replace('src/regulated_pure_pursuit_controller.cpp',
        '  // Collision checking on this velocity heading', '''  // OFFLINE only: final regulated/heading command, before real collision projection.
  if (offline_goal_caps_) {
    const auto bounded = patrolbot::ceiling::limit_forward(
      {linear_vel, angular_vel}, *offline_goal_caps_);
    if (!bounded) {throw nav2_core::NoValidControl("invalid offline forward command");}
    linear_vel = bounded->linear;
    angular_vel = bounded->angular;
  }

  // Collision checking on this velocity heading''')
replace('include/nav2_regulated_pure_pursuit_controller/collision_checker.hpp',
        '#include <memory>', '#include <memory>\n#include <functional>')
replace('include/nav2_regulated_pure_pursuit_controller/collision_checker.hpp',
        'public:', 'public:\n  std::function<void(double, double)> offline_projection_probe;')
replace('src/collision_checker.cpp',
        '  // Note(stevemacenski): This may be a bit unusual, but the robot_pose is in',
        '  if (offline_projection_probe) {offline_projection_probe(linear_vel, angular_vel);}\n'
        '  // Note(stevemacenski): This may be a bit unusual, but the robot_pose is in')
with (target / 'CMakeLists.txt').open('a') as out:
    out.write('''
target_include_directories(${library_name} PUBLIC /study/proposals/speed-preprojection)
add_executable(offline_preprojection_test /study/proposals/speed-preprojection/test_rpp.cpp)
ament_target_dependencies(offline_preprojection_test ${dependencies})
target_link_libraries(offline_preprojection_test ${library_name})
''')

with Path('/build/native-source-hashes.txt').open('w') as out:
    for tree in (source, target):
        for path in sorted(tree.rglob('*')):
            if path.is_file():
                out.write(f'{hashlib.sha256(path.read_bytes()).hexdigest()}  {path}\n')

with Path('/build/native-experiment.patch').open('w') as out:
    for path in sorted(source.rglob('*')):
        if path.is_file():
            relative = path.relative_to(source)
            if path.read_bytes() == (target / relative).read_bytes():
                continue
            out.writelines(difflib.unified_diff(
                path.read_text().splitlines(keepends=True),
                (target / relative).read_text().splitlines(keepends=True),
                fromfile=f'a/{relative}', tofile=f'b/{relative}'))
