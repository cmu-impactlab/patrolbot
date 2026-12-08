"""Compile standalone OFFLINE proposal regressions; no ROS, network or hardware."""

from pathlib import Path
import subprocess

import pytest


@pytest.mark.parametrize('source', ['test_admission.cpp', 'test_preprojection.cpp'])
def test_native_portable(source, tmp_path):
    directory = Path(__file__).resolve().parent
    binary = tmp_path / 'test'
    subprocess.run([
        'g++', '-std=c++17', '-pthread', '-Wall', '-Wextra', '-Werror', '-pedantic',
        str(directory / source), '-o', str(binary),
    ], check=True, timeout=60)
    subprocess.run([str(binary)], check=True, timeout=20)
