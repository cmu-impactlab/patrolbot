"""Offline wire contract: unknown rear acquisition never means fresh-clear."""

from patrolbot_bridge.sonar_timing import sonar_age_ns
import pytest


@pytest.mark.parametrize('age', [0, 1, 499, 500])
def test_age_boundaries(age):
    assert sonar_age_ns(f'AUX:SONAR=|SONAR_AGE_MS={age}', 0) == age * 1_000_000


def test_queue_age_is_added():
    assert sonar_age_ns('AUX:SONAR=|SONAR_AGE_MS=375', .125) == 500_000_000
    with pytest.raises(ValueError):
        sonar_age_ns('AUX:SONAR=|SONAR_AGE_MS=376', .125)


@pytest.mark.parametrize('age', ['', '-1', '+1', '1.0', ' 1', '1 ', 'nan', 'inf',
                                 '501', '9' * 5000, '١'])
def test_invalid_age(age):
    with pytest.raises(ValueError):
        sonar_age_ns(f'AUX:SONAR=|SONAR_AGE_MS={age}', 0)


@pytest.mark.parametrize('line', [
    'AUX:SONAR=',  # Old SBC: requires paired upgrade, never arrival-time fallback.
    'AUX:SONAR_AGE_MS=0',
    'AUX:SONAR=|SONAR=|SONAR_AGE_MS=0',
    'AUX:SONAR=|SONAR_AGE_MS=0|SONAR_AGE_MS=0',
    'AUX:SONAR=|SONAR_AGE_MS:0',
    'AUX:SONAR=|SONAR_AGE_MS=0|SONAR_BOGUS=0',
])
def test_missing_or_ambiguous_metadata(line):
    with pytest.raises(ValueError):
        sonar_age_ns(line, 0)


@pytest.mark.parametrize('queue_age', [-1, float('nan'), float('inf'), .501])
def test_invalid_queue_age(queue_age):
    with pytest.raises(ValueError):
        sonar_age_ns('AUX:SONAR=|SONAR_AGE_MS=0', queue_age)


def test_zero_padding_cannot_bypass_or_break_age_validation():
    assert sonar_age_ns('AUX:SONAR=|SONAR_AGE_MS=' + '0' * 5000 + '1', 0) == 1_000_000
