"""Rear acquisition age; legacy AUX cannot establish freshness.

SBC age and local queue delay are measurable; TCP transit delay is not.
"""

import math


def sonar_age_ns(line, queue_age):
    """Require one SONAR and age field and the unchanged 500 ms total limit."""
    fields = [part for part in line[4:].split('|') if part.startswith('SONAR')]
    ages = [part[len('SONAR_AGE_MS='):] for part in fields
            if part.startswith('SONAR_AGE_MS=')]
    if (len(fields) != 2 or len(ages) != 1
            or sum(part.startswith('SONAR=') for part in fields) != 1):
        raise ValueError('missing, duplicate or malformed sonar acquisition metadata')
    value = ages[0].lstrip('0') or '0'
    if (not ages[0] or len(value) > 3 or not value.isascii() or not value.isdecimal()
            or not math.isfinite(queue_age) or queue_age < 0):
        raise ValueError('invalid sonar age')
    age = int(value) * 1_000_000 + math.ceil(queue_age * 1_000_000_000)
    if age > 500_000_000:
        raise ValueError('stale sonar acquisition')
    return age
