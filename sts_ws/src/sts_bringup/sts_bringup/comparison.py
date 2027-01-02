# Copyright 2026 Hariharan Chandrasekaran
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Find the first difference between two lists of messages without ROS."""


def first_difference(first, second, equal):
    """Return the index of the first different or missing message, or None."""
    for index, (a, b) in enumerate(zip(first, second)):
        if not equal(a, b):
            return index
    if len(first) != len(second):
        return min(len(first), len(second))
    return None


def differing_field(a, b, path=''):
    """Name the first different field of two messages with both values."""
    if hasattr(a, 'get_fields_and_field_types') and type(a) is type(b):
        for name in a.get_fields_and_field_types():
            found = differing_field(getattr(a, name), getattr(b, name),
                                    f'{path}.{name}' if path else name)
            if found:
                return found
        return None
    if not isinstance(a, (str, bytes)) and hasattr(a, '__len__') and hasattr(b, '__len__'):
        for index, (x, y) in enumerate(zip(a, b)):
            found = differing_field(x, y, f'{path}[{index}]')
            if found:
                return found
        return None if len(a) == len(b) else f'{path} has {len(a)} and {len(b)} entries'
    # A missing number is equal to another missing number, although NaN != NaN.
    if a == b or (a != a and b != b):
        return None
    return f'{path}: {a!r} and {b!r}'
