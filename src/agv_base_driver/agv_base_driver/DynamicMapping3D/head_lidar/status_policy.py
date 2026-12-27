"""Experiment-only status exception explicitly requested by the operator."""
from .bootstrap import legacy_path

legacy_path()
from FirstAutoTestV8.route_control import _error_codes


def without_10032(status):
    """Copy validation input; retain every other code and all safety flags.

    Raw protocol logging remains unchanged. Never change the received object.
    """
    result = dict(status)
    for key in ('errorcode', 'errcode'):
        if 10032 in _error_codes(status.get(key)):
            result[key] = [code for code in _error_codes(status[key]) if code != 10032]
    return result
