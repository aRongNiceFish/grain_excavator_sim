"""Generate SI constants from the pinned upstream file, entirely offline."""
from pathlib import Path
import sys
from third_party import hydraulics as zx


def parameters():
    yield '#pragma once'
    yield 'namespace grain::zx {'
    for name in ('PUMP_FLOW', 'P_RELIEF', 'P_PORT', 'P_SWING', 'SWING_SPEED', 'SWING_FRICTION', 'J_MIN'):
        yield f'constexpr double {name} = {getattr(zx, name)};'
    yield 'struct Valve { double head, rod, extend, retract; };'
    yield 'constexpr Valve valve[] = {'
    yield f'  {{{zx.SWING_DISP}, {zx.SWING_DISP}, {zx.SWING_FLOW}, {zx.SWING_FLOW}}},'
    for name in ('boom', 'arm', 'bucket'):
        data = (*zx.area(name), *zx.CYLINDERS[name][4])
        yield '  {' + ', '.join(map(str, data)) + '},'
    yield '};'
    yield '}'


if __name__ == '__main__':
    Path(sys.argv[1]).write_text('\n'.join(parameters()) + '\n')
