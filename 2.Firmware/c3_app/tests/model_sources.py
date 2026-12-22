"""Native model build inputs shared by host regressions and the upgrade fixture."""
from pathlib import Path

APP = Path(__file__).resolve().parents[1]
CFLAGS = ['-std=c11', '-O2', '-fshort-enums', '-Wall', '-Wextra', '-Werror',
          '-Itests/stubs', '-Iaxis', '-Iapp']
AXIS = sorted((APP / 'axis').glob('*.c'))
CONTROL = ['app/od.c', 'app/od_table.c', 'app/sys_fields.c', 'app/host_pdo.c', 'app/sys_control.c',
           'app/sys_fault.c', 'app/sys_update.c', 'app/update_pdo.c',
           'tests/update_mock.c', 'app/c3_image.c', *AXIS]
