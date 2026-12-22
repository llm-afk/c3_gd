"""Compare two unstripped C3 App ELFs with Unicorn and pyelftools.

Only the compiled platform_blanking_update path is emulated. Registers are
memory, not peripheral models. Counts are executed instructions, not cycles.
"""
import itertools
import random
import statistics
import struct
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC

GTIM9 = 0x40011000
ATIM1 = 0x40032000
DMA1 = 0x40020000
RETURN = 0x080f0000


class Image:
    def __init__(self, path):
        u = self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for addr, size in [(0x08000000, 0x100000), (0x20000000, 0x40000), (0x40000000, 0x40000)]:
            u.mem_map(addr, size)
        with open(path, 'rb') as file:
            elf = ELFFile(file)
            self.sym = {s.name: s.entry.st_value for s in elf.get_section_by_name('.symtab').iter_symbols()}
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD':
                    u.mem_write(segment['p_vaddr'], segment.data())
        self.entry = self.sym['platform_blanking_update']
        u.hook_add(UC_HOOK_CODE, self.instruction)

    def instruction(self, cpu, addr, size, user):
        self.count += 1

    def run(self, ccr, cnt, last_end, tail, started=True, pending=True, fault=0):
        u, s = self.cpu, self.sym
        u.mem_write(s['pwm'], struct.pack('<iiiI', *ccr, pending))
        u.mem_write(s['edges'], bytes([0xcc])*256)
        u.mem_write(s['blank'], struct.pack('<IiI', tail, last_end, started))
        u.mem_write(s['pwm_trip'], bytes(1))
        u.mem_write(GTIM9, bytes(256))
        u.mem_write(GTIM9+72, struct.pack('<I', cnt))
        u.mem_write(ATIM1+8, struct.pack('<I', 0x80000 if fault == 1 else 0))
        u.mem_write(DMA1+0xa4, struct.pack('<I', 0x800000 if fault == 2 else 0))
        u.mem_write(GTIM9+8, struct.pack('<I', int(fault == 3)))
        u.reg_write(UC_ARM_REG_SP, 0x2003f000)
        u.reg_write(UC_ARM_REG_LR, RETURN | 1)
        self.count = 0
        u.emu_start(self.entry | 1, RETURN, count=2000)
        assert u.reg_read(UC_ARM_REG_PC) == RETURN
        if fault:
            assert u.mem_read(s['pwm_trip'], 1)[0], fault
        fields = [('pwm_trip', 1), ('edges', 256), ('blank', 12), ('pwm', 16)]
        return tuple(bytes(u.mem_read(s[k], n)) for k, n in fields) + (bytes(u.mem_read(GTIM9, 256)),)


def main(old, new):
    a, b = Image(old), Image(new)
    assert b.sym['edges'] % 512 == 0
    rng = random.Random(105)

    def check(group, cases):
        m, n = [], []
        for args in cases:
            assert a.run(*args) == b.run(*args), (group, args)
            m.append(a.count)
            n.append(b.count)
        print(group, len(m), round(statistics.mean(m), 2), round(statistics.mean(n), 2), max(m), max(n))

    print("group cases old_mean new_mean old_max new_max")
    check("start", [((2500,)*3, c, 0, 0, False) for c in (0, 10000)])
    check("idle", [((0,)*3, 0, 0, 0, False, False)])
    for name, sets in [('neutral', [(2500,)*3]), ('narrow', [(2100,2300,2700)]),
                       ('middle', [(1300,2100,3700)]), ('wide', [(300,2500,4700),(800,2400,4200)])]:
        check(name, [(cc,c,-4400+max(cc),t) for v in sets for cc in set(itertools.permutations(v))
                     for c in (0,10000) for t in (0,7,29,31)])
    values = [0,699,700,701,1399,1400,1401,2500,3900,4200,4399,4400,4401,5000]
    check("threshold", ((cc,rng.choice([0,10000]),4400-max(cc)-rng.choice([199,200,201]),rng.randrange(32))
                        for cc in itertools.product(values, repeat=3)))
    check("random", [(tuple(rng.randrange(5001) for _ in range(3)), rng.randrange(20000),
                      rng.randrange(-4400,601), rng.randrange(32)) for _ in range(3000)])
    check("wrap", [((700,2100,4500),cnt,last,t) for cnt in (0,9999,10000,19999)
                   for t in range(32) for last in (-301,-300,-299)])
    check("trip", [((2500,)*3,0,0,7,True,True,f) for f in (1,2,3)])


if __name__ == "__main__":
    main(*sys.argv[1:])
