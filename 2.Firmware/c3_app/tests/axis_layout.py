"""Resolve C3 public object and member addresses from the exact built ELF. No target I/O."""
from dataclasses import dataclass
from pathlib import Path
import argparse
import hashlib
import struct
import zlib

from elftools.elf.elffile import ELFFile


@dataclass(frozen=True)
class Field:
    address: int
    size: int
    fmt: str | None


def underlying(die):
    while die.tag in ('DW_TAG_typedef', 'DW_TAG_volatile_type', 'DW_TAG_const_type'):
        die = die.get_DIE_from_attribute('DW_AT_type')
    return die


def walk(fields, prefix, address, die):
    die = underlying(die)
    if die.tag == 'DW_TAG_array_type':
        element = underlying(die.get_DIE_from_attribute('DW_AT_type'))
        size = element.attributes['DW_AT_byte_size'].value
        for dim in die.iter_children():
            if dim.tag != 'DW_TAG_subrange_type':
                continue
            attrs = dim.attributes
            if 'DW_AT_count' in attrs:
                size *= attrs['DW_AT_count'].value
            else:
                lower = attrs['DW_AT_lower_bound'].value if 'DW_AT_lower_bound' in attrs else 0
                size *= attrs['DW_AT_upper_bound'].value - lower + 1
        fields[prefix] = Field(address, size, None)
        return
    size = die.attributes['DW_AT_byte_size'].value
    code = None
    if die.tag == 'DW_TAG_enumeration_type':
        code = {1: 'B', 2: 'H', 4: 'I'}[size]
    if die.tag == 'DW_TAG_base_type':
        encoding = die.attributes['DW_AT_encoding'].value
        code = {(2, 1): '?', (4, 4): 'f', (7, 4): 'I', (7, 2): 'H',
                (7, 1): 'B', (5, 4): 'i', (5, 8): 'q'}.get((encoding, size))
    fields[prefix] = Field(address, size, code)
    if die.tag != 'DW_TAG_structure_type':
        return
    for item in die.iter_children():
        if item.tag != 'DW_TAG_member':
            continue
        name = item.attributes['DW_AT_name'].value.decode()
        offset = item.attributes['DW_AT_data_member_location'].value
        walk(fields, f'{prefix}.{name}', address + offset, item.get_DIE_from_attribute('DW_AT_type'))


def layout(elf_path):
    data = elf_path.with_suffix('.bin').read_bytes()
    if len(data) > 0x2A000 or zlib.crc32(data[:-4]) != struct.unpack_from('<I', data, len(data) - 4)[0]:
        raise ValueError('APP size or CRC mismatch')
    fields = {}
    with elf_path.open('rb') as stream:
        elf = ELFFile(stream)
        for segment in elf.iter_segments():
            if segment['p_type'] != 'PT_LOAD' or not segment['p_filesz']:
                continue
            offset = segment['p_paddr'] - 0x08016000
            if offset < 0 or segment.data() != data[offset:offset + segment['p_filesz']]:
                raise ValueError('ELF does not match APP')
        symbols = {s.name: s for s in elf.get_section_by_name('.symtab').iter_symbols()
                   if s['st_info']['bind'] == 'STB_GLOBAL' and s['st_info']['type'] == 'STT_OBJECT'
                   and 0x20000000 <= s['st_value'] < 0x20030000}
        for unit in elf.get_dwarf_info().iter_CUs():
            for var in unit.get_top_DIE().iter_children():
                if var.tag != 'DW_TAG_variable' or 'DW_AT_location' not in var.attributes:
                    continue
                if 'DW_AT_specification' in var.attributes:
                    var = var.get_DIE_from_attribute('DW_AT_specification')
                if 'DW_AT_name' not in var.attributes:
                    continue
                name = var.attributes['DW_AT_name'].value.decode()
                if name not in symbols or not name.startswith(('axis_', 'sys_params_status', 'sys_fault_status')):
                    continue
                symbol = symbols[name]
                walk(fields, name, symbol['st_value'], var.get_DIE_from_attribute('DW_AT_type'))
                if fields[name].size != symbol['st_size']:
                    raise ValueError(f'Inconsistent sizes for {name}')
    return fields, data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('names', nargs='*')
    parser.add_argument('--elf', type=Path, default=Path(__file__).resolve().parents[1]/'build/c3_app.elf')
    args = parser.parse_args()
    fields, image = layout(args.elf)
    print('APP SHA256', hashlib.sha256(image).hexdigest())
    for name in args.names or sorted(fields):
        loc = fields[name]
        print(f'{name:55} 0x{loc.address:08x} {loc.size:3} {loc.fmt or "-"}')
