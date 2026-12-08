"""Exercise the guarded uploader with real ELF data and a simulated ST-LINK."""
import contextlib
import io
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

from elftools.elf.elffile import ELFFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from tools.upload_ball_pit import candidate, upload

PAGE0, ERASE1, HEADER1, JOURNAL1 = 0x10000, 0x18000, 0x20000, 0x30000
PAGE = 2048
BLANK = b'\xff' * (256 * 1024)
DEFAULTS = (12000, 835)  # 15 A in controller units; floor(2.5 km/h on 254 mm tyres × 16 RPM units)


def record(current=DEFAULTS[0], speed=DEFAULTS[1]):
    return [0x1002, current, speed, 2, -1000, 0, 1000, 2, -1000, 0, 1000]


def entries(values):
    return list(enumerate(values, 1000))


def store(page, pairs):
    data = bytearray(BLANK)
    struct.pack_into('<H', data, PAGE0 if page == 0 else HEADER1, 0)
    offset = PAGE0 + 4 if page == 0 else JOURNAL1
    for i, (address, value) in enumerate(pairs):
        struct.pack_into('<HH', data, offset + 4*i, value & 0xffff, address)
    return data


def changed(data, offset, value):
    data = bytearray(data)
    struct.pack_into('<H', data, offset, value)
    return data


def fixtures():
    saved = entries(record())
    yield 'erased', BLANK, True
    yield 'formatted empty', store(0, []), True
    yield 'formatted empty on second page', store(1, []), True
    yield 'both equal', store(0, saved), True
    yield 'both looser', store(0, entries(record(16000, 2400))), True
    yield 'tighter current only', store(0, entries(record(11999, 835))), False
    yield 'tighter speed only', store(0, entries(record(12000, 834))), False
    yield 'both tighter', store(0, entries(record(6000, 80))), False
    yield 'newest complete save wins', store(0, entries(record(6000, 80)) + saved), True
    yield 'newest save tightens speed', store(0, saved + entries(record(16000, 160))), False
    # The donor transfers the overflowing field first, copies the other fields, then finishes the save.
    for pivot in range(len(saved)):
        prefix = [saved[pivot]] + saved[:pivot] + saved[pivot+1:]
        yield f'completed rollover at {pivot}', store(1, prefix + saved[pivot+1:]), True
        if pivot < 10:
            yield f'interrupted save after rollover at {pivot}', store(1, prefix + saved[pivot+1:-1]), False
    tighter = entries(record(11999, 834))
    yield 'rollover finishes with tighter limits', store(1, saved + tighter[1:]), False
    yield 'rollover finishes with matching limits', store(1, tighter + saved[1:]), True
    yield 'incomplete first save', store(0, saved[:-1]), False
    yield 'incomplete second save', store(0, saved + saved[:4]), False
    yield 'missing field', store(0, saved[:4] + saved[5:]), False
    yield 'torn data before address', store(0, saved + [(0xffff, 0x1002)]), False
    yield 'foreign field', store(0, saved + [(1011, 2)]), False
    yield 'both pages valid', changed(store(0, saved), HEADER1, 0), False
    yield 'interrupted transfer', changed(store(0, saved), HEADER1, 0xeeee), False
    yield 'bad header', changed(BLANK, PAGE0, 0x1234), False
    yield 'trace of erase at wrong address', changed(BLANK, ERASE1+PAGE-2, 0), False
    yield 'dirty last halfword of second header page', changed(BLANK, HEADER1+PAGE-2, 0), False
    yield 'dirty last halfword of second data page', changed(BLANK, JOURNAL1+PAGE-2, 0), False
    yield 'gap then a valid-looking entry', changed(store(0, saved), PAGE0+PAGE-2, 1000), False
    for field, value in [(0, 0x1102), (1, 0), (1, -1), (2, 0), (2, -1), (2, 1),
                         (3, 0x0102), (4, 0), (5, 20), (5, 200), (6, -1000), (7, 1), (8, 0), (9, -200), (10, 0)]:
        row = record()
        row[field] = value
        yield f'invalid field {field} = {value}', store(0, entries(row)), False


def image_with_limits(source, target, current, speed):
    with open(source, 'rb') as f:
        elf = ELFFile(f)
        symbol, = elf.get_section_by_name('.symtab').get_symbol_by_name('ball_pit_image_limits')
        offset, = elf.address_offsets(symbol['st_value'], 4)
        f.seek(0)
        image = bytearray(f.read())
    struct.pack_into('<hh', image, offset, current, speed)
    target.write_bytes(image)


def check(elf, donor, expect_write, swap=False, bad_backup=False):
    memory = bytearray(donor)
    programmed = []
    calls = []

    def probe(argv, *, cwd=None, check=True):
        assert argv[0] == 'fake-openocd'
        commands = argv[-1].split('; ')
        assert argv[1:-1] == ['-s', 'scripts', '-f', 'interface/stlink.cfg', '-f', 'target/stm32f1x.cfg', '-c']
        assert commands[:2] == ['init', 'reset halt'] and '0x1ffff7e0' in commands[2]
        if calls and swap:
            memory[8] ^= 1
        calls.append(commands)
        for command in commands[3:-1]:
            args = command.split()
            if args[0] == 'dump_image':
                assert args[1:] == ['donor.bin', '0x08000000', '0x40000'] and len(calls) == 1
                (cwd / args[1]).write_bytes(memory[:-2] if bad_backup else memory)
            elif args[0] == 'verify_image':
                data = (cwd / args[1]).read_bytes()
                off = int(args[2], 0) - 0x08000000
                if data != memory[off:off+len(data)]:
                    raise subprocess.CalledProcessError(1, argv)
            elif args[:3] == ['flash', 'write_image', 'erase']:
                assert commands[3] == 'verify_image donor.bin 0x08000000 bin' and len(calls) == 2
                assert args[4:] == ['0x08000000', 'bin']
                data = (cwd / args[3]).read_bytes()
                assert len(data) <= PAGE0
                programmed.append(data)
                memory[:len(data)] = data
            else:
                assert args == ['reset', 'run'], args
        assert commands[-1] == 'shutdown'

    with tempfile.TemporaryDirectory() as tmp, patch('subprocess.run', probe), contextlib.redirect_stdout(io.StringIO()):
        root = Path(tmp)/'backups'
        try:
            upload(elf, 'fake-openocd', 'scripts', root)
        except (ValueError, subprocess.CalledProcessError):
            assert not expect_write
            assert len(calls) == (2 if swap else 1)
        else:
            assert expect_write and calls[-1][-2] == 'reset run'
            assert 'verify_image' in calls[-1][-3] and '0x08010000' in calls[-1][-3]
        backup, = root.glob('*/donor.bin')
        assert backup.read_bytes() == bytes(donor[:-2] if bad_backup else donor)
        assert programmed == ([bytes(candidate(elf)[0])] if expect_write else [])
        assert memory[PAGE0:] == donor[PAGE0:]


if __name__ == '__main__':
    normal, = sys.argv[1:]
    # A loadable segment that would touch the donor settings must fail before opening the probe.
    with tempfile.TemporaryDirectory() as tmp:
        oversized = Path(tmp)/'oversized.elf'
        oversized.write_bytes(Path(normal).read_bytes())
        with oversized.open('r+b') as f:
            elf = ELFFile(f)
            data_segment = max(i for i, s in enumerate(elf.iter_segments())
                               if s['p_type'] == 'PT_LOAD' and s['p_filesz'])
            f.seek(elf['e_phoff'] + data_segment * elf['e_phentsize'] + 12)  # ELF32 p_paddr
            f.write(struct.pack('<I', 0x08000000 + PAGE0))
        try:
            candidate(oversized)
        except ValueError as exc:
            assert 'load range' in str(exc)
        else:
            raise AssertionError('Accepted image overlapping settings')
        lower = Path(tmp)/'lower.elf'
        image_with_limits(normal, lower, 6000, 80)
        check(lower, store(0, entries(record(6000, 80))), True)
        check(lower, store(0, entries(record(5999, 80))), False)
        check(lower, store(0, entries(record(6000, 79))), False)
        for limits in ((0, 80), (6000, 3)):
            image_with_limits(normal, lower, *limits)
            try:
                candidate(lower)
            except ValueError as exc:
                assert 'motor limits' in str(exc)
            else:
                raise AssertionError('Accepted invalid limits in the image')
    for name, donor, accepted in fixtures():
        try:
            check(normal, donor, accepted)
        except Exception as exc:
            raise AssertionError(name) from exc
    saved = store(0, entries(record()))
    check(normal, saved, False, swap=True)
    check(normal, saved, False, bad_backup=True)
    print('Verified fixed image limits against saved, empty, torn and rolled-over settings before programming.')
