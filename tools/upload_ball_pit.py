"""Guarded ST-LINK upload for BALL_PIT_USART. Preserve a verified full donor readback."""
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

from elftools.elf.elffile import ELFFile

ROOT = Path(__file__).resolve().parents[1]
FLASH = 0x08000000
SETTINGS = 0x10000


def candidate(path):
    with open(path, 'rb') as f:
        elf = ELFFile(f)
        if elf.elfclass != 32 or not elf.little_endian or elf['e_machine'] != 'EM_ARM':
            raise ValueError('Expected a little-endian ARM firmware ELF')
        regions = sorted((s['p_paddr'] - FLASH, s.data()) for s in elf.iter_segments()
                         if s['p_type'] == 'PT_LOAD' and s['p_filesz'])
        if not regions or regions[0][0] != 0:
            raise ValueError('Missing wheel-board vector table')
        image = bytearray()
        for start, data in regions:
            if start < len(image) or start + len(data) > SETTINGS:
                raise ValueError('Firmware load range overlaps donor storage or another segment')
            image.extend(b'\xff' * (start - len(image)))
            image.extend(data)
        symtab = elf.get_section_by_name('.symtab')
        symbols = symtab.get_symbol_by_name('ball_pit_image_limits') if symtab else None
        if not symbols or len(symbols) != 1:
            raise ValueError('Expected an unstripped BALL_PIT_USART ELF with fixed motor limits')
        limits = symbols[0]
        offset = limits['st_value'] - FLASH
        if (limits['st_info']['type'] != 'STT_OBJECT' or limits['st_size'] != 4 or
                not any(start <= offset and offset + 4 <= start + len(data) for start, data in regions)):
            raise ValueError('Invalid motor limits in candidate image')
        current, speed = struct.unpack_from('<hh', image, offset)
        if current <= 0 or speed < 4:
            raise ValueError('Invalid motor limits in candidate image')
        return image, current, speed


def donor_limits(donor):
    """Decode the latest complete single-pair USART save from the GD32F103RC readback."""
    if len(donor) != 256 * 1024:
        raise ValueError('Incomplete donor backup')
    erased = b'\xff' * 2048
    first = donor[SETTINGS:SETTINGS + 2048]
    header = donor[0x20000:0x20800]
    journal = donor[0x30000:0x30800]
    # The donor used different addresses for the second erase page, header and records.
    if donor[0x18000:0x18800] != erased:
        raise ValueError('Unrecognised donor erase page')
    rolled = header == b'\x00\x00' + erased[2:]
    if rolled and first == erased:
        data = journal
    elif header == erased and journal == erased:
        if first == erased:
            return None
        if first[:4] != b'\x00\x00\xff\xff':
            raise ValueError('Unrecognised donor page header')
        data = first[4:]
    else:
        raise ValueError('Ambiguous donor settings pages')

    records = list(struct.iter_unpack('<HH', data))  # value, field ID
    while records and records[-1] == (0xffff, 0xffff):
        records.pop()
    if not records:
        return None
    fields = list(range(1000, 1011))
    if rolled:
        # Rollover writes the triggering field first, then copies the other fields.
        # Fields after the trigger must be present again in the completed save.
        trigger = records[0][1]
        copied = [trigger] + [field for field in fields if field != trigger]
        if [field for _, field in records[:len(fields)]] != copied:
            raise ValueError('Incomplete donor settings rollover')
        pivot = fields.index(trigger)
        records = records[1:pivot + 1] + records[:1] + records[len(fields):]
    for offset in range(0, len(records), len(fields)):
        row = records[offset:offset + len(fields)]
        if [field for _, field in row] != fields or row[0][0] != 0x1002:
            raise ValueError('Incomplete or unrecognised donor USART save')
    values = [value for value, _ in records[-len(fields):]]
    current, speed = values[1:3]
    if not (0 < current <= 0x7fff and 4 <= speed <= 0x7fff):
        raise ValueError('Invalid saved motor limits')
    if values[3:] != [2, (-1000) & 0xffff, 0, 1000] * 2:
        raise ValueError('Incompatible saved UART calibration')
    return current, speed


def upload(elf, openocd='openocd', scripts=None, backups=ROOT/'.donor-backups'):
    image, current, speed = candidate(elf)
    backups.mkdir(mode=0o700, exist_ok=True)
    backup = Path(tempfile.mkdtemp(prefix='donor-', dir=backups))
    print(f'Donor backup: {backup / "donor.bin"}', flush=True)
    board = [openocd]
    if scripts:
        board.extend(['-s', scripts])
    board.extend(['-f', 'interface/stlink.cfg', '-f', 'target/stm32f1x.cfg'])
    probe = 'init; reset halt; if {[lindex [read_memory 0x1ffff7e0 16 1] 0] != 256} {error {Expected a 256 KiB donor}}; '
    verify_backup = 'verify_image donor.bin 0x08000000 bin; '
    def run_board(commands):
        subprocess.run(board + ['-c', probe + commands + 'shutdown'], cwd=backup, check=True)

    run_board('dump_image donor.bin 0x08000000 0x40000; ' + verify_backup)
    donor = (backup / 'donor.bin').read_bytes()
    saved = donor_limits(donor)
    if saved is not None:
        saved_current, saved_speed = saved
        if current > saved_current or speed > saved_speed:
            raise ValueError(f'Image would raise a saved motor limit. Motor current is {current} '
                             f'controller units (saved {saved_current}). Speed is {speed / 16:g} RPM '
                             f'(saved {saved_speed / 16:g} RPM).')
    with tempfile.TemporaryDirectory(prefix='upload-', dir=backup) as tmp:
        work = Path(tmp)
        (work/'firmware.bin').write_bytes(image)
        (work/'preserved.bin').write_bytes(donor[SETTINGS:])
        # Compare the complete donor readback again before erasing application sectors.
        run_board(verify_backup + f'flash write_image erase {work.name}/firmware.bin 0x08000000 bin; '
                  f'verify_image {work.name}/firmware.bin 0x08000000 bin; '
                  f'verify_image {work.name}/preserved.bin 0x08010000 bin; reset run; ')


if __name__ == '__main__':
    try:
        upload(*sys.argv[1:])
    except ValueError as exc:
        sys.exit(f'Upload refused. {exc}')
