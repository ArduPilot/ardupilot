# AP_FLAKE8_CLEAN

"""Exercise the M95P08 page EEPROM model from the Renode monitor, without firmware."""

import os
import subprocess
import sys

from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))

import gen_board  # noqa: E402

from launch import clean_monitor_text  # noqa: E402
from process_utils import terminate_process_group  # noqa: E402

MODEL = HERE / 'peripherals' / 'storage' / 'AP_M95P.cs'
DEVICE = 'sysbus.spi1.pgeeprom'


@pytest.fixture
def renode(tmp_path):
    executable = Path(os.environ.get('RENODE', ROOT / 'build/renode/renode'))
    if not executable.is_file():
        pytest.skip('build Renode or set RENODE')
    image = tmp_path / 'pg_eeprom.img'
    platform = tmp_path / 'm95p.repl'
    platform.write_text('''
spi1: SPI.STM32H7_SPI @ sysbus 0x40013000
pgeeprom: Miscellaneous.AP_M95P @ spi1
    fileName: "%s"
''' % image)

    def run(commands, page_write_us=0):
        script = tmp_path / 'test.resc'
        device_commands = '\n'.join('%s %s' % (DEVICE, command) for command in commands)
        script.write_text('''
include @%s
mach create
machine LoadPlatformDescription @%s
%s PageWriteMicroseconds %u
%s
''' % (MODEL, platform, DEVICE, page_write_us, device_commands))
        process = subprocess.Popen(
            [str(executable.resolve()), '--disable-xwt', '--console',
             '-e', 'include @%s' % script, '-e', 'quit'],
            cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            env=dict(os.environ, TMPDIR=str(tmp_path),
                     XDG_CONFIG_HOME=str(tmp_path / 'xdg')),
            start_new_session=True)
        try:
            stdout, _ = process.communicate(timeout=60)
        except subprocess.TimeoutExpired:
            terminate_process_group(process, graceful_timeout=0.2)
            stdout, _ = process.communicate()
            pytest.fail(clean_monitor_text(stdout))
        output = clean_monitor_text(stdout)
        assert process.returncode == 0, output
        assert 'There was an error' not in output, output
        return output

    run.image = image
    return run


def lines_of(output):
    return [line.strip() for line in output.splitlines()]


def page_write(address, data):
    """WREN and PGWR transactions writing data at address."""
    return [
        'Exchange "06"',
        'Exchange "02 %02X %02X %02X %s"' % (
            (address >> 16) & 0xFF, (address >> 8) & 0xFF, address & 0xFF, data),
    ]


def test_identification_and_erased_contents(renode):
    output = renode([
        'Exchange "9F 00 00 00"',
        'Exchange "05 00"',
        'Exchange "03 00 00 10 00 00"',
    ])
    lines = lines_of(output)
    # JEDID: ST, SPI family, 8-Mbit density (DS13999 table 13)
    assert '00 20 00 14' in lines, output
    # RDSR: write-enable latch and write-in-progress both clear
    assert '00 00' in lines, output
    # erased cells read FFh
    assert '00 00 00 00 FF FF' in lines, output
    assert renode.image.stat().st_size == 1024 * 1024


def test_page_write_needs_write_enable(renode):
    output = renode([
        'Exchange "02 00 04 00 11 22"',
        'Dump 0x400 2',
        'Exchange "06"',
        'Exchange "05 00"',
    ] + page_write(0x400, '11 22')[1:] + [
        'Dump 0x400 2',
    ])
    lines = lines_of(output)
    assert 'FF FF' in lines, output
    # WREN sets the write-enable latch (bit 1)
    assert '00 02' in lines, output
    assert '11 22' in lines, output


def test_page_write_wraps_within_the_page(renode):
    output = renode(
        page_write(0x1FE, 'A1 A2 A3 A4') + [
            'Dump 0x1FE 2',
            'Dump 0x000 2',
            'Dump 0x200 2',
        ])
    lines = lines_of(output)
    # A8-A0 roll over to the start of the same page (DS13999 6.15)
    assert 'A1 A2' in lines, output
    assert 'A3 A4' in lines, output
    assert 'FF FF' in lines, output


def test_only_status_is_decoded_while_writing(renode):
    output = renode(
        page_write(0x800, '5A 5B') + [
            'Exchange "05 00"',
            'Exchange "03 00 08 00 00 00 00"',
            'Dump 0x800 2',
        ], page_write_us=2000)
    lines = lines_of(output)
    # WIP stays set because virtual time does not advance here
    assert '00 01' in lines, output
    # READ is ignored during the cycle
    assert '00 00 00 00 00 00 00' in lines, output
    assert '5A 5B' in lines, output


def test_contents_persist_across_runs(renode):
    renode(page_write(0x12345, 'C1 C2 C3'))
    output = renode(['Dump 0x12345 3'])
    assert 'C1 C2 C3' in lines_of(output), output


@pytest.mark.parametrize(('mode', 'expected'), [
    ('Unchanged', 'AA AA AA AA FF FF'),
    ('Erased', 'FF FF FF FF FF FF'),
    ('Partial', '55 55 FF FF FF FF'),
    ('Completed', '55 55 55 55 FF FF'),
])
def test_cut_during_page_write(renode, mode, expected):
    output = renode(
        page_write(0x400, 'AA AA AA AA') + [
            'CutPartialBytes 2',
            'ArmCut 1 "%s"' % mode,
        ] + page_write(0x400, '55 55 55 55') + [
            'Dump 0x400 6',
            # no write enable is left over from the interrupted write
            'Exchange "05 00"',
        ])
    lines = lines_of(output)
    assert expected in lines, output
    assert '00 00' in lines, output


def test_cut_at_a_chosen_page(renode):
    output = renode([
        'ArmCutAtPage 0x600 "Erased"',
    ] + page_write(0x400, '11 11') + page_write(0x600, '22 22') + [
        'Dump 0x400 2',
        'Dump 0x600 2',
    ])
    lines = lines_of(output)
    assert '11 11' in lines, output
    assert '22 22' not in lines, output


def test_damage_after_a_write(renode):
    output = renode(
        page_write(0x1000, '0F 0F') + [
            'CorruptByte 0x1000 0xFF',
            'Dump 0x1000 2',
            'SetUnstablePage 0x1000',
            'Exchange "03 00 10 00 00 00"',
            'Exchange "03 00 10 00 00 00"',
        ])
    lines = lines_of(output)
    assert 'F0 0F' in lines, output
    # READ responses: four zero bytes for opcode and address, then data
    reads = [line for line in lines
             if line.startswith('00 00 00 00 ') and line != '00 00 00 00 00 00']
    # the driver's repeated reads of an unstable page never agree
    assert len(reads) == 2 and reads[0] != reads[1], output


def test_bad_write(renode):
    data = ' '.join(['33'] * 40)
    output = renode([
        'ArmBadWrites 1',
    ] + page_write(0x2000, data) + [
        'Dump 0x2000 2',
        'Dump 0x2026 2',
    ] + page_write(0x2200, data) + [
        'Dump 0x2226 2',
    ])
    lines = lines_of(output)
    assert '33 33' in lines, output
    assert '33 CC' in lines, output
    assert lines.count('33 33') >= 2, output


def test_rejected_write(renode):
    output = renode([
        'ArmRejectedWrites 1',
    ] + page_write(0x3000, '44 44') + [
        'Dump 0x3000 2',
    ] + page_write(0x3000, '55 55') + [
        'Dump 0x3000 2',
    ])
    lines = lines_of(output)
    assert 'FF FF' in lines, output
    assert '55 55' in lines, output


def test_generated_board_has_the_page_eeprom(tmp_path):
    generated = gen_board.generate(
        ROOT, 'MatekH743', tmp_path / 'generated', state_dir=tmp_path,
        extra_hwdef=HERE / 'tests' / 'MatekH743-pageeeprom.hwdef')
    repl = generated['repl'].read_text()
    assert generated['has_page_eeprom'], generated['warnings']
    assert 'pgeeprom: Miscellaneous.AP_M95P @ spi3Mux' in repl, repl
    assert str(tmp_path / gen_board.PAGE_EEPROM_IMAGE) in repl, repl

    plain = gen_board.generate(
        ROOT, 'MatekH743', tmp_path / 'plain', state_dir=tmp_path)
    assert not plain['has_page_eeprom']
    assert 'AP_M95P' not in plain['repl'].read_text()
