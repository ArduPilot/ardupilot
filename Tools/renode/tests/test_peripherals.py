# AP_FLAKE8_CLEAN

"""Exercise reset and flash behavior in Renode without vehicle firmware."""

import json
import os
import re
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


@pytest.fixture
def renode(tmp_path):
    executable = Path(os.environ.get('RENODE', ROOT / 'build/renode/renode'))
    if not executable.is_file():
        pytest.skip('build Renode or set RENODE')

    def run(script):
        path = tmp_path / 'test.resc'
        path.write_text(script)
        process = subprocess.Popen(
            [str(executable.resolve()), '--disable-xwt', '--console',
             '-e', 'include @%s' % path, '-e', 'quit'],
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

    return run


def test_generated_gpio_defaults_survive_reset(tmp_path, renode):
    generated = gen_board.generate(ROOT, 'CubeOrangePlus', tmp_path / 'generated')
    script = generated['resc'].read_text()
    reset = re.search(r'macro reset\n""".*?"""\nrunMacro \$reset', script, re.S)
    assert reset is not None
    platform = tmp_path / 'gpio.repl'
    platform.write_text('''
flash: Memory.MappedMemory @ sysbus 0x08000000
    size: 0x200000
nvic: IRQControllers.NVIC @ sysbus 0xE000E000
    IRQ -> cpu@0
cpu: CPU.CortexM @ sysbus
    cpuType: "cortex-m7"
    nvic: nvic
gpioPortA: GPIOPort.STM32_GPIOPort @ sysbus <0x58020000, +0x400>
gpioPortB: GPIOPort.STM32_GPIOPort @ sysbus <0x58020400, +0x400>
gpioPortC: GPIOPort.STM32_GPIOPort @ sysbus <0x58020800, +0x400>
gpioPortE: GPIOPort.STM32_GPIOPort @ sysbus <0x58021000, +0x400>
''')
    output = renode('''
mach create
machine LoadPlatformDescription @%s
$vector_base=0x08020000
%s
sysbus ReadDoubleWord 0x58020410
machine Reset
sysbus ReadDoubleWord 0x58020410
cpu VectorTableOffset
''' % (platform, reset.group()))
    assert output.count('0x000000A0') == 2, output
    assert '0x08020000' in output, output


@pytest.mark.parametrize(('platform_name', 'address', 'page_size'), [
    ('stm32f103_base.repl', 0x08000800, 1024),
    ('stm32f105_base.repl', 0x08020800, 2048),
])
def test_f1_flash_page_geometry(renode, platform_name, address, page_size):
    includes = (HERE / 'scripts/ardupilot_f103.resc').read_text().split('mach create')[0]
    output = renode('''
$repo=@%s
include $repo/Tools/renode/peripherals/common/AP_SigrokInterface.cs
%s
mach create
machine LoadPlatformDescription @%s
sysbus WriteDoubleWord 0x%X 0x12345678
sysbus WriteDoubleWord 0x%X 0x12345678
sysbus WriteDoubleWord 0x%X 0x12345678
sysbus WriteDoubleWord 0x40022004 0x45670123
sysbus WriteDoubleWord 0x40022004 0xCDEF89AB
sysbus WriteDoubleWord 0x40022014 0x%X
sysbus WriteDoubleWord 0x40022010 0x42
sysbus ReadDoubleWord 0x%X
sysbus ReadDoubleWord 0x%X
sysbus ReadDoubleWord 0x%X
''' % (ROOT, includes, HERE / 'platforms' / platform_name,
       address, address + page_size - 4, address + page_size,
       address, address, address + page_size - 4, address + page_size))
    assert output.count('0xFFFFFFFF') == 2, output
    assert '0x12345678' in output, output


@pytest.mark.parametrize('blocked_write', [False, True])
def test_persistent_flash_replaces_existing_image(tmp_path, renode, blocked_write):
    image = tmp_path / 'flash.img'
    image.write_bytes(b'old image')
    temporary = image.with_name(image.name + '.tmp')
    if blocked_write:
        temporary.mkdir()
    platform = tmp_path / 'flash.repl'
    platform.write_text('''
flash: Memory.MappedMemory @ sysbus 0x08000000
    size: 0x1000
persistence: Miscellaneous.AP_PersistentMemory @ none
    fileName: "%s"
    address: 0x08000000
    size: 0x1000
''' % image)
    output = renode('''
include @%s
mach create
machine LoadPlatformDescription @%s
sysbus WriteDoubleWord 0x08000000 0x12345678
start
pause
''' % (HERE / 'peripherals/common/AP_PersistentMemory.cs', platform))
    if blocked_write:
        assert 'Failed to persist' in output
        assert image.read_bytes() == b'old image'
    else:
        assert image.read_bytes() == b'\x78\x56\x34\x12' + bytes(4092)
        assert not temporary.exists()


LSM6DSV_PRELUDE = '''
import json
from Antmicro.Renode.Core import EmulationManager
machine = list(EmulationManager.Instance.CurrentEmulation.Machines)[0]
imu = [entry.Peripheral for entry in machine.GetRegisteredPeripherals()
       if entry.Peripheral.GetType().Name == "AP_RegisterIMU"][0]


def transfer(register, data):
    values = [imu.Transmit(register)] + [imu.Transmit(value) for value in data]
    imu.FinishTransmission()
    return [int(value) for value in values[1:]]


def status():
    # FIFO_STATUS1 and FIFO_STATUS2 in one read, as the driver does
    status1, status2 = transfer(0x80 | 0x1B, [0, 0])
    return {"words": status1 | (status2 & 1) << 8, "overrun": bool(status2 & 0x40),
            "latched": bool(status2 & 0x08)}
'''


def test_lsm6dsv_fifo_overrun_and_bypass(tmp_path, renode):
    platform = tmp_path / 'imu.repl'
    platform.write_text('''
spi1: SPI.STM32SPI @ sysbus 0x40013000
imu: Sensors.AP_RegisterIMU @ spi1
    whoAmI: 0x70
''')
    before = tmp_path / 'before.py'
    before.write_text(LSM6DSV_PRELUDE + '''
transfer(0x03, [0x01])  # IF_CFG: disable I2C and I3C
transfer(0x12, [0x01])  # CTRL3: software reset
result = {"ctrl3_after_reset": transfer(0x80 | 0x12, [0])[0],
          "if_cfg_after_reset": transfer(0x80 | 0x03, [0])[0]}
transfer(0x11, [0x1A])  # CTRL2: HAODR, 2 kHz gyro
transfer(0x09, [0x99])  # FIFO_CTRL3: batch gyro and accel
transfer(0x0A, [0x06])  # FIFO_CTRL4: continuous mode
result["first"] = status()
print("RESULT " + json.dumps(result))
''')
    after = tmp_path / 'after.py'
    after.write_text(LSM6DSV_PRELUDE + '''
result = {"stalled": status(), "read_again": status()}
transfer(0x0A, [0x00])  # FIFO_CTRL4: bypass empties the FIFO
transfer(0x0A, [0x06])  # FIFO_CTRL4: continuous mode again
result["after_bypass"] = status()
print("RESULT " + json.dumps(result))
''')
    peripherals = HERE / 'peripherals'
    output = renode('''
include @%s
include @%s
include @%s
mach create
machine LoadPlatformDescription @%s
include @%s
emulation RunFor "0.1"
include @%s
''' % (peripherals / 'common/AP_Physics.cs', peripherals / 'common/AP_BoardThermal.cs',
       peripherals / 'sensors/AP_RegisterIMU.cs', platform, before, after))
    results = [json.loads(match) for match in re.findall(r'^RESULT (.*)$', output, re.M)]
    assert len(results) == 2, output
    before_stall, after_stall = results

    # CTRL3 comes back with BDU and IF_INC set
    assert before_stall['ctrl3_after_reset'] == 0x44
    # IF_CFG is not reset by SW_RESET (DS15060 p57)
    assert before_stall['if_cfg_after_reset'] == 0x01
    assert before_stall['first'] == {'words': 2, 'overrun': False, 'latched': False}

    # 100 ms at 2 kHz is more than the FIFO holds: 256 words, as read on the part
    stalled = after_stall['stalled']
    assert stalled['words'] == 256
    assert stalled['overrun'] and stalled['latched']
    # FIFO_OVR_LATCHED clears when FIFO_STATUS2 is read
    assert not after_stall['read_again']['latched']

    # bypass mode empties the FIFO, and continuous mode starts afresh
    assert after_stall['after_bypass'] == {'words': 2, 'overrun': False, 'latched': False}
