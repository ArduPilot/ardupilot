# TBS Lucid H5

This board does not exist. It is a [TBS Lucid H7](../TBS_LUCID_H7/README.md)
with the MCU replaced by an STM32H573, for running the sensor, OSD, CAN and
microSD drivers on an STM32H5 in Renode:

    ./waf configure --board TBS_LUCID_H5
    ./waf copter
    Tools/renode/run.py TBS_LUCID_H5

Do not load this firmware on a real board. See the H7 board for the UART and
output mapping. The pins which differ, as the H573 does not have the function
or pin of the H743, are:

| Function | H7 | H5 |
|---|---|---|
| I2C2 SDA | PB11 | PB12 |
| OSD chip select | PB12 | PE1 |
| UART8 TX | PE1 | PE2 |
| second external SPI chip select | PE2 | none |
