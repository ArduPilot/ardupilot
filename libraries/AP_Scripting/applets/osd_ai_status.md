# `osd_ai_status.lua`: show the companion computer's detector status on the OSD

Draws the normal OSD screen and adds one text item with the state of the neural network running on the companion computer.

## Status message

The companion computer sends `NAMED_VALUE_INT` with the name `AI_STATUS` to the autopilot:

| `value` | OSD text   |
|---------|------------|
| 0       | `SEARCH`   |
| 1       | `DETECTED` |

Messages with any other name or value, or with a bad checksum, are ignored. The sender is not checked: any system on any MAVLink link can set the status.

Send the status at 2 Hz or faster, and only while the detector is processing fresh frames. If no valid status arrives for 2 seconds the OSD shows `NO DATA`, so a stopped detector never leaves an old `DETECTED` on the screen.

`NAMED_VALUE_INT` carries no target address, so ArduPilot also forwards it to the other MAVLink links.

## Setup

1. Set `SCR_ENABLE` to 1 and reboot.
2. Check that the OSD works without the script. MSP DisplayPort needs `OSD_TYPE` set to 5 and `SERIALx_PROTOCOL` set to 42 on the port wired to the video transmitter.
3. Copy `osd_ai_status.lua` to the `APM/scripts` directory on the autopilot's storage.
4. Reboot.

The status is drawn from column 2, row 10. Change `OSD_COL` and `OSD_ROW` at the top of the script to move it.

The text appears 5 seconds after the script starts. It is hidden on the OSD parameter screens and when the OSD is disabled.

If no OSD backend is running the script stops with an error, and scripting then fails the pre-arm checks.

If the script stops while flying, the OSD does not update for about 2 seconds and keeps the last frame, then the normal OSD returns without the status text.

All scripts share one MAVLink receive queue, so do not run this script together with another one that calls `mavlink:receive_chan()`.
