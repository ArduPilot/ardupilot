# FSO_Beacon

FSO_Beacon is a cut-down Pixhawk6X build for use with `AP_GenericVehicle`. It
includes the Pixhawk6X hwdef, so see the Pixhawk6X documentation for the
hardware, pinout and UART order.

GPS, compass and AHRS are enabled. RC input, servo outputs, arming, the IOMCU
and most other vehicle features are compiled out.

![FSO_Beacon (placeholder image)](FSO_Beacon.png)

## Building

```bash
./waf configure --board FSO_Beacon
./waf --targets bin/genericvehicle
```
