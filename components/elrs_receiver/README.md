# ELRS 2.4 GHz receiver + safety pilot

`elrs_link.py` streams stick packets at 50 Hz and runs scripted pilot actions:
- stick takeover
- mode-switch flips (RTL, LAND, HOLD, POSCTL)
- link loss

In SIL the packets reach PX4 as MAVLink MANUAL_CONTROL (`COM_RC_IN_MODE=1`). On hardware the receiver feeds CRSF into the Pixhawk RC port (`COM_RC_IN_MODE=0`).
