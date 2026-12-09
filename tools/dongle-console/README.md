# dongle console

A single static page that talks to the dongle's shell over Web Serial, so the
edge-motion, scroll and acceleration settings can be changed while the pad is
in use.

No build step, no dependencies, no backend: `index.html` is the whole app.

## Run it

Web Serial needs a secure context and a Chromium browser (Chrome or Edge).
Serve the folder over localhost and open it:

```
python -m http.server 8765 --directory tools/dongle-console
```

or, with Node:

```
npx --yes http-server tools/dongle-console -p 8765 -c-1
```

then open <http://localhost:8765>, press **Connect** and pick the dongle's COM
port (`XIAO` / `COM8` on this machine). Firefox and Safari do not implement
Web Serial.

## What it does

- **Edge motion** - on/off, the four border margins, speed floor/ceiling, ramp,
  inherited-vs-ramp, and the from-inside/always rule.
- **Accel** - the RawAccel-style curve: sensitivity, sync speed, motivity,
  gamma, smooth, output cap, and the speed-averaging window. Every change is a
  live shell command; nothing is written to flash, so a reboot restores the
  devicetree defaults.
- **Gain curve** - the same table the firmware builds, plotted against mm/s,
  with the live speed/gain point moving as you move a finger.
- **Scroll** - the wheel scale (counts per tick, per axis).
- **Presets** - named command sets in `localStorage`, exportable as JSON.
  `reapply on connect` pushes the current panel values again after a reconnect,
  which is how to survive a dongle reboot.
- **UF2 mode** - reboots the dongle into the bootloader, then tells you to drop
  the `.uf2` on the `XIAO-SENSE` drive.

The port is exclusive: close the app (or press Disconnect) before flashing with
another tool.
