# To do

## Install the `web-server-library` branch
Written and unit-tested 2026-12-31, not yet tried on the heater. `master` stays as it is until this passes.

**What it changes**
- A newer web server library. The old one can hang under a burst of requests, and the watchdog then restarts the board. It hung the battery box heater. It has not been seen here: no unexpected restarts or web server hangs from 2026-12-18 to 2026-12-31
- Web restarts and updates close the gas first, then restart from the main loop
- If it restarts while hot, the fans come back on at once (not after a power loss)
- The encoder is read by interrupt, because quick clicks were missed while the screen redrew

**Before**
- [ ] On the current firmware, turn the knob slowly, one click per second. Missed or backward clicks mean the knob is dirty or worn, whatever the firmware does. If only quick clicks are missed, it's the code
- [ ] Be at the heater with a laptop and USB cable. It has no automatic return to the old firmware
- [ ] Write down the setpoints, mode and cycle times
- [ ] Check `sketch_size` at `/cgi-bin/sysinfo`, since there is no version number: 985632 is the current `master` (`c53b89e`), and 996672 is this branch as built on 2026-12-31 (saved as `backup/firmware-web-server-library.bin`). Another build can differ
- [ ] Set Full Off, wait for the fans to stop, and shut the gas valve by hand

**Install** `firmware.bin` from the Settings page, or with `pio run -t upload`. The web pages didn't change, so nothing else needs uploading.

**With the gas shut off**
- [ ] It joins WiFi, and the setpoints, mode and cycle times are unchanged
- [ ] Knob: slow and quick turns both ways, the first click after changing direction, and the push button. Don't turn it while the heater starts, because that's when the code learns how it rests
- [ ] Every web page button, and a bad request such as `/cgi-bin/setMode` with no mode (400, and the mode doesn't change)
- [ ] Heat On with the setpoint above the room: the gas and exhaust relays switch on, and the blower about 5 seconds later. After about 2 minutes it reports that the exhaust didn't warm up, which is right with no gas
- [ ] During those 2 minutes, restart it from the Settings page. The page gets its reply, the gas relay goes off, and both fans come back on at once and stay on while it starts
- [ ] Several pages open at once for a minute, without a restart

**With the gas back on**
- [ ] A full heating cycle and a normal stop
- [ ] Restart from the Settings page while it's heating. The fans come straight back on, and the gas waits out its rest time
- [ ] Leave it a few days, then check Zabbix for restarts, offline alerts and free memory (about 190 KB free before this change)
- [ ] Merge the branch into `master`

**If it goes wrong:** shut the gas valve, then upload `backup/firmware-master-c53b89e.bin` from the Settings page. `backup/` is only on the owner's desktop, because those files hold the password. If the page doesn't work, use USB. This keeps the settings:
```
python ~/.platformio/packages/tool-esptoolpy/esptool.py --chip esp32 --port COMx write_flash \
  0xe000 ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin \
  0x10000 backup/firmware-master-c53b89e.bin
```

## Ideas, not decided
- [ ] Ask for the password to change the mode, restart, change WiFi or erase the web pages. Now anyone on the home network can, and only firmware uploads ask
- [ ] A version number on the Settings page
- [ ] Go back to the old firmware by itself when an update fails, as the trailer boards do
- [ ] Stop printing the WiFi password on the USB console
