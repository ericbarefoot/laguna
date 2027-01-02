# Rig checks

Nobody has confirmed these on the hardware for this manual. Until someone does, assume the
worse answer. When you have checked one, correct the page that it belongs to.

!!! danger "Do these with two people"
    One works at the keyboard and one stands at the physical e-stop. Use small moves, low
    flow and a clear gantry path.

## Safety

- [ ] Where is the physical e-stop, and which of the gantry, pump, valves and weir does it
      cut?
- [ ] What do the pump, the weir and a moving gantry do when the Python process is killed,
      or the network cable is pulled?
- [ ] Does the controller refuse a `move_to()` beyond a soft limit? laguna does not check
      it. Try it at low speed with a temporary limit well inside the real travel.
- [ ] Do the Y and Z brakes hold the load after an e-stop, with the motors off?

## Pump and valves

From [#128](https://github.com/ericbarefoot/laguna/issues/128):

- [ ] The drive reports the status text `motor on` while it runs. laguna depends on it.
- [ ] Pause and resume with the pump running: it stops, then restarts.
- [ ] Pause and resume with the pump off: it stays off.
- [ ] A schedule row with 0 L/min stops the pump.
- [ ] A pause in the middle of a schedule row leaves the pump off.
- [ ] After an e-stop and a resume, the pump stays off.
- [ ] The pump calibration matches a measured flow at low, middle and high speed.

## Gantry

- [ ] Which way Z moves when it homes. The code sends it in the negative direction, which
      is down. Do this before anyone homes over the bed.
- [ ] The real travel of each axis
      ([#63](https://github.com/ericbarefoot/laguna/issues/63)).
- [ ] Whether the position survives a power cycle, and whether `restore_last_position()`
      gives the right one ([#27](https://github.com/ericbarefoot/laguna/issues/27)).
- [ ] Homing finds all three switches from the far end of each axis.

## Scanner

- [ ] The sign of the scanner mounting
      ([#26](https://github.com/ericbarefoot/laguna/issues/26)). Scan something asymmetric
      and compare it with the real object.
- [ ] `lab.place()` puts each instrument over the same physical mark.
- [ ] `lab.acquire_scan()` along Z: how far does the gantry really go? See
      [Rangefinders](scanning.md#rangefinders).

## Weir

- [ ] How long homing takes, and whether it reports a timeout early
      ([#13](https://github.com/ericbarefoot/laguna/issues/13)).
