# Fly Buffer Firmware

This is the PlatformIO firmware project for the Fly Buffer/LLL Buffer module. It monitors filament buffer position, drives a BMG feeder, reports runout and blockage states, and communicates with a TMC2225 stepper driver.

Chinese documentation is available in [README.md](README.md). Version history is maintained in [CHANGELOG.md](CHANGELOG.md).

## Features

- Reads three optical buffer sensors:
  - `HALL3`: forward position, feeds filament forward.
  - `HALL2`: stop position, stops the motor immediately.
  - `HALL1`: back position, retracts filament.
- Supports the onboard filament switch and optional MDM runout/blockage module.
- Provides runout output, blockage output, status LED, and start LED.
- Drives the motor using STEP/DIR timer pulses. Speed is configured in `mm/s`.
- Uses BMG gear geometry for step-per-mm calculation.
- Uses a TMC2225 driver through the TMC2208-compatible UART register model.
- Supports serial commands for speed, acceleration, current, blockage detection, timeout, and output polarity.
- Uses a hardware watchdog to improve reliability.

## Hardware Signals

| Function | Pin | Description |
| --- | --- | --- |
| Optical sensor 1 | `HALL3 / PB4` | Forward position |
| Optical sensor 2 | `HALL2 / PB3` | Stop position |
| Optical sensor 3 | `HALL1 / PB2` | Back position |
| Filament switch | `ENDSTOP_3 / PB7` | Filament present/runout detection |
| Motor enable | `EN_PIN / PA6` | TMC enable |
| Motor direction | `DIR_PIN / PA7` | STEP/DIR direction |
| Motor step | `STEP_PIN / PC13` | Timer pulse output |
| TMC UART | `UART / PB1` | TMC2225 UART communication |
| Runout output | `DUANLIAO / PB15` | Configurable active level |
| Fault output | `FAULT_PIN / PB14` | Active low, for printer/RRF fault detection |
| Status LED | `ERR_LED / PA15` | Status/fault indication |
| Filament LED | `START_LED / PA8` | Filament/mode indication |

## Operating Modes

The firmware provides TPU1, TPU2, and non-TPU modes. Short-pressing both buttons cycles `TPU1 → TPU2 → non-TPU → TPU1`; the change takes effect after both buttons are released. The selected mode is stored in EEPROM and survives power cycles. New devices and the first upgrade from older firmware default to non-TPU mode.

| Item | TPU1 | TPU2 | Non-TPU |
| --- | --- | --- | --- |
| Stop wait after `HALL3` forward position is released | `250ms` | `10ms` | No TPU-specific wait; continues using normal buffer-position logic |
| Run speed | Half the `speed` setting | Half the `speed` setting | The `speed` setting |
| Run current | Fixed `400mA RMS`, unaffected by the `I` command | Fixed `400mA RMS`, unaffected by the `I` command | Uses `I_CURRENT`, default `500mA RMS`, configurable with the `I` command |
| High-speed boost | Always disabled | Always disabled | Available only when fast mode is enabled; after more than `100mm` of continuous movement, target speed becomes `100mm/s` and current becomes `1.2x I_CURRENT`, capped at `3000mA` |
| When filament is absent | Runout output and indication still work; the motor continues using the three buffer-position sensors | Same as TPU1 | The motor stops after runout is confirmed |
| After the motor stops | Driver remains enabled with about `30mA RMS` standstill current and is disabled after `30s` | Same as TPU1 | Driver is disabled immediately with no standstill current |
| Filament LED with filament present | Blinks out of phase with the `PA15` status LED; one flash per cycle | Flashes twice during each `PA15` off interval | Stays solid on |
| Filament LED without filament | On and off together with the `PA15` status LED; one flash per cycle | Flashes twice during each `PA15` on interval | Off |

TPU1 and TPU2 share all other TPU behavior. In TPU mode the filament LED keeps blinking whether filament is present or absent; out-of-phase illumination indicates filament is present, while lighting together with the status LED indicates it is absent. TPU1 keeps its one-flash-per-cycle pattern and TPU2 keeps its two-flashes-per-cycle pattern. Fast mode is an independent setting and only affects non-TPU mode. Its setting can still be stored while TPU1 or TPU2 is selected, but high-speed boost has no effect.

## Behavior

- In automatic control, the stop position has the highest priority. When detected, it disables STEP pulses immediately before the main loop completes current/mode/enable recovery; a single-button long-press manual command or an asserted external IO signal has priority over the stop position.
- The non-TPU speed is set with the `speed` command in `mm/s`. Default: `30mm/s`. TPU1 and TPU2 run at half this value, `15mm/s` by default.
- Acceleration is set with the `accel` command in `mm/s^2`. Default: `250mm/s^2`.
- Direction is controlled by buffer sensors, buttons, or external forward/back signals.
- `speed` is a shared base speed and `accel` has the same meaning in all modes. Mode selection also changes the actual run speed, current, stopping behavior, runout behavior, and high-speed boost. When switching modes during motion, the actual speed transitions using `accel`.
- TPU standstill current is set with `IHOLD=0`, which selects `1/32` of full scale. Firmware explicitly sets `PWMCONF.freewheel=0`, so current regulation remains active rather than freewheeling or passive braking.
- Boost raises current and selects high-speed mode. On exit it ramps back to normal speed using `accel`, then restores normal current and silent mode.
- Boost is disabled when there is no filament.
- The firmware uses 16 microsteps everywhere to reduce STEP interrupt load and improve stability at `100mm/s`.

## Button Controls

- Single-click either button to clear the pause/error state and resume automatic operation.
- Double-click either button to pause automatic operation and stop the motor.
- Hold the back button for manual retraction, or hold the forward button for manual feeding. A single-button long press has the highest priority and ignores all three buffer sensors, including the HALL2 stop position, until the button is released. External forward/back signals use the same sensor override while asserted and stop when released.
- Short-press both buttons: cycle through TPU1, TPU2, and non-TPU modes and save the selection to EEPROM. Both buttons must be released before another switch is accepted.
- Hold both buttons together for `2s`: toggle boost mode. It is off by default, is saved to EEPROM, and survives power cycles. Enabling gives five status-LED flashes; disabling gives `2s` solid on followed by `500ms` off.
- Boost mode only enables high-speed compensation in non-TPU mode; TPU modes always keep high-speed compensation disabled.

## Filament Runout

- If the device powers on with no filament, runout is reported immediately.
- The 10-second delay is only used after filament was present and then becomes absent.
- During the 10-second delay, the buffer continues working; only the runout output and indication are delayed.
- After runout is confirmed, TPU mode continues controlling the motor from the three buffer-position sensors; non-TPU mode stops the motor.
- If filament is reloaded during the delay, the delay is cancelled and normal operation resumes.
- If filament is removed again during the delay, the timer starts again.

## Timeout Recovery

- If forward feeding exceeds the configured `timeout`, the firmware enters timeout error and stops.
- A single click, manual button control, a dual-button filament-mode switch, or any filament-state change (reload/removal) clears a timeout error and resumes operation.
- The same recovery actions also clear pause mode; double-clicking either individual button still explicitly enters pause mode.
- Other manually triggered errors are not cleared as timeout errors.

## Fault Output

`FAULT_PIN / PB14` is the aggregate fault output and is **active low**:

- It stays high during normal operation.
- It goes low for a forward timeout, a persistent TMC communication/configuration/driver fault, or a detected blockage.
- It returns high after the timeout is cleared or the TMC status recovers; the current blockage state lasts about `3s`.
- Manual pause and runout are not included on this pin. Runout remains available on `DUANLIAO / PB15`.

The printer can configure `PB14` as an active-low input and use its falling edge to trigger an RRF macro for pausing or notification.

## Status LED

All `ERR_LED / PA15` indications are listed below:

| Indication | Timing | Repeats | Meaning |
| --- | --- | --- | --- |
| Triple fast flash and pause | Each on/off interval is `80ms`, followed by `700ms` off | Yes | Repeated TMC communication, configuration, or driver-status fault |
| Continuous fast flash | Toggles every `50ms` | Yes | Filament blockage detected |
| Continuous ultra-fast flash | Toggles every `25ms` | Yes | Forward motion exceeded `timeout` |
| Solid on | Continuously on | Yes | Paused by double-clicking a button |
| Double flash | `100ms` on, `100ms` off, `100ms` on, then `600ms` off | Yes | Normal operation with an MDM module connected |
| Slow blink | `500ms` on and `500ms` off | Yes | Normal operation without an MDM module |

Boost-mode changes use a one-shot indication with priority over the repeating status patterns. The normal status indication resumes afterward. Serial output reports `fast mode: enabled/disabled`, and `info` shows the current setting.

When multiple states are active, the display priority is: TMC fault → blockage → forward timeout → pause → MDM connected → normal without MDM.

`START_LED / PA8` is the filament LED. TPU1 and TPU2 keep blinking regardless of filament presence. TPU1 flashes once per cycle: it blinks out of phase with `PA15` when filament is present and lights together with the status LED when filament is absent. TPU2 flashes twice per cycle during the status-LED off interval when filament is present, and during the on interval when filament is absent. Non-TPU mode stays solid on with filament present and turns off after runout is confirmed.

### Confirming the Selected Mode

- Short-pressing both buttons cycles through `TPU1 → TPU2 → non-TPU`, and the serial output reports `material mode: TPU1/TPU2/non-TPU`.
- Use the `material_mode=` field from the `info` command for reliable identification; filament-LED patterns can be affected while the status LED is showing a fault.

## Default Parameters

All configurable parameters below are stored in EEPROM and survive power cycles:

| Parameter | Default | Unit/meaning | How to change |
| --- | ---: | --- | --- |
| Filament mode | Non-TPU | TPU1, TPU2, or non-TPU mode | Short-press both buttons |
| Boost mode | Off | Enables high-speed compensation in non-TPU mode; survives power cycles | Hold both buttons for `2s` |
| Forward timeout `timeout` | `60000` | `ms`; enters timeout error after `60s` of continuous forward motion | `timeout <value>` |
| Base speed `speed` | `30` | `mm/s`; used directly in non-TPU mode and halved in TPU modes | `speed <value>` |
| Acceleration/deceleration `accel` | `250` | `mm/s²` | `accel <value>` |
| Non-TPU run current `I_CURRENT` | `500` | `mA RMS`; command range `100–3000mA` | `I <value>` |
| Host extrusion conversion `steps` | `916` | `pulse/mm`; range `1–51200` | `steps <value>` |
| MDM encoder length `encoder_length` | `1.73` | `mm/pulse` | `encoder <value>` |
| Blockage error scale `allow_error_scale` | `2` | Default allowed error: `1.73 × 2 = 3.46mm` | `scale <value>` |
| Runout active level | `0` | `DUANLIAO` active low | `out <0/1>` |

The main fixed parameters are:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| Runout confirmation delay | `10s` | After filament has previously been present, runout is confirmed after this continuous no-filament interval |
| Boost trigger distance | `100mm` | Available only in non-TPU mode |
| Boost target speed | `100mm/s` | Used when normal speed is lower |
| Boost current multiplier | `1.2` | `120%` of run current, capped in code at `3000mA` |
| TPU run current | `400mA RMS` | Fixed in TPU mode and unaffected by the `I` command |
| TPU standstill current | `IHOLD=0` | `1/32` of full scale, about `30mA RMS` with default configuration |
| TPU stopped disable delay | `30s` | Standstill holding current remains active during this interval |
| Non-TPU stopped disable delay | `0s` | Driver is disabled immediately after stopping |
| Motor microsteps | `16` | Shared by normal and boosted motion |
| BMG gear ratio | `3:1` | Used for motor STEP conversion |
| BMG drive circumference | `22.93mm` | Used for motor STEP conversion |
| Watchdog timeout | About `4s` | A stalled main loop normally resets in about `4–5s` |

## Serial Commands

Commands end with a newline.

| Command | Description |
| --- | --- |
| `info` | Show main parameters |
| `version` | Show firmware version |
| `speed` | Show speed |
| `speed <value>` | Set the base speed in `mm/s`; TPU modes run at half this value |
| `accel` | Show acceleration |
| `accel <value>` | Set acceleration in `mm/s^2` |
| `I` | Show TMC current |
| `I <value>` | Set non-TPU run current, range `100-3000mA` |
| `timeout <value>` | Set forward timeout in `ms` |
| `rt` | Show forward timeout |
| `steps <value>` | Set host pulse conversion parameter |
| `encoder <value>` | Set MDM filament length per pulse |
| `scale <value>` | Set blockage detection error scale |
| `out <0/1>` | Set runout output active level |
| `clear` | Clear blockage detection counters |
| `flyboot` | Enter bootloader |

## Build

1. Install VS Code.
2. Install the PlatformIO IDE extension.
3. Open this project directory.
4. Run PlatformIO Build, or run:

```bash
pio run
```

The active project environment is `fly_f072cb`.
