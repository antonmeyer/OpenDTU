# NRF24 predictive request (experimental)

Fewer transmissions between the DTU and Hoymiles **HM** inverters (nRF24). Based on OpenDTU v26.3.30.

**Status: experimental.** Measured with a single HM300 at one location. HM600/HM800/HM1200/HM1500, several inverters and control commands
(power limit, on/off, restart) are **untested**.

## What it does
- An HM inverter listens on one of the channels 3/23/40/61/75 at a time and steps to the next one every ~5.19 ms.
- The DTU finds the phase of this grid from the answers, tracks it and then usually sends **one single transmission** at the right time.
- Without an answer it retries with single transmissions; as a last step (and while the grid is unknown) it uses a **split burst**:
  7 transmissions, listen, and 4 more only if there is still no answer.
- The radio processing runs in its own FreeRTOS task, so that the web server and MQTT do not delay timed transmissions.

## Switching it on
Web interface: *Settings → DTU → NRF24 predictive request*. It is **off by default**; off means the usual 16 transmissions per request.
Note that the separate radio task is active in both cases (build flag `HOY_RADIO_TASK` in `platformio.ini`); it also runs the CMT2300A
(HMS/HMT) radio, whose behaviour is otherwise unchanged.

## Building
As usual for OpenDTU, for example `pio run -e generic_esp32` (build the web app first if you change it). Back up your configuration
before flashing. Tested hardware: classic ESP32 and ESP32-C3. Other targets only compile.

## Feedback wanted
- Inverter model, ESP board, nRF24 module (with or without PA), transmit power level, rough distance
- Radio statistics of the web interface after some hours **with** and **without** the switch
- With log level *Info*, the line `NRF predict: ... transmissions per request`
- Reboots or anything unusual

Please remove serial numbers from logs before posting them.

## Hints
- Prediction needs a decent radio link. On a weak link it falls back to more transmissions.
- More transmit power is not always better: on one ESP32-C3 setup level 2 worked much better than level 3. Antenna position mattered a lot.
- Stay within the transmit power limits of your country.
