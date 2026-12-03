# NRF24 predictive request (experimental)

An additional transmit method between the DTU and Hoymiles **HM** inverters (nRF24) that works without a hardware acknowledgement
and usually needs a single transmission per request. Based on OpenDTU **v26.11.11**.

**Status: experimental.** Measured with **one HM300** at one location. HM600/HM800/HM1200/HM1500, several inverters and control
commands (power limit, on/off, restart) are **untested**.

> **Correction (December 2026).** The earlier branch `nrf-predictive` (based on v26.3.30) had a bug: `txStandBy(10)` repeated a
> predicted "single" transmission until 10 ms had passed, so about **6 frames** went out instead of 1. Its frame counts
> (1.33 to 1.5 per request) and success rates of the prediction are wrong. This branch contains the fix and only numbers measured with
> it, or numbers the bug does not affect.

## When this is of interest
Some HM inverters send no hardware acknowledgement, although they answer the requests. The time slot method of v26.11.11 then has
nothing to synchronise on when a request goes out and sends all its 10 transmissions, partly into the time in which the answer starts.

* The HM300 used here never acknowledged. This was checked with a passive receiver, with both values of the NO_ACK flag, so an
  nRF24 clone with an inverted flag is not the explanation here.
* Another HM-300 with the same radio versions was reported to acknowledge (tbnobody/OpenDTU, 2979). What makes the difference is
  not known.
* To see what your inverter does: in the time slot method, set the log level to Verbose and look for `Acknowledge: Yes/No`.

If your inverter acknowledges, the default method is probably the better choice (an expectation, not measured here).

## The three transmit methods
Web interface: *Settings → DTU → NRF24 transmit method*.

| Method | What it does |
|---|---|
| Time slots (default) | the method of OpenDTU v26.11.11 |
| 16-fold burst | 16 transmissions on one channel |
| Predictive (experimental) | see below |

The radio processing runs in its own FreeRTOS task, so that the web server and MQTT do not delay timed transmissions. This is active
with **all three** methods.

## How the predictive method works
* An HM inverter listens on one of the channels 3/23/40/61/75 at a time and steps to the next one about every 5.188 ms.
* **Search:** single frames, staggered in time, until the first answer. The answer tells which frame was heard and so where the grid is.
* **Tracking:** one single transmission in the predicted slot. The slot length of the inverter is fitted from the history
  (measured: about 25 ppm shorter than nominal).
* **Without an answer:** further single transmissions; as the last step (and while the grid is unknown) a **split burst**: 7
  transmissions, listen, and 4 more only if there is still no answer.
* **Poll interval:** starts at 5 s and is lengthened to 30, 60 and at most 120 s while the predictions hit. The configured poll
  interval stays the upper limit.
* **Silent inverter:** after some minutes without any answer the DTU only searches briefly, then pauses for 60 s.

## Measurements
All with the same HM300. Different runs at different times; do not read small differences as significant.

| Run | Transmissions per live data request | Failed requests |
|---|---|---|
| OpenDTU v26.11.11, ESP32-C3, 5 s polling, about 30 min | 12.7 | 0 of 357 |
| split burst alone, ESP32-C3, 5 s polling, 20 min | 10.7 | 0 of 240 |
| predictive, this code, ESP32-C3, 5 to 120 s polling, 3 h | 1.3 | 0 of 199 |

In the 3 h run 162 of the 199 live data requests (81 %) needed exactly one predicted transmission; the grid was never lost and the
split burst was not needed. The request for the system configuration (power limit), which follows directly after the live data, usually
needs two transmissions; the reason is not known yet.

Split burst compared with the 16-fold burst on a classic ESP32 (older base v26.3.30, about 20 min per method): 10.5 instead of 39.9
transmissions per request including resends, 0 of 240 instead of 23 of 274 failed requests, reception per answer packet 93 % instead
of 68 %.

## Limits and open points
* One inverter, one location, a few hours of operation with the corrected code. No all-day comparison.
* **300 s does not work** (with this code): requests after 5 minutes missed the grid. It had moved by several ms, more than the
  remaining error of the slot length explains. Therefore the limit is 120 s.
* **A start can go wrong.** While searching, the DTU can miss the first answer packet and take the second one, which arrives
  after the next search frame, as the answer to that frame. The grid is then placed wrongly. Before the last change of the receive
  timing, 3 of 15 restarts stayed unanswered for about 45 s until the search was repeated.
* **Receive timing (3 December 2026).** The receiver now changes to the later answer channel 1.3 ms later. In tracked operation,
  repeated requests for late answers on the earlier channel went down from 38 of 181 to 2 of 37. In 20 restarts the grid was never
  lost. The cause of the start problem is only reduced, not removed: the first packet was still missed in 5 of 20 searches, and 4
  starts had 1 to 3 unanswered requests. These runs used the development build; 20 further restarts of the `generic_esp32c3` build
  of this branch had no unanswered request, and the first packet was missed in 1 of them.
* Inverter temperatures seen: about 5 to 13 °C.
* The learned slot length is not stored; after a restart it is learned again.
* The 7 transmissions of the split burst fit because this HM300 never answered earlier than 11 ms after the frame it heard. Not
  checked for other models.

## Also in this branch
* WiFi transmit power setting (*Network settings*). Some ESP32-C3 Super Mini boards cannot log in at full power.
* Requests to a sleeping inverter (no light) are counted separately and not as failures.
* MQTT: `<serial>/radio/tx_request_asleep`, and while the predictive method has fitted the slot length
  `<serial>/radio/nrf_slot_ppm` and `<serial>/radio/nrf_fit_minutes`.

## Building
As usual for OpenDTU, for example `pio run -e generic_esp32` or `pio run -e generic_esp32c3`. Back up your configuration before
flashing. The `generic_*` builds need a pin mapping (device profile) for the radio.

Tested hardware: **ESP32-C3**. The `generic_esp32c3` build of this branch was only run for restarts and short stretches of polling;
the longer measurements above used the same code (before the change of the receive timing) with its own build settings. The
classic ESP32 build compiles, but the predictive method of this branch has **not** been run on a classic ESP32. Other targets are
untested.

## Feedback wanted
* Inverter model and firmware version, radio hardware/firmware version, ESP board, nRF24 module
* Does your inverter acknowledge (see above)?
* Radio statistics of the web interface after some hours with the time slot and with the predictive method
* With log level *Info* the line `NRF predict: ... transmissions per request`
* Reboots or anything unusual

Please remove serial numbers from logs before posting them. Stay within the transmit power limits of your country.

## How this was made
Code, measurements and this text were made with the help of an AI assistant (Claude); see the co-author line of the commits.
