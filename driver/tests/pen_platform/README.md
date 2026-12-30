# Offline M-Pencil transport and recovery checks

Run `python3 -B tests/check_rework.py --pen` from the source root with
Clang++, AddressSanitizer and UndefinedBehaviorSanitizer. No physical
device, firmware, Apple SDK, input log or network is needed.

* `events.cpp` checks the complete IF1 messages in one successful bulk
  completion. Pass the reported length. The keyboard uses the same wire
  envelope. A battery change, connection or tap is never pen coordinates,
  contact or permission to open a device.
* `lease.cpp` exercises the actual GENI reader with a simulated independent
  SPI20 owner. A failed transfer, an expired IRQ or a clock change fences
  the reader. Neither a new ID nor a FIFO reset proves recovery by itself.
* `recovery.cpp` runs the FIFO, pressure decoder and pen pipeline together.
  The fake owner supplies synthetic proximity, contact and clock evidence.
  The IF1 and SPI epochs differ. A matching disconnect retires the stroke
  even when followed immediately by a reconnect in the same transfer.
  Pending lifts must finish before another stream can submit a read.

The two fixture headers and the fake owner live under tests. This does
not select IF1, claim SPI20, register a pen or change the running board.
The verified master is SPI6. A live implementation still requires an
independent QUP2 SE4 resource owner with shared clock coordination, verified
cascade and IRQ recovery, reliable pressure configuration, calibrated
geometry, a common timestamp domain and independent tip evidence.

References include the [sensor layout](https://github.com/awarson2233/EGoTouchRev/blob/6365e327f2aea50024e8ba96d5cb810ca39e21ad/docs/linux_port_status.md),
[MCU packet format](https://github.com/awarson2233/EGoTouchRev/blob/6365e327f2aea50024e8ba96d5cb810ca39e21ad/EGoTouchService/Device/penevt/BTMCU_PROTOCOL.md)
and [Android event handling](https://github.com/gaokun3-dev/android_device_huawei_gaokun3/blob/75eccbcf3bae3013076704e7721ecf9c5d740d5b/stylus/gk3pend.c).
