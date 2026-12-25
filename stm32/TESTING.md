# Receiver bench tests

These checks are pending. Keep the wheels off the ground and test UART4 independently of the radio link. See [wiring and build notes](README.txt).

- [ ] Check that both motors remain stopped on startup.
- [ ] Send `F`, `B`, `L` and `R` separately. Check each direction and send `S` between trials.
- [ ] Repeat `F` every 100 ms, then stop transmitting. Verify that the receiver stops the motors after its 500 ms timeout.
- [ ] After matching the Bluetooth protocols, repeat the tests wirelessly and verify that a neutral hand position stops the car.
