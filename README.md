# devices
Chips on I2C and SPI, written against the `hal` bus interfaces
(`hal::i2c_driver`, `hal::spi_driver`), with their registers as groov groups whose
bus is a transfer on that interface.

Displays, LEDs, touch, sensors, DACs, storage, radios and CAN: the full list is
in [docs/devices.adoc](docs/devices.adoc).

## Documentation

The manual is AsciiDoc in `docs/`. `ninja -C build docs/manual docs/reference`
renders it (Asciidoctor) and the API reference from the headers' comments
(Doxygen 1.18 or newer) to `build/docs/`.

## Tests

Host tests (`tests/`) check the bytes each driver puts on a mock bus:

    meson setup build && meson test -C build
