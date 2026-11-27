# devices
Chips on I2C and SPI, written against the `hal` bus interfaces
(`hal::i2c_bus`, `hal::spi_bus`), with their registers as groov groups whose
bus is a transfer on that interface.

- `hal::device::ssd1306<I2c, Address = 0x3C>` (`<hal/device/ssd1306.hpp>`):
  128x64 OLED controller. Its commands are a groov group on a command bus (the
  register address is the opcode; flag commands OR their value into it), so
  settings are groov writes: `oled::write("invert.on"_f = true)`. `init()`
  runs the power-on sequence, `show(frame)` sends a frame buffer, drawn with
  `set(x, y)` and `text(x, y, "...")` (`<hal/device/font5x7.hpp>`, ASCII
  0x20 to 0x7E). On a bus with interrupts (`hal::irq_i2c_bus`),
  `async_show(frame)` is a sender that sends the frame from the bus ISRs.
- `hal::device::mcp4822<Spi, Cs, {gain}>` (`<hal/device/mcp4822.hpp>`): dual
  12-bit SPI DAC, a `hal::dac_device` like an on-chip DAC
  (`write_millivolts(0, 1000 * mV, 1 * ms)`); each channel a write-only groov
  register (one 16-bit command word, CS around it), `shutdown(channel)`.

Host tests (`tests/`) check the bytes each groov write puts on a mock bus:

    meson setup build && meson test -C build
