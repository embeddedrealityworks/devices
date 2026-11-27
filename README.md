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
- `hal::device::mcp4xxx<Spi, Cs, {bits, channels, vref, gain, buffered}>`
  (`<hal/device/mcp4xxx.hpp>`): the MCP48xx (internal 2.048 V) and MCP49xx
  (VREF pin) SPI DACs, 8/10/12 bits, one or two channels, with an alias per
  part (`mcp4802<Spi, Cs>`, `mcp4922<Spi, Cs, 3300 * mV>`...). A
  `hal::dac_device` like an on-chip DAC (`write_millivolts(0, 1000 * mV, 1 *
  ms)`); each channel a write-only groov register (one 16-bit command word,
  CS around it), `shutdown(channel)`.
- `hal::device::ili9488<Spi, Cs, Dc, Rst, Clock>` (`<hal/device/ili9488.hpp>`):
  480x320 TFT on 4-wire SPI (e.g. DIS03501R), landscape, 18-bit colour.
  No frame buffer: `fill(x, y, w, h, rgb)` and `text(x, y, "...", fg, bg,
  scale)` draw straight to the panel; `init()` resets it (Clock is a
  `hal::monotonic_clock` for the delays).

- `hal::device::lsm303agr<I2c>` (`<hal/device/lsm303agr.hpp>`): accelerometer
  (0x19) and magnetometer (0x1E) on I2C; `init()` checks both WHO_AM_I and
  sets 100 Hz / 10 Hz continuous, `accel()` in mg, `mag()` in 1.5 mgauss
  counts, each a `hal::device::xyz`.
- `hal::device::i3g4250d<Spi, Cs>` (`<hal/device/i3g4250d.hpp>`): gyroscope on
  SPI (mode 3); `init()` checks WHO_AM_I and powers it at 100 Hz, `rate()` in
  8.75 mdps counts.

Register-addressed devices use the groov buses in `detail/groov_bus.hpp`:
`i2c_regs<I2c, Address>` and `st_spi_regs<Spi, Cs>` (address byte with read
and auto-increment bits).

Host tests (`tests/`) check the bytes each driver puts on a mock bus:

    meson setup build && meson test -C build
