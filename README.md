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
  `hal::monotonic_clock` for the delays). A `hal::pixel_display` of
  `hal::rgb888`.
- `hal::device::st7789<Spi, Cs, Dc, Rst, Clock, W = 240, H = 320, XOff, YOff>`
  (`<hal/device/st7789.hpp>`): the 240x320 and 240x240 IPS TFTs, RGB565, a
  `hal::pixel_display`. Both TFTs share the MIPI DCS part
  (`detail/mipi_dcs.hpp`): window, `fill`, `blit`, `text`, clipping.
- `hal::device::sh1106<I2c, Address = 0x3C>` (`<hal/device/sh1106.hpp>`): the
  1.3 inch 128x64 OLEDs; the SSD1306's commands and frame, sent page by page
  at the SH1106's 2-column offset. Both OLEDs are also `hal::pixel_display`s
  of `hal::mono`: `fill`/`blit` draw into a canvas that `flush(t)` sends.
- `hal::device::hd44780<I2c, Clock, Address = 0x27, Columns = 16, Rows = 2>`
  (`<hal/device/hd44780.hpp>`): character LCDs behind a PCF8574 backpack,
  4-bit mode, a `hal::text_display`.
- `hal::device::pca9685<I2c, Clock, Frequency, Address = 0x40>`
  (`<hal/device/pca9685.hpp>`): 16-channel 12-bit PWM; `duty(channel,
  permille, t)`, with full-on and full-off at 1000 and 0.
- `hal::device::ws2812<Spi, N>` (`<hal/device/ws2812.hpp>`): WS2812B/SK6812
  LEDs on MOSI at about 3.2 MHz, four SPI bits a data bit, a
  `hal::led_strip`; use an SPI with a DMA write.
- `hal::device::ft6206<I2c, Address = 0x38>` (`<hal/device/ft6206.hpp>`):
  capacitive touch, a `hal::touch_panel` (the first point).
- `hal::device::w25qxx<Spi, Cs, Clock, Kb>` (`<hal/device/w25qxx.hpp>`):
  SPI NOR flash up to 16 MB, a `hal::flash_memory` (4 KB sectors, programs
  split at 256-byte pages); a firmware-update stage or settings store.
- `hal::device::sd_spi<Spi, Cs, Clock>` (`<hal/device/sd_spi.hpp>`): SD
  card in SPI mode (SDSC v1/v2, SDHC/SDXC), a `hal::block_device` for
  fatfs; init with the bus at 100-400 kHz.
- `hal::device::at24cxx<I2c, Clock, Bytes, Page, Address = 0x50>`
  (`<hal/device/at24cxx.hpp>`): I2C EEPROM, 24C01 to 24CM02, a
  `hal::flash_memory` (erase writes 0xFF over a page; ACK polling after
  each page write); a settings store or a small stage.

- `hal::device::bme280<I2c, Address = 0x76>` (`<hal/device/bme280.hpp>`):
  temperature, pressure and humidity (the sensor.hpp concepts) through
  Bosch's integer compensation; normal mode, a sample every 125 ms.

- `hal::device::mpu6050<I2c, Address = 0x68>` (`<hal/device/mpu6050.hpp>`):
  acceleration (+-2 g), angular rate (+-250 °/s) and die temperature.

- `hal::device::ds18b20<Bus, Clock>` (`<hal/device/ds18b20.hpp>`): a
  temperature_sensor alone on a `hal::onewire_bus`, VDD-powered; checks the
  scratchpad CRC.

- `hal::device::mcp2515<Spi, Cs, Clock, Osc, can_config>`
  (`<hal/device/mcp2515.hpp>`): CAN controller, a `hal::can_bus`; bit
  timing from the crystal at compile time, every frame received, polled.

- `hal::device::nrf24l01<Spi, Cs, Ce, Clock>` (`<hal/device/nrf24l01.hpp>`):
  2.4 GHz radio, a `hal::packet_radio`; 32-byte payloads with a length byte
  (31 bytes a packet), no auto-ack.

- `hal::device::sx1276<Spi, Cs, Clock, Sf = 7, BwKhz = 125>`
  (`<hal/device/sx1276.hpp>`): LoRa radio on PA_BOOST, a
  `hal::packet_radio`; explicit header, CR 4/5, payload CRC.

- `hal::device::lsm303agr<I2c>` (`<hal/device/lsm303agr.hpp>`): accelerometer
  (0x19) and magnetometer (0x1E) on I2C; `init()` checks both WHO_AM_I and
  sets 100 Hz / 10 Hz continuous, `accel()` in mg, `mag()` in 1.5 mgauss
  counts, each a `hal::device::xyz`; `acceleration(t)` (mm/s²) and
  `magnetic_field(t)` (nT) make it a `hal::accelerometer` and
  `hal::magnetometer`.
- `hal::device::i3g4250d<Spi, Cs>` (`<hal/device/i3g4250d.hpp>`): gyroscope on
  SPI (mode 3); `init()` checks WHO_AM_I and powers it at 100 Hz, `rate()` in
  8.75 mdps counts; `angular_rate(t)` in m°/s makes it a `hal::gyroscope`.

Register-addressed devices use the groov buses in `detail/groov_bus.hpp`:
`i2c_regs<I2c, Address>` and `st_spi_regs<Spi, Cs>` (address byte with read
and auto-increment bits).

Host tests (`tests/`) check the bytes each driver puts on a mock bus:

    meson setup build && meson test -C build
