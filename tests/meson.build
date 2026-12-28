ut_dep = subproject('ut').get_variable('boostut_dep')

foreach name : ['i3g4250d', 'ili9488', 'lsm303agr', 'mcp4xxx', 'mipi_dcs', 'stored_font', 'ssd1306', 'st7789', 'sh1106', 'hd44780', 'pcf8574', 'pca9685', 'ws2812', 'ft6206', 'w25qxx', 'sd_spi', 'at24cxx', 'bme280', 'mpu6050', 'ds18b20', 'mcp2515', 'nrf24l01', 'sx1276']
  test(name, executable(name + '_test', name + '_test.cpp',
    dependencies: [devices_dep, ut_dep],
    # GCC: stdx::type_map has a lambda base.
    cpp_args: meson.get_compiler('cpp').get_supported_arguments('-Wno-subobject-linkage')))
endforeach
