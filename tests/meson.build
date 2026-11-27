ut_dep = subproject('ut').get_variable('boostut_dep')

foreach name : ['i3g4250d', 'ili9488', 'lsm303agr', 'mcp4822', 'ssd1306']
  test(name, executable(name + '_test', name + '_test.cpp',
    dependencies: [devices_dep, ut_dep],
    # GCC: stdx::type_map has a lambda base.
    cpp_args: meson.get_compiler('cpp').get_supported_arguments('-Wno-subobject-linkage')))
endforeach
