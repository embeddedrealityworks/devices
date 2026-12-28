project('devices', 'cpp',
  version : '0.1.0',
  default_options : [
    'cpp_std=c++23',
    'cpp_eh=none',
    'cpp_rtti=false',
    'warning_level=3',
    ],
  meson_version: '>=1.12',
  license: 'MIT',
  )

# hal: the bus and device interfaces, and async.
hal_dep = subproject('hal').get_variable('hal_dep')
fonts_dep = subproject('fonts').get_variable('fonts_dep')
groov_dep = subproject('generic-register-operation-optimizer').get_variable('groov_dep')

devices_dep = declare_dependency(
  include_directories: include_directories('include'),
  dependencies: [hal_dep, groov_dep, fonts_dep],
  )

if not meson.is_subproject()
  if get_option('tests') and not meson.is_cross_build()
    subdir('tests')
  endif
  if get_option('docs')
    subdir('docs')
  endif
endif
