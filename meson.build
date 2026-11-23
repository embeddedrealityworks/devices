project('devices', 'cpp',
  version : '0.1.0',
  default_options : [
    'cpp_std=c++23',
    'cpp_eh=none',
    'cpp_rtti=false',
    ],
  meson_version: '>=1.12',
  license: 'MIT',
  )

groov_sub = subproject('generic-register-operation-optimizer')
groov_dep = groov_sub.get_variable('groov_dep')

inc = include_directories('include')

devices_dep = declare_dependency(
  include_directories: inc,
  )
