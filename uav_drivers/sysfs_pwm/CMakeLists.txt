find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBPWM REQUIRED IMPORTED_TARGET libpwm)

add_library(pwm_sysfs SHARED pwm_sysfs.cpp)
target_link_libraries(pwm_sysfs PUBLIC
  hardware_interface::hardware_interface
)
target_link_libraries(pwm_sysfs PRIVATE
  PkgConfig::LIBPWM
)
target_compile_features(pwm_sysfs PUBLIC cxx_std_20)

install(TARGETS pwm_sysfs
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
)
