find_package(libCRSF REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

add_library(rc_crsf SHARED rc_crsf.cpp)
target_link_libraries(rc_crsf PUBLIC
  hardware_interface::hardware_interface
  realtime_tools::realtime_tools
  ${std_msgs_TARGETS}
)
target_link_libraries(rc_crsf PRIVATE
  crsf::crsf
  Eigen3::Eigen
)
# required by libCRSF
target_compile_features(rc_crsf PRIVATE cxx_std_23)

install(TARGETS rc_crsf
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
)
