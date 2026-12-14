# soar_lib is a static library, so packages that link soar_ros also link its
# private dependencies. Built with -DONNXRUNTIME=ON (the embedding linker of
# `explain question`), that includes the imported target
# onnxruntime::onnxruntime, which the kernel's CMake defines only inside
# soar_ros's own build. Define it from the library soar_ros installs.
if(NOT TARGET onnxruntime::onnxruntime)
  get_filename_component(_soar_ros_onnxruntime
    "${soar_ros_DIR}/../../../lib/libonnxruntime.so.1" ABSOLUTE)
  if(EXISTS "${_soar_ros_onnxruntime}")
    add_library(onnxruntime::onnxruntime SHARED IMPORTED)
    set_target_properties(onnxruntime::onnxruntime PROPERTIES
      IMPORTED_LOCATION "${_soar_ros_onnxruntime}"
      IMPORTED_SONAME "libonnxruntime.so.1")
  endif()
  unset(_soar_ros_onnxruntime)
endif()
