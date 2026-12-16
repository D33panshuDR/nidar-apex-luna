cmake_minimum_required(VERSION 3.10)
project(nidar_edge CXX)

# Scout drone edge pipeline (uav/edge). Built ON the Jetson: `make -C uav/edge build`.
# ONNX Runtime GPU backend (dev PC only): pass -DORT_GPU_LIB=/path/libonnxruntime.so.N and put the SDK headers in third_party/onnxruntime/include.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

set(ORT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/onnxruntime")

# --- TensorRT backend: Jetson-specific (JetPack's bundled TensorRT/CUDA,
# too old for modern onnxruntime). Only built where TensorRT is actually
# installed -- e.g. never on the x86_64 dev workstation unless it also has
# a TensorRT install. Finds CUDA manually (find_package(CUDAToolkit) needs
# CMake 3.17+, unavailable on JetPack's 3.10.2). ---
find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  PATHS /usr/include/aarch64-linux-gnu /usr/include/x86_64-linux-gnu /usr/include)
find_library(TENSORRT_NVINFER_LIB nvinfer
  PATHS /usr/lib/aarch64-linux-gnu /usr/lib/x86_64-linux-gnu /usr/lib)
find_path(CUDA_INCLUDE_DIR cuda_runtime_api.h
  PATHS /usr/local/cuda/include /usr/local/cuda-10.2/include)
find_library(CUDA_CUDART_LIB cudart
  PATHS /usr/local/cuda/lib64 /usr/local/cuda-10.2/lib64
        /usr/local/cuda/targets/aarch64-linux/lib
        /usr/local/cuda/targets/x86_64-linux/lib)


# =====================================================================
# nidar_pipeline: pipelined GPU pipeline + geotagging (src/pipeline/).
# Needs nvcc. Backends: TensorRT (Jetson) and/or ONNX Runtime GPU (dev PC,
# the onnxruntime-gpu library from the project venv). MAVROS input when
# catkin/roscpp is found. CMake 3.10 compatible (no check_language, no
# CUDA_ARCHITECTURES).
# =====================================================================
find_package(Threads REQUIRED)
if(POLICY CMP0104)
  cmake_policy(SET CMP0104 OLD)  # arch flags are set by hand below (CMake 3.10 has no CUDA_ARCHITECTURES)
endif()

add_executable(test_pose_buffer tests/test_pose_buffer.cpp)
target_link_libraries(test_pose_buffer PRIVATE Threads::Threads)

# Direct MAVLink reader (no ROS): usable on any host, tested against pymavlink frames.
add_library(nidar_mavlink STATIC src/pipeline/mavlink_source.cpp)
target_link_libraries(nidar_mavlink PUBLIC Threads::Threads)
add_executable(test_mavlink tests/test_mavlink.cpp)
target_link_libraries(test_mavlink PRIVATE nidar_mavlink)
add_executable(mavlink_probe src/pipeline/mavlink_probe.cpp)
target_link_libraries(mavlink_probe PRIVATE nidar_mavlink)

find_program(NVCC_EXE nvcc PATHS /usr/local/cuda/bin /usr/local/cuda-10.2/bin /usr/local/cuda-12.4/bin)
if(NVCC_EXE)
  set(CMAKE_CUDA_COMPILER ${NVCC_EXE})
  enable_language(CUDA)
  set(CMAKE_CUDA_STANDARD 14)  # CUDA 10.2 (JetPack 4.6) supports C++14 at most
  if(CMAKE_SYSTEM_PROCESSOR STREQUAL "aarch64")
    set(NIDAR_CUDA_ARCH "-gencode arch=compute_53,code=sm_53")  # Jetson Nano (Maxwell)
    if(CMAKE_CUDA_COMPILER_VERSION VERSION_GREATER_EQUAL 11.4)
      set(NIDAR_CUDA_ARCH "${NIDAR_CUDA_ARCH} -gencode arch=compute_87,code=sm_87")  # Orin
    endif()
  else()
    set(NIDAR_CUDA_ARCH "-gencode arch=compute_86,code=sm_86")  # RTX 30xx dev PC
  endif()
  set(CMAKE_CUDA_FLAGS "${CMAKE_CUDA_FLAGS} ${NIDAR_CUDA_ARCH}")  # -O3 comes from CMAKE_CUDA_FLAGS_RELEASE (nvcc 10.2 rejects a duplicate)
  get_filename_component(NIDAR_CUDA_INC "${NVCC_EXE}" DIRECTORY)
  set(NIDAR_CUDA_INC "${NIDAR_CUDA_INC}/../include")
  find_library(NIDAR_CUDART cudart PATHS "${NIDAR_CUDA_INC}/../lib64" "${NIDAR_CUDA_INC}/../lib" NO_DEFAULT_PATH)

  add_executable(test_kernels tests/test_kernels.cu src/pipeline/gpu_kernels.cu)

  set(PIPE_SRC src/pipeline/pipeline_main.cpp src/pipeline/gpu_kernels.cu src/stb_impl.cpp src/pipeline/mavlink_source.cpp)
  set(PIPE_DEFS "")
  set(PIPE_INC third_party "${NIDAR_CUDA_INC}")
  set(PIPE_LIBS Threads::Threads ${NIDAR_CUDART})

  if(TENSORRT_INCLUDE_DIR AND TENSORRT_NVINFER_LIB)
    list(APPEND PIPE_SRC src/pipeline/backend_trt.cpp)
    list(APPEND PIPE_DEFS NIDAR_WITH_TRT)
    list(APPEND PIPE_INC ${TENSORRT_INCLUDE_DIR})
    list(APPEND PIPE_LIBS ${TENSORRT_NVINFER_LIB})
  endif()

  # ONNX Runtime GPU (dev PC, optional): -DORT_GPU_LIB=...
  if(ORT_GPU_LIB AND EXISTS "${ORT_DIR}/include/onnxruntime_cxx_api.h")
    get_filename_component(ORT_GPU_DIR "${ORT_GPU_LIB}" DIRECTORY)
    list(APPEND PIPE_SRC src/pipeline/backend_ort.cpp)
    list(APPEND PIPE_DEFS NIDAR_WITH_ORT)
    list(APPEND PIPE_INC ${ORT_DIR}/include)
    list(APPEND PIPE_LIBS ${ORT_GPU_LIB})
    message(STATUS "nidar_pipeline: ONNX Runtime GPU backend from ${ORT_GPU_LIB}")
  endif()

  # Live camera (GStreamer appsink + nvarguscamerasrc): Jetson only, needs the GStreamer dev headers.
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(GST QUIET gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)
  endif()
  if(GST_FOUND)
    add_executable(camera_probe src/pipeline/camera_probe.cpp src/pipeline/camera_source.cpp)
    target_include_directories(camera_probe PRIVATE ${GST_INCLUDE_DIRS})
    target_link_libraries(camera_probe PRIVATE ${GST_LIBRARIES} Threads::Threads)
    add_executable(nidar_record src/pipeline/record_main.cpp src/pipeline/camera_source.cpp)
    target_include_directories(nidar_record PRIVATE ${GST_INCLUDE_DIRS})
    target_link_libraries(nidar_record PRIVATE ${GST_LIBRARIES} nidar_mavlink Threads::Threads)
    list(APPEND PIPE_SRC src/pipeline/camera_source.cpp)
    list(APPEND PIPE_DEFS NIDAR_WITH_GST)
    list(APPEND PIPE_INC ${GST_INCLUDE_DIRS})
    list(APPEND PIPE_LIBS ${GST_LIBRARIES})
    message(STATUS "nidar_pipeline: live camera enabled (GStreamer)")
  endif()

  find_package(catkin QUIET COMPONENTS roscpp geometry_msgs sensor_msgs)
  if(catkin_FOUND)
    list(APPEND PIPE_SRC src/pipeline/mavros_source.cpp)
    list(APPEND PIPE_DEFS NIDAR_WITH_ROS)
    list(APPEND PIPE_INC ${catkin_INCLUDE_DIRS})
    list(APPEND PIPE_LIBS ${catkin_LIBRARIES})
    message(STATUS "nidar_pipeline: MAVROS input enabled (roscpp)")
  endif()

  if(PIPE_DEFS MATCHES "NIDAR_WITH_(TRT|ORT)")
    add_executable(nidar_pipeline ${PIPE_SRC})
    target_include_directories(nidar_pipeline PRIVATE ${PIPE_INC})
    target_compile_definitions(nidar_pipeline PRIVATE ${PIPE_DEFS})
    target_link_libraries(nidar_pipeline PRIVATE ${PIPE_LIBS})
    if(ORT_GPU_DIR)
      # The venv ships libonnxruntime.so.1.24.1 but no libonnxruntime.so.1
      # (its soname). Symlink it and its providers into the build dir;
      # ORT finds providers next to the path it was loaded from.
      set(ORT_LINK_DIR "${CMAKE_BINARY_DIR}/ort-gpu-lib")
      file(MAKE_DIRECTORY "${ORT_LINK_DIR}")
      file(GLOB ORT_GPU_PROVIDERS "${ORT_GPU_DIR}/libonnxruntime_providers_*.so")
      foreach(f ${ORT_GPU_PROVIDERS})
        get_filename_component(fn "${f}" NAME)
        execute_process(COMMAND ln -sf "${f}" "${ORT_LINK_DIR}/${fn}")
      endforeach()
      execute_process(COMMAND ln -sf "${ORT_GPU_LIB}" "${ORT_LINK_DIR}/libonnxruntime.so.1")
      set_target_properties(nidar_pipeline PROPERTIES BUILD_RPATH "${ORT_LINK_DIR}")
    endif()
    message(STATUS "nidar_pipeline: building with ${PIPE_DEFS}")
  else()
    message(STATUS "nidar_pipeline: no TensorRT or ONNX Runtime GPU found -- skipped")
  endif()
else()
  message(STATUS "nvcc not found -- skipping nidar_pipeline and test_kernels")
endif()
