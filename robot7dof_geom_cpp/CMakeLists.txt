cmake_minimum_required(VERSION 3.16)
project(robot7dof_geom_cpp CXX)

# Lõi C++ của robot7dof_bridge/geom.py (module Python _geom_core). coal lấy từ gói pip (cmeel) mà geom.py vẫn dùng:
# tìm thư mục cmeel.prefix qua "import coal" của chính python3 sẽ chạy chương trình.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)

# Thiếu coal / pybind11: KHÔNG làm hỏng cả workspace (colcon build), chỉ bỏ qua module -> geom.py chạy bản Python.
set(GEOM_CPP_OK ON)
execute_process(
  COMMAND ${Python3_EXECUTABLE} -c "import coal, os; p = os.path.dirname(coal.__file__); print(p[:p.rindex('cmeel.prefix') + len('cmeel.prefix')] if 'cmeel.prefix' in p else '')"
  OUTPUT_VARIABLE COAL_PREFIX OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE _coal_rc ERROR_QUIET)
if(NOT _coal_rc EQUAL 0)
  message(WARNING "python3 không import được coal (pip install coal): bỏ qua lõi C++, geom.py chạy bản Python")
  set(GEOM_CPP_OK OFF)
endif()
if(COAL_PREFIX)
  list(PREPEND CMAKE_PREFIX_PATH "${COAL_PREFIX}")
  message(STATUS "coal (cmeel): ${COAL_PREFIX}")
endif()
if(GEOM_CPP_OK)
  find_package(coal CONFIG QUIET)
  if(NOT coal_FOUND)
    message(WARNING "không thấy coal (CMake): bỏ qua lõi C++, geom.py chạy bản Python")
    set(GEOM_CPP_OK OFF)
  endif()
endif()
if(GEOM_CPP_OK)
  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import pybind11; print(pybind11.get_cmake_dir())"
    OUTPUT_VARIABLE _pyb_dir OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  find_package(pybind11 CONFIG QUIET HINTS ${_pyb_dir})
  if(NOT pybind11_FOUND)
    message(WARNING "không thấy pybind11 (sudo apt install pybind11-dev hoặc pip install pybind11): "
                    "bỏ qua lõi C++, geom.py chạy bản Python")
    set(GEOM_CPP_OK OFF)
  endif()
endif()

if(GEOM_CPP_OK)
  pybind11_add_module(_geom_core src/geom_core.cpp)
  target_link_libraries(_geom_core PRIVATE coal::coal)
  target_compile_options(_geom_core PRIVATE -O3 -Wall -Wextra)
  if(COAL_PREFIX)
    set_target_properties(_geom_core PROPERTIES INSTALL_RPATH "${COAL_PREFIX}/lib")
  endif()
endif()

ament_python_install_package(${PROJECT_NAME})
if(GEOM_CPP_OK)
  install(TARGETS _geom_core DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")
endif()

ament_package()
