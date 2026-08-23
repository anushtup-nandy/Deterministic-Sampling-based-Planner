include(FetchContent)

find_package(Python 3.10 REQUIRED COMPONENTS Interpreter Development.Module)

FetchContent_Declare(
    nanobind
    GIT_REPOSITORY https://github.com/wjakob/nanobind.git
    GIT_TAG        v2.4.0
)
FetchContent_MakeAvailable(nanobind)

# Target name differs from the C++ library target; the importable module is
# still `detplan` via OUTPUT_NAME.
nanobind_add_module(pydetplan python_bindings.cpp)
target_link_libraries(pydetplan PRIVATE detplan)
set_target_properties(pydetplan PROPERTIES OUTPUT_NAME detplan)
