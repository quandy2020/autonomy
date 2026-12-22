#=============================================================================
# FindCppAD.cmake — CppAD + CppADCodeGen for bolza (cmake/modules/).
#
# Bolza needs <cppad/cg.hpp> (CodeGen layered on CppAD) and the small
# CppAD runtime library libcppad_lib (thread_alloc / ErrorHandler symbols
# referenced by every translation unit that instantiates CppAD types).
#
# Imported target: CppAD::CppAD
# Variables: CppAD_FOUND, CppAD_INCLUDE_DIRS, CppAD_LIBRARIES
#=============================================================================
include(FindPackageHandleStandardArgs)

unset(CppAD_FOUND)

# Drop stale cache that points at a prefix without <cppad/cg.hpp>
# (e.g. /usr/include after a partial reconfigure).
if(CppAD_INCLUDE_DIRS AND NOT EXISTS "${CppAD_INCLUDE_DIRS}/cppad/cg.hpp")
  unset(CppAD_INCLUDE_DIRS CACHE)
endif()

find_path(CppAD_INCLUDE_DIRS
  NAMES cppad/cg.hpp
  HINTS
    ENV CppAD_DIR
    ENV CPPAD_DIR
    ENV CPPADCG_DIR
  PATH_SUFFIXES include
  PATHS
    /usr
    /usr/local
    /opt/homebrew
)

# libcppad_lib lives next to the headers (prefix/lib). Prefer the prefix that
# provided <cppad/cg.hpp> so a system CppAD (e.g. apt libcppad-dev) cannot be
# mixed with a newer /usr/local install.
if(CppAD_INCLUDE_DIRS)
  get_filename_component(_cppad_prefix "${CppAD_INCLUDE_DIRS}" DIRECTORY)
  find_library(CppAD_LIBRARY
    NAMES cppad_lib
    HINTS "${_cppad_prefix}/lib" "${_cppad_prefix}/lib64"
    PATHS /usr/local/lib /usr/lib /opt/homebrew/lib
  )
endif()

find_package_handle_standard_args(CppAD
  REQUIRED_VARS CppAD_INCLUDE_DIRS CppAD_LIBRARY
)

if(CppAD_FOUND)
  set(CppAD_LIBRARIES "${CppAD_LIBRARY}")
  message(STATUS "CppAD: ${CppAD_INCLUDE_DIRS} (lib: ${CppAD_LIBRARY})")
endif()

mark_as_advanced(CppAD_FOUND CppAD_INCLUDE_DIRS CppAD_LIBRARY)

if(CppAD_FOUND AND NOT TARGET CppAD::CppAD)
  add_library(CppAD::CppAD INTERFACE IMPORTED)
  set_target_properties(CppAD::CppAD PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${CppAD_INCLUDE_DIRS}"
    INTERFACE_LINK_LIBRARIES "${CppAD_LIBRARY}"
  )
endif()
