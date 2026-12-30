# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_cloud_metadata_store
  SOURCES
    metadata_store.cpp
  DEPENDENCIES
    autoloop_common_base
)
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
  pkg_check_modules(SQLITE3 QUIET sqlite3)
  if(SQLITE3_FOUND)
    target_include_directories(autoloop_cloud_metadata_store PRIVATE ${SQLITE3_INCLUDE_DIRS})
    target_link_libraries(autoloop_cloud_metadata_store PUBLIC ${SQLITE3_LIBRARIES})
    target_compile_definitions(autoloop_cloud_metadata_store PUBLIC AUTOLOOP_WITH_SQLITE3=1)
    message(STATUS "Autoloop metadata_store: SQLite3 WAL backend enabled")
  endif()
  pkg_check_modules(LIBPQ QUIET libpq)
  if(LIBPQ_FOUND)
    target_include_directories(autoloop_cloud_metadata_store PRIVATE ${LIBPQ_INCLUDE_DIRS})
    target_link_libraries(autoloop_cloud_metadata_store PUBLIC ${LIBPQ_LIBRARIES})
    target_compile_definitions(autoloop_cloud_metadata_store PUBLIC AUTOLOOP_WITH_LIBPQ=1)
    message(STATUS "Autoloop metadata_store: PostgreSQL libpq backend enabled")
  endif()
endif()
autoloop_test(autoloop_cloud_metadata_store_test
  SOURCES
    metadata_store_test.cpp
  DEPENDENCIES
    autoloop_cloud_metadata_store
)
