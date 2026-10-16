set(CV_UTILS_FILES
    utils/Diag.h 
    utils/Diag.cpp 
    utils/OS.h 
    utils/OS.cpp 
    utils/Str.h 
    utils/Str.cpp 
)
source_group("utils" FILES ${CV_UTILS_FILES})

file(GLOB COMMON_SOURCES "*.cpp")
list(APPEND COMMON_SOURCES ${CV_UTILS_FILES})

add_library(Common STATIC ${COMMON_SOURCES})

# Aggiungi le tue include path (visibili anche ai progetti che la linkano)
target_include_directories(Common PUBLIC ${CMAKE_SOURCE_DIR})

# Se vuoi che anche la common usi le stesse definizioni/flag di Chrono:
target_compile_definitions(Common PUBLIC CHRONO_DATA_DIR="${CMAKE_SOURCE_DIR}/data")
target_compile_options(Common PUBLIC ${CHRONO_CXX_FLAGS})
target_link_options(Common PUBLIC ${CHRONO_LINKER_FLAGS})
