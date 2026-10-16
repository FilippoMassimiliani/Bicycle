#=============================================================================
# CMake configuration file for demos of various Chrono::Vehicle models.
# These example programs require run-time visualization.
#=============================================================================

#--------------------------------------------------------------
# Include directories, compiler flags, libraries
message(STATUS "----------------------------------------------- CMakeLists Bicycle -----------------------------------------------")



#--------------------------------------------------------------
# Create the executables
file(GLOB SOURCES "*.cpp")

add_executable(Bicycle ${SOURCES})
target_link_libraries(Bicycle PRIVATE Common)
