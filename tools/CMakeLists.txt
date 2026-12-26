
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIE")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fPIE")
#set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,-z,noexecstack -pie")
add_executable(
        DriverStation
        DriverStationModeThread.cpp
        main.cpp
)
target_include_directories(
        DriverStation
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
        ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(
        DriverStation
        PRIVATE
        framework
)
add_executable(
        PackageGenerator
        PackageGenerator.cpp
)
add_executable(
        ImuSimulator
        imuSimulator.cpp
)

add_executable(
        DamiaoSimulator
        DamiaoSimulator.cpp
)
target_include_directories(
        DamiaoSimulator
        PRIVATE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../cmake-build-debug/_deps/spdlog-src/include>
)
target_link_libraries(
        DamiaoSimulator
        PRIVATE
        pthread
        rt
)
# Bench-only shared-memory producer for consumer tests (test_shm_lifecycle). It
# must not be installed on the robot: there, dracobip_service is the only
# producer on the segment (services/dracobip-service.service).
add_executable(
        mercury_controller
        mercury_controller.cpp
)

target_link_libraries(
        mercury_controller
        PRIVATE
        mercury_shm
        pthread
        rt
)

add_executable(
        test_scheduling
        scheduling.cpp
)
target_include_directories(
        test_scheduling
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
)

target_link_libraries(
        test_scheduling
        PRIVATE
        pthread
        rt
)

add_executable(
        test_shm_lifecycle
        test_shm_lifecycle.cpp
)

target_link_libraries(
        test_shm_lifecycle
        PRIVATE
        mercury_shm
        pthread
        rt
)

# Active Damiao motor test client: "direct" (raw CanBus frames) and "stack"
# (Motor -> CAN -> CANAPI -> CanBus) modes. See tools/damiao_test_scripts/.
add_executable(
        DamiaoMotorTest
        DamiaoMotorTest.cpp
        damiao_frame_utils.h
)
target_include_directories(
        DamiaoMotorTest
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
        ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
        DamiaoMotorTest
        PRIVATE
        framework
        pthread
        rt
)

# Hardware-free SocketCAN transport check on a vcan interface (see file header).
add_executable(
        test_socketcan_transport
        test_socketcan_transport.cpp
)
target_include_directories(
        test_socketcan_transport
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
        ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
        test_socketcan_transport
        PRIVATE
        framework
        pthread
        rt
)

# Shared leg scheduler and standalone loop checks (see file header).
add_executable(
        test_control_tick
        test_control_tick.cpp
)
target_include_directories(
        test_control_tick
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
        ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
        test_control_tick
        PRIVATE
        framework
        pthread
        rt
)

# Register read-back decode and MIT mapping check, no bus (see file header).
add_executable(
        test_mapping_check
        test_mapping_check.cpp
)
target_include_directories(
        test_mapping_check
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
        ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
        test_mapping_check
        PRIVATE
        framework
        pthread
        rt
)

add_executable(
        test_canbus_faults
        test_canbus_faults.cpp
)
target_include_directories(
        test_canbus_faults
        PRIVATE
        ${PROJECT_SOURCE_DIR}/lib
        ${PROJECT_SOURCE_DIR}/include
)
target_link_libraries(
        test_canbus_faults
        PRIVATE
        framework
        pthread
        rt
)
