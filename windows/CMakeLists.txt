cmake_minimum_required(VERSION 3.16)
project(WooDriveWindowsCheck LANGUAGES CXX)

add_executable(WooDriveBasicCheck
    BasicCheck.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveBasicCheck PRIVATE cxx_std_17)
target_compile_options(WooDriveBasicCheck PRIVATE -Wall -Wextra)

add_executable(WooDriveLowSpeedRun
    LowSpeedRun.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveLowSpeedRun PRIVATE cxx_std_17)
target_compile_options(WooDriveLowSpeedRun PRIVATE -Wall -Wextra)

add_executable(WooDriveContinuous20Rpm
    Continuous20Rpm.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveContinuous20Rpm PRIVATE cxx_std_17)
target_compile_options(WooDriveContinuous20Rpm PRIVATE -Wall -Wextra)

add_executable(WooDrivePosition360
    Position360.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDrivePosition360 PRIVATE cxx_std_17)
target_compile_options(WooDrivePosition360 PRIVATE -Wall -Wextra)

add_executable(WooDriveSoftwareReset
    SoftwareReset.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveSoftwareReset PRIVATE cxx_std_17)
target_compile_options(WooDriveSoftwareReset PRIVATE -Wall -Wextra)

add_executable(WooDriveGenericMotionTest
    GenericMotionTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveGenericMotionTest PRIVATE cxx_std_17)
target_compile_options(WooDriveGenericMotionTest PRIVATE -Wall -Wextra)

add_executable(WooDriveCommunicationTest
    CommunicationTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveCommunicationTest PRIVATE cxx_std_17)
target_compile_options(WooDriveCommunicationTest PRIVATE -Wall -Wextra)

add_executable(WooDriveAutoSetupTest
    AutoSetupTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveAutoSetupTest PRIVATE cxx_std_17)
target_compile_options(WooDriveAutoSetupTest PRIVATE -Wall -Wextra)

add_executable(WooDriveAllReadTest
    AllReadTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveAllReadTest PRIVATE cxx_std_17)
target_compile_options(WooDriveAllReadTest PRIVATE -Wall -Wextra)

add_executable(WooDriveWatchdogTest
    WatchdogTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveWatchdogTest PRIVATE cxx_std_17)
target_compile_options(WooDriveWatchdogTest PRIVATE -Wall -Wextra)

add_executable(WooDrivePositionSoakTest
    PositionSoakTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDrivePositionSoakTest PRIVATE cxx_std_17)
target_compile_options(WooDrivePositionSoakTest PRIVATE -Wall -Wextra)

add_executable(WooDriveSpeedSoakTest
    SpeedSoakTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveSpeedSoakTest PRIVATE cxx_std_17)
target_compile_options(WooDriveSpeedSoakTest PRIVATE -Wall -Wextra)

add_executable(WooDriveFaultResponseTest
    FaultResponseTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveFaultResponseTest PRIVATE cxx_std_17)
target_compile_options(WooDriveFaultResponseTest PRIVATE -Wall -Wextra)

add_executable(WooDriveFaultRecoveryTest
    FaultRecoveryTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveFaultRecoveryTest PRIVATE cxx_std_17)
target_compile_options(WooDriveFaultRecoveryTest PRIVATE -Wall -Wextra)

add_executable(WooDriveHighBaudSoakTest
    HighBaudSoakTest.cpp
    ../core/WindowsSerialTransport.cpp
    ../core/WooDriveSdk.cpp
)
target_compile_features(WooDriveHighBaudSoakTest PRIVATE cxx_std_17)
target_compile_options(WooDriveHighBaudSoakTest PRIVATE -Wall -Wextra)
