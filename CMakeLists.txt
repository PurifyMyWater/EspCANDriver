idf_component_register(SRCS "EspCANDriver.cpp"
                    INCLUDE_DIRS "include")

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

FetchContent_Declare(
        CANInterface
        GIT_REPOSITORY  git@github.com:purifymywater/CANInterface.git
        GIT_TAG         v1.0.0
)
FetchContent_MakeAvailable(CANInterface)

target_link_libraries(${COMPONENT_LIB} PUBLIC CANInterface)
