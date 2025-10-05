idf_component_register(SRCS "EspCANDriver.cpp"
                    INCLUDE_DIRS "include")

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

FetchContent_Declare(
        CANInterface
        GIT_REPOSITORY  git@github.com:purifymywater/CANInterface.git
        #        GIT_TAG         v1.0.0
        GIT_TAG         adapt-canFrame-to-v2-driver
)

FetchContent_Declare(
        EspOS
        GIT_REPOSITORY  git@github.com:purifymywater/CANInterface.git
        #        GIT_TAG         v1.0.0
        GIT_TAG         adapt-canFrame-to-v2-driver
)
FetchContent_MakeAvailable(CANInterface)

target_link_libraries(${COMPONENT_LIB} PUBLIC CANInterface)
