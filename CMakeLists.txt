idf_component_register(SRC_DIRS "Source"
                    INCLUDE_DIRS "Source/include"
                    REQUIRES esp_driver_twai EspOSInterface)

include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

FetchContent_Declare(
        CANInterface
        GIT_REPOSITORY  git@github.com:purifymywater/CANInterface.git
        #        GIT_TAG         v0.1.1
        GIT_TAG         adapt-canFrame-to-v2-driver # TODO change back to a tag when development is done
)

FetchContent_MakeAvailable(CANInterface)

target_link_libraries(${COMPONENT_LIB} PUBLIC CANInterface)
