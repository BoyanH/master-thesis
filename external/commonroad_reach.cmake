include(FetchContent)

set(CRREACH_SOURCE_DIR $ENV{CRREACH_SOURCE_DIR})
if(CRREACH_SOURCE_DIR)
    FetchContent_Declare(crreach
        SOURCE_DIR ${CRREACH_SOURCE_DIR}
        SYSTEM
    )
else ()
    FetchContent_Declare(crreach
        GIT_REPOSITORY git@git.imp.fu-berlin.de:autoauto/commonroad-reach.git
        # TODO: Pin dependency to a specific tag once functionality is stable.
        GIT_TAG        origin/main
        SYSTEM
    )
endif()

FetchContent_MakeAvailable(crreach)
