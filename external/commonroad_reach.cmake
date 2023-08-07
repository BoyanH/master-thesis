include(FetchContent)

FetchContent_Declare(crreach
        GIT_REPOSITORY git@git.imp.fu-berlin.de:autoauto/commonroad-reach.git
        # TODO: Pin dependency to a specific tag once functionality is stable.
        GIT_TAG        origin/main
)

FetchContent_MakeAvailable(crreach)
