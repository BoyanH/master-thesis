include(FetchContent)

# Needed to apply patch below
find_package(Git REQUIRED)

FetchContent_Declare(crdc
    GIT_REPOSITORY https://gitlab.lrz.de/tum-cps/commonroad-drivability-checker.git
    GIT_TAG        c3542a3f13dc9236401aa0f65ecf29bac819adfa  # v2023.1

    # Everything works just as fine with cmake 3.16,
    # but CommonRoad-DC uses 3.18+
    PATCH_COMMAND
        ${GIT_EXECUTABLE}
        apply
        --ignore-space-change
        --ignore-whitespace
        ${PROJECT_SOURCE_DIR}/extern/patch/libcrdc-downgrade-cmake-to-3.16.patch
)
FetchContent_MakeAvailable(crdc)
