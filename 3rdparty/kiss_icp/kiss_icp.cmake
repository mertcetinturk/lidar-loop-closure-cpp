include(FetchContent)
FetchContent_Declare(kiss-icp 
    GIT_REPOSITORY https://github.com/PRBonn/kiss-icp.git
    GIT_TAG v1.3.0
    SOURCE_SUBDIR cpp/kiss_icp)
FetchContent_MakeAvailable(kiss-icp)