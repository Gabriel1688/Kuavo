# mercury_shm.h, the shared-memory contract between this robot process and the
# whole-body controller, is owned by the Controller_Bip repository
# (IJRR_WBLC_DracoBip) and fetched here at a pinned commit (OpenSpec change
# leg-tick-controller-sync, design D8). A layout bump is a change of
# MERCURY_SHM_COMMIT below, nothing else.
#
# The fetch is one `git fetch --depth 1` of that commit followed by a checkout of
# the single file: about 9 MB of objects, where a FetchContent clone of the
# repository would be the whole pack. Overrides, for development:
#   -DMERCURY_SHM_REPO=/path/to/IJRR_WBLC_DracoBip   fetch from a local clone
#   -DMERCURY_SHM_HEADER_DIR=/path/with/mercury_shm.h use that file, no fetch
# The fetch runs once per build directory; a changed commit fetches again.
set(MERCURY_SHM_REPO "git@github.com:Gabriel1688/Controller_Bip.git" CACHE STRING
    "Repository that owns include/mercury_shm.h")
set(MERCURY_SHM_COMMIT "867f26972fb18c08609a10bb0ffec68c48c9f28d" CACHE STRING
    "Pinned Controller_Bip commit of mercury_shm.h (layout v8; contact_source byte since 867f269)")
set(MERCURY_SHM_HEADER_DIR "" CACHE PATH
    "Directory holding mercury_shm.h to use instead of fetching (development only)")

if(MERCURY_SHM_HEADER_DIR)
    if(NOT EXISTS "${MERCURY_SHM_HEADER_DIR}/mercury_shm.h")
        message(FATAL_ERROR "MERCURY_SHM_HEADER_DIR=${MERCURY_SHM_HEADER_DIR} holds no mercury_shm.h")
    endif()
    set(MERCURY_SHM_INCLUDE_DIR "${MERCURY_SHM_HEADER_DIR}")
    message(STATUS "mercury_shm.h: using ${MERCURY_SHM_HEADER_DIR} (not fetched)")
else()
    find_package(Git REQUIRED)
    set(_shm_dir "${CMAKE_BINARY_DIR}/_deps/mercury_shm")
    set(_shm_stamp "${_shm_dir}/.commit")
    set(_shm_have "")
    if(EXISTS "${_shm_stamp}")
        file(READ "${_shm_stamp}" _shm_have)
        string(STRIP "${_shm_have}" _shm_have)
    endif()
    if(NOT _shm_have STREQUAL MERCURY_SHM_COMMIT OR NOT EXISTS "${_shm_dir}/include/mercury_shm.h")
        message(STATUS "mercury_shm.h: fetching ${MERCURY_SHM_COMMIT} from ${MERCURY_SHM_REPO}")
        file(REMOVE_RECURSE "${_shm_dir}")
        file(MAKE_DIRECTORY "${_shm_dir}")
        execute_process(COMMAND "${GIT_EXECUTABLE}" init -q .
                        WORKING_DIRECTORY "${_shm_dir}" RESULT_VARIABLE _r1 OUTPUT_QUIET ERROR_QUIET)
        execute_process(COMMAND "${GIT_EXECUTABLE}" fetch -q --depth 1 "${MERCURY_SHM_REPO}" "${MERCURY_SHM_COMMIT}"
                        WORKING_DIRECTORY "${_shm_dir}" RESULT_VARIABLE _r2 ERROR_VARIABLE _e2)
        if(NOT _r1 EQUAL 0 OR NOT _r2 EQUAL 0)
            message(FATAL_ERROR "mercury_shm.h: fetch of ${MERCURY_SHM_COMMIT} from ${MERCURY_SHM_REPO} failed:\n${_e2}\n"
                                "Check network and SSH access, or point MERCURY_SHM_REPO at a local clone "
                                "that has the commit, or set MERCURY_SHM_HEADER_DIR.")
        endif()
        execute_process(COMMAND "${GIT_EXECUTABLE}" checkout -q FETCH_HEAD -- include/mercury_shm.h
                        WORKING_DIRECTORY "${_shm_dir}" RESULT_VARIABLE _r3 ERROR_VARIABLE _e3)
        if(NOT _r3 EQUAL 0)
            message(FATAL_ERROR "mercury_shm.h: commit ${MERCURY_SHM_COMMIT} has no include/mercury_shm.h:\n${_e3}")
        endif()
        file(WRITE "${_shm_stamp}" "${MERCURY_SHM_COMMIT}\n")
    else()
        message(STATUS "mercury_shm.h: ${MERCURY_SHM_COMMIT} already fetched")
    endif()
    set(MERCURY_SHM_INCLUDE_DIR "${_shm_dir}/include")
endif()

# Every target that includes <mercury_shm.h> links this interface target.
add_library(mercury_shm INTERFACE)
target_include_directories(mercury_shm INTERFACE "${MERCURY_SHM_INCLUDE_DIR}")
