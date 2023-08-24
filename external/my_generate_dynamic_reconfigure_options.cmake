# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
#
#  * Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
#  * Redistributions in binary form must reproduce the above
#    copyright notice, this list of conditions and the following
#    disclaimer in the documentation and/or other materials provided
#    with the distribution.
#  * Neither the name of copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived
#    from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
# LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
# FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
# COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
# INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
# BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
# LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
# LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
# ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# Signed-off-by: Shane Loretz <sloretz@openrobotics.org>

macro(my_generate_dynamic_reconfigure_options)
    message(WARNING "Im here yo")

    if(${PROJECT_NAME}_CATKIN_PACKAGE)
        message(FATAL_ERROR "generate_dynamic_reconfigure_options() must be called before catkin_package() in project '${PROJECT_NAME}'")
    endif()

    # ensure that package destination variables are defined
    catkin_destinations()

    _my_generate_dynamic_reconfigure_options(${ARGN})
endmacro()

function(_my_generate_dynamic_reconfigure_options)
    # parse arguments
    cmake_parse_arguments(ARG "" "" "SOURCES;DEPENDENCIES" ${ARGN})

    # backwards compatibility with old interface,
    # i.e. the passed arguments are a list of sources
    if (NOT ARG_SOURCES AND NOT ARG_DEPENDENCIES)
        set(ARG_SOURCES ${ARGN})
        set(ARG_DEPENDENCIES "")
    elseif(NOT ARG_SOURCES)
        message(FATAL_ERROR "generate_dynamic_reconfigure_options() called with DEPENDENCIES but no SOURCES argument.")
    endif()

    message(WARNING "source: ${ARG_SOURCES}")

    set(_autogen "")
    foreach(_cfg ${ARG_SOURCES})
        # Construct the path to the .cfg file
        set(_input ${_cfg})
        if(NOT IS_ABSOLUTE ${_input})
            set(_input ${PROJECT_SOURCE_DIR}/${_input})
        endif()

        # The .cfg file is its own generator.
        set(gencfg_build_files
                ${dynamic_reconfigure_BASE_DIR}/templates/ConfigType.py.template
                ${dynamic_reconfigure_BASE_DIR}/templates/ConfigType.h.template
                )

        get_filename_component(_cfgonly ${_cfg} NAME_WE)
        set(_output_cpp ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_INCLUDE_DESTINATION}/${_cfgonly}Config.h)
        set(_output_py ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}/cfg/${_cfgonly}Config.py)
        set(_output_dox ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_SHARE_DESTINATION}/docs/${_cfgonly}Config.dox)
        set(_output_wikidoc ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_SHARE_DESTINATION}/docs/${_cfgonly}Config.wikidoc)
        set(_output_usage ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_SHARE_DESTINATION}/docs/${_cfgonly}Config-usage.dox)

        # we need to explicitly add the devel space to the PYTHONPATH
        # since it might contain dynamic_reconfigure or Python code of the current package
        set("_CUSTOM_PYTHONPATH_ENV")
        if(EXISTS "${CATKIN_DEVEL_PREFIX}/${CATKIN_GLOBAL_PYTHON_DESTINATION}")
            if(WIN32)
                configure_file(
                        "${dynamic_reconfigure_BASE_DIR}/cmake/setup_custom_pythonpath.bat.in"
                        "setup_custom_pythonpath.bat"
                        @ONLY
                )
                set("_CUSTOM_PYTHONPATH_ENV" "${CMAKE_CURRENT_BINARY_DIR}/setup_custom_pythonpath.bat")
            else()
                configure_file(
                        "${dynamic_reconfigure_BASE_DIR}/cmake/setup_custom_pythonpath.sh.in"
                        "setup_custom_pythonpath.sh"
                        @ONLY
                )
                set("_CUSTOM_PYTHONPATH_ENV" "${CMAKE_CURRENT_BINARY_DIR}/setup_custom_pythonpath.sh")
            endif()
        else()
            # Package could have no ${CATKIN_GLOBAL_PYTHON_DESTINATION} if it doesn't call
            # catkin_python_setup(), however we still need to use the correct Python.
            set("_CUSTOM_PYTHONPATH_ENV" "${PYTHON_EXECUTABLE}")
        endif()

        assert(CATKIN_ENV)
        set(_cmd
                ${CATKIN_ENV}
                ${_CUSTOM_PYTHONPATH_ENV}
                ${_input}
                ${dynamic_reconfigure_BASE_DIR}
                ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_SHARE_DESTINATION}
                ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_INCLUDE_DESTINATION}
                ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}
                )

        #file(WRITE ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_PYTHON_DESTINATION}/cfg/__init__.py)

        add_custom_command(OUTPUT
                ${_output_cpp} ${_output_dox} ${_output_usage} ${_output_py} ${_output_wikidoc}
                COMMAND ${_cmd}
                DEPENDS ${_input} ${gencfg_build_files} ${ARG_DEPENDENCIES}
                COMMENT "Generating dynamic reconfigure files from ${_cfg}: ${_output_cpp} ${_output_py}"
                )

        list(APPEND ${PROJECT_NAME}_generated
                ${_output_cpp} ${_output_py}
                )

        install(FILES ${_output_cpp}
                DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
    endforeach(_cfg)

    # gencfg target for hard dependency on dynamic_reconfigure generation
    add_custom_target(${PROJECT_NAME}_gencfg ALL DEPENDS ${${PROJECT_NAME}_generated})

    # register target for catkin_package(EXPORTED_TARGETS)
    list(APPEND ${PROJECT_NAME}_EXPORTED_TARGETS ${PROJECT_NAME}_gencfg)

    dynreconf_called()
endfunction()