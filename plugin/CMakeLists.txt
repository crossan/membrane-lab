# Membrane.clap: the real-time plugin around the DSP core.

include(FetchContent)
FetchContent_Declare(clap
  GIT_REPOSITORY https://github.com/free-audio/clap.git
  GIT_TAG 1.2.10
  GIT_SHALLOW TRUE)
# clap-helpers has no releases; pinned to a known commit on main.
FetchContent_Declare(clap-helpers
  GIT_REPOSITORY https://github.com/free-audio/clap-helpers.git
  GIT_TAG a380c978f429103e08afc1d17e9efbf3e3c96ee2)
FetchContent_MakeAvailable(clap clap-helpers)
# Treat their headers as system headers, so -Wall -Wextra reports only our code.
foreach(dep clap clap-helpers)
  get_target_property(dep_includes ${dep} INTERFACE_INCLUDE_DIRECTORIES)
  set_target_properties(${dep} PROPERTIES INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${dep_includes}")
endforeach()

add_library(membrane-clap MODULE src/entry.cpp src/MembranePlugin.cpp)
target_link_libraries(membrane-clap PRIVATE membrane_dsp clap clap-helpers)
target_include_directories(membrane-clap PRIVATE src)
# One version, from project(): the bundle, the plugin descriptor and the release package agree.
target_compile_definitions(membrane-clap PRIVATE MEMBRANE_VERSION="${PROJECT_VERSION}")
set_target_properties(membrane-clap PROPERTIES
  OUTPUT_NAME Membrane
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON)

if(APPLE)
  set_target_properties(membrane-clap PROPERTIES
    BUNDLE TRUE
    BUNDLE_EXTENSION clap
    MACOSX_BUNDLE_GUI_IDENTIFIER dev.membrane-lab.membrane
    MACOSX_BUNDLE_BUNDLE_NAME Membrane
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION}
    MACOSX_BUNDLE_INFO_PLIST ${CMAKE_CURRENT_SOURCE_DIR}/Info.plist.in)
  target_link_options(membrane-clap PRIVATE -exported_symbols_list ${CMAKE_CURRENT_SOURCE_DIR}/macos-symbols.txt)
  # Ad-hoc signature: enough to load on this Mac (notarise only to distribute).
  add_custom_command(TARGET membrane-clap POST_BUILD
    COMMAND codesign --force --sign - --timestamp=none $<TARGET_BUNDLE_DIR:membrane-clap>
    VERBATIM)
  # cmake --build build --target install-clap  ->  ~/Library/Audio/Plug-Ins/CLAP/Membrane.clap
  set(MEMBRANE_CLAP_DIR "$ENV{HOME}/Library/Audio/Plug-Ins/CLAP")
  add_custom_target(install-clap
    COMMAND ${CMAKE_COMMAND} -E make_directory ${MEMBRANE_CLAP_DIR}
    COMMAND ${CMAKE_COMMAND} -E rm -rf ${MEMBRANE_CLAP_DIR}/Membrane.clap
    COMMAND ${CMAKE_COMMAND} -E copy_directory $<TARGET_BUNDLE_DIR:membrane-clap> ${MEMBRANE_CLAP_DIR}/Membrane.clap
    DEPENDS membrane-clap
    COMMENT "Installing Membrane.clap to ${MEMBRANE_CLAP_DIR}"
    VERBATIM)
else()
  set_target_properties(membrane-clap PROPERTIES PREFIX "" SUFFIX ".clap")
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_options(membrane-clap PRIVATE -Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/linux-symbols.version -Wl,-z,defs)
  endif()
endif()

# Tests: the engine without CLAP, and a minimal host that loads the built plugin.
add_executable(membrane-engine-tests ${PROJECT_SOURCE_DIR}/tests/test_engine.cpp)
target_link_libraries(membrane-engine-tests PRIVATE membrane_dsp)
target_include_directories(membrane-engine-tests PRIVATE src)
add_test(NAME membrane-engine-tests COMMAND membrane-engine-tests)

add_executable(membrane-plugin-tests ${PROJECT_SOURCE_DIR}/tests/test_plugin.cpp)
target_link_libraries(membrane-plugin-tests PRIVATE clap ${CMAKE_DL_LIBS})
target_compile_definitions(membrane-plugin-tests PRIVATE MEMBRANE_CLAP_BINARY="$<TARGET_FILE:membrane-clap>")
add_dependencies(membrane-plugin-tests membrane-clap)
add_test(NAME membrane-plugin-tests COMMAND membrane-plugin-tests)
