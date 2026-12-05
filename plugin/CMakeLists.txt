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

# The plugin, compiled once: the CLAP and the Audio Unit link the same objects,
# so they are always the same plugin.
add_library(membrane-plugin OBJECT src/entry.cpp src/MembranePlugin.cpp)
target_link_libraries(membrane-plugin PUBLIC membrane_dsp clap clap-helpers)
if(APPLE)
  # The editor window: AppKit, with ARC. Its Objective-C class names carry the
  # version, so two builds loaded in one host don't collide.
  target_sources(membrane-plugin PRIVATE src/EditorMac.mm)
  set_source_files_properties(src/EditorMac.mm PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
  string(REPLACE "." "_" MEMBRANE_OBJC_SUFFIX "v${PROJECT_VERSION}")
  target_compile_definitions(membrane-plugin PRIVATE MEMBRANE_OBJC_SUFFIX=${MEMBRANE_OBJC_SUFFIX})
  target_link_libraries(membrane-plugin PUBLIC "-framework AppKit")
endif()
target_include_directories(membrane-plugin PUBLIC src)
# One version, from project(): the bundles, the plugin descriptor and the release package agree.
target_compile_definitions(membrane-plugin PRIVATE MEMBRANE_VERSION="${PROJECT_VERSION}")
set_target_properties(membrane-plugin PROPERTIES
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
  POSITION_INDEPENDENT_CODE ON)

add_library(membrane-clap MODULE)
target_link_libraries(membrane-clap PRIVATE membrane-plugin)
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

  # The Audio Unit (AUv2, for Logic), from the same plugin through clap-wrapper,
  # which also fetches Apple's AudioUnitSDK.
  option(MEMBRANE_BUILD_AU "Build the Membrane Audio Unit" ON)
  if(MEMBRANE_BUILD_AU)
    set(CLAP_WRAPPER_DOWNLOAD_DEPENDENCIES ON CACHE BOOL "" FORCE)
    set(CLAP_WRAPPER_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(clap-wrapper
      GIT_REPOSITORY https://github.com/free-audio/clap-wrapper.git
      GIT_TAG v0.18.0
      GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(clap-wrapper)

    add_library(membrane-auv2 MODULE)
    target_link_libraries(membrane-auv2 PRIVATE membrane-plugin)
    target_add_auv2_wrapper(
      TARGET membrane-auv2
      OUTPUT_NAME Membrane
      BUNDLE_IDENTIFIER dev.membrane-lab.membrane.auv2
      BUNDLE_VERSION ${PROJECT_VERSION}
      MANUFACTURER_NAME "membrane-lab"
      MANUFACTURER_CODE "Mlab" # at least one capital: all-lowercase codes are Apple's
      SUBTYPE_CODE "Mbrn"
      INSTRUMENT_TYPE "aumu")  # a music device: notes in, audio out
    add_custom_command(TARGET membrane-auv2 POST_BUILD
      COMMAND codesign --force --sign - --timestamp=none $<TARGET_BUNDLE_DIR:membrane-auv2>
      VERBATIM)
    # CMake rewrites a bundle's Info.plist each time it configures, and
    # clap-wrapper copies in its own (with AudioComponents, which registers the
    # Audio Unit) only when the component links. A configure with nothing to
    # relink would leave a component macOS ignores, so put the plist back and
    # re-sign on every build.
    add_custom_target(membrane-auv2-plist ALL
      COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_CURRENT_BINARY_DIR}/membrane-auv2-build-helper-output/auv2_Info.plist
        $<TARGET_BUNDLE_DIR:membrane-auv2>/Contents/Info.plist
      COMMAND codesign --force --sign - --timestamp=none $<TARGET_BUNDLE_DIR:membrane-auv2>
      DEPENDS membrane-auv2
      VERBATIM)
    # cmake --build build --target install-au  ->  ~/Library/Audio/Plug-Ins/Components/Membrane.component
    set(MEMBRANE_AU_DIR "$ENV{HOME}/Library/Audio/Plug-Ins/Components")
    add_custom_target(install-au
      COMMAND ${CMAKE_COMMAND} -E make_directory ${MEMBRANE_AU_DIR}
      COMMAND ${CMAKE_COMMAND} -E rm -rf ${MEMBRANE_AU_DIR}/Membrane.component
      COMMAND ${CMAKE_COMMAND} -E copy_directory $<TARGET_BUNDLE_DIR:membrane-auv2> ${MEMBRANE_AU_DIR}/Membrane.component
      COMMAND killall -9 AudioComponentRegistrar || true # so hosts see the new build
      DEPENDS membrane-auv2 membrane-auv2-plist
      COMMENT "Installing Membrane.component to ${MEMBRANE_AU_DIR}"
      VERBATIM)
  endif()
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

if(APPLE)
  # The editor window, opened off screen by a tiny host: a picture of it, and
  # a check that a knob drag reaches the host as a gesture.
  #   membrane-gui-snapshot <Membrane.clap binary> <out.png> [seconds] [id=value ...]
  add_executable(membrane-gui-snapshot ${PROJECT_SOURCE_DIR}/tools/gui-snapshot.mm)
  set_source_files_properties(${PROJECT_SOURCE_DIR}/tools/gui-snapshot.mm PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
  target_link_libraries(membrane-gui-snapshot PRIVATE clap ${CMAKE_DL_LIBS} "-framework AppKit")
  add_dependencies(membrane-gui-snapshot membrane-clap)
  add_test(NAME membrane-editor-tests
    COMMAND membrane-gui-snapshot $<TARGET_FILE:membrane-clap> ${CMAKE_CURRENT_BINARY_DIR}/editor.png 0.5)

  # The Audio Unit's window, opened as Logic opens it, from the installed component.
  #   membrane-au-view-snapshot <out.png>
  add_executable(membrane-au-view-snapshot ${PROJECT_SOURCE_DIR}/tools/au-view-snapshot.mm)
  set_source_files_properties(${PROJECT_SOURCE_DIR}/tools/au-view-snapshot.mm PROPERTIES COMPILE_OPTIONS "-fobjc-arc")
  target_link_libraries(membrane-au-view-snapshot PRIVATE "-framework AppKit" "-framework AudioToolbox")
endif()
