cmake_minimum_required(VERSION 3.25.0)

# THE **DIGITONE's **VST3 (PHASE M4**): **THE **SELF-CONTAINED's BUILD.
#
# **THE **SDK **IS **VENDORED**: **`third_party/vst3sdk`** (THE **STEINBERG's
# **VST3's SDK**, **PINNED**, **HEADLESS** - **NO **THE **SAMPLES**, **NO
# **THE **VSTGUI**). **=>** **THE **REPO **BUILDS **COMPLETELY
# **SELF-CONTAINED** - **NO **EXTERNAL's SDK's PATH.
#
# **THE **SDK's **ROOT:** **IT **IS **THE **VENDORED's TREE**.
set(SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/vst3sdk")

list(APPEND CMAKE_MODULE_PATH "${SDK_ROOT}/cmake/modules")
include(SMTG_VST3_SDK)

project(digiemu_vst3 VERSION 1.0.0 LANGUAGES C CXX)

# DIGIEMU_RELEASE: the plugin as one file - Unicorn and Capstone linked in
# (third_party/static, made by tools/build_unicorn.sh --static and
# tools/build_capstone.sh), the C runtime too - and no log, no measuring.
option(DIGIEMU_RELEASE "one-file plugin, no diagnostics" OFF)
if(DIGIEMU_RELEASE)
  set(SMTG_USE_STATIC_CRT ON CACHE BOOL "" FORCE)
endif()

smtg_setup_platform_toolset()
smtg_setup_symbol_visibility()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(MSVC)
  add_compile_options(/W3 /permissive- /EHsc)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

# THE **SDK's **TARGETs (**THE **BASE's **LIBRARY **AND **THE **PUBLIC's
# **SDK**).
# THE **SDK's **TARGETs (**THE **EXACT's NAMES **FROM
# **cmake/modules/SMTG_VST3_SDK.cmake**):
#   **base**           (THE **FACTORY's **HELPERS **AND **THE **THREAD's
#                       **PRIMITIVES**)
#   **pluginterfaces** (THE **VST3's **INTERFACES **AND **THE **i's IDS**)
#   **public.sdk**     (THE **VstComponent **AND **THE **VstEditController**)
smtg_create_lib_base_target()
smtg_create_pluginterfaces_target()
# THE **`sdk_common`** **TARGET **IS **A **SEPARATE's ONE** (THE **`sdk`**
# **TARGET **LINKS **IT**) - **=>** **IT **MUST **BE **CREATED **TOO**.
smtg_create_public_sdk_common_target()
smtg_create_public_sdk_target()

# THE **ENGINE (THE **CORE **AND **THE **HOST**): **THE **PLUGIN **LINKS
# **IT **STATICALLY** (THE **PLUGIN **IS **ONE's DLL**).
add_library(cf_engine STATIC
    ../engine/src/cf_engine.cpp ../engine/src/cf_engine.h
    ../engine/src/cf_periph.cpp ../engine/src/cf_periph.h
    ../engine/src/cf_dsp.cpp ../engine/src/cf_dsp.h
    ../engine/src/cf_edma.cpp ../engine/src/cf_edma.h
    ../engine/src/cf_machine.cpp ../engine/src/cf_machine.h
    ../engine/src/cf_host.cpp ../engine/src/cf_host.h
    ../engine/src/cf_state.h
    ../engine/src/snap_import.cpp ../engine/src/snap_import.h
    ../engine/src/cf_softfloat.cpp ../engine/src/cf_softfloat.h
    ../engine/src/cf_esdhc.cpp ../engine/src/cf_esdhc.h
    ../engine/src/cf_usb.cpp ../engine/src/cf_usb.h
    ../engine/src/cf_ekfs.cpp ../engine/src/cf_ekfs.h
    ../engine/src/cf_syx.cpp ../engine/src/cf_syx.h
    ../engine/src/cf_symbols.cpp ../engine/src/cf_symbols.h
    # M12e: the native first boot ("Load samples"); capstone.dll ships beside
    # the plugin (loaded at run time, like unicorn.dll)
    ../engine/src/cf_coldboot.cpp ../engine/src/cf_coldboot.h
    ../engine/src/cf_semscan.cpp ../engine/src/cf_semscan.h
    ../engine/src/cf_intro.cpp ../engine/src/cf_intro.h
    ../engine/src/cf_firstboot.cpp ../engine/src/cf_firstboot.h)
target_include_directories(cf_engine PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../engine/src")
target_include_directories(cf_engine PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/capstone/include")
if(DIGIEMU_UNICORN_DIR)
  target_include_directories(cf_engine PUBLIC "${DIGIEMU_UNICORN_DIR}/include")
endif()
if(DIGIEMU_RELEASE)
  set(DK_STATIC "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/static")
  target_compile_definitions(cf_engine PUBLIC DIGIEMU_STATIC_LIBS DIGIEMU_QUIET)
  target_link_libraries(cf_engine PUBLIC
      "${DK_STATIC}/unicorn.lib" "${DK_STATIC}/unicorn-common.lib"
      "${DK_STATIC}/m68k-softmmu.lib" "${DK_STATIC}/capstone.lib" ws2_32)
endif()

# THE **PLUGIN (THE **CONTROLLER **AND **THE **PROCESSOR **AND **THE
# **FACTORY**).
smtg_add_vst3plugin(digiemu_vst3
    SOURCES_LIST
        ../engine/src/vst3_digiemu.cpp
        ../engine/src/vst3_digiemu.h
        ../engine/src/vst3_view.cpp
        ../engine/src/vst3_view.h
        ../engine/src/vst3_bridge.cpp
        ../engine/src/vst3_bridge.h
        ../engine/src/vst3_firmware.cpp
        ../engine/src/vst3_vmidi.cpp ../engine/src/vst3_vmidi.h
        ../engine/src/vst3_firmware.h
        ../engine/src/vst3_panel_text.cpp
        ../engine/src/vst3_panel_text.h)

target_include_directories(digiemu_vst3 PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../engine/src")
# THE **SDK's **INCLUDE's PATHS **AND **THE **SDK's **TARGETs** (THE
# **PLUGIN **NEEDS **`public.sdk/source/vst/**` **AND **`pluginterfaces/`**).
target_include_directories(digiemu_vst3 PRIVATE
    "${SDK_ROOT}"
    "${SDK_ROOT}/public.sdk/source"
    "${SDK_ROOT}/pluginterfaces/vst"
    "${SDK_ROOT}/pluginterfaces/base")
target_link_libraries(digiemu_vst3 PRIVATE cf_engine sdk pluginterfaces base ole32 shell32)
if(DIGIEMU_RELEASE)
  # no build machine's paths in the binary
  target_link_options(digiemu_vst3 PRIVATE /PDBALTPATH:%_PDB% /OPT:REF /OPT:ICF)
endif()
if(DIGIEMU_UNICORN_DIR)
  target_include_directories(digiemu_vst3 PRIVATE "${DIGIEMU_UNICORN_DIR}/include")
endif()

# THE **UNICORN's DLL **MUST **SIT **BESIDE **THE **PLUGIN** (THE **VST3's
# **BUNDLE's RULE**: **THE **PLUGIN **IS **IN **`Contents/x86_64-win/`**).
# **THE **PATH **IS **RESOLVED **FROM **THE **PLUGIN's OWN's ADDRESS** (THE
# **CWD's TRAP** - **INSIDE **A **DAW **THE **CWD **IS **THE **HOST's
# **FOLDER**).
# THE **UNICORN's DLL **MUST **SIT **BESIDE **THE **PLUGIN** (THE **VST3's
# **BUNDLE's RULE**: **THE **PLUGIN **IS **IN **`Contents/x86_64-win/`**).
# **THE **PATH **IS **RESOLVED **FROM **THE **PLUGIN's OWN's ADDRESS** (THE
# **CWD's TRAP** - **INSIDE **A **DAW **THE **CWD **IS **THE **HOST's
# **FOLDER**).
#
# **MEASURED: **THE **SDK's **OWN's POST-BUILD's STEPS **FAIL **ON **THE
# **Z:** **NETWORK's MOUNT** (THE **`cmake -E copy`** **AND **THE
# **`attrib +s`**) - **=>** **THE **BUNDLE's **ASSEMBLY **IS **DONE **BY
# **THE **REPO's OWN's SCRIPT** (**`vst3/build_bundle.sh`**) **AND **THE
# **UNICORN's DLL **IS **COPIED **WITH **A **PLAIN's COPY**.
if(DIGIEMU_UNICORN_DLL AND EXISTS "${DIGIEMU_UNICORN_DLL}")
  get_target_property(_pkg digiemu_vst3 SMTG_PLUGIN_PACKAGE_PATH)
  add_custom_command(TARGET digiemu_vst3 POST_BUILD
      COMMENT "[digiemu] the unicorn.dll -> beside the plugin"
      COMMAND ${CMAKE_COMMAND} -E make_directory "${_pkg}/Contents/x86_64-win"
      COMMAND copy /Y "${DIGIEMU_UNICORN_DLL}" "${_pkg}/Contents/x86_64-win/unicorn.dll"
      VERBATIM)
endif()

# The .snap -> DGNATIVE2 importer's CLI (the C++ twin of tools/snap_export2.py).
add_executable(snap_import ../engine/src/snap_import_tool.cpp)
target_link_libraries(snap_import PRIVATE cf_engine)

# THE **VST3's SMOKE's HOST (PHASE M4**): **THE **MULTI-INSTANCE's TEST.**
# **IT **USES **THE **SDK's **`sdk_hosting`** (THE **OFFICIAL's HOST's
# **CLASSES**).
smtg_create_public_sdk_hosting_target()
add_executable(smoke_host smoke_host.cpp
    # **THE **MEMORY's STREAM (THE **`memorystream.cpp`** **IS **NOT **IN **THE
    # **SDK's **`sdk_common`** **TARGET** - **MEASURED: **THE **LINK **FAILED
    # **ON **`Steinberg::MemoryStream`**) - **=>** **IT **IS **COMPILED **HERE**).
    "${SDK_ROOT}/public.sdk/source/common/memorystream.cpp"
    # **THE **PLUG's PROVIDER (MEASURED: **THE **SDK's **`sdk_hosting`**
    # **TARGET **HAS **THE **HOSTING's **FILES **BUT **NOT
    # **`plugprovider.cpp`** (cmake/modules/SMTG_VST3_SDK.cmake:342-365) -
    # **THE **VALIDATOR's **OWN's BUILD **COMPILES **IT **DIRECTLY**).
    "${SDK_ROOT}/public.sdk/source/vst/hosting/plugprovider.cpp"
    # **THE **MODULE's **`create()`** (MEASURED: **IT **IS **IN
    # **`module_win32.cpp`** - **AND **THE **SDK's **`sdk_hosting`** **TARGET
    # **HAS **ONLY **`module.cpp`**) - **=>** **THE **WINDOWS's MODULE **IS
    # **COMPILED **HERE**).
    "${SDK_ROOT}/public.sdk/source/vst/hosting/module_win32.cpp")
target_link_libraries(smoke_host PRIVATE sdk_hosting sdk pluginterfaces base)
target_include_directories(smoke_host PRIVATE
    "${SDK_ROOT}"
    "${SDK_ROOT}/public.sdk/source"
    "${SDK_ROOT}/pluginterfaces/vst"
    "${SDK_ROOT}/pluginterfaces/base")

# THE **STEINBERG's VALIDATOR (THE **SDK's OWN's HOST **- **THE **OFFICIAL's
# **CONTRACT's CHECK**).
#
# **IT **IS **THE **`public.sdk/samples/vst-hosting/validator`** **TARGET**
# (THE **SDK's **ROOT's **`CMakeLists.txt:81`** **ADDS **THE **WHOLE's
# **`vst-hosting`** **FOLDER** - **AND **THE **VALIDATOR **IS **THERE**).
# The editor's test host (opens the GUI, clicks a key, saves screenshots).
add_executable(view_host view_host.cpp
    "${SDK_ROOT}/public.sdk/source/common/memorystream.cpp"
    "${SDK_ROOT}/public.sdk/source/vst/hosting/plugprovider.cpp"
    "${SDK_ROOT}/public.sdk/source/vst/hosting/module_win32.cpp")
target_link_libraries(view_host PRIVATE sdk_hosting sdk pluginterfaces base)
target_include_directories(view_host PRIVATE
    "${SDK_ROOT}"
    "${SDK_ROOT}/public.sdk/source"
    "${SDK_ROOT}/pluginterfaces/vst"
    "${SDK_ROOT}/pluginterfaces/base")

add_subdirectory("${SDK_ROOT}/public.sdk/samples/vst-hosting" "${CMAKE_CURRENT_BINARY_DIR}/vst-hosting")
