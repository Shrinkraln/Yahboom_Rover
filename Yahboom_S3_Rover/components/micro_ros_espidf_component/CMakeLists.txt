# Offline ESP32-S3 archive and its matching generated headers.
if(ROVER_REBUILD_UROS)
    include("${CMAKE_CURRENT_LIST_DIR}/SourceBuild.cmake")
    return()
endif()
idf_component_register(SRCS "network_interfaces/uros_wlan_netif.c"
    INCLUDE_DIRS "network_interfaces" REQUIRES nvs_flash esp_wifi esp_eth lwip)
add_prebuilt_library(libmicroros-prebuilt "${COMPONENT_DIR}/libmicroros.a" REQUIRES lwip)
target_include_directories(libmicroros-prebuilt INTERFACE ${COMPONENT_DIR}/include)

file(GLOB include_folders LIST_DIRECTORIES true CONFIGURE_DEPENDS ${COMPONENT_DIR}/include/*)
foreach(include_folder ${include_folders})
    if(IS_DIRECTORY ${include_folder})
        get_filename_component(folder_name ${include_folder} NAME)
        target_include_directories(libmicroros-prebuilt INTERFACE ${COMPONENT_DIR}/include/${folder_name})
    endif()
endforeach()

add_dependencies(${COMPONENT_LIB} libmicroros-prebuilt)
target_link_libraries(${COMPONENT_LIB} INTERFACE libmicroros-prebuilt)

