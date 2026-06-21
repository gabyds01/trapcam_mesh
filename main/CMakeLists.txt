# Determine source files based on node type using Kconfig
set(COMMON_SRCS "main.c" "http_upload.c")

# Shared camera/storage sources (used by relay, leaf, and optionally root)
set(CAMERA_SRCS "leaf_node/camera_driver.c"
                "leaf_node/sd_storage.c")

# ULP sources (used by relay and leaf for deep sleep PIR monitoring)
set(ULP_SRCS "leaf_node/ulp_pir.c")

# Conditionally include sources based on selected role
# Note: We read Kconfig values via idf_build_get_property or sdkconfig cache
if(CONFIG_MESH_ROOT)
    set(ROLE_SRCS "root_node/root_node.c")
    if(CONFIG_ROOT_CAMERA_ENABLE)
        list(APPEND ROLE_SRCS ${CAMERA_SRCS} ${ULP_SRCS})
    endif()
elseif(CONFIG_MESH_RELAY)
    set(ROLE_SRCS "relay_node/relay_node.c" ${CAMERA_SRCS} ${ULP_SRCS})
else()
    # Default: LEAF
    set(ROLE_SRCS "leaf_node/leaf_node.c" ${CAMERA_SRCS} ${ULP_SRCS})
endif()

set(SRCS ${COMMON_SRCS} ${ROLE_SRCS})

idf_component_register(SRCS ${SRCS}
                       INCLUDE_DIRS "." "root_node" "relay_node" "leaf_node"
                       REQUIRES esp_driver_gpio ulp esp_driver_ledc
                       PRIV_REQUIRES esp_wifi 
                                     nvs_flash 
                                     esp_netif 
                                     esp_event
                                     driver
                                     esp_http_client
                                     fatfs
                                     espressif__iot_bridge 
                                     mesh_lite
                                     espressif__esp32-camera)

# ULP configuration for PIR monitoring (relay and leaf nodes)
if(NOT CONFIG_MESH_ROOT OR CONFIG_ROOT_CAMERA_ENABLE)
    set(ulp_app_name ulp_pir_monitor)
    set(ulp_sources "ulp/pir_monitor.S")
    set(ulp_exp_dep_srcs "leaf_node/ulp_pir.c")
    ulp_embed_binary(${ulp_app_name} "${ulp_sources}" "${ulp_exp_dep_srcs}")
endif()