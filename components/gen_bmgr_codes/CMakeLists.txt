# Board information output
message(STATUS "Selected Board: esp32_s31_korvo1")
message(STATUS "Board Path: ${CMAKE_CURRENT_SOURCE_DIR}/../esp32_s31_korvo1")

idf_component_register(
    SRC_DIRS "." "../esp32_s31_korvo1"
    INCLUDE_DIRS "." "../esp32_s31_korvo1"
    REQUIRES esp_board_manager
)

# WHOLE_ARCHIVE ensures every object in this component is linked, including
# esp_board_subdevice_pull.c which holds direct references to the sub-device
# init functions. Those references pull the sub-device objects out of
# libespressif__esp_board_manager.a so their .esp_board_entries_desc entries
# survive into the final binary.
idf_component_set_property(${COMPONENT_NAME} WHOLE_ARCHIVE TRUE)
