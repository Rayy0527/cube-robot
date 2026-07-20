idf_component_register(SRCS "scurve.c" "compress.c" "table.c" "solve.c" "scramble.c" "optimizer.c" "motion.c" "color_detect.c" "cfop_adapter.c" "cfop_solver_core.c"
        "third_party/d4m4s74-cube-solver/src/utils.c"
        "third_party/d4m4s74-cube-solver/src/cube.c"
        "third_party/d4m4s74-cube-solver/src/cross.c"
        "third_party/d4m4s74-cube-solver/src/f2l.c"
        "third_party/d4m4s74-cube-solver/src/lastlayer.c"
                    "main.c"
    INCLUDE_DIRS "." "third_party/d4m4s74-cube-solver/src")

set(WEB_INDEX_HTML "${CMAKE_CURRENT_LIST_DIR}/../web/index.html")
set(WEB_INDEX_GZ "${CMAKE_CURRENT_LIST_DIR}/../data/index.html.gz")
set(GZIP_FILE_SCRIPT "${CMAKE_CURRENT_LIST_DIR}/../tools/gzip_file.py")
set(WEB_NOTATION_DIR "${CMAKE_CURRENT_LIST_DIR}/../web/notation")
set(DATA_NOTATION_DIR "${CMAKE_CURRENT_LIST_DIR}/../data/notation")
set(NOTATION_COPY_STAMP "${CMAKE_CURRENT_BINARY_DIR}/notation_assets.stamp")
file(GLOB WEB_NOTATION_IMAGES CONFIGURE_DEPENDS "${WEB_NOTATION_DIR}/move_*.png")
list(FILTER WEB_NOTATION_IMAGES EXCLUDE REGEX "move_turn_R_prime(2)?[.]png$")

add_custom_command(
    OUTPUT "${WEB_INDEX_GZ}"
    COMMAND ${PYTHON} "${GZIP_FILE_SCRIPT}" "${WEB_INDEX_HTML}" "${WEB_INDEX_GZ}" "index.html"
    DEPENDS "${WEB_INDEX_HTML}" "${GZIP_FILE_SCRIPT}"
    VERBATIM
)

add_custom_command(
    OUTPUT "${NOTATION_COPY_STAMP}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${DATA_NOTATION_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${WEB_NOTATION_IMAGES} "${DATA_NOTATION_DIR}"
    COMMAND ${CMAKE_COMMAND} -E touch "${NOTATION_COPY_STAMP}"
    DEPENDS ${WEB_NOTATION_IMAGES}
    VERBATIM
)

spiffs_create_partition_image(storage ../data FLASH_IN_PROJECT
    DEPENDS "${WEB_INDEX_GZ}" "${NOTATION_COPY_STAMP}")
