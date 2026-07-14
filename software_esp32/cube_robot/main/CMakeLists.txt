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

add_custom_command(
    OUTPUT "${WEB_INDEX_GZ}"
    COMMAND ${PYTHON} "${GZIP_FILE_SCRIPT}" "${WEB_INDEX_HTML}" "${WEB_INDEX_GZ}" "index.html"
    DEPENDS "${WEB_INDEX_HTML}" "${GZIP_FILE_SCRIPT}"
    VERBATIM
)

spiffs_create_partition_image(storage ../data FLASH_IN_PROJECT DEPENDS "${WEB_INDEX_GZ}")
