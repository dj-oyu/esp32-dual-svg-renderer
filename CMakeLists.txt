# ESP-IDF Component manifest for StackChan-dazo (CoreS3 Interpreter) and guition-jc4880p443c (ESP32-P4 Renderer)
# Drop this directory into `components/esp32-dual-svg-renderer` in either ESP-IDF v5.5.x or v6.0.x project.

set(COMPONENT_SRCS
    "protocol/ir_framing.c"
    "interpreter/interpreter.c"
    "interpreter/svg_ttf_provider.c"
    "interpreter/svg_anim.c"
    "renderer/renderer.c"
    "renderer/renderer_pie.c"
    "audio/svg_synth.c"
)

set(COMPONENT_INCLUDE_DIRS
    "protocol"
    "interpreter"
    "renderer"
    "audio"
)

idf_component_register(
    SRCS ${COMPONENT_SRCS}
    INCLUDE_DIRS ${COMPONENT_INCLUDE_DIRS}
)
