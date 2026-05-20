idf_component_register(SRCS "Controller.c"
                    INCLUDE_DIRS "include"
                    REQUIRES Motor Encoder)
target_compile_options(${COMPONENT_LIB} PRIVATE 
    "-Wno-error=absolute-value" 
    "-Wno-error=unused-but-set-variable"
)