idf_component_register(SRCS "src/protocol.c" "src/attitude.c" "src/control.c" "src/safety.c" INCLUDE_DIRS "include")
if(CONFIG_UAV_FAILSAFE_W12)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC FC_FAILSAFE_W12=1)
endif()
