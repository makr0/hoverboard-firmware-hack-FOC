OPENOCD_PATH=~/.platformio/packages/tool-openocd

${OPENOCD_PATH}/bin/openocd \
    -f ${OPENOCD_PATH}/openocd/scripts/interface/stlink-v2.cfg \
    -f ${OPENOCD_PATH}/openocd/scripts/target/stm32f1x.cfg \
    -c "init" \
    -c "reset halt" \
    -c "stm32f1x unlock 0" \
    -c "reset halt" \
    -c "exit"