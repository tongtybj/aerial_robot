# ビルド
/opt/st/stm32cubeide_1.8.0/stm32cubeide -nosplash \
  -application org.eclipse.cdt.managedbuilder.core.headlessbuild \
  -data /tmp/cubeide_headless_ws_spinal_h7v2 \
  -import $(rospack find spinal)/mcu_project/boards/stm32H7_v2/STM32CubeIDE/ \
  -cleanBuild spinal/Debug

# 書き込み
/opt/st/stm32cubeide_1.8.0/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_2.0.100.202110141430/tools/bin/STM32_Programmer_CLI \
  -c port=SWD mode=UR reset=SWrst \
  -w $(rospack find spinal)/mcu_project/boards/stm32H7_v2/STM32CubeIDE/Debug/spinal.elf -v -rst