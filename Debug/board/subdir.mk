################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../board/board.c \
../board/clock_config.c \
../board/hardware_init.c \
../board/peripherals.c \
../board/pin_mux.c 

C_DEPS += \
./board/board.d \
./board/clock_config.d \
./board/hardware_init.d \
./board/peripherals.d \
./board/pin_mux.d 

OBJS += \
./board/board.o \
./board/clock_config.o \
./board/hardware_init.o \
./board/peripherals.o \
./board/pin_mux.o 


# Each subdirectory must supply rules for building sources it contributes
board/%.o: ../board/%.c board/subdir.mk
	@echo 'Building file: $<'
	@echo 'Invoking: MCU C Compiler'
	arm-none-eabi-gcc -std=gnu99 -D__REDLIB__ -DCPU_MCXN947VDF -DCPU_MCXN947VDF_cm33 -DCPU_MCXN947VDF_cm33_core0 -DMCUXPRESSO_SDK -DSDK_DEBUGCONSOLE=0 -DMCUX_META_BUILD -DMCXN947_cm33_core0_SERIES -DCR_INTEGER_PRINTF -DPRINTF_FLOAT_ENABLE=0 -D__MCUXPRESSO -D__USE_CMSIS -DDEBUG -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\drivers" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\CMSIS" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\CMSIS\m-profile" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\device" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\device\periph" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\utilities" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\utilities\str" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\utilities\debug_console_lite" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\component\uart" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\CMSIS_driver\Include" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\board" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\source" -I"C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\include" -O0 -fno-common -g3 -gdwarf-4 -mcpu=cortex-m33 -c -ffunction-sections -fdata-sections -fno-builtin -imacros "C:\Users\nxg03272\OneDrive - NXP\Projects\NXPCup\Software\nxpcup-linefollower\source\mcux_config.h" -fmerge-constants -fmacro-prefix-map="$(<D)/"= -mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb -D__REDLIB__ -fstack-usage -specs=redlib.specs -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@:%.o=%.o)" -MT"$(@:%.o=%.d)" -o "$@" "$<"
	@echo 'Finished building: $<'
	@echo ' '


clean: clean-board

clean-board:
	-$(RM) ./board/board.d ./board/board.o ./board/clock_config.d ./board/clock_config.o ./board/hardware_init.d ./board/hardware_init.o ./board/peripherals.d ./board/peripherals.o ./board/pin_mux.d ./board/pin_mux.o

.PHONY: clean-board

