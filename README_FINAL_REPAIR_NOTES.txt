Visibility Sensor STM32F407 - repair notes
==========================================

This package is based on the user-provided STM32CubeIDE project ZIP.

Changes in this repair pass:
1. Removed the duplicate amplifier x10 mapping. A=0,B=0,C=1 (binary 001)
   remains the single x10 selection. A=1,B=1,C=0 (binary 110) is reserved
   and HW_SetAmplifier rejects it. No undocumented gain value is assigned.
2. main.c now calls VisibilitySensor_Task() from the foreground loop.
3. TIM1_CH1 PWM output is started after peripheral initialization.
4. Sampling timer TIM8 is started/stopped using PWM channel 1 because its
   TRGO source is OC1REF; starting only the TIM base counter does not ensure
   the configured OC1REF trigger is active.
5. UART command parser now includes PULSE, PULSESTOP, and PULSESTATUS.
6. Removed a no-op snprintf from TEST1.
7. Added ADC1 DMA full-completion dispatch so finite V4 DMA capture can set
   dmaDone, while Pulse Mode retains half/full buffer notifications.
8. RX contamination capture temporarily switches ADC1 common mode to
   independent, samples PC5/ADC1_IN15, then restores ADC1_IN1, ADC2_IN2,
   and dual regular simultaneous mode with DMA access mode 2.
9. DMA mode changes use abort/deinit/init rather than changing Init.Mode
   and reinitializing an active DMA stream.

Important validation limits:
- This environment did not have arm-none-eabi-gcc installed, so this package
  has NOT been proven by a fresh STM32 target build here.
- No physical STM32F407 board, sensor analog front-end, or oscilloscope was
  available for hardware validation.
- Pulse I/Q thresholds and baseline/noise constants remain initial bench
  parameters, not meteorologically calibrated thresholds.
- TIM1/TIM8 synchronization, actual 900 Hz optical drive, 18 kHz sampling,
  ADC packed-word ordering, PC5 restoration, and amplifier analog gain ratios
  must be verified on the actual board with the schematic and oscilloscope.
- The reserved 110 amplifier code is deliberately disabled until the actual
  resistor/switch network confirms what gain that state produces.

Build in STM32CubeIDE, inspect Problems/Console, then test first with LEDs and
ADC inputs safely disconnected or at known voltages. Do not connect the sensor
front-end until analog pin voltage range (0..VDDA) and switching sequence are
verified.

Amplifier gain code table after duplicate removal:
A B C | multiplier | status
0 0 0 | x1         | enabled
1 0 0 | x2         | enabled
0 1 0 | x5         | enabled
0 0 1 | x10        | enabled (only x10 state)
1 0 1 | x20        | enabled
0 1 1 | x50        | enabled
1 1 0 | reserved   | disabled (previous duplicate x10)
1 1 1 | x100       | enabled

The hardware resistor/switch network must confirm the measured multipliers.


Additional bench-test update: B1 USER button + PC6 marker
========================================================
10. STM32F4-Discovery blue B1 USER button (PA0, active HIGH) is configured
    as a readable GPIO input. A 30 ms stable-state debounce starts one full
    TEST measurement on each press; holding the button does not repeat TEST.
11. PC6 remains a one-shot GPIO acquisition marker. It is HIGH while the
    first TIM8 OC1 compare/TRGO event is awaited, then LOW. Trigger the
    Rigol on PC6 rising edge to capture the beginning of each capture.
12. TIM8 channel 1 is started internally with HAL_TIM_PWM_Start so its
    OC1REF can drive the configured internal TRGO; PC6 is not connected to
    the TIM8_CH1 alternate-function output. TIM8 PWM is stopped after each
    finite capture.
13. Press the blue B1 button to launch TEST; no USART terminal or USB-TTL
    adapter is required for this bench test. USART3 command control remains
    available as before.

Validation note: these source changes have not been built with the user's
STM32CubeIDE toolchain or tested on the physical board in this environment.
Build the project before flashing. If PC6 does not pulse, inspect the first
TIM8 CC1/TRGO event and the ADC capture start path.
