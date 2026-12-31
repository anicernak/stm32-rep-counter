# Gym Rep Counter (STM32)

Firmware that counts bicep curls using an accelerometer, so you can focus on the exercise instead of on counting. It runs on an STM32L476 microcontroller and is written in C.

Individual project for the Embedded Systems course at ETH Zurich, December 2026. The application idea, both counting algorithms and the measurements are my own.

## How it works

1. The board reads the accelerometer over SPI at 100 Hz.
2. Once per second, two algorithms process the same 100 samples of the y-axis.
3. The counts are printed over UART, and an LED matrix shows the count as a bar.
4. After 10 seconds without a rep, the board goes into a low-power sleep mode (STOP2). A button press wakes it up for the next set.

## Two algorithms

| | A: threshold | B: moving average + peak detection |
|---|---|---|
| Idea | Counts when the signal rises above a fixed level, and re-arms when the arm is down | Smooths the last 10 samples, then counts when the signal drops far enough below its last peak |
| Accuracy (6 sets of 10 curls) | 98 % | 97 % |
| CPU cycles per sample | about 13 | about 43 |
| Time per second of data (80 MHz) | 16.8 µs | 53.6 µs |
| Board worn in a different orientation | 0 of 10 reps | 8 of 10 reps |

All cycle counts were measured with the Cortex-M4 cycle counter (DWT) in the Release build.

**What I learned**

- B costs about three times as many cycles as A, but copes much better when the board is worn differently, because it looks at relative changes instead of fixed levels.
- The choice of algorithm hardly affects battery life. In my estimate (40 mW active, 15 µW asleep, values given by the course), over 99 % of the energy goes into the time the board is awake waiting for the next sample.
- One counting error was a real bug: after waking up, old samples caused a phantom rep. Both algorithms are now reset on wake-up.

**Limitations:** all errors were one rep too many, some probably caused by jerky movements. The test set is small (60 curls), and only bicep curls are supported.

## Code

| Path | Content |
|---|---|
| `Core/Src/main.c` | The application: sensor access, both algorithms, sleep mode, accuracy test |
| `data/curls_10.csv` | Recorded accelerometer data (time in ms, x, y, z) |
| `Drivers/`, `cmake/`, `RepCounter.ioc` | STM32 HAL drivers and STM32CubeMX project files |

## Build

Requires CMake, Ninja and the `arm-none-eabi-gcc` toolchain.

```bash
cmake --preset Release
cmake --build --preset Release
```

Flash the resulting `rep_counter.elf` with STM32CubeProgrammer or an ST-Link debugger. The firmware expects the STM32 student board used in the course.

## Credits

The project is based on the course template by Philipp Schilk (ETH Zurich). The HAL and CMSIS drivers are by STMicroelectronics and Arm; their licenses are in the `Drivers` folder.
