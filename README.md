# Air Hockey: Human vs. Robot

Play air hockey with your mouse against a robot opponent: either a two-link robot arm or a four-wheel mobile robot.

## Build and run

Works on **macOS**, **Windows** and **Linux**. Requirements:

- **macOS:** Xcode Command Line Tools (`xcode-select --install`) and CMake 3.16+ (`brew install cmake`)
- **Windows:** Visual Studio 2019+ with "Desktop development with C++" (includes CMake), or MinGW-w64 g++ plus
  CMake from https://cmake.org/download/
- **Linux (Ubuntu/Debian):**
  `sudo apt install build-essential cmake libx11-dev libgl1-mesa-dev libglu1-mesa-dev libasound2-dev`

From the project root:

```
cmake -S . -B build                 # configure (first time only)
cmake --build build --target run    # compile and run the game
```

- The game must run from the project root so it can find `assets/sounds/`. The `run` target does this for you. To
  start the executable yourself, run it from the project root (`./build/airhockey` on macOS and Linux,
  `build\Debug\airhockey.exe` with Visual Studio, `build\airhockey.exe` with MinGW).
- To use MinGW on Windows, configure with `cmake -S . -B build -G "MinGW Makefiles"`.
- To start over from a clean build, delete the `build/` folder and configure again.

## External toolkits

These are the only tools used that weren't provided in class:

- **CMake 3.16+** (build system): https://cmake.org/download/ (macOS: `brew install cmake`; Visual Studio
  already includes it)
- **MinGW-w64** (optional, only to build on Windows without Visual Studio): https://www.mingw-w64.org/downloads/
- **Linux only:** the X11, OpenGL/GLU and ALSA development packages used by the course's Linux library, from the
  system package manager: `sudo apt install libx11-dev libgl1-mesa-dev libglu1-mesa-dev libasound2-dev`

Everything else (FsSimpleWindow, YsSimpleSound, ysglfont, OpenGL) is from class and included in `lib/`.

## How to play

You control the **blue mallet** on the bottom half of the table. The robot controls the **red mallet** on the top
half. Knock the puck into the robot's goal at the top and defend your goal at the bottom.

### Title screen

Choose an opponent and a difficulty, then start the game.

| Input | Action |
|---|---|
| `UP` / `DOWN` | Move between Opponent, Difficulty, Start and Quit |
| `LEFT` / `RIGHT` | Change the opponent or the difficulty |
| `ENTER` or `SPACE` | Select the highlighted item (on Opponent or Difficulty, switches to the next choice) |
| `S` | Start the game |
| `ESC` or `Q` | Quit |
| Mouse | Hover to highlight, click to change or select |

- **Opponent:** **Robot Arm** (a two-link arm on a pedestal behind the robot's goal) or **Mobile Robot** (a
  four-wheel omni-drive base that drives around the robot's half).
- **Difficulty:** **Easy**, **Medium** or **Hard**. Harder robots move faster and attack more often.

### During a game

| Input | Action |
|---|---|
| Mouse | Move your mallet. It follows the cursor, but stays on your half of the table and has a top speed. |
| `R` | Re-serve the puck if it gets stuck (no score change) |
| `D` | Turn the debug view on or off (shows the robot's defense line, its target and the shots it considered) |
| `ESC` | End the game and return to the title screen |

The score and these controls are also shown on the panel to the right of the table.

### Rules

- The first player to score **7 goals** wins.
- The puck starts at center ice. After a goal, play pauses for 3 seconds, then the puck is served on the half of
  the player who was just scored on.
- Your mallet can't cross the center line, and the robot stays on its own half.
- When the game ends, the result stays on screen for 12 seconds before returning to the title screen. Press
  `SPACE` or `ENTER` to return sooner.

## Test programs

Each file in `tests/` is a separate program with its own `main`, used to test one component on its own. They're
not built by default. From the project root:

```
cmake --build build --target run_<TEST_NAME>    # build and run one test, e.g. run_opponent_test
cmake --build build --target <TEST_NAME>        # build only, e.g. opponent_test
```

Available tests: `opponent_test`, `table_test`, `robotarm_test`, `mobile_robot_test`.

Some tests print results to the terminal before opening a window. Press `ESC` to close a test's window.

## Developer notes

The libraries are in `lib/windows/`, `lib/macosx/` and `lib/linux/`; CMake picks the right folder for your
OS. `lib/ysglfontdata.c/.h` is shared by all three.

Changes we made to the libraries (re-apply them if you replace these files with a fresh copy):

- `lib/macosx/fssimplewindowobjc.m`: `FsOpenWindowC` calls
  `[NSApp setActivationPolicy:NSApplicationActivationPolicyRegular]` before `activateIgnoringOtherApps`. Without
  it, newer macOS versions don't give keyboard focus to a program started from a terminal, and keys go to the
  terminal instead of the game.
- `lib/macosx/fssimplewindowobjc.m` and `fssimplewindowcpp.cpp`: added `FsMakeFullScreenC`, which switches the
  window to macOS's native full screen (`toggleFullScreen`), and made `FsMakeFullScreen` call it (it was empty).
- `lib/windows/yssimplesound.cpp`: a debug `printf` prints the window handle with `%p` and `(void *)hWnd` instead
  of `%08x` and `(int)hWnd`. Casting a 64-bit pointer to `int` is an error in MinGW g++ (Visual Studio only warns).

The game is laid out for a 1100 x 1240 area and scales down to fit smaller windows (`GetViewScale`, `GetViewSize`
and `WindowToView` in `src/shared.h`).
