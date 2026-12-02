# Air Hockey: Human vs. Robot

## Build and run

Works on **macOS**, **Windows** and **Linux**. Requirements:

- **macOS:** Xcode Command Line Tools (`xcode-select --install`) and CMake 3.16+ (`brew install cmake`)
- **Windows:** Visual Studio 2019+ with "Desktop development with C++" (includes CMake), or MinGW-w64 g++ plus
  CMake from https://cmake.org/download/
- **Linux (Ubuntu/Debian):**
  `sudo apt install build-essential cmake libx11-dev libgl1-mesa-dev libglu1-mesa-dev libasound2-dev`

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

### Test programs

Each file in `tests/` is a separate program with its own `main`. They're not built by default:

```
cmake --build build --target run_<TEST_NAME>    # build and run one test, e.g. run_opponent_test
cmake --build build --target <TEST_NAME>        # build only, e.g. opponent_test
```

Available tests: `opponent_test`, `table_test`, `robotarm_test`, `mobile_robot_test`.

### Compile and run

```
cmake --build build --target run_<TEST_NAME>   # checks, then the window
cmake --build build --target <TEST_NAME>       # build only
./build/<TEST_NAME> check                      # checks only (macOS path; see "Build and run")
```

### Keys in the scenario window

| Key | Action |
|---|---|
| `1` | Fast shot at the robot's goal (expect DEFEND: block at the defense line) |
| `2` | Slow puck on the robot's half (expect ATTACK, strike, RECOVER) |
| `3` | Same, with the human mallet blocking the middle (expect a bank shot) |
| `4` | Puck stays on the human's half (expect GUARD, shifted toward the puck) |
| `SPACE` | Replay the current scenario |
| `T` | Switch robot: FakeRobot / MobileRobot |
| `E` / `M` / `H` | Difficulty: Easy / Medium / Hard |
| `ESC` | Quit |

On screen: mode, robot and difficulty at the top; the scenario, the expected result and the actual result in
the middle. Gray line = predicted puck path, red line = defense line, orange ring = robot's current target,
in ATTACK green/pink lines = usable/blocked candidate shots and the thick green line = chosen shot.
