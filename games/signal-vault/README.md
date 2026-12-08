# Signal Vault

An original first-person touchscreen course for the Waveshare ESP32-S3-Touch-AMOLED-1.75C. Aim at the cyan signal until the crosshair turns green. Approach the amber door and aim at it until **Use door** appears. Tap it, then walk through to complete the course.

Drag one finger below the view. Up and down move forward and backward. Left and right turn, and a diagonal drag does both. Lift your finger to stop. Tap **Replay** after completing the course.

## Build and verify

Use ESP-IDF v5.5.5 and run from the repository root.

```sh
idf.py -C games/signal-vault build
cmake -S games/signal-vault/tests -B build/signal-vault-host
cmake --build build/signal-vault-host
ctest --test-dir build/signal-vault-host --output-on-failure
```

For a dedicated board, use `idf.py -C games/signal-vault -p PORT flash monitor`. Its standalone USB flash bundle writes a partition table. On a board running the EspHub launcher, use an EspHub-compatible application image built for the board's existing layout.

Enable **Signal Vault → Show touch diagnostics** in `idf.py -C games/signal-vault menuconfig` to show the last touchscreen coordinates, contact state, and the count of action taps delivered to the game.

On hardware, hold a diagonal drag and release near a wall. Scan the signal, then aim at the nearby door and tap **Use door**. Complete and replay the course. The firmware prints achieved FPS and peak update-and-flush time every five seconds. Screen readability and touch-to-visible delay require a physical test.
