# ESP32-S3 AMOLED Games

A collection of standalone games for the Waveshare ESP32-S3-Touch-AMOLED-1.75C. Each game builds its own firmware so you can work on and install games individually.

## Games

The [game catalog](games/README.md) lists each game's controls, build instructions, and installation options.

## Repository layout

| Directory | Contents |
| --- | --- |
| [`games/`](games/) | One ESP-IDF project per game, with its own source, assets, and tests. |
| [`components/`](components/) | Reusable ESP-IDF components such as display, touch, and audio support. |
| [`docs/`](docs/) | Board reference and the guide for adding games. |

See the [board reference](docs/board.md) for hardware details and [Adding a game](docs/adding-a-game.md) for the project layout and build commands.
