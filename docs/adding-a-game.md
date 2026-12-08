# Adding a game

Choose a lowercase, kebab-case game ID and create an ESP-IDF project under `games/<game-id>/`.

```text
games/my-game/
├── README.md
├── CMakeLists.txt
├── sdkconfig.defaults
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml
│   └── ...                    # Entry point, gameplay, and rendering
├── assets/                    # If the game ships assets
└── tests/                     # If the game needs local tests
```

Keep rules and state separate from device I/O so gameplay can be exercised on a host and reused by a future launcher. Keep assets beside the game that uses them and document their source and license. Declare managed dependencies in `main/idf_component.yml` as needed and commit the resulting `dependencies.lock` for reproducible application builds.

Activate the game's documented ESP-IDF version and build from the repository root.

```sh
game=games/my-game
idf.py -C "$game" set-target esp32s3
idf.py -C "$game" build
```

In the game's README, include its controls, ESP-IDF version, and the supported build and installation commands. Link that README from the [game catalog](../games/README.md).
