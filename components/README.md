# Shared ESP-IDF components

Use this directory for code shared by games, such as adapting the board's display, touch, or audio APIs. Start with the [Waveshare board support component](../docs/board.md#board-support) and extract local helpers when a second game can reuse them.

Each shared component has its own `CMakeLists.txt` with `idf_component_register()`. A game sets `EXTRA_COMPONENT_DIRS` to the component directories it uses before including ESP-IDF's `project.cmake`, then declares the dependencies in its own component registration.

Keep game rules, level data, and game-specific rendering in the corresponding game directory. Shared components can depend on ESP-IDF and board libraries.
