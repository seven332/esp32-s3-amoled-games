// SPDX-License-Identifier: GPL-2.0-or-later
#include "controls.h"
#include "wad_store.h"

#include <array>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <vector>

#include <zlib.h>

extern "C" {
#include "w_file.h"
extern wad_file_class_t stdc_wad_file;
}

namespace {
using namespace doom_runtime;

void require(bool passes, const char* message)
{
    if (!passes) {
        std::fprintf(stderr, "%s\n", message);
        std::exit(1);
    }
}

void expect(Controls& controls, std::int64_t now, std::initializer_list<KeyEvent> expected,
            Mode mode = Mode::game, bool boot = false)
{
    for (const auto& wanted : expected) {
        const auto next = controls.next(now, mode, boot);
        require(next && next->key == wanted.key && next->down == wanted.down, "Unexpected input edge");
    }
    require(!controls.next(now, mode, boot), "Unexpected additional input edge");
}

void testControls()
{
    Controls controls;
    controls.touch({true, 210, 300}, 10000, Mode::game);
    controls.touch({true, 240, 245}, 16000, Mode::game);
    expect(controls, 16000, {{Key::up, true}, {Key::right, true}, {Key::run, true}});
    expect(controls, 20000, {{Key::fire, true}}, Mode::game, true);
    expect(controls, 137000, {{Key::up, false}, {Key::right, false}, {Key::run, false}}, Mode::game, true);
    controls.touch({true, 300, 402}, 138000, Mode::game);
    controls.touch({true, 270, 350}, 148000, Mode::game);
    expect(controls, 150000, {{Key::up, true}, {Key::left, true}, {Key::run, true}});
    controls.touch({false, 0, 0}, 160000, Mode::game);
    expect(controls, 160000, {{Key::up, false}, {Key::left, false}, {Key::run, false}}, Mode::game, true);
    expect(controls, 209000, {});
    expect(controls, 220000, {{Key::fire, false}});

    controls.touch({true, 320, 64}, 221000, Mode::game);
    controls.touch({false, 0, 0}, 224000, Mode::game);
    require(controls.strafing(), "Strafe should toggle on one press");
    controls.touch({true, 210, 300}, 230000, Mode::game);
    controls.touch({true, 170, 307}, 236000, Mode::game);
    expect(controls, 236000, {{Key::strafeLeft, true}});
    controls.touch({false, 0, 0}, 240000, Mode::game);
    expect(controls, 240000, {{Key::strafeLeft, false}});
    controls.touch({true, 160, 400}, 245000, Mode::menu);
    controls.touch({false, 0, 0}, 246000, Mode::menu);
    // A render stall can delay consumption without making this contact stale.
    expect(controls, 345000, {{Key::select, true}}, Mode::menu);
    expect(controls, 400000, {}, Mode::menu);
    expect(controls, 415000, {{Key::select, false}}, Mode::menu);
}

void writeFile(const char* path, const std::vector<unsigned char>& bytes)
{
    FILE* file = std::fopen(path, "wb");
    require(file && std::fwrite(bytes.data(), 1, bytes.size(), file) == bytes.size(), "Fixture write failed");
    require(std::fclose(file) == 0, "Fixture close failed");
}

void put32(std::vector<unsigned char>& data, unsigned offset, unsigned value)
{
    for (unsigned i = 0; i < 4; ++i) {
        data[offset + i] = (value >> (i * 8)) & 0xff;
    }
}

void testWad(unsigned block, unsigned char version)
{
    const unsigned directory = block - 4;
    std::vector<unsigned char> original(block + 96, 0xcc);
    original[0] = 'I'; original[1] = 'W'; original[2] = 'A'; original[3] = 'D';
    put32(original, 4, 1);
    put32(original, 8, directory);
    put32(original, directory, 12);
    put32(original, directory + 4, 128);
    writeFile("test-raw.wad", original);
    require(validIwad("test-raw.wad"), "Valid raw IWAD rejected");

    std::vector<unsigned char> compressed(compressBound(block));
    uLongf encodedSize = compressed.size();
    require(compress2(compressed.data(), &encodedSize, original.data(), block, 9) == Z_OK,
            "Fixture compression failed");
    compressed.resize(encodedSize);
    std::vector<unsigned char> packed(20);
    packed[0] = 'D'; packed[1] = 'W'; packed[2] = 'Z'; packed[3] = version;
    put32(packed, 4, original.size());
    put32(packed, 8, packed.size());
    put32(packed, 12, packed.size() + compressed.size());
    put32(packed, 16, packed.size() + compressed.size() + original.size() - block);
    packed.insert(packed.end(), compressed.begin(), compressed.end());
    packed.insert(packed.end(), original.begin() + block, original.end());
    writeFile("test-packed.wad", packed);
    require(validIwad("test-packed.wad"), "Directory spanning compressed and stored blocks rejected");
    char path[] = "test-packed.wad";
    wad_file_t* file = stdc_wad_file.OpenFile(path);
    require(file && file->length == original.size(), "Incorrect logical WAD size");
    std::vector<unsigned char> unpacked(original.size());
    const auto read = stdc_wad_file.Read(file, 0, unpacked.data(), unpacked.size());
    stdc_wad_file.CloseFile(file);
    require(read == original.size() && unpacked == original, "Packed read lost bytes across blocks");

    put32(packed, 12, 4);
    writeFile("test-packed.wad", packed);
    require(!validIwad("test-packed.wad"), "Overlapping index accepted");
    put32(original, directory + 4, UINT32_MAX);
    writeFile("test-raw.wad", original);
    require(!validIwad("test-raw.wad"), "Out-of-bounds lump accepted");
    std::remove("test-raw.wad");
    std::remove("test-packed.wad");
}
}

int main()
{
    testControls();
    testWad(32768, '1');
    testWad(8192, '2');
}
