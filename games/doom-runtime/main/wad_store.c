// SPDX-License-Identifier: GPL-2.0-or-later
#include "wad_store.h"
#include "w_file.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "miniz.h"
#else
#include <zlib.h>
#endif

enum { blockSize = 8192, maxWadSize = 32 * 1024 * 1024, entrySize = 16 };

typedef struct {
    wad_file_t base;
    FILE* stream;
    uint32_t* offsets;
    uint8_t* decoded;
    uint8_t* encoded;
    unsigned cachedBlock;
} WadStore;

extern wad_file_class_t stdc_wad_file;

#ifdef DOOM_EMBED_DEMOS
extern const uint8_t attractStart[] asm("_binary_attract_wad_start");
extern const uint8_t attractEnd[] asm("_binary_attract_wad_end");

static size_t readEmbedded(wad_file_t* file, unsigned offset, void* buffer, size_t bytes)
{
    if (offset >= file->length) {
        return 0;
    }
    if (bytes > file->length - offset) {
        bytes = file->length - offset;
    }
    memcpy(buffer, file->mapped + offset, bytes);
    return bytes;
}

static void closeEmbedded(wad_file_t* file)
{
    (void)file;
}

static wad_file_class_t embeddedFileClass = {NULL, closeEmbedded, readEmbedded};
static wad_file_t embeddedFile;
#endif

static uint32_t little32(const uint8_t* bytes)
{
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static bool readAt(FILE* stream, uint32_t offset, void* buffer, size_t bytes)
{
    return fseek(stream, (long)offset, SEEK_SET) == 0 &&
           fread(buffer, 1, bytes, stream) == bytes;
}

static void closeStore(wad_file_t* file)
{
    WadStore* store = (WadStore*)file;
    fclose(store->stream);
    free(store->offsets);
    free(store->decoded);
    free(store->encoded);
    free(store);
}

static bool loadIndex(WadStore* store, unsigned logicalSize, unsigned fileSize)
{
    if (logicalSize < 12 || logicalSize > maxWadSize) {
        return false;
    }
    const unsigned blocks = (logicalSize + blockSize - 1) / blockSize;
    const unsigned indexSize = 4 * (blocks + 1);
    const unsigned firstOffset = 8 + indexSize;
    if (firstOffset >= fileSize) {
        return false;
    }
    store->offsets = malloc(indexSize);
    store->decoded = malloc(blockSize);
    store->encoded = malloc(blockSize);
    if (!store->offsets || !store->decoded || !store->encoded) {
        return false;
    }
    if (!readAt(store->stream, 8, store->offsets, indexSize)) {
        return false;
    }
    unsigned previous = firstOffset;
    for (unsigned i = 0; i <= blocks; ++i) {
        const uint32_t offset = little32((const uint8_t*)&store->offsets[i]);
        const unsigned limit = i == blocks ? logicalSize - (blocks - 1) * blockSize : blockSize;
        if (offset > fileSize || (i == 0 && offset != firstOffset) ||
            (i != 0 && (offset <= previous || offset - previous > limit))) {
            return false;
        }
        store->offsets[i] = offset;
        previous = offset;
    }
    store->base.length = logicalSize;
    return previous == fileSize;
}

static wad_file_t* openStore(char* path)
{
#ifdef DOOM_EMBED_DEMOS
    if (strcmp(path, "embedded-attract.wad") == 0) {
        embeddedFile.file_class = &embeddedFileClass;
        embeddedFile.mapped = (uint8_t*)attractStart;
        embeddedFile.length = (uintptr_t)attractEnd - (uintptr_t)attractStart;
        return &embeddedFile;
    }
#endif
    FILE* stream = fopen(path, "rb");
    if (!stream) {
        return NULL;
    }
    WadStore* store = calloc(1, sizeof(*store));
    if (!store) {
        fclose(stream);
        return NULL;
    }
    store->stream = stream;
    store->base.file_class = &stdc_wad_file;
    store->cachedBlock = UINT32_MAX;
    const long length = fseek(stream, 0, SEEK_END) == 0 ? ftell(stream) : -1;
    uint8_t header[8];
    if (length < 12 || length > maxWadSize || !readAt(stream, 0, header, sizeof(header))) {
        closeStore(&store->base);
        return NULL;
    }
    store->base.length = (unsigned)length;
    if (memcmp(header, "DWZ2", 4) == 0 && !loadIndex(store, little32(header + 4), (unsigned)length)) {
        closeStore(&store->base);
        return NULL;
    }
    return &store->base;
}

static bool loadBlock(WadStore* store, unsigned block)
{
    if (store->cachedBlock == block) {
        return true;
    }
    store->cachedBlock = UINT32_MAX;
    const unsigned offset = store->offsets[block];
    const unsigned storedBytes = store->offsets[block + 1] - offset;
    unsigned bytes = store->base.length - block * blockSize;
    if (bytes > blockSize) {
        bytes = blockSize;
    }
    if (storedBytes == bytes) {
        if (!readAt(store->stream, offset, store->decoded, bytes)) {
            return false;
        }
    } else {
        if (!readAt(store->stream, offset, store->encoded, storedBytes)) {
            return false;
        }
#ifdef ESP_PLATFORM
        if (tinfl_decompress_mem_to_mem(store->decoded, bytes, store->encoded, storedBytes,
                                       TINFL_FLAG_PARSE_ZLIB_HEADER) != bytes) {
            return false;
        }
#else
        uLongf decodedBytes = bytes;
        if (uncompress(store->decoded, &decodedBytes, store->encoded, storedBytes) != Z_OK ||
            decodedBytes != bytes) {
            return false;
        }
#endif
    }
    store->cachedBlock = block;
    return true;
}

static size_t readStore(wad_file_t* file, unsigned offset, void* buffer, size_t bytes)
{
    WadStore* store = (WadStore*)file;
    if (offset >= file->length) {
        return 0;
    }
    if (bytes > file->length - offset) {
        bytes = file->length - offset;
    }
    if (!store->offsets) {
        return fseek(store->stream, (long)offset, SEEK_SET) == 0
            ? fread(buffer, 1, bytes, store->stream) : 0;
    }
    size_t copied = 0;
    while (copied < bytes) {
        const unsigned block = offset / blockSize;
        const unsigned within = offset % blockSize;
        const size_t available = blockSize - within;
        const size_t chunk = bytes - copied < available ? bytes - copied : available;
        if (!loadBlock(store, block)) {
            break;
        }
        memcpy((uint8_t*)buffer + copied, store->decoded + within, chunk);
        offset += chunk;
        copied += chunk;
    }
    return copied;
}

wad_file_class_t stdc_wad_file = {openStore, closeStore, readStore};

static bool checkDirectory(wad_file_t* file)
{
    uint8_t header[12];
    if (readStore(file, 0, header, sizeof(header)) != sizeof(header) ||
        memcmp(header, "IWAD", 4) != 0) {
        return false;
    }
    const uint32_t count = little32(header + 4);
    uint32_t offset = little32(header + 8);
    if (offset < sizeof(header) || offset > file->length || !count || count > 65536 ||
        count > (file->length - offset) / entrySize) {
        return false;
    }
    for (uint32_t i = 0; i < count; ++i, offset += entrySize) {
        uint8_t entry[entrySize];
        if (readStore(file, offset, entry, sizeof(entry)) != sizeof(entry)) {
            return false;
        }
        const uint32_t start = little32(entry);
        const uint32_t size = little32(entry + 4);
        if (size && (start > file->length || size > file->length - start)) {
            return false;
        }
    }
    return true;
}

bool validIwad(const char* path)
{
    wad_file_t* file = openStore((char*)path);
    if (!file) {
        return false;
    }
    const bool valid = checkDirectory(file);
    closeStore(file);
    return valid;
}
