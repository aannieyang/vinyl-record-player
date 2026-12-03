// Draw a JPEG album cover on the VGA screen (see cover.c).
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define COVER_SIZE 480   // the cover area: 480x480, centered on 640x480

// Scratch RAM cover_show needs: one band of decoded rows (480 x 16, RGB).
#define COVER_WORK_BYTES (COVER_SIZE * 16 * 3)

// Decode a baseline JPEG and draw it, dithered to 8 colors, centered in the
// cover area. `work` is COVER_WORK_BYTES of scratch RAM, 4-byte aligned.
// Returns false (and prints why) if the JPEG can't be decoded.
bool cover_show(const uint8_t *jpeg, size_t len, void *work);
