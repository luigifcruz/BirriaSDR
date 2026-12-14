/* SPDX-License-Identifier: MIT
 * Copyright (c) 2026 m8n6
 *
 * The companion Linux driver checks event headers and exports raw Q,I slots.
 * Consume complete ICAP revolutions, never USB frames. Only the sample decoder
 * is shared with the USB path. Check the producer's exit status separately.
 */
#include "internal.h"
#include <stdio.h>
#include <unistd.h>

enum { BLOCKS = 32, BYTES = BLOCKS * BS_PAYLOAD_BYTES };
_Static_assert(BS_PACKET_SAMPLES == 2048 && BS_PAYLOAD_BYTES == 8192, "PCIe payload format");

/* A normal stop always ends on a 32-block boundary. Validate every slot before
 * emitting a revolution. The bridge cannot detect a missing whole revolution
 * after the producer has stripped sequence numbers.
 */
static int receive(void)
{
    static uint8_t raw[BYTES];
    static int16_t iq[2 * BLOCKS * BS_PACKET_SAMPLES];
    bool received = false;

    for (;;) {
        size_t n = fread(raw, 1, sizeof(raw), stdin);
        if (ferror(stdin)) {
            perror("reading PCIe stream");
            return 1;
        }
        if (!n && received)
            break;
        if (n != sizeof(raw)) {
            fprintf(stderr, "Empty or incomplete PCIe stream (%zu of %zu bytes)\n", n, sizeof(raw));
            return 1;
        }
        if (bs_decode_iq(raw, iq, BLOCKS * BS_PACKET_SAMPLES) < 0) {
            fprintf(stderr, "Invalid 14-bit PCIe sample slot\n");
            return 1;
        }
        if (fwrite(iq, 1, sizeof(iq), stdout) != sizeof(iq)) {
            perror("writing I/Q");
            return 1;
        }
        received = true;
    }
    if (fflush(stdout)) {
        perror("flushing I/Q");
        return 1;
    }
    return 0;
}

/* Refuse terminals, which would expose raw binary data or wait for keystrokes. */
int main(int argc, char **argv)
{
    if (argc != 1 || isatty(STDIN_FILENO) || isatty(STDOUT_FILENO)) {
        fprintf(stderr, "Usage: %s < capture.qi14 > capture.cs16\n", argv[0]);
        return 2;
    }
    return receive();
}
