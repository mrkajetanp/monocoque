/*
 * mozaphf_query - Manual hardware probe for MOZA PHF query/reply behaviour
 *
 * Usage: mozaphf_query <port|auto> [pedal 1-3] [slot 0-8]
 *
 * Example: mozaphf_query auto 2 1
 *   Sends one sub-command 0x02 query for brake/slot 1 and prints whatever
 *   the box sends back, in hex.
 *
 * Build (not built by CMake, compile manually):
 *   gcc -o mozaphf_query mozaphf_query.c \
 *       ../../src/monocoque/devices/serial/moza_phf_protocol.c \
 *       -I../../src -lserialport
 *
 * moza_phf_init() never queries the box, so nothing else exercises the reply
 * direction. Never enables a slot, so it cannot move a motor.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <libserialport.h>

#include "../../src/monocoque/devices/serial/moza_phf_protocol.h"

static void print_hex(const char *label, const uint8_t *data, size_t len)
{
    printf("%s (%zu bytes): ", label, len);
    for (size_t i = 0; i < len; i++)
        printf("%02x ", data[i]);
    printf("\n");
}

static struct sp_port *find_phf_port(void)
{
    struct sp_port **ports;
    if (sp_list_ports(&ports) != SP_OK)
    {
        fprintf(stderr, "Error listing ports\n");
        return NULL;
    }

    struct sp_port *found = NULL;
    for (int i = 0; ports[i] != NULL; i++)
    {
        int vid, pid;
        if (sp_get_port_usb_vid_pid(ports[i], &vid, &pid) == SP_OK
            && vid == MOZA_PHF_USB_VID && pid == MOZA_PHF_USB_PID)
        {
            sp_copy_port(ports[i], &found);
            printf("Found PHF at %s (VID=%04X PID=%04X)\n",
                   sp_get_port_name(ports[i]), vid, pid);
            char *mfr  = sp_get_port_usb_manufacturer(ports[i]);
            char *prod = sp_get_port_usb_product(ports[i]);
            char *ser  = sp_get_port_usb_serial(ports[i]);
            if (mfr)  printf("  Manufacturer: %s\n", mfr);
            if (prod) printf("  Product: %s\n", prod);
            if (ser)  printf("  Serial: %s\n", ser);
            break;
        }
    }

    sp_free_port_list(ports);
    return found;
}

int main(int argc, char *argv[])
{
    if (argc < 2 || argc > 4)
    {
        fprintf(stderr, "Usage: %s <port|auto> [pedal 1-3] [slot 0-8]\n", argv[0]);
        fprintf(stderr, "\nPedals: 1=Throttle, 2=Brake, 3=Clutch (default 2)\n");
        fprintf(stderr, "Slots:  0-8 (default 1 = ABS)\n");
        return 1;
    }

    const char *port_arg = argv[1];
    int pedal = (argc > 2) ? atoi(argv[2]) : 2;
    int slot  = (argc > 3) ? atoi(argv[3]) : 1;

    if (pedal < 1 || pedal > 3)
    {
        fprintf(stderr, "Invalid pedal %d (must be 1-3)\n", pedal);
        return 1;
    }
    if (slot < 0 || slot > 8)
    {
        fprintf(stderr, "Invalid slot %d (must be 0-8)\n", slot);
        return 1;
    }

    struct sp_port *port = NULL;
    if (strcmp(port_arg, "auto") == 0)
    {
        port = find_phf_port();
        if (!port)
        {
            fprintf(stderr, "Could not find MOZA PHF device\n");
            return 1;
        }
    }
    else if (sp_get_port_by_name(port_arg, &port) != SP_OK)
    {
        fprintf(stderr, "Could not find port %s\n", port_arg);
        return 1;
    }

    if (sp_open(port, SP_MODE_READ_WRITE) != SP_OK)
    {
        fprintf(stderr, "Could not open port %s\n", sp_get_port_name(port));
        sp_free_port(port);
        return 1;
    }

    sp_set_baudrate(port, MOZA_PHF_BAUD);
    sp_set_bits(port, 8);
    sp_set_parity(port, SP_PARITY_NONE);
    sp_set_stopbits(port, 1);
    sp_set_flowcontrol(port, SP_FLOWCONTROL_NONE);

    printf("Port: %s\n", sp_get_port_name(port));
    printf("Querying pedal=%d slot=%d\n", pedal, slot);

    /* Clear anything stale so the reply we print is a reply to our frame */
    sp_flush(port, SP_BUF_INPUT);

    uint8_t frame[MOZA_PHF_MAX_FRAME_SIZE];
    size_t len = moza_phf_build_query((uint8_t)pedal, (uint8_t)slot,
                                      frame, sizeof(frame));
    if (len == 0)
    {
        fprintf(stderr, "Failed to build query frame\n");
        sp_close(port);
        sp_free_port(port);
        return 1;
    }

    print_hex("Sent ", frame, len);
    if (sp_blocking_write(port, frame, len, 200) < 0)
    {
        fprintf(stderr, "Write failed\n");
        sp_close(port);
        sp_free_port(port);
        return 1;
    }

    /* Poll for a reply for up to ~1s, printing whatever arrives */
    uint8_t buf[128];
    size_t total = 0;
    int silent_polls = 0;
    for (int i = 0; i < 20 && total < sizeof(buf); i++)
    {
        usleep(50000); /* 50ms */
        int waiting = sp_input_waiting(port);
        if (waiting > 0)
        {
            int n = sp_nonblocking_read(port, buf + total, sizeof(buf) - total);
            if (n > 0)
            {
                total += (size_t)n;
                silent_polls = 0;
                continue;
            }
        }
        /* stop early once input has arrived and then gone quiet */
        if (total > 0 && ++silent_polls >= 3)
            break;
    }

    if (total > 0)
    {
        print_hex("Reply", buf, total);
        printf("\nExpected reply shape per the protocol notes:\n");
        printf("  7e 0b cd 21 01 02 PD SL EN RH RL FH FL SH SL CK\n");
        printf("  (RH RL = remaining ms; approximate, meaningless for slots 4/8)\n");
        if (total >= 4 && buf[0] == 0x7e && buf[2] == 0xcd && buf[3] == 0x21)
            printf("Header matches (7e .. cd 21).\n");
        else
            printf("NOTE: header does NOT match the documented reply shape.\n");
    }
    else
    {
        printf("No reply within ~1s.\n");
        printf("That is information, not necessarily a failure: it would mean the\n");
        printf("box does not answer queries on the direct-USB envelope. Record it.\n");
    }

    sp_close(port);
    sp_free_port(port);
    printf("Done.\n");
    return 0;
}
