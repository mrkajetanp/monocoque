/*
 * mozaphf_buzz - Manual hardware test tool for MOZA PHF
 *
 * Usage: mozaphf_buzz <port|auto> <pedal 1-3> <slot 0-8> <hz> <strength%> <seconds>
 *
 * Example: mozaphf_buzz auto 2 1 50 30 3
 *   Sends 50Hz vibration at 30% strength to brake pedal slot 1 for 3 seconds.
 *
 * Build (not built by CMake, compile manually):
 *   gcc -o mozaphf_buzz mozaphf_buzz.c \
 *       ../../src/monocoque/devices/serial/moza_phf_protocol.c \
 *       -I../../src -lserialport
 *
 * The tool uses 'auto' to scan for the PHF (VID 0x346E, PID 0x002F).
 * Streams 100ms frames every 20ms, then sends a stop frame (including on SIGINT).
 * Prints any reply frames in hex.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include <libserialport.h>

#include "../../src/monocoque/devices/serial/moza_phf_protocol.h"

static volatile int running = 1;
static struct sp_port *port = NULL;

static void sigint_handler(int sig)
{
    (void)sig;
    running = 0;
}

static void print_hex(const char *label, const uint8_t *data, size_t len)
{
    printf("%s: ", label);
    for (size_t i = 0; i < len; i++)
        printf("%02x ", data[i]);
    printf("\n");
}

static struct sp_port *find_phf_port(void)
{
    struct sp_port **ports;
    enum sp_return result = sp_list_ports(&ports);

    if (result != SP_OK)
    {
        fprintf(stderr, "Error listing ports\n");
        return NULL;
    }

    struct sp_port *found = NULL;
    for (int i = 0; ports[i] != NULL; i++)
    {
        int vid, pid;
        enum sp_return r = sp_get_port_usb_vid_pid(ports[i], &vid, &pid);
        if (r == SP_OK && vid == MOZA_PHF_USB_VID && pid == MOZA_PHF_USB_PID)
        {
            sp_copy_port(ports[i], &found);
            printf("Found PHF at %s (VID=%04X PID=%04X)\n",
                   sp_get_port_name(ports[i]), vid, pid);

            char *mfr = sp_get_port_usb_manufacturer(ports[i]);
            char *prod = sp_get_port_usb_product(ports[i]);
            char *ser = sp_get_port_usb_serial(ports[i]);
            if (mfr) printf("  Manufacturer: %s\n", mfr);
            if (prod) printf("  Product: %s\n", prod);
            if (ser) printf("  Serial: %s\n", ser);
            break;
        }
    }

    sp_free_port_list(ports);
    return found;
}

static void drain_and_print_replies(void)
{
    uint8_t buf[64];
    int waiting = sp_input_waiting(port);
    if (waiting > 0)
    {
        int n = sp_nonblocking_read(port, buf, sizeof(buf));
        if (n > 0)
            print_hex("Reply", buf, (size_t)n);
    }
}

int main(int argc, char *argv[])
{
    if (argc != 7)
    {
        fprintf(stderr, "Usage: %s <port|auto> <pedal 1-3> <slot 0-8> <hz> <strength%%> <seconds>\n", argv[0]);
        fprintf(stderr, "\nPedals: 1=Throttle, 2=Brake, 3=Clutch\n");
        fprintf(stderr, "Slots: 0=TC, 1=ABS, 2=Lockup, 3=Threshold, 4=Engine, 5=Clutch, 6=Gear, 7=Slip, 8=Texture\n");
        return 1;
    }

    const char *port_arg = argv[1];
    int pedal = atoi(argv[2]);
    int slot = atoi(argv[3]);
    int hz = atoi(argv[4]);
    int strength_pct = atoi(argv[5]);
    int seconds = atoi(argv[6]);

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
    if (hz < 10 || hz > 100)
    {
        fprintf(stderr, "Warning: hz %d will be clamped to 10-100\n", hz);
    }
    if (strength_pct < 0 || strength_pct > 100)
    {
        fprintf(stderr, "Invalid strength %d%% (must be 0-100)\n", strength_pct);
        return 1;
    }

    /* Find or open port */
    if (strcmp(port_arg, "auto") == 0)
    {
        port = find_phf_port();
        if (!port)
        {
            fprintf(stderr, "Could not find MOZA PHF device\n");
            return 1;
        }
    }
    else
    {
        if (sp_get_port_by_name(port_arg, &port) != SP_OK)
        {
            fprintf(stderr, "Could not find port %s\n", port_arg);
            return 1;
        }
    }

    /* Open port */
    if (sp_open(port, SP_MODE_READ_WRITE) != SP_OK)
    {
        fprintf(stderr, "Could not open port %s\n", sp_get_port_name(port));
        sp_free_port(port);
        return 1;
    }

    /* Configure port */
    sp_set_baudrate(port, MOZA_PHF_BAUD);
    sp_set_bits(port, 8);
    sp_set_parity(port, SP_PARITY_NONE);
    sp_set_stopbits(port, 1);
    sp_set_flowcontrol(port, SP_FLOWCONTROL_NONE);

    printf("Port: %s\n", sp_get_port_name(port));
    printf("Pedal: %d, Slot: %d, Freq: %dHz, Strength: %d%%, Duration: %ds\n",
           pedal, slot, hz, strength_pct, seconds);

    /* Setup signal handler */
    signal(SIGINT, sigint_handler);

    /* Calculate strength */
    uint16_t strength = moza_phf_strength((double)strength_pct / 100.0);
    uint16_t freq = moza_phf_freq_hz((double)hz);

    printf("Starting vibration (Ctrl+C to stop)...\n");

    uint8_t frame[MOZA_PHF_MAX_FRAME_SIZE];
    int iterations = seconds * 50;  /* 20ms interval = 50 per second */

    for (int i = 0; i < iterations && running; i++)
    {
        size_t len = moza_phf_build_set((uint8_t)pedal, (uint8_t)slot,
                                        100, freq, strength,
                                        frame, sizeof(frame));
        if (len > 0)
        {
            sp_blocking_write(port, frame, len, 100);
            if (i == 0)
                print_hex("Sent", frame, len);
        }

        drain_and_print_replies();
        usleep(20000);  /* 20ms */
    }

    /* Send stop frame */
    printf("Sending stop frame...\n");
    size_t len = moza_phf_build_stop((uint8_t)pedal, (uint8_t)slot,
                                     frame, sizeof(frame));
    if (len > 0)
    {
        sp_blocking_write(port, frame, len, 100);
        print_hex("Stop", frame, len);
    }

    /* Drain any remaining replies */
    usleep(100000);
    drain_and_print_replies();

    sp_close(port);
    sp_free_port(port);

    printf("Done.\n");
    return 0;
}
