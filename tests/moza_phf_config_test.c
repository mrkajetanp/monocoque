// Parses a MozaPHF config and checks the entries survive
// save_device_config(), which silently drops any key it does not serialise.
// Scratch files go under TMPDIR, or /tmp.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../src/monocoque/helper/confighelper.h"
#include "../src/monocoque/slog/slog.h"

static int failures = 0;
static int checks = 0;

static void check_int(const char* what, long long expected, long long got)
{
    checks++;
    if (expected != got)
    {
        fprintf(stderr, "FAIL: %s = %lld, expected %lld\n", what, got, expected);
        failures++;
    }
}

static void check_true(const char* what, int cond)
{
    checks++;
    if (!cond)
    {
        fprintf(stderr, "FAIL: %s\n", what);
        failures++;
    }
}

/* Two PHF entries sharing one port, plus a third with a nonexistent devpath.
 * Entry 0 relies on the pedal/slot/baud defaults; entry 1 sets them all
 * explicitly, including a `slot` override that differs from the effect's
 * default mapping. */
static const char* CONFIG_TEXT =
"configs = (\n"
"    {\n"
"        sim = \"default\";\n"
"        car = \"default\";\n"
"        devices = (\n"
"        {\n"
"            device       = \"Serial\";\n"
"            type         = \"Haptic\";\n"
"            subtype      = \"MozaPHF\";\n"
"            devpath      = \"/dev/null\";\n"
"            effect       = \"ABS\";\n"
"            tyre         = \"Fronts\";\n"
"            threshold    = 0.1;\n"
"            frequency    = 50;\n"
"            amplitude    = 60;\n"
"            modulation   = \"none\";\n"
"            fps          = 60;\n"
"        },\n"
"        {\n"
"            device       = \"Serial\";\n"
"            type         = \"Haptic\";\n"
"            subtype      = \"MozaPHF\";\n"
"            devpath      = \"/dev/null\";\n"
"            effect       = \"TyreSlip\";\n"
"            tyre         = \"Rears\";\n"
"            pedal        = \"Throttle\";\n"
"            slot         = 3;\n"
"            threshold    = 0.15;\n"
"            frequency    = 40;\n"
"            frequencyMax = 80;\n"
"            amplitude    = 50;\n"
"            amplitudeMax = 100;\n"
"            modulation   = \"frequency\";\n"
"            baud         = 115200;\n"
"            fps          = 30;\n"
"        },\n"
"        {\n"
"            device       = \"Serial\";\n"
"            type         = \"Haptic\";\n"
"            subtype      = \"MozaPHF\";\n"
"            devpath      = \"/dev/serial/by-id/this-port-does-not-exist\";\n"
"            effect       = \"ABS\";\n"
"            pedal        = \"Clutch\";\n"
"            fps          = 60;\n"
"        },\n"
"        {\n"
"            device       = \"Serial\";\n"
"            type         = \"Haptic\";\n"
"            subtype      = \"MozaPHF\";\n"
"            devpath      = \"/dev/null\";\n"
"            effect       = \"Suspension\";\n"
"            tyre         = \"Fronts\";\n"
"            pedal        = \"Brake\";\n"
"            threshold    = 0.02;\n"
"            amplitude    = 25;\n"
"            amplitudeMax = 60;\n"
"            modulation   = \"amplify\";\n"
"            fps          = 60;\n"
"        }\n"
"        );\n"
"    }\n"
");\n";

static int write_file(const char* path, const char* text)
{
    FILE* f = fopen(path, "w");
    if (f == NULL)
        return -1;
    fputs(text, f);
    fclose(f);
    return 0;
}

/* Assert the PHF-specific fields of one parsed entry. */
static void verify_entries(const char* label, DeviceSettings* ds, int n)
{
    printf("-- %s --\n", label);
    check_int("device count", 4, n);
    if (n < 4)
        return;

    /* entry 0: defaults */
    check_int("ds[0].dev_type (Serial)", SIMDEV_SERIAL, ds[0].dev_type);
    check_int("ds[0].dev_subtype (SerialHaptic)",
              SIMDEVTYPE_SERIALHAPTIC, ds[0].dev_subtype);
    check_int("ds[0].dev_subsubtype (MozaPHF)",
              SIMDEVSUBTYPE_MOZA_PHF, ds[0].dev_subsubtype);
    check_int("ds[0].pedal defaults to Brake(2)", 2, ds[0].serialdevsettings.pedal);
    check_int("ds[0].slot defaults to -1 (auto)", -1, ds[0].serialdevsettings.slot);
    check_int("ds[0].baud defaults to 115200", 115200, ds[0].serialdevsettings.baud);
    check_int("ds[0].effect_type (ABS)", EFFECT_ABSBRAKES,
              ds[0].hapticsettings.effect_type);
    check_int("ds[0].modulation (none)", EFFECT_MODULATION_NONE,
              ds[0].hapticsettings.modulation);

    /* entry 1: explicit pedal + slot override */
    check_int("ds[1].dev_subsubtype (MozaPHF)",
              SIMDEVSUBTYPE_MOZA_PHF, ds[1].dev_subsubtype);
    check_int("ds[1].pedal = Throttle(1)", 1, ds[1].serialdevsettings.pedal);
    check_int("ds[1].slot override = 3", 3, ds[1].serialdevsettings.slot);
    check_int("ds[1].baud = 115200", 115200, ds[1].serialdevsettings.baud);
    check_int("ds[1].effect_type (TyreSlip)", EFFECT_TYRESLIP,
              ds[1].hapticsettings.effect_type);
    check_int("ds[1].modulation (frequency)", EFFECT_MODULATION_FREQUENCY,
              ds[1].hapticsettings.modulation);

    /* entry 2: bad devpath must still parse */
    check_int("ds[2].dev_subsubtype (MozaPHF)",
              SIMDEVSUBTYPE_MOZA_PHF, ds[2].dev_subsubtype);
    check_int("ds[2].pedal = Clutch(3)", 3, ds[2].serialdevsettings.pedal);
    /* Opening the port is moza_phf_init()'s job, not the parser's. */
    check_true("ds[2].dev (from devpath) is preserved despite not existing",
               ds[2].dev != NULL
               && strcmp(ds[2].dev, "/dev/serial/by-id/this-port-does-not-exist") == 0);
    check_true("ds[0].dev carries the shared port path",
               ds[0].dev != NULL && strcmp(ds[0].dev, "/dev/null") == 0);
    check_true("ds[1].dev carries the same shared port path",
               ds[1].dev != NULL && strcmp(ds[1].dev, "/dev/null") == 0);

    /* Suspension was once rejected at construction; guard against that. */
    check_int("ds[3].dev_subsubtype (MozaPHF)",
              SIMDEVSUBTYPE_MOZA_PHF, ds[3].dev_subsubtype);
    check_int("ds[3].effect_type (Suspension)", EFFECT_SUSPENSION,
              ds[3].hapticsettings.effect_type);
    check_int("ds[3].pedal = Brake(2)", 2, ds[3].serialdevsettings.pedal);
    check_int("ds[3].modulation (amplify)", EFFECT_MODULATION_AMPLIFY,
              ds[3].hapticsettings.modulation);
    check_int("ds[3].amplitudeMax = 60", 60, ds[3].hapticsettings.amplitudeMax);
}

int main(void)
{
    /* Without slog live, slog_display() never formats its arguments and a
     * bad format string in the parse path passes silently. */
    slog_init("moza_phf_config_test", SLOG_FLAGS_ALL, 1);

    const char* tmpdir = getenv("TMPDIR");
    if (tmpdir == NULL || tmpdir[0] == '\0')
        tmpdir = "/tmp";

    char in_path[512];
    char out_path[512];
    snprintf(in_path, sizeof(in_path), "%s/moza_phf_cfg_in_%d.config", tmpdir, (int)getpid());
    snprintf(out_path, sizeof(out_path), "%s/moza_phf_cfg_out_%d.config", tmpdir, (int)getpid());

    if (write_file(in_path, CONFIG_TEXT) != 0)
    {
        fprintf(stderr, "FAIL: could not write %s\n", in_path);
        return 1;
    }

    /* ---- 1. parse ---- */
    int devices = 0;
    configcheck(in_path, 0, &devices);
    check_int("configcheck device count", 4, devices);

    MonocoqueSettings ms = {0};
    DeviceSettings ds[8] = {0};
    int n = uiloadconfig(in_path, 0, devices, &ms, ds);
    verify_entries("parsed from source config", ds, n);

    /* ---- 2. round-trip through save_device_config ---- */
    /* save_device_config writes into an existing config_t, so start from a
     * copy of the input and rewrite every device entry from DeviceSettings. */
    if (write_file(out_path, CONFIG_TEXT) != 0)
    {
        fprintf(stderr, "FAIL: could not write %s\n", out_path);
        unlink(in_path);
        return 1;
    }

    config_t* cfg = open_monocoque_config(out_path);
    check_true("open_monocoque_config on the scratch copy", cfg != NULL);
    if (cfg != NULL)
    {
        for (int i = 0; i < n && i < 4; i++)
        {
            save_device_config(cfg, out_path, 0, i, &ds[i]);
        }
        close_monocoque_config(cfg);
        free(cfg);

        /* ---- 3. re-parse what was written ---- */
        int devices2 = 0;
        configcheck(out_path, 0, &devices2);
        check_int("device count after save", 4, devices2);

        MonocoqueSettings ms2 = {0};
        DeviceSettings ds2[8] = {0};
        int n2 = uiloadconfig(out_path, 0, devices2, &ms2, ds2);
        verify_entries("re-parsed after save_device_config", ds2, n2);
    }

    unlink(in_path);
    unlink(out_path);

    if (failures > 0)
    {
        fprintf(stderr, "\nmoza_phf_config_test: %d of %d check(s) failed\n",
                failures, checks);
        return 1;
    }

    printf("\nmoza_phf_config_test: all %d checks passed\n", checks);
    return 0;
}
