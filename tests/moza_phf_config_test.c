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

/* One PHF block listing three effects, then a flat PHF entry, then a
 * non-PHF block whose effects list must be ignored. The block sets pedal
 * and ampfactor as defaults; the children override pedal, slot and fps. */
static const char* NESTED_TEXT =
"configs = (\n"
"    {\n"
"        sim = \"default\";\n"
"        car = \"default\";\n"
"        devices = (\n"
"        {\n"
"            device    = \"Serial\";\n"
"            type      = \"Haptic\";\n"
"            subtype   = \"MozaPHF\";\n"
"            devpath   = \"/dev/null\";\n"
"            fps       = 60;\n"
"            pedal     = \"Brake\";\n"
"            ampfactor = 1.5;\n"
"            effects = (\n"
"                { effect = \"ABS\"; tyre = \"Fronts\"; threshold = 0.1; frequency = 50; amplitude = 60; },\n"
"                { effect = \"TyreSlip\"; tyre = \"Rears\"; pedal = \"Throttle\"; slot = 3;\n"
"                  frequency = 40; frequencyMax = 80; amplitude = 50; modulation = \"frequency\"; },\n"
"                { effect = \"Engine\"; pedal = \"Throttle\"; fps = 30; amplitude = 10; }\n"
"            );\n"
"        },\n"
"        {\n"
"            device  = \"Serial\";\n"
"            type    = \"Haptic\";\n"
"            subtype = \"MozaPHF\";\n"
"            devpath = \"/dev/null\";\n"
"            effect  = \"ABS\";\n"
"            pedal   = \"Clutch\";\n"
"        },\n"
"        {\n"
"            device  = \"Serial\";\n"
"            type    = \"Haptic\";\n"
"            devpath = \"/dev/null\";\n"
"            effect  = \"Gear\";\n"
"            effects = ( { effect = \"ABS\"; } );\n"
"        }\n"
"        );\n"
"    }\n"
");\n";

static void verify_nested(const char* label, DeviceSettings* ds, int n)
{
    printf("-- %s --\n", label);
    check_int("nested device count", 5, n);
    if (n < 5)
        return;

    check_int("fx0 MozaPHF", SIMDEVSUBTYPE_MOZA_PHF, ds[0].dev_subsubtype);
    check_int("fx0 effect ABS", EFFECT_ABSBRAKES, ds[0].hapticsettings.effect_type);
    check_int("fx0 tyre Fronts", FRONTS, ds[0].hapticsettings.tyre);
    check_int("fx0 pedal from block (Brake)", 2, ds[0].serialdevsettings.pedal);
    check_int("fx0 fps from block", 60, ds[0].fps);
    check_int("fx0 baud defaults to 115200", 115200, ds[0].serialdevsettings.baud);
    check_true("fx0 ampfactor from block", ds[0].serialdevsettings.ampfactor == 1.5);
    check_true("fx0 dev from block", ds[0].dev != NULL && strcmp(ds[0].dev, "/dev/null") == 0);

    check_int("fx1 MozaPHF", SIMDEVSUBTYPE_MOZA_PHF, ds[1].dev_subsubtype);
    check_int("fx1 effect TyreSlip", EFFECT_TYRESLIP, ds[1].hapticsettings.effect_type);
    check_int("fx1 pedal override (Throttle)", 1, ds[1].serialdevsettings.pedal);
    check_int("fx1 slot override", 3, ds[1].serialdevsettings.slot);
    check_int("fx1 modulation frequency", EFFECT_MODULATION_FREQUENCY,
              ds[1].hapticsettings.modulation);
    check_int("fx1 frequencyMax", 80, ds[1].hapticsettings.frequencyMax);
    check_true("fx1 dev from block", ds[1].dev != NULL && strcmp(ds[1].dev, "/dev/null") == 0);

    check_int("fx2 effect Engine", EFFECT_ENGINERPM, ds[2].hapticsettings.effect_type);
    check_int("fx2 fps override", 30, ds[2].fps);
    check_int("fx2 amplitude", 10, ds[2].hapticsettings.amplitude);

    check_int("flat entry MozaPHF", SIMDEVSUBTYPE_MOZA_PHF, ds[3].dev_subsubtype);
    check_int("flat entry pedal Clutch", 3, ds[3].serialdevsettings.pedal);

    check_true("non-PHF block is not MozaPHF", ds[4].dev_subsubtype != SIMDEVSUBTYPE_MOZA_PHF);
    check_int("non-PHF block keeps its own effect (Gear)", EFFECT_GEARSHIFT,
              ds[4].hapticsettings.effect_type);
}

static config_setting_t* test_devices(config_t* cfg)
{
    config_setting_t* configs = config_lookup(cfg, "configs");
    return config_setting_lookup(config_setting_get_elem(configs, 0), "devices");
}

static int load_nested(const char* path, DeviceSettings* ds)
{
    int devices = 0;
    configcheck(path, 0, &devices);
    MonocoqueSettings ms = {0};
    return uiloadconfig(path, 0, devices, &ms, ds);
}

static void test_nested(const char* tmpdir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/moza_phf_cfg_nested_%d.config", tmpdir, (int)getpid());
    if (write_file(path, NESTED_TEXT) != 0)
    {
        fprintf(stderr, "FAIL: could not write %s\n", path);
        failures++;
        return;
    }

    int devices = 0;
    configcheck(path, 0, &devices);
    check_int("nested configcheck count", 5, devices);

    DeviceSettings ds[8] = {0};
    int n = load_nested(path, ds);
    verify_nested("nested, parsed", ds, n);

    config_t* cfg = open_monocoque_config(path);
    check_true("open nested config", cfg != NULL);
    if (cfg == NULL)
    {
        unlink(path);
        return;
    }
    config_setting_t* devs = test_devices(cfg);
    int block = -9, effect = -9;
    check_true("locate 0", config_device_locate(devs, 0, &block, &effect) && block == 0 && effect == 0);
    check_true("locate 2", config_device_locate(devs, 2, &block, &effect) && block == 0 && effect == 2);
    check_true("locate 3 (flat)", config_device_locate(devs, 3, &block, &effect) && block == 1 && effect == -1);
    check_true("locate 4 (non-PHF)", config_device_locate(devs, 4, &block, &effect) && block == 2 && effect == -1);
    check_true("locate 5 is out of range", !config_device_locate(devs, 5, &block, &effect));

    /* Save every device back, then check where the keys landed. */
    for (int i = 0; i < n && i < 5; i++)
        save_device_config(cfg, path, 0, i, &ds[i]);

    devs = test_devices(cfg);
    config_setting_t* phf = config_setting_get_elem(devs, 0);
    config_setting_t* fx = config_setting_get_member(phf, "effects");
    check_int("effects list survives save", 3, fx == NULL ? -1 : config_setting_length(fx));
    check_true("block gains no effect key", config_setting_get_member(phf, "effect") == NULL);
    check_true("block gains no frequency key", config_setting_get_member(phf, "frequency") == NULL);
    const char* str = NULL;
    check_true("child 0 effect saved in child",
               config_setting_lookup_string(config_setting_get_elem(fx, 0), "effect", &str)
               && strcmp(str, "ABS") == 0);
    check_true("child 0 pedal saved in child",
               config_setting_lookup_string(config_setting_get_elem(fx, 0), "pedal", &str)
               && strcmp(str, "Brake") == 0);
    int ival = 0;
    check_true("child 2 fps override stays in child",
               config_setting_lookup_int(config_setting_get_elem(fx, 2), "fps", &ival) && ival == 30);
    check_true("block fps untouched by child override",
               config_setting_lookup_int(phf, "fps", &ival) && ival == 60);
    check_true("child 0 gains no fps key",
               config_setting_get_member(config_setting_get_elem(fx, 0), "fps") == NULL);

    DeviceSettings ds2[8] = {0};
    int n2 = load_nested(path, ds2);
    verify_nested("nested, re-parsed after save", ds2, n2);

    /* Setting the slot back to auto drops the saved override. */
    ds[1].serialdevsettings.slot = -1;
    save_device_config(cfg, path, 0, 1, &ds[1]);
    fx = config_setting_get_member(config_setting_get_elem(test_devices(cfg), 0), "effects");
    check_true("auto slot removes the slot key",
               fx != NULL && config_setting_get_member(config_setting_get_elem(fx, 1), "slot") == NULL);

    /* Adding a device appends a new block past the last effect. */
    save_device_config(cfg, path, 0, 5, &ds[3]);
    check_int("append adds a block", 4, config_setting_length(test_devices(cfg)));
    check_int("append adds one device", 6, config_device_count(test_devices(cfg)));

    /* Deleting an effect removes only that child... */
    check_int("delete TyreSlip", 0, delete_device_config(cfg, path, 0, 1));
    fx = config_setting_get_member(config_setting_get_elem(test_devices(cfg), 0), "effects");
    check_int("two effects left", 2, fx == NULL ? -1 : config_setting_length(fx));
    check_true("Engine moved up",
               fx != NULL && config_setting_lookup_string(config_setting_get_elem(fx, 1), "effect", &str)
               && strcmp(str, "Engine") == 0);
    /* ...and deleting the last one removes the block. */
    delete_device_config(cfg, path, 0, 0);
    delete_device_config(cfg, path, 0, 0);
    check_int("block removed with its last effect", 3, config_setting_length(test_devices(cfg)));
    check_int("device count after deletes", 3, config_device_count(test_devices(cfg)));

    close_monocoque_config(cfg);
    free(cfg);
    unlink(path);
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

    test_nested(tmpdir);

    if (failures > 0)
    {
        fprintf(stderr, "\nmoza_phf_config_test: %d of %d check(s) failed\n",
                failures, checks);
        return 1;
    }

    printf("\nmoza_phf_config_test: all %d checks passed\n", checks);
    return 0;
}
